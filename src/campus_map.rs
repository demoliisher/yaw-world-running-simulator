//! The road network: GeoJSON features -> routable undirected graph.
//!
//! Matches Python `routing/campus_map.py`. `CampusMap::from_features`
//! builds from an in-memory feature list (a school mod's roads, GCJ-02
//! lng/lat); rings carry optional one-way directions, areas get interior
//! visibility chords, and `crossing: "slow"` points are kept as marks.
//! `plan_point_run` (the retired route-planning mode) is not ported: the
//! simulator consumes `ImmersiveSession` only.

use std::collections::{HashMap, HashSet};

use serde_json::Value;

use crate::dijkstra::dijkstra;
use crate::geo::paths::{append_path, lerp, polyline_distance, polyline_midpoint, truncate_path};
use crate::geo::polygons::{point_in_polygon, ring_distance, segment_inside};
use crate::geo::projection::LocalProjection;
use crate::models::{Area, CapExtension, Edge, Projection, RouteResult};

/// The band half-width (m) a `speed_factor` LineString or ring measures its
/// reach with: a point within this of the geometry carries its factor. The
/// road camber follows the same band the retired track test used.
pub const SPEED_FACTOR_BAND_M: f64 = 5.0;

/// The accepted `speed_factor` range: a mod carrying a value outside it is
/// refused (fast-fail at the mod door, not clamped into the model).
pub const SPEED_FACTOR_MIN: f64 = 1.0;
pub const SPEED_FACTOR_MAX: f64 = 3.0;

/// One speed-factor zone: the geometry that carries a mod's `speed_factor`
/// plus its reach. Points inside an area polygon, or within the band of a
/// ring / polyline, run at the zone's factor (the fastest zone wins).
#[derive(Debug, Clone)]
pub struct SpeedZone {
    pub factor: f64,
    pub kind: SpeedZoneKind,
}

/// The geometry shapes a `speed_factor` can attach to.
#[derive(Debug, Clone)]
pub enum SpeedZoneKind {
    /// Polygon `traverse: "area"`: inside the ring.
    Area(Vec<(f64, f64)>),
    /// Polygon `traverse: "ring"`: within the band of the ring.
    Ring(Vec<(f64, f64)>),
    /// LineString: within the band of the polyline.
    Line(Vec<(f64, f64)>),
}

impl SpeedZoneKind {
    fn covers(&self, x: f64, y: f64) -> bool {
        match self {
            SpeedZoneKind::Area(ring) => point_in_polygon(x, y, ring),
            SpeedZoneKind::Ring(ring) => ring_distance(x, y, ring) <= SPEED_FACTOR_BAND_M,
            SpeedZoneKind::Line(pts) => polyline_distance(x, y, pts) <= SPEED_FACTOR_BAND_M,
        }
    }
}

/// The routable campus graph plus the queries the simulator needs.
#[derive(Debug, Clone)]
pub struct CampusMap {
    pub features: Vec<Value>,
    pub proj: LocalProjection,
    pub coords: Vec<(f64, f64)>,
    pub edges: Vec<Edge>,
    pub areas: Vec<Area>,
    /// edge -> area (boundary/chord)
    pub edge_area: HashMap<usize, usize>,
    /// in-area chord edges
    pub crossing_eids: HashSet<usize>,
    pub labels: Vec<(String, (f64, f64))>,
    /// Marked junctions (`crossing: "slow"` Points): (desc, xy).
    pub slow_spots: Vec<(String, (f64, f64))>,
    /// Mod zones with a `speed_factor` property, as parsed.
    pub speed_zones: Vec<SpeedZone>,
    /// The `crossing: "randlane"` Point: the track lane decision mark.
    pub randlane_mark: Option<(f64, f64)>,
    /// Per node: (neighbour, weight, edge id, forward).
    pub adj: Vec<Vec<(usize, f64, usize, bool)>>,
    /// Edges a query may project onto (everything but area chords).
    pub proj_eids: Vec<usize>,
    /// proj_eids not excluded from checkpoint generation.
    pub random_eids: Vec<usize>,
    pub random_total_m: f64,
    /// Rounded lon/lat key -> node id (altitude lookups).
    pub node_index: std::collections::HashMap<(i64, i64), usize>,
}

impl CampusMap {
    /// Build from a GeoJSON file path.
    pub fn from_path(path: impl AsRef<std::path::Path>) -> Result<Self, String> {
        let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
        let data: Value = serde_json::from_str(&text).map_err(|e| e.to_string())?;
        let features = data
            .get("features")
            .and_then(|f| f.as_array())
            .cloned()
            .unwrap_or_default();
        Self::from_features(features)
    }

    /// Build from an in-memory feature list (a school mod's roads).
    pub fn from_features(features: Vec<Value>) -> Result<Self, String> {
        let positions: Vec<(f64, f64)> = features.iter().flat_map(iter_positions).collect();
        if positions.is_empty() {
            return Err("GeoJSON contains no usable road coordinates".to_string());
        }
        let lon0 = positions.iter().map(|p| p.0).sum::<f64>() / positions.len() as f64;
        let lat0 = positions.iter().map(|p| p.1).sum::<f64>() / positions.len() as f64;
        let proj = LocalProjection::new(lon0, lat0);

        let mut map = Self {
            features,
            proj,
            coords: vec![],
            edges: vec![],
            areas: vec![],
            edge_area: HashMap::new(),
            crossing_eids: HashSet::new(),
            labels: vec![],
            slow_spots: vec![],
            speed_zones: vec![],
            randlane_mark: None,
            adj: vec![],
            proj_eids: vec![],
            random_eids: vec![],
            random_total_m: 0.0,
            node_index: HashMap::new(),
        };
        map.build()?;
        Ok(map)
    }

    fn build(&mut self) -> Result<(), String> {
        let mut node_index_storage: HashMap<(i64, i64), usize> = HashMap::new();
        let node_index: &mut HashMap<(i64, i64), usize> = &mut node_index_storage;
        let mut pairs: HashSet<(usize, usize)> = HashSet::new();

        let features = self.features.clone();
        for (fi, feat) in features.iter().enumerate() {
            let geom = feat.get("geometry").cloned().unwrap_or(Value::Null);
            let props = feat.get("properties").cloned().unwrap_or(Value::Null);
            let desc = props
                .get("desc")
                .and_then(|d| d.as_str())
                .map(|s| s.to_string())
                .unwrap_or_else(|| format!("Feature {}", fi + 1));
            let gtype = geom.get("type").and_then(|t| t.as_str()).unwrap_or("");

            match gtype {
                "Point" => {
                    // Marked spots on the road network; not routable, only
                    // the mark is kept. "slow" = the pace schedule slows
                    // there unconditionally; "randlane" = the track lane
                    // decision point (each passage re-picks a lane).
                    let crossing = props
                        .get("crossing")
                        .and_then(|c| c.as_str())
                        .unwrap_or("")
                        .trim()
                        .to_lowercase();
                    if crossing == "slow" || crossing == "randlane" {
                        if let Some(p) = geom.get("coordinates").and_then(pos2) {
                            let xy = self.proj.xy(p.0, p.1);
                            if crossing == "randlane" {
                                self.randlane_mark = Some(xy);
                            } else {
                                self.slow_spots.push((desc.clone(), xy));
                            }
                        }
                    }
                }
                "LineString" => {
                    let lonlat: Vec<(f64, f64)> = geom
                        .get("coordinates")
                        .and_then(|c| c.as_array())
                        .map(|a| a.iter().filter_map(pos2).collect())
                        .unwrap_or_default();
                    self.add_polyline(&lonlat, fi, &desc, "line", node_index, &mut pairs);
                    if lonlat.len() >= 2 {
                        let pts: Vec<(f64, f64)> =
                            lonlat.iter().map(|p| self.proj.xy(p.0, p.1)).collect();
                        let mid = polyline_midpoint(&pts);
                        self.labels.push((desc.clone(), mid));
                        // A mod's `speed_factor` on a line: the band along it.
                        if let Some(factor) = props.get("speed_factor").and_then(|v| v.as_f64()) {
                            if !(SPEED_FACTOR_MIN..=SPEED_FACTOR_MAX).contains(&factor) {
                                return Err(format!(
                                    "feature {desc:?}: speed_factor {factor} outside \
                                     [{SPEED_FACTOR_MIN}, {SPEED_FACTOR_MAX}]"
                                ));
                            }
                            self.speed_zones.push(SpeedZone {
                                factor,
                                kind: SpeedZoneKind::Line(pts),
                            });
                        }
                    }
                }
                "Polygon" => {
                    let rings: Vec<Vec<(f64, f64)>> = geom
                        .get("coordinates")
                        .and_then(|c| c.as_array())
                        .map(|a| {
                            a.iter()
                                .map(|r| {
                                    r.as_array()
                                        .map(|r| r.iter().filter_map(pos2).collect::<Vec<_>>())
                                        .unwrap_or_default()
                                })
                                .collect()
                        })
                        .unwrap_or_default();
                    if rings.is_empty() {
                        continue;
                    }
                    let traverse = props
                        .get("traverse")
                        .and_then(|t| t.as_str())
                        .unwrap_or("area");
                    let kind: &'static str = if traverse == "area" { "area" } else { "ring" };
                    let mut run_dir = props
                        .get("run_direction")
                        .and_then(|t| t.as_str())
                        .unwrap_or("")
                        .trim()
                        .to_lowercase();
                    match run_dir.as_str() {
                        "ccw" | "counterclockwise" => run_dir = "ccw".to_string(),
                        "cw" | "clockwise" => run_dir = "cw".to_string(),
                        _ => run_dir.clear(),
                    }
                    if kind != "ring" {
                        run_dir.clear(); // areas are freely traversable
                    }
                    let mut outer = rings[0].clone();
                    if outer.len() < 3 {
                        continue;
                    }
                    if outer[0] == outer[outer.len() - 1] {
                        outer.pop();
                    }
                    let mut ring_xy: Vec<(f64, f64)> =
                        outer.iter().map(|p| self.proj.xy(p.0, p.1)).collect();
                    // A mod's `speed_factor` on the polygon: the zone keeps
                    // the polygon's own kind — an area covers its interior,
                    // a ring its band. The factor is range-checked here, so
                    // a nonsensical mod refuses at the door.
                    if let Some(factor) = props.get("speed_factor").and_then(|v| v.as_f64()) {
                        if !(SPEED_FACTOR_MIN..=SPEED_FACTOR_MAX).contains(&factor) {
                            return Err(format!(
                                "feature {desc:?}: speed_factor {factor} outside \
                                 [{SPEED_FACTOR_MIN}, {SPEED_FACTOR_MAX}]"
                            ));
                        }
                        let kind = if kind == "area" {
                            SpeedZoneKind::Area(ring_xy.clone())
                        } else {
                            SpeedZoneKind::Ring(ring_xy.clone())
                        };
                        self.speed_zones.push(SpeedZone { factor, kind });
                    }
                    if !run_dir.is_empty() {
                        // Align vertex order with the requested direction
                        // (planar coordinates, y points north).
                        let area2: f64 = ring_xy
                            .iter()
                            .enumerate()
                            .map(|(i, p)| {
                                let q = ring_xy[(i + 1) % ring_xy.len()];
                                p.0 * q.1 - q.0 * p.1
                            })
                            .sum();
                        let stored_ccw = area2 > 0.0;
                        if (run_dir == "ccw") != stored_ccw {
                            outer.reverse();
                            ring_xy.reverse();
                        }
                    }
                    let node_ids: Vec<usize> =
                        outer.iter().map(|p| self.node(p.0, p.1, node_index)).collect();
                    let mut boundary_eids = vec![];
                    let edge_kind = if kind == "area" { "area_boundary" } else { "ring" };
                    for i in 0..outer.len() {
                        let eid = self.add_segment(
                            outer[i],
                            outer[(i + 1) % outer.len()],
                            fi,
                            &desc,
                            edge_kind,
                            !run_dir.is_empty(),
                            node_index,
                            &mut pairs,
                        );
                        if let Some(eid) = eid {
                            boundary_eids.push(eid);
                        }
                    }
                    let ai = self.areas.len();
                    let cx = ring_xy.iter().map(|p| p.0).sum::<f64>() / ring_xy.len() as f64;
                    let cy = ring_xy.iter().map(|p| p.1).sum::<f64>() / ring_xy.len() as f64;
                    self.labels.push((desc.clone(), (cx, cy)));
                    self.areas.push(Area {
                        desc: desc.clone(),
                        kind,
                        ring_xy,
                        node_ids,
                        boundary_eids,
                        chord_eids: vec![],
                        run_direction: run_dir,
                    });
                    for eid in self.areas[ai].boundary_eids.clone() {
                        self.edge_area.insert(eid, ai);
                    }
                    // Inner rings (holes) contribute boundaries only.
                    for hole in rings.iter().skip(1) {
                        let mut pts = hole.clone();
                        if pts.len() >= 3 {
                            if pts[0] == pts[pts.len() - 1] {
                                pts.pop();
                            }
                            for i in 0..pts.len() {
                                self.add_segment(
                                    pts[i],
                                    pts[(i + 1) % pts.len()],
                                    fi,
                                    &desc,
                                    "ring",
                                    false,
                                    node_index,
                                    &mut pairs,
                                );
                            }
                        }
                    }
                }
                _ => {}
            }
        }

        if self.coords.is_empty() {
            return Err("Map contains no valid nodes".to_string());
        }

        // Area chords only after all lines and rings, so they do not
        // duplicate existing roads.
        for ai in 0..self.areas.len() {
            if self.areas[ai].kind == "area" {
                self.build_area_chords(ai, &mut pairs);
            }
        }

        self.adj = vec![vec![]; self.coords.len()];
        for (eid, e) in self.edges.iter().enumerate() {
            self.adj[e.u].push((e.v, e.length, eid, true));
            if !e.oneway {
                self.adj[e.v].push((e.u, e.length, eid, false));
            }
        }

        self.proj_eids = (0..self.edges.len())
            .filter(|&i| self.edges[i].kind != "area_chord")
            .collect();
        // Features marked random_exclude are off limits for generated
        // checkpoints (the roads leading to the campus gates).
        let excluded: HashSet<usize> = self
            .features
            .iter()
            .enumerate()
            .filter(|(_, f)| {
                f.get("properties")
                    .map(|p| p.get("random_exclude").is_some())
                    .unwrap_or(false)
            })
            .map(|(fi, _)| fi)
            .collect();
        self.random_eids = self
            .proj_eids
            .iter()
            .cloned()
            .filter(|eid| !excluded.contains(&self.edges[*eid].feature_id))
            .collect();
        if self.random_eids.is_empty() {
            self.random_eids = self.proj_eids.clone();
        }
        self.random_total_m = self.random_eids.iter().map(|&eid| self.edges[eid].length).sum();
        self.node_index = node_index_storage;
        Ok(())
    }

    fn node(
        &mut self,
        lon: f64,
        lat: f64,
        node_index: &mut HashMap<(i64, i64), usize>,
    ) -> usize {
        // Round to 7 decimals like the Python `round(lon, 7)` key.
        let key = (to_key(lon), to_key(lat));
        if let Some(&idx) = node_index.get(&key) {
            return idx;
        }
        let idx = self.coords.len();
        node_index.insert(key, idx);
        self.coords.push(self.proj.xy(lon, lat));
        idx
    }

    #[allow(clippy::too_many_arguments)]
    fn add_segment(
        &mut self,
        a: (f64, f64),
        b: (f64, f64),
        feature_id: usize,
        desc: &str,
        kind: &'static str,
        oneway: bool,
        node_index: &mut HashMap<(i64, i64), usize>,
        pairs: &mut HashSet<(usize, usize)>,
    ) -> Option<usize> {
        let u = self.node(a.0, a.1, node_index);
        let v = self.node(b.0, b.1, node_index);
        if u == v {
            return None;
        }
        let (ax, ay) = self.coords[u];
        let (bx, by) = self.coords[v];
        let length = (bx - ax).hypot(by - ay);
        if length < 1e-6 {
            return None;
        }
        let eid = self.edges.len();
        self.edges.push(Edge {
            u,
            v,
            length,
            feature_id,
            desc: desc.to_string(),
            kind,
            oneway,
        });
        pairs.insert((u.min(v), u.max(v)));
        Some(eid)
    }

    #[allow(clippy::too_many_arguments)]
    fn add_polyline(
        &mut self,
        lonlat: &[(f64, f64)],
        feature_id: usize,
        desc: &str,
        kind: &'static str,
        node_index: &mut HashMap<(i64, i64), usize>,
        pairs: &mut HashSet<(usize, usize)>,
    ) {
        for w in lonlat.windows(2) {
            self.add_segment(w[0], w[1], feature_id, desc, kind, false, node_index, pairs);
        }
    }

    fn build_area_chords(&mut self, ai: usize, pairs: &mut HashSet<(usize, usize)>) {
        let nodes = self.areas[ai].node_ids.clone();
        let ring = self.areas[ai].ring_xy.clone();
        let desc = self.areas[ai].desc.clone();
        let n = nodes.len();
        for i in 0..n {
            for j in i + 1..n {
                let (u, v) = (nodes[i], nodes[j]);
                let pair = (u.min(v), u.max(v));
                if pairs.contains(&pair) {
                    continue;
                }
                let a = self.coords[u];
                let b = self.coords[v];
                if !segment_inside(a, b, &ring) {
                    continue;
                }
                let length = (b.0 - a.0).hypot(b.1 - a.1);
                if length < 1e-6 {
                    continue;
                }
                let eid = self.edges.len();
                self.edges.push(Edge {
                    u,
                    v,
                    length,
                    feature_id: usize::MAX,
                    desc: desc.clone(),
                    kind: "area_chord",
                    oneway: false,
                });
                pairs.insert(pair);
                self.areas[ai].chord_eids.push(eid);
                self.edge_area.insert(eid, ai);
                self.crossing_eids.insert(eid);
            }
        }
    }

    /// The area freely traversable at (x, y), if any.
    pub fn area_at(&self, x: f64, y: f64) -> Option<usize> {
        self.areas
            .iter()
            .position(|a| a.kind == "area" && point_in_polygon(x, y, &a.ring_xy))
    }

    /// The pace multiplier the mod puts on (x, y): the fastest covering
    /// zone's factor, 1.0 when no zone reaches here.
    pub fn factor_at(&self, x: f64, y: f64) -> f64 {
        let mut factor = 1.0;
        for zone in &self.speed_zones {
            if zone.factor > factor && zone.kind.covers(x, y) {
                factor = zone.factor;
            }
        }
        factor
    }

    /// Orthogonal projection onto the nearest road (area chords excluded).
    pub fn nearest_projection(&self, x: f64, y: f64) -> Result<Projection, String> {
        let mut best: Option<Projection> = None;
        for &eid in &self.proj_eids {
            let e = &self.edges[eid];
            let (ax, ay) = self.coords[e.u];
            let (bx, by) = self.coords[e.v];
            let (dx, dy) = (bx - ax, by - ay);
            let ll = dx * dx + dy * dy;
            if ll <= 0.0 {
                continue;
            }
            let t = (((x - ax) * dx + (y - ay) * dy) / ll).clamp(0.0, 1.0);
            let (fx, fy) = (ax + t * dx, ay + t * dy);
            let d = (x - fx).hypot(y - fy);
            if best.as_ref().map_or(true, |b| d < b.dist - 1e-9) {
                best = Some(Projection { edge_id: eid, t, foot: (fx, fy), dist: d });
            }
        }
        best.ok_or_else(|| "Road network is empty; cannot project".to_string())
    }

    /// A -> nearest-road foot C -> route -> foot D -> B, with temporary
    /// connectors. `snap_radius` suppresses a connector when the point
    /// already lies that close to its road.
    pub fn shortest_route(
        &self,
        axy: (f64, f64),
        bxy: (f64, f64),
        snap_radius: f64,
    ) -> Option<RouteResult> {
        let pa = self.nearest_projection(axy.0, axy.1).ok()?;
        let pb = self.nearest_projection(bxy.0, bxy.1).ok()?;

        let mut coords = self.coords.clone();
        let mut adj: Vec<Vec<(usize, f64, usize, bool)>> =
            self.adj.iter().cloned().collect();
        let mut next_eid = self.edges.len();
        let mut local_crossing: HashMap<usize, usize> = HashMap::new();

        // Split the original edges containing C and D, inserting virtual
        // nodes; two feet on the same edge are split together.
        let mut groups: HashMap<usize, Vec<(f64, u8)>> = HashMap::new(); // tag: 0=C, 1=D
        groups.entry(pa.edge_id).or_default().push((pa.t, 0));
        groups.entry(pb.edge_id).or_default().push((pb.t, 1));

        let mut tag_node: HashMap<u8, usize> = HashMap::new();
        let mut group_keys: Vec<usize> = groups.keys().cloned().collect();
        group_keys.sort();
        for eid in group_keys {
            let items = &groups[&eid];
            let e = &self.edges[eid];
            let (u, v) = (e.u, e.v);
            let oneway = e.oneway;
            let length = e.length;
            adj[u].retain(|item| item.2 != eid);
            adj[v].retain(|item| item.2 != eid);

            let mut items = items.clone();
            items.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
            let mut prev_node = u;
            let mut prev_t = 0.0_f64;
            for &(t, tag) in &items {
                if (t - prev_t).abs() <= 1e-12 {
                    tag_node.insert(tag, prev_node);
                    continue;
                }
                if t <= 1e-9 {
                    tag_node.insert(tag, u);
                    continue;
                }
                if t >= 1.0 - 1e-9 {
                    tag_node.insert(tag, v);
                    continue;
                }
                let node = coords.len();
                coords.push(lerp(self.coords[u], self.coords[v], t));
                adj.push(vec![]);
                let w = (t - prev_t) * length;
                // Sub-edges follow the original edge direction; one-way
                // edges only forward.
                adj[prev_node].push((node, w, eid, true));
                if !oneway {
                    adj[node].push((prev_node, w, eid, false));
                }
                tag_node.insert(tag, node);
                prev_node = node;
                prev_t = t;
            }
            let w = (1.0 - prev_t) * length;
            if w > 1e-9 {
                adj[prev_node].push((v, w, eid, true));
                if !oneway {
                    adj[v].push((prev_node, w, eid, false));
                }
            }
        }

        let c_node = tag_node[&0];
        let d_node = tag_node[&1];

        // When C or D lands mid-boundary of an area, connect it to every
        // boundary vertex so the plaza stays crossable from this edge.
        let area_of_boundary_edge =
            |eid: usize| -> Option<usize> {
                if self.edges[eid].kind != "area_boundary" {
                    return None;
                }
                self.edge_area.get(&eid).cloned()
            };
        for (proj, node_tag) in [(&pa, 0u8), (&pb, 1u8)] {
            if !(0.0 < proj.t && proj.t < 1.0) {
                continue;
            }
            let Some(ai) = area_of_boundary_edge(proj.edge_id) else { continue };
            let node = tag_node[&node_tag];
            let here = coords[node];
            let e = &self.edges[proj.edge_id];
            let area_nodes = self.areas[ai].node_ids.clone();
            let ring = self.areas[ai].ring_xy.clone();
            for &vid in &area_nodes {
                if vid == node || vid == e.u || vid == e.v {
                    continue;
                }
                if !segment_inside(here, coords[vid], &ring) {
                    continue;
                }
                let w = dist(coords[node], coords[vid]);
                if w >= 1e-9 {
                    let eid = next_eid;
                    next_eid += 1;
                    adj[node].push((vid, w, eid, true));
                    adj[vid].push((node, w, eid, true));
                    local_crossing.insert(eid, ai);
                }
            }
        }

        // C and D on different edges of the same area boundary: a direct
        // interior chord when visible.
        let ai_c = area_of_boundary_edge(pa.edge_id);
        let ai_d = area_of_boundary_edge(pb.edge_id);
        if let (Some(ac), Some(ad)) = (ai_c, ai_d) {
            if ac == ad
                && pa.edge_id != pb.edge_id
                && 0.0 < pa.t
                && pa.t < 1.0
                && 0.0 < pb.t
                && pb.t < 1.0
            {
                let ring = self.areas[ac].ring_xy.clone();
                if segment_inside(coords[c_node], coords[d_node], &ring) {
                    let w = dist(coords[c_node], coords[d_node]);
                    if w >= 1e-9 && c_node != d_node {
                        let eid = next_eid;
                        next_eid += 1;
                        adj[c_node].push((d_node, w, eid, true));
                        adj[d_node].push((c_node, w, eid, true));
                        local_crossing.insert(eid, ac);
                    }
                }
                let _ = next_eid;
            }
        }

        let (net_m, node_path, used_eids) = dijkstra(&adj, coords.len(), c_node, d_node)?;
        let path: Vec<(f64, f64)> = node_path.iter().map(|&i| coords[i]).collect();

        let mut areas_used: HashSet<usize> = HashSet::new();
        if let Some(a) = self.area_at(axy.0, axy.1) {
            areas_used.insert(a);
        }
        if let Some(b) = self.area_at(bxy.0, bxy.1) {
            areas_used.insert(b);
        }
        for eid in used_eids {
            if let Some(ai) = local_crossing.get(&eid) {
                areas_used.insert(*ai);
            } else if self.crossing_eids.contains(&eid) {
                areas_used.insert(self.edge_area[&eid]);
            }
        }

        let snap_a = snap_radius > 0.0 && pa.dist <= snap_radius + 1e-9;
        let snap_b = snap_radius > 0.0 && pb.dist <= snap_radius + 1e-9;
        let ac_m = if snap_a { 0.0 } else { pa.dist };
        let bd_m = if snap_b { 0.0 } else { pb.dist };
        Some(RouteResult {
            a_xy: axy,
            b_xy: bxy,
            c_xy: pa.foot,
            d_xy: pb.foot,
            c_lonlat: self.proj.lonlat(pa.foot.0, pa.foot.1),
            d_lonlat: self.proj.lonlat(pb.foot.0, pb.foot.1),
            path,
            ac_m,
            net_m,
            bd_m,
            total_m: ac_m + net_m + bd_m,
            proj_a: pa,
            proj_b: pb,
            areas_used: areas_used.into_iter().collect(),
            snap_a,
            snap_b,
        })
    }

    /// Length-uniform random point on a traversable road (lon/lat).
    /// Checkpoint generation skips `random_exclude` features.
    pub fn random_road_point(&self, rng: &mut impl FnMut() -> f64) -> Result<(f64, f64), String> {
        if self.random_total_m <= 0.0 {
            return Err("Road network is empty; cannot sample a point".to_string());
        }
        let mut r = rng() * self.random_total_m;
        let mut chosen = self.random_eids[self.random_eids.len() - 1];
        for &eid in &self.random_eids {
            let e = &self.edges[eid];
            if r <= e.length {
                chosen = eid;
                break;
            }
            r -= e.length;
        }
        let e = &self.edges[chosen];
        let (ax, ay) = self.coords[e.u];
        let (bx, by) = self.coords[e.v];
        let t = rng();
        Ok(self.proj.lonlat(ax + (bx - ax) * t, ay + (by - ay) * t))
    }

    /// Same distribution as [`random_road_point`], from two pre-drawn
    /// uniforms — for callers that own a single rng stream.
    pub fn random_road_point_seeded(&self, r1: f64, r2: f64) -> Result<(f64, f64), String> {
        if self.random_total_m <= 0.0 {
            return Err("Road network is empty; cannot sample a point".to_string());
        }
        let mut r = r1 * self.random_total_m;
        let mut chosen = self.random_eids[self.random_eids.len() - 1];
        for &eid in &self.random_eids {
            let e = &self.edges[eid];
            if r <= e.length {
                chosen = eid;
                break;
            }
            r -= e.length;
        }
        let e = &self.edges[chosen];
        let (ax, ay) = self.coords[e.u];
        let (bx, by) = self.coords[e.v];
        Ok(self.proj.lonlat(ax + (bx - ax) * r2, ay + (by - ay) * r2))
    }

    /// Track vertices that connect to non-track roads (track entrances).
    fn track_access_nodes(&self, track: &Area) -> Vec<usize> {
        let boundary: HashSet<usize> = track.boundary_eids.iter().cloned().collect();
        let mut incident: HashMap<usize, Vec<usize>> = HashMap::new();
        for (eid, e) in self.edges.iter().enumerate() {
            if boundary.contains(&eid) {
                continue;
            }
            incident.entry(e.u).or_default().push(eid);
            incident.entry(e.v).or_default().push(eid);
        }
        let mut out = vec![];
        for &nid in &track.node_ids {
            if incident.contains_key(&nid) && !out.contains(&nid) {
                out.push(nid);
            }
        }
        out
    }

    /// Running track geometry for the stroll: (ring, lane-decision point).
    ///
    /// The `"田径场跑道"` (running-track) match is a **data contract**, kept verbatim: `desc`
    /// values come from the mod document as written in yaw-world-school-modules, and that
    /// repository names the track in Chinese. Renaming here would silently drop the track from
    /// every stroll and every cap extension.
    pub fn track_lane_guide(&self) -> Option<(Vec<(f64, f64)>, (f64, f64))> {
        let track = self
            .areas
            .iter()
            .find(|a| a.desc == "田径场跑道" && a.kind == "ring")?;
        if track.ring_xy.len() < 3 {
            return None;
        }
        // The lane-decision point is the mod's `crossing: "randlane"` mark
        // (each passage of it re-picks a lane) — a map annotation, not an
        // inferred position. Maps without the mark fall back to the
        // track's northernmost boundary node.
        if let Some(mark) = self.randlane_mark {
            return Some((track.ring_xy.clone(), mark));
        }
        let access = self.track_access_nodes(track);
        if access.is_empty() {
            return None;
        }
        let mut north = access[0];
        for &nid in access.iter().skip(1) {
            if self.coords[nid].1 > self.coords[north].1 {
                north = nid;
            }
        }
        Some((track.ring_xy.clone(), self.coords[north]))
    }

    /// Run counterclockwise from a track entrance for `distance` metres.
    fn track_loop_path(
        &self,
        track: &Area,
        access_node: usize,
        distance: f64,
    ) -> Vec<(f64, f64)> {
        if distance <= 1e-9 || track.boundary_eids.is_empty() {
            return vec![];
        }
        let mut idx = None;
        for (i, &eid) in track.boundary_eids.iter().enumerate() {
            if self.edges[eid].u == access_node {
                idx = Some(i);
                break;
            }
        }
        let Some(mut idx) = idx else { return vec![] };
        let mut pts = vec![self.coords[access_node]];
        let mut remaining = distance;
        let n = track.boundary_eids.len();
        let mut guard = 0;
        while remaining > 1e-9 && guard < 300_000 {
            guard += 1;
            let e = &self.edges[track.boundary_eids[idx]];
            let take = remaining.min(e.length);
            if e.length > 1e-12 {
                pts.push(lerp(self.coords[e.u], self.coords[e.v], take / e.length));
            } else {
                pts.push(self.coords[e.v]);
            }
            remaining -= take;
            idx = (idx + 1) % n;
        }
        pts
    }

    /// Travel from `last_xy` to the track and keep running to the cap.
    pub fn plan_track_extension(
        &self,
        last_xy: (f64, f64),
        base_total: f64,
        target_m: f64,
    ) -> CapExtension {
        let cap_m = target_m;
        // `"田径场跑道"` is the mod's track name (data contract, see track_lane_guide).
        let Some(track) = self
            .areas
            .iter()
            .find(|a| a.desc == "田径场跑道" && a.kind == "ring")
        else {
            return empty_cap(cap_m, "no_track");
        };
        if base_total >= cap_m - 1e-9 {
            return empty_cap(cap_m, "over");
        }

        let mut best: Option<(usize, RouteResult)> = None;
        for nid in self.track_access_nodes(track) {
            let Some(transit) = self.shortest_route(last_xy, self.coords[nid], 0.0) else {
                continue;
            };
            if best.as_ref().map_or(true, |(_, b)| transit.total_m < b.total_m) {
                best = Some((nid, transit));
            }
        }
        let Some((entry_node, transit)) = best else {
            return empty_cap(cap_m, "no_track");
        };

        let need = cap_m - base_total;
        if transit.total_m >= need - 1e-9 {
            // Cap reached before or just after entering the track.
            return CapExtension {
                cap_m,
                transit_m: transit.total_m.min(need),
                track_m: 0.0,
                limit_state: "transit".to_string(),
                transit_leg: Some(transit.clone()),
                track_entry_xy: Some(self.coords[entry_node]),
                areas_used: transit.areas_used.clone(),
                path: truncate_path(&transit.path, need),
                extra_m: need,
            };
        }

        let transit_m = transit.total_m;
        let track_m = cap_m - base_total - transit_m;
        let track_path = self.track_loop_path(track, entry_node, track_m);
        let mut path: Vec<(f64, f64)> = vec![];
        append_path(&mut path, &transit.path);
        append_path(&mut path, &track_path);
        CapExtension {
            cap_m,
            transit_m,
            track_m,
            limit_state: "track".to_string(),
            transit_leg: Some(transit.clone()),
            track_entry_xy: Some(self.coords[entry_node]),
            areas_used: transit.areas_used.clone(),
            path,
            extra_m: cap_m - base_total,
        }
    }
}

fn empty_cap(cap_m: f64, state: &str) -> CapExtension {
    CapExtension {
        cap_m,
        transit_m: 0.0,
        track_m: 0.0,
        limit_state: state.to_string(),
        transit_leg: None,
        track_entry_xy: None,
        areas_used: vec![],
        path: vec![],
        extra_m: 0.0,
    }
}

fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    (b.0 - a.0).hypot(b.1 - a.1)
}

/// Round to 7 decimals and scale to an integer hash key (the Python code
/// rounds coordinates to 7 decimals before deduplicating nodes).
fn to_key(v: f64) -> i64 {
    (v * 1e7).round() as i64
}

fn pos2(p: &Value) -> Option<(f64, f64)> {
    let arr = p.as_array()?;
    if arr.len() < 2 {
        return None;
    }
    Some((arr[0].as_f64()?, arr[1].as_f64()?))
}

fn iter_positions(feat: &Value) -> Vec<(f64, f64)> {
    let geom = match feat.get("geometry") {
        Some(g) => g,
        None => return vec![],
    };
    match geom.get("type").and_then(|t| t.as_str()) {
        Some("Point") => geom
            .get("coordinates")
            .and_then(pos2)
            .map(|p| vec![p])
            .unwrap_or_default(),
        Some("LineString") => geom
            .get("coordinates")
            .and_then(|c| c.as_array())
            .map(|a| a.iter().filter_map(pos2).collect())
            .unwrap_or_default(),
        Some("Polygon") => geom
            .get("coordinates")
            .and_then(|c| c.as_array())
            .map(|a| {
                a.iter()
                    .flat_map(|r| {
                        r.as_array()
                            .map(|r| r.iter().filter_map(pos2).collect::<Vec<_>>())
                            .unwrap_or_default()
                    })
                    .collect()
            })
            .unwrap_or_default(),
        _ => vec![],
    }
}

#[cfg(test)]
mod speed_zone_tests {
    use super::*;
    use serde_json::json;

    /// One small map: a road across the middle plus the zone features under test.
    fn map_with(extra_features: Vec<serde_json::Value>) -> CampusMap {
        let mut features = vec![json!({
            "type": "Feature", "properties": {"desc": "road"},
            "geometry": {"type": "LineString",
                         "coordinates": [[0.0, 0.0], [0.001, 0.0]]}
        })];
        features.extend(extra_features);
        CampusMap::from_features(features).expect("the fixture map builds")
    }

    /// The projected metre position of a GeoJSON lng/lat on the fixture map.
    fn xy(map: &CampusMap, lng: f64, lat: f64) -> (f64, f64) {
        map.proj.xy(lng, lat)
    }

    #[test]
    fn a_map_without_zones_answers_one_everywhere() {
        let map = map_with(vec![]);
        let p = xy(&map, 0.0005, 0.0);
        assert_eq!(map.factor_at(p.0, p.1), 1.0);
    }

    #[test]
    fn an_area_zone_covers_its_interior_only() {
        let map = map_with(vec![json!({
            "type": "Feature",
            "properties": {"desc": "plaza", "traverse": "area", "speed_factor": 1.3},
            "geometry": {"type": "Polygon", "coordinates": [[
                [0.0, 0.0], [0.002, 0.0], [0.002, 0.001], [0.0, 0.001], [0.0, 0.0]
            ]]}
        })]);
        let inside = xy(&map, 0.001, 0.0005);
        assert!((map.factor_at(inside.0, inside.1) - 1.3).abs() < 1e-9);
        let outside = xy(&map, 0.004, 0.004);
        assert_eq!(map.factor_at(outside.0, outside.1), 1.0);
    }

    #[test]
    fn a_ring_zone_covers_its_band() {
        let map = map_with(vec![json!({
            "type": "Feature",
            "properties": {"desc": "track", "traverse": "ring", "speed_factor": 1.25},
            "geometry": {"type": "Polygon", "coordinates": [[
                [0.004, 0.0], [0.006, 0.0], [0.006, 0.002], [0.004, 0.002], [0.004, 0.0]
            ]]}
        })]);
        // On the ring's edge: within the 5 m band.
        let on_edge = xy(&map, 0.005, 0.0);
        assert!((map.factor_at(on_edge.0, on_edge.1) - 1.25).abs() < 1e-9);
        // Deep inside the ring (well past the band): no factor.
        let deep = xy(&map, 0.005, 0.001);
        let deep_xy = map.proj.xy(deep.0, deep.1);
        let _ = deep_xy;
        let deep_m = map.proj.xy(0.005, 0.001);
        // 0.001° lat is ~111 m, far past the band.
        assert_eq!(map.factor_at(deep_m.0, deep_m.1), 1.0);
    }

    #[test]
    fn a_line_zone_covers_its_band() {
        let map = map_with(vec![json!({
            "type": "Feature",
            "properties": {"desc": "avenue", "speed_factor": 1.1},
            "geometry": {"type": "LineString",
                         "coordinates": [[0.0, 0.002], [0.002, 0.002]]}
        })]);
        // On the line: the factor applies.
        let on_line = xy(&map, 0.001, 0.002);
        assert!((map.factor_at(on_line.0, on_line.1) - 1.1).abs() < 1e-9);
        // ~111 m off the line: past the band.
        let far = xy(&map, 0.001, 0.003);
        assert_eq!(map.factor_at(far.0, far.1), 1.0);
    }

    #[test]
    fn overlapping_zones_take_the_fastest() {
        let map = map_with(vec![
            json!({
                "type": "Feature",
                "properties": {"desc": "slow shade", "traverse": "area", "speed_factor": 1.1},
                "geometry": {"type": "Polygon", "coordinates": [[
                    [0.0, 0.0], [0.002, 0.0], [0.002, 0.001], [0.0, 0.001], [0.0, 0.0]
                ]]}
            }),
            json!({
                "type": "Feature",
                "properties": {"desc": "fast lane", "speed_factor": 1.4},
                "geometry": {"type": "LineString",
                             "coordinates": [[0.0, 0.0005], [0.002, 0.0005]]}
            }),
        ]);
        let both = xy(&map, 0.001, 0.0005);
        assert!((map.factor_at(both.0, both.1) - 1.4).abs() < 1e-9);
    }

    #[test]
    fn an_out_of_range_factor_refuses_the_map() {
        for factor in [0.5, 3.5] {
            let err = CampusMap::from_features(vec![json!({
                "type": "Feature",
                "properties": {"desc": "road", "speed_factor": factor},
                "geometry": {"type": "LineString",
                             "coordinates": [[0.0, 0.0], [0.001, 0.0]]}
            })])
            .expect_err("an out-of-range factor refuses the map");
            assert!(err.contains("speed_factor"), "{err}");
        }
    }

    #[test]
    fn a_non_numeric_factor_is_ignored() {
        let map = map_with(vec![json!({
            "type": "Feature",
            "properties": {"desc": "road", "speed_factor": "fast"},
            "geometry": {"type": "LineString",
                         "coordinates": [[0.0, 0.0], [0.001, 0.0]]}
        })]);
        let p = xy(&map, 0.0005, 0.0);
        assert_eq!(map.factor_at(p.0, p.1), 1.0);
    }
}
