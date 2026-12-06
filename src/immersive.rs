//! Immersive simulation: the scoring-run state machine.
//!
//! Matches Python `routing/immersive.py`. The whole five-checkpoint run
//! (and the optional daily-cap extension) is planned when the start point
//! is chosen; playback only reveals it one checkpoint at a time.

use std::collections::HashSet;

use crate::campus_map::CampusMap;
use crate::geo::paths::append_path;
use crate::models::{CapExtension, PointRun, RouteResult};

/// A seeded xorshift64* for checkpoint picks (f64 uniforms only).
pub struct SessionRng(u64);

impl SessionRng {
    pub fn new(seed: u64) -> Self {
        Self(seed.wrapping_add(0x9E3779B97F4A7C15))
    }

    pub fn random(&mut self) -> f64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        let v = x.wrapping_mul(0x2545F4914F6CDD1D);
        (v >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// The immersive scoring run: planned whole at the start, revealed in parts.
pub struct ImmersiveSession<'a> {
    cmap: &'a CampusMap,
    /// The mod's fence in metric xy (lat/lng converted), empty when the
    /// caller has none. A start inside it skips the road-distance cap.
    fence_xy: Vec<(f64, f64)>,
    n: usize,
    min_sep_m: f64,
    /// (rule minimum, rule maximum) of a run's mileage, in metres. The
    /// slider target is validated against these by the caller.
    pub target_bounds: (f64, f64),
    /// The user's mileage target; `<= 0` disables the track cruising leg.
    pub target_m: f64,
    rng: SessionRng,

    run: Option<PointRun>,
    start_xy: Option<(f64, f64)>,
    start_ll: Option<(f64, f64)>,
    points_ll: Vec<(f64, f64)>,
    points_xy: Vec<(f64, f64)>,
    legs: Vec<RouteResult>,
    leg_m: Vec<f64>,
    leg_areas: Vec<Vec<usize>>,
    cap: Option<CapExtension>,
    return_leg: Option<RouteResult>,
    revealed: usize,
    completed: usize,
    finished: bool,
}

impl<'a> ImmersiveSession<'a> {
    pub fn new(
        cmap: &'a CampusMap,
        min_sep_m: f64,
        target_bounds: (f64, f64),
        target_m: f64,
        seed: u64,
    ) -> Self {
        Self {
            cmap,
            fence_xy: Vec::new(),
            n: 5,
            min_sep_m,
            target_bounds,
            target_m,
            rng: SessionRng::new(seed),
            run: None,
            start_xy: None,
            start_ll: None,
            points_ll: vec![],
            points_xy: vec![],
            legs: vec![],
            leg_m: vec![],
            leg_areas: vec![],
            cap: None,
            return_leg: None,
            revealed: 0,
            completed: 0,
            finished: false,
        }
    }

    /// The start point this session was planned from.
    pub fn start_xy(&self) -> Option<(f64, f64)> {
        self.start_xy
    }

    /// Hand the session the mod's fence (lat, lng pairs as the mod stores
    /// them); a start inside it is accepted however far the nearest road is.
    /// Without this call the road-distance cap applies everywhere.
    pub fn set_fence_ll(&mut self, fence_ll: &[(f64, f64)]) {
        self.fence_xy = fence_ll
            .iter()
            .map(|&(lat, lng)| self.cmap.proj.xy(lng, lat))
            .collect();
    }

    /// Use a map point as the start and plan the complete run.
    ///
    /// Bench-only: the five checkpoints are drawn by this session's RNG on
    /// the mod's road network. A record planned here carries checkpoints the
    /// server never issued — it can look right but must not be uploaded.
    /// The upload-facing path is [`Self::start_from_points`].
    pub fn start(&mut self, start_xy: (f64, f64)) -> Option<&PointRun> {
        if self.run.is_some() {
            return self.run.as_ref();
        }
        let cp_ll = self.new_point(&[start_xy])?;
        let cp_xy = self.cmap.proj.xy(cp_ll.0, cp_ll.1);
        let leg = self.cmap.shortest_route(start_xy, cp_xy, 0.0)?;

        self.start_xy = Some(start_xy);
        self.start_ll = Some(self.cmap.proj.lonlat(start_xy.0, start_xy.1));
        self.points_ll = vec![cp_ll];
        self.points_xy = vec![cp_xy];
        self.leg_m = vec![leg.total_m];
        self.leg_areas = vec![leg.areas_used.clone()];
        self.legs = vec![leg];
        snap_last(&mut self.legs, start_xy, cp_xy);

        while self.legs.len() < self.n {
            let source = self.points_xy[self.points_xy.len() - 1];
            let mut exclude = self.points_xy.clone();
            exclude.push(start_xy);
            let cp_ll = self.new_point(&exclude)?;
            let cp_xy = self.cmap.proj.xy(cp_ll.0, cp_ll.1);
            let leg = self.cmap.shortest_route(source, cp_xy, 0.0)?;
            self.points_ll.push(cp_ll);
            self.points_xy.push(cp_xy);
            self.leg_m.push(leg.total_m);
            self.leg_areas.push(leg.areas_used.clone());
            self.legs.push(leg);
            snap_last(&mut self.legs, source, cp_xy);
        }

        self.seal_plan()
    }

    /// Plan the complete run through caller-supplied checkpoints — the
    /// upload-facing path. The points come from the server's checkpoint
    /// request (parsed by the caller into [`SimCheckpoint`]s); the session
    /// only routes between them.
    ///
    /// The run visits `start -> points[0] -> … -> points[n-1]` in input
    /// order. Exactly one point must carry `is_fixed`, and it is moved to
    /// the end of the visit if it is not already last (the fixed point is
    /// the destination the official client heads for). `n` is whatever the
    /// caller supplied; the round's size is the server's to decide.
    pub fn start_from_points(
        &mut self,
        start_xy: (f64, f64),
        points: &[crate::models::SimCheckpoint],
    ) -> Option<&PointRun> {
        if self.run.is_some() {
            return self.run.as_ref();
        }
        if points.len() < 2 {
            return None;
        }
        if points.iter().filter(|p| p.is_fixed).count() != 1 {
            return None;
        }
        // The fixed point is the destination: reorder so it is visited last.
        let fixed_idx = points.iter().position(|p| p.is_fixed).unwrap();
        let mut ordered: Vec<&crate::models::SimCheckpoint> = points.iter().collect();
        if fixed_idx != points.len() - 1 {
            let fixed = ordered.remove(fixed_idx);
            ordered.push(fixed);
        }

        let (x, y) = start_xy;
        // The start guard mirrors pipeline's `guard_start`: inside the fence
        // any distance to the network is fine (the connector leg just gets
        // longer); outside it the old cap applies. An empty fence (no fence
        // in the mod) falls through to the cap.
        if self.fence_xy.is_empty()
            || !crate::geo::polygons::point_in_polygon(x, y, &self.fence_xy)
        {
            let near = self.cmap.nearest_projection(x, y).ok()?;
            if near.dist > crate::pacing::CHECKPOINT_ZONE_M {
                return None;
            }
        }
        // Every checkpoint must sit on the network too: a far-off point
        // would plan a giant connector leg, same failure mode as a bad
        // start. The 25 m check-in radius the client judges with bounds
        // where a real fix could be; the road projection must beat it.
        for p in &ordered {
            let xy = self.cmap.proj.xy(p.gcj02.0, p.gcj02.1);
            let near = self.cmap.nearest_projection(xy.0, xy.1).ok()?;
            if near.dist > p.radius_m {
                return None;
            }
        }

        self.start_xy = Some(start_xy);
        self.start_ll = Some(self.cmap.proj.lonlat(x, y));
        self.points_ll = vec![];
        self.points_xy = vec![];
        self.leg_m = vec![];
        self.leg_areas = vec![];
        self.legs = vec![];
        self.n = ordered.len();

        let mut source = start_xy;
        for p in &ordered {
            let cp_xy = self.cmap.proj.xy(p.gcj02.0, p.gcj02.1);
            let leg = self.cmap.shortest_route(source, cp_xy, 0.0)?;
            self.points_ll.push(p.gcj02);
            self.points_xy.push(cp_xy);
            self.leg_m.push(leg.total_m);
            self.leg_areas.push(leg.areas_used.clone());
            self.legs.push(leg);
            snap_last(&mut self.legs, source, cp_xy);
            source = cp_xy;
        }

        self.seal_plan()
    }

    /// Shared tail of both planning paths: cap, walk home, first reveal.
    fn seal_plan(&mut self) -> Option<&PointRun> {
        self.cap = self.plan_cap();
        self.return_leg = self.plan_return();
        self.revealed = 1;
        self.completed = 0;
        self.finished = false;
        self.run = Some(self.snapshot(None, None, None, None));
        self.run.as_ref()
    }

    /// Reveal the next checkpoint (or finish after the last one).
    pub fn advance(&mut self) -> Option<&PointRun> {
        if self.run.is_none() {
            return None;
        }
        if self.finished {
            return self.run.as_ref();
        }
        if self.revealed >= self.n {
            self.completed = self.n;
            self.finished = true;
        } else {
            self.revealed += 1;
            self.completed = self.revealed - 1;
        }
        self.run = Some(self.snapshot(None, None, None, None));
        self.run.as_ref()
    }

    /// Rewind to the first checkpoint, keeping the planned run.
    pub fn restart(&mut self) -> Option<&PointRun> {
        if self.run.is_none() {
            return None;
        }
        self.revealed = 1;
        self.completed = 0;
        self.finished = false;
        self.run = Some(self.snapshot(None, None, None, None));
        self.run.as_ref()
    }

    /// All planned checkpoints and legs, without changing the reveal state.
    pub fn full_snapshot(&mut self) -> Option<&PointRun> {
        if self.run.is_none() {
            return None;
        }
        self.run = Some(self.snapshot(
            Some(self.n),
            Some(0),
            Some(false),
            Some(true),
        ));
        self.run.as_ref()
    }

    /// Recompute the cap extension (cap or gender setting changed).
    pub fn refresh_cap(&mut self) -> Option<&PointRun> {
        if self.run.is_none() {
            return None;
        }
        self.cap = self.plan_cap();
        self.return_leg = self.plan_return();
        self.run = Some(self.snapshot(None, None, None, None));
        self.run.as_ref()
    }

    /// Pick a bench point on a road, away from start and the planned points.
    /// Only [`Self::start`] (the bench path) uses this.
    fn new_point(&mut self, exclude: &[(f64, f64)]) -> Option<(f64, f64)> {
        for _ in 0..4000 {
            let r1 = self.rng.random();
            let r2 = self.rng.random();
            // Inline random_road_point's two draws on the session stream.
            let p = self.cmap.random_road_point_seeded(r1, r2).ok()?;
            let xy = self.cmap.proj.xy(p.0, p.1);
            if exclude.iter().all(|&q| dist(xy, q) >= self.min_sep_m) {
                return Some(p);
            }
        }
        None
    }

    /// The track cruising leg, planned when the checkpoint round alone does
    /// not reach the mileage target: navigate to the track, cruise until the
    /// target is met, then walk home. Reaching the target before the track
    /// (or no target) means no extension — the run ends after the round.
    fn plan_cap(&self) -> Option<CapExtension> {
        if self.target_m <= 0.0 || self.legs.is_empty() {
            return None;
        }
        Some(self.cmap.plan_track_extension(
            self.points_xy[self.points_xy.len() - 1],
            self.leg_m.iter().sum(),
            self.target_m,
        ))
    }

    /// The walk home: from the last planned position back to the start.
    fn plan_return(&mut self) -> Option<RouteResult> {
        let start_xy = self.start_xy?;
        if self.legs.is_empty() {
            return None;
        }
        let last_xy = match &self.cap {
            Some(cap) if !cap.path.is_empty() => cap.path[cap.path.len() - 1],
            _ => self.points_xy[self.points_xy.len() - 1],
        };
        let mut leg = self.cmap.shortest_route(last_xy, start_xy, 0.0)?;
        if !leg.path.is_empty() {
            // Snap both ends so the walk home really closes the loop; the
            // snapped length is the one the totals must agree with.
            leg.path[0] = last_xy;
            let last = leg.path.len() - 1;
            leg.path[last] = start_xy;
            leg.total_m = leg.path.windows(2).map(|w| dist(w[0], w[1])).sum();
        }
        Some(leg)
    }

    fn snapshot(
        &self,
        revealed: Option<usize>,
        completed: Option<usize>,
        finished: Option<bool>,
        with_cap: Option<bool>,
    ) -> PointRun {
        let revealed = revealed.unwrap_or(self.revealed).clamp(1, self.n);
        let completed = completed.unwrap_or(self.completed);
        let finished = finished.unwrap_or(self.finished);
        let include_cap = with_cap.unwrap_or(finished);
        let legs: Vec<RouteResult> = self.legs[..revealed].to_vec();
        let mut path: Vec<(f64, f64)> = match self.start_xy {
            Some(p) => vec![p],
            None => vec![],
        };
        let mut areas: HashSet<usize> = HashSet::new();
        for (leg, leg_areas) in legs.iter().zip(self.leg_areas[..revealed].iter()) {
            append_path(&mut path, &leg.path);
            areas.extend(leg_areas.iter().cloned());
        }
        let extension = if include_cap { self.cap.as_ref() } else { None };
        if let Some(ext) = extension {
            append_path(&mut path, &ext.path);
            areas.extend(ext.areas_used.iter().cloned());
        }
        // The walk home closes the loop to the start; it belongs to the
        // finished plan (cap included).
        let return_leg = if include_cap { self.return_leg.clone() } else { None };
        if let Some(ret) = &return_leg {
            append_path(&mut path, &ret.path);
            areas.extend(ret.areas_used.iter().cloned());
        }
        let base_total: f64 = self.leg_m[..revealed].iter().sum();
        let return_m = return_leg.as_ref().map(|r| r.total_m).unwrap_or(0.0);
        PointRun {
            points_lonlat: self.points_ll[..revealed].to_vec(),
            points_xy: self.points_xy[..revealed].to_vec(),
            legs,
            path,
            leg_m: self.leg_m[..revealed].to_vec(),
            total_m: base_total + extension.map(|e| e.extra_m).unwrap_or(0.0) + return_m,
            areas_used: areas.into_iter().collect(),
            cap_m: extension.map(|e| e.cap_m).unwrap_or(0.0),
            transit_m: extension.map(|e| e.transit_m).unwrap_or(0.0),
            track_m: extension.map(|e| e.track_m).unwrap_or(0.0),
            limit_state: extension.map(|e| e.limit_state.clone()).unwrap_or_default(),
            transit_leg: extension.and_then(|e| e.transit_leg.clone()),
            track_entry_xy: extension.and_then(|e| e.track_entry_xy),
            kind: "immersive".to_string(),
            start_lonlat: self.start_ll,
            start_xy: self.start_xy,
            completed,
            finished,
            return_m,
            return_leg,
        }
    }
}

/// Snap the last leg's endpoints to the actual start/end.
fn snap_last(legs: &mut [RouteResult], source: (f64, f64), dest: (f64, f64)) {
    if let Some(leg) = legs.last_mut() {
        if leg.path.is_empty() {
            return;
        }
        if dist(leg.path[0], source) <= 1.0 {
            leg.path[0] = source;
        }
        let last = leg.path.len() - 1;
        if dist(leg.path[last], dest) <= 1.0 {
            leg.path[last] = dest;
        }
    }
}

fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    (b.0 - a.0).hypot(b.1 - a.1)
}
