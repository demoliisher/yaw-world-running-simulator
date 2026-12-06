//! Data structures for the road network and planning results.
//!
//! Matches Python `routing/models.py` one for one; the `Option` fields map
//! to the Python `None` defaults.

use serde::Serialize;

/// The check-in radius in metres when the caller supplies none: the official client's own
/// constant. The server never sends a radius, and the client judges with a closed `<= 25.0`
/// interval (`RunRandomPImpl.java:349`, `RunSequencePImpl.java:201`, `FivePointPlugin.java:262`).
pub const DEFAULT_CHECKPOINT_RADIUS_M: f64 = 25.0;

/// One externally supplied scoring checkpoint (GCJ-02).
///
/// Field-for-field the client's parsed `RunCheckpoint` (ywa
/// `data/runarea/CampusZone.kt`), which is itself the parsed shape of the
/// server's `pointsResModels[]` (`{lon,lat,isFixed,pointName,glon,glat}`).
/// The raw response is parsed *by the caller* into this — the sim never
/// sees server JSON or the bare `lon/lat` pair (BD-09 magnitude, not
/// WGS-84; see ywa `.agents/knowledge/geo-datums.md`).
#[derive(Debug, Clone)]
pub struct SimCheckpoint {
    pub id: i64,
    pub name: String,
    /// GCJ-02 (lng, lat) — the datum the mod's roads/fence already use.
    pub gcj02: (f64, f64),
    /// Check-in judgement radius in metres; the client passes the value it
    /// judges with ([`DEFAULT_CHECKPOINT_RADIUS_M`] unless the server sent one).
    pub radius_m: f64,
    /// `pointsResModels[].isFixed == 1`: the one fixed point of the round.
    /// The fixed point is run *last* (it is the destination checkpoint the
    /// official client heads for); un-ordered input is sorted by it.
    pub is_fixed: bool,
}

/// A graph edge. `kind`: line / ring / area_boundary / area_chord.
#[derive(Debug, Clone, Serialize)]
pub struct Edge {
    pub u: usize,
    pub v: usize,
    pub length: f64,
    pub feature_id: usize,
    pub desc: String,
    pub kind: &'static str,
    /// If true, only u -> v is allowed (one-way ring).
    pub oneway: bool,
}

/// A polygon feature that participates in routing.
#[derive(Debug, Clone)]
pub struct Area {
    pub desc: String,
    /// ring / area
    pub kind: &'static str,
    pub ring_xy: Vec<(f64, f64)>,
    pub node_ids: Vec<usize>,
    pub boundary_eids: Vec<usize>,
    pub chord_eids: Vec<usize>,
    /// ccw / cw (rings only), empty otherwise.
    pub run_direction: String,
}

/// Orthogonal projection of a point onto an edge.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct Projection {
    pub edge_id: usize,
    pub t: f64,
    pub foot: (f64, f64),
    pub dist: f64,
}

/// A planned route between two points.
#[derive(Debug, Clone, Serialize)]
pub struct RouteResult {
    pub a_xy: (f64, f64),
    pub b_xy: (f64, f64),
    pub c_xy: (f64, f64),
    pub d_xy: (f64, f64),
    pub c_lonlat: (f64, f64),
    pub d_lonlat: (f64, f64),
    pub path: Vec<(f64, f64)>,
    pub ac_m: f64,
    pub net_m: f64,
    pub bd_m: f64,
    pub total_m: f64,
    pub proj_a: Projection,
    pub proj_b: Projection,
    pub areas_used: Vec<usize>,
    /// A was close enough to its road: no connector.
    pub snap_a: bool,
    pub snap_b: bool,
}

/// Leg appended for the daily cap: travel to the track and keep running.
#[derive(Debug, Clone, Serialize)]
pub struct CapExtension {
    pub cap_m: f64,
    pub transit_m: f64,
    pub track_m: f64,
    /// over / transit / track / no_track
    pub limit_state: String,
    pub transit_leg: Option<RouteResult>,
    pub track_entry_xy: Option<(f64, f64)>,
    pub areas_used: Vec<usize>,
    pub path: Vec<(f64, f64)>,
    /// transit_m + track_m
    pub extra_m: f64,
}

/// Scoring run: five ordered waypoints and the ordered route.
#[derive(Debug, Clone, Serialize)]
pub struct PointRun {
    pub points_lonlat: Vec<(f64, f64)>,
    pub points_xy: Vec<(f64, f64)>,
    pub legs: Vec<RouteResult>,
    pub path: Vec<(f64, f64)>,
    pub leg_m: Vec<f64>,
    pub total_m: f64,
    pub areas_used: Vec<usize>,
    /// Daily cap in metres when enabled.
    pub cap_m: f64,
    /// Checkpoint 5 -> track entrance (hidden point 6).
    pub transit_m: f64,
    /// Distance run on the track.
    pub track_m: f64,
    /// over / transit / track / no_track
    pub limit_state: String,
    pub transit_leg: Option<RouteResult>,
    pub track_entry_xy: Option<(f64, f64)>,
    /// auto / immersive
    pub kind: String,
    pub start_lonlat: Option<(f64, f64)>,
    pub start_xy: Option<(f64, f64)>,
    /// Immersive mode: checkpoints completed.
    pub completed: usize,
    pub finished: bool,
    /// Walk home: last position -> start.
    pub return_m: f64,
    /// The walk-home leg (plain road route).
    pub return_leg: Option<RouteResult>,
}

impl PointRun {
    /// Empty run with the defaults the Python dataclass carried.
    pub fn new(
        points_lonlat: Vec<(f64, f64)>,
        points_xy: Vec<(f64, f64)>,
        legs: Vec<RouteResult>,
        path: Vec<(f64, f64)>,
        leg_m: Vec<f64>,
        total_m: f64,
        areas_used: Vec<usize>,
    ) -> Self {
        Self {
            points_lonlat,
            points_xy,
            legs,
            path,
            leg_m,
            total_m,
            areas_used,
            cap_m: 0.0,
            transit_m: 0.0,
            track_m: 0.0,
            limit_state: String::new(),
            transit_leg: None,
            track_entry_xy: None,
            kind: "auto".to_string(),
            start_lonlat: None,
            start_xy: None,
            completed: 0,
            finished: false,
            return_m: 0.0,
            return_leg: None,
        }
    }
}
