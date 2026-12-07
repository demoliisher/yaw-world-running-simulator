//! The simulate() facade: one seed reproduces one whole record.
//!
//! Matches Python `pipeline.py`: road graph from the mod, stroll wander,
//! speed schedule, cadence, altitude, folded into one frozen `RunRecord`.

use serde::{Deserialize, Serialize};

use crate::altitude::{simulated_series, PerpLookup};
use crate::campus_map::CampusMap;
use crate::immersive::ImmersiveSession;
use crate::moddata::SchoolMod;
use crate::models::{PointRun, SimCheckpoint};
use crate::pacing::{
    anchor_stations_of, slow_stations_of, SpeedScheduler, CHECKPOINT_ZONE_M, DT_SEC,
};
use crate::params::SimParams;
use crate::stroll::build_stroll_path;

/// One finished simulated record: the deliverable the client consumes.
///
/// `Deserialize` rides along so a caller can hand a serialized record back into the library
/// (`ffi::sim_preview_json` reads the record it just generated to judge it against the rules).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RunRecord {
    pub school: String,
    pub seed: u64,
    pub total_m: f64,
    pub total_sec: f64,
    /// One entry per 5 s interval: (t, lng, lat, alt, steps).
    pub fixes: Vec<Fix>,
    /// m/s per plan step.
    pub pace_series: Vec<f64>,
    /// Spm per plan step.
    pub cadence_series: Vec<f64>,
    /// Pool remainder per plan step.
    pub stamina_series: Vec<f64>,
    /// The checkpoint long/lat in tag order.
    pub points_ll: Vec<(f64, f64)>,
    pub day_goal_m: f64,
    /// The caller's sex side, when the caller knows it; the record-shape door
    /// (`record::sim_record_json`) never judges by sex, so a raw document without the field
    /// deserialises with the default instead of refusing the whole record.
    #[serde(default)]
    pub sex: usize,
    /// The track-cruise leg's state: "" (no extension), "over" (target
    /// reached before the track), "transit", "track", "no_track".
    pub limit_state: String,
    /// Distance run on the track during the cruise leg (0.0 if none).
    pub track_m: f64,
}

/// One reported fix (every 5 s, the official location interval).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Fix {
    pub t: f64,
    pub lng: f64,
    pub lat: f64,
    pub alt: Option<f64>,
    pub steps: i64,
    /// The receiver's columns, written by [`degenerate::blend_row_shape`] on
    /// every record (the mod path and the degenerate path both pass through
    /// it): accuracy, per-hop speed, satellites, row type, GPS status,
    /// location type, screen state, latched step distance. `None` only in
    /// pre-shape intermediate states.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub receiver: Option<crate::degenerate::ReceiverCols>,
}

impl RunRecord {
    /// The record's effective pace: the number the server reads back.
    pub fn pace_min_per_km(&self) -> f64 {
        let minutes = self.total_sec / 60.0;
        let km = self.total_m / 1000.0;
        if km > 0.0 {
            minutes / km
        } else {
            f64::INFINITY
        }
    }
}

/// The pipeline fix as a shape-pass target: coordinates live at the top
/// level, the receiver columns in the `receiver` option. `None` is a
/// pre-shape state; the shape pass itself always runs on a vector whose
/// receivers were pre-filled, so the unwrap cannot fire.
impl crate::degenerate::ShapeTarget for Fix {
    fn lat(&self) -> f64 {
        self.lat
    }
    fn lng(&self) -> f64 {
        self.lng
    }
    fn set_lat_lng(&mut self, lat: f64, lng: f64) {
        self.lat = lat;
        self.lng = lng;
    }
    fn receiver(&mut self) -> &mut crate::degenerate::ReceiverCols {
        self.receiver.as_mut().expect("shape pass needs pre-filled receiver columns")
    }
    fn hop_meters(lng1: f64, lat1: f64, lng2: f64, lat2: f64) -> f64 {
        crate::degenerate::degree_hop_meters(lng1, lat1, lng2, lat2)
    }
}

fn mod_to_map(mod_: &SchoolMod) -> Result<CampusMap, String> {
    CampusMap::from_features(mod_.roads_features.clone())
}

/// The mileage target the caller picked on the slider, validated against
/// the rules' bounds (minDistance..dayGoal). `None` = no track cruising.
fn resolve_target(
    mod_: &SchoolMod,
    sex: usize,
    target_m: f64,
) -> Result<((f64, f64), f64), String> {
    let rules = mod_.rules_for(sex)?;
    let bounds = (rules.min_distance_m, rules.day_goal_m);
    if target_m <= 0.0 {
        return Ok((bounds, 0.0));
    }
    if target_m < bounds.0 || target_m > bounds.1 {
        return Err(format!(
            "target mileage {:.0} m outside the rules' bounds [{:.0}, {:.0}] m",
            target_m, bounds.0, bounds.1
        ));
    }
    Ok((bounds, target_m))
}

/// The start guard: anywhere inside the fence is accepted, whatever the
/// walk to the nearest road costs. Outside the fence the old road-distance
/// cap applies — an off-campus start has no business planning a run.
///
/// The fence ring is (lat, lng) as the mod stores it; the projection works
/// in metric xy, so the ring is converted once per call. An empty fence
/// (a mod without one) falls through to the road-distance cap.
fn guard_start(mod_: &SchoolMod, cmap: &CampusMap, x: f64, y: f64) -> Result<(), String> {
    let fence_xy: Vec<(f64, f64)> = mod_
        .fence_ll
        .iter()
        .map(|&(lat, lng)| cmap.proj.xy(lng, lat))
        .collect();
    if !fence_xy.is_empty() && crate::geo::polygons::point_in_polygon(x, y, &fence_xy) {
        return Ok(());
    }
    let near = cmap.nearest_projection(x, y)?;
    if near.dist > CHECKPOINT_ZONE_M {
        return Err(format!(
            "start is {:.0} m from the nearest road (max {CHECKPOINT_ZONE_M:.0} m)",
            near.dist
        ));
    }
    Ok(())
}

/// Simulate one full scoring run from `start_ll` (GCJ-02 lng/lat).
///
/// Bench-only: the five checkpoints are drawn by the session RNG. The record
/// carries checkpoints the server never issued, so it must not be uploaded;
/// the upload-facing path is [`simulate_with_points`].
///
/// One seed determines the whole record: checkpoint picks, stroll wander
/// and every random draw derive from it. Raises when the start is outside
/// the fence and too far from the network, or unplannable.
pub fn simulate(
    mod_: &SchoolMod,
    params: &SimParams,
    start_ll: (f64, f64),
    seed: u64,
    sex: usize,
    target_m: f64,
) -> Result<RunRecord, String> {
    params.validate()?;
    let cmap = mod_to_map(mod_)?;
    let (x, y) = cmap.proj.xy(start_ll.0, start_ll.1);
    guard_start(mod_, &cmap, x, y)?;
    let (bounds, target) = resolve_target(mod_, sex, target_m)?;
    let mut session = ImmersiveSession::new(&cmap, 60.0, bounds, target, seed);
    session.set_fence_ll(&mod_.fence_ll);
    session.start((x, y)).ok_or("start does not yield a plannable scoring run")?;
    // start() reveals one checkpoint; the record consumes the complete plan.
    let run = session
        .full_snapshot()
        .cloned()
        .ok_or("planned run has no full snapshot")?;
    assemble(&cmap, mod_, params, &run, seed, seed ^ 0x51C4, sex)
}

/// Simulate one full scoring run through caller-supplied checkpoints — the
/// upload-facing path.
///
/// The points are the server's checkpoint answer, parsed by the client into
/// [`SimCheckpoint`]s (GCJ-02, exactly one `is_fixed`). `target_m` is the
/// user's mileage pick from the slider: when the checkpoint round alone
/// reaches it the run ends there, otherwise the runner cruises the track
/// until the target and walks home (so the final mileage slightly exceeds
/// the pick). Everything else — start guard, seed semantics, output shape —
/// matches [`simulate`]. Raises when a point is off the network beyond its
/// check-in radius, the fixed point is missing or duplicated, fewer than
/// two points are supplied, or the target sits outside the rules' bounds.
pub fn simulate_with_points(
    mod_: &SchoolMod,
    params: &SimParams,
    start_ll: (f64, f64),
    points: &[SimCheckpoint],
    seed: u64,
    sex: usize,
    target_m: f64,
) -> Result<RunRecord, String> {
    params.validate()?;
    if points.len() < 2 {
        return Err(format!(
            "the server's checkpoint answer has {} point(s); a scoring run needs at least 2",
            points.len()
        ));
    }
    let fixed = points.iter().filter(|p| p.is_fixed).count();
    if fixed != 1 {
        return Err(format!(
            "exactly one checkpoint must carry is_fixed, got {fixed}"
        ));
    }
    let cmap = mod_to_map(mod_)?;
    let (x, y) = cmap.proj.xy(start_ll.0, start_ll.1);
    guard_start(mod_, &cmap, x, y)?;
    let (bounds, target) = resolve_target(mod_, sex, target_m)?;
    let mut session = ImmersiveSession::new(&cmap, 60.0, bounds, target, seed);
    session.set_fence_ll(&mod_.fence_ll);
    session
        .start_from_points((x, y), points)
        .ok_or("checkpoints do not yield a plannable scoring run")?;
    let run = session
        .full_snapshot()
        .cloned()
        .ok_or("planned run has no full snapshot")?;
    assemble(&cmap, mod_, params, &run, seed, seed ^ 0x51C4, sex)
}

/// Assemble a record from an already-planned run (the GUI reuses its map
/// and session and re-rolls only the wander).
pub fn simulate_full(
    mod_: &SchoolMod,
    params: &SimParams,
    cmap: &CampusMap,
    run: &PointRun,
    seed: u64,
    sex: usize,
) -> Result<RunRecord, String> {
    params.validate()?;
    assemble(cmap, mod_, params, run, seed, seed ^ 0x51C4, sex)
}

fn assemble(
    cmap: &CampusMap,
    mod_: &SchoolMod,
    params: &SimParams,
    run: &PointRun,
    stroll_seed: u64,
    schedule_seed: u64,
    sex: usize,
) -> Result<RunRecord, String> {
    let track_guide = cmap.track_lane_guide();
    let forced_slow: Vec<(f64, f64)> = cmap.slow_spots.iter().map(|(_, xy)| *xy).collect();

    let clean = clean_path(&run.path);
    let mut anchors = run.points_xy.clone();
    if let Some(start) = run.start_xy {
        anchors.push(start);
    }
    let stroll = build_stroll_path(
        &clean,
        stroll_seed,
        &anchors,
        &track_guide.as_ref().map(|g| g.0.clone()).unwrap_or_default(),
        track_guide.as_ref().map(|g| g.1),
    );
    let walked = stroll.points.clone();
    let perp = PerpLookup::new(&clean, &stroll.lat_offsets);
    let total_m = stroll.total_m;

    let return_station = if run.return_m > 0.0 {
        return_walk_start(run, total_m)
    } else {
        f64::INFINITY
    };
    let plan = if total_m > 0.0 {
        let st = anchor_stations_of(&walked, &anchors);
        let slow = slow_stations_of(&walked, &forced_slow, crate::pacing::SLOW_SPOT_RADIUS_M);
        let finish_at = random_finish_station(total_m, return_station, stroll_seed);
        let track_ring: Vec<(f64, f64)> =
            track_guide.as_ref().map(|g| g.0.clone()).unwrap_or_default();
        let track_test = move |x: f64, y: f64| -> bool {
            !track_ring.is_empty()
                && crate::geo::polygons::ring_distance(x, y, &track_ring)
                    <= crate::pacing::TRACK_BAND_M
        };
        let mut sched = SpeedScheduler::new(
            st,
            Box::new(track_test),
            slow,
            schedule_seed,
            return_station,
            finish_at,
            1.0,
            params.to_physio(),
        );
        Some(sched.build(&walked))
    } else {
        None
    };

    let total_sec = plan.as_ref().map(|p| p.total_sec()).unwrap_or(0.0);
    let alt_series = if total_m > 0.0 {
        let distance_at = plan.as_ref().map(|p| {
            move |t: f64| -> f64 { p.distance_at(t) }
        });
        simulated_series(
            cmap,
            &walked,
            Some(&|s: f64| perp.at(s)),
            distance_at.as_ref().map(|f| f as &dyn Fn(f64) -> f64),
        )
    } else {
        vec![]
    };

    let (pace_series, cadence_series, stamina_series, fixes) = match &plan {
        Some(p) => {
            let mut fixes = fold_fixes(p, &walked, &alt_series, cmap);
            // The receiver columns ride on top of the finished geometry, the
            // mod path and the degenerate path alike (same real-device
            // distributions, same RNG conventions).
            apply_receiver_shape(&mut fixes, schedule_seed);
            (
                p.speed.iter().map(|s| s / DT_SEC).collect(),
                p.cadence.clone(),
                p.stamina.clone(),
                fixes,
            )
        }
        None => (vec![], vec![], vec![], vec![]),
    };

    Ok(RunRecord {
        school: mod_.school.clone(),
        seed: stroll_seed,
        total_m,
        total_sec,
        fixes,
        pace_series,
        cadence_series,
        stamina_series,
        points_ll: run
            .points_xy
            .iter()
            .map(|&xy| cmap.proj.lonlat(xy.0, xy.1))
            .collect(),
        day_goal_m: mod_.rules_for(sex)?.day_goal_m,
        sex,
        limit_state: run.limit_state.clone(),
        track_m: run.track_m,
    })
    .map_err(|e: String| e)
}

/// Fill every fix's receiver columns with the defaults, then run the
/// official row-shape pass over them (start/finish row types first).
fn apply_receiver_shape(fixes: &mut [Fix], schedule_seed: u64) {
    if fixes.is_empty() {
        return;
    }
    let len = fixes.len();
    for (i, fix) in fixes.iter_mut().enumerate() {
        fix.receiver = Some(crate::degenerate::ReceiverCols::defaults(i, len));
    }
    // Pre-shape accuracy/satellites for the moving fixes: accepted rows
    // keep what they were given (the shape pass only overwrites the rows it
    // rejects), so draw the moving-fix bands here.
    let mut rng = crate::stroll::StrollRng::new(schedule_seed ^ 0x3D77);
    for fix in fixes.iter_mut().skip(1) {
        let recv = fix.receiver.as_mut().expect("just filled");
        recv.acc = crate::degenerate::radius_m(&mut rng);
        recv.sats = crate::degenerate::satellites_for(&mut rng);
    }
    crate::degenerate::blend_row_shape(fixes, &mut rng);
}

fn clean_path(pts: &[(f64, f64)]) -> Vec<(f64, f64)> {    let mut clean = vec![];
    for &p in pts {
        if clean.is_empty() || dist(clean[clean.len() - 1], p) > 1e-9 {
            clean.push(p);
        }
    }
    clean
}

/// Cut the record mid-walk-home (a random cool-down end).
fn random_finish_station(total_m: f64, return_station: f64, seed: u64) -> f64 {
    if return_station.is_infinite() || total_m <= 0.0 {
        return f64::INFINITY;
    }
    let tail = total_m - return_station;
    if tail <= 30.0 {
        return f64::INFINITY;
    }
    let mut rng = crate::stroll::StrollRng::new(seed ^ 0x91C7);
    return_station + tail * rng.uniform(0.25, 0.9)
}

/// Station where the walk-home leg starts (by planned-path share).
fn return_walk_start(run: &PointRun, anim_total: f64) -> f64 {
    let Some(ret) = &run.return_leg else {
        return f64::INFINITY;
    };
    if ret.path.is_empty() {
        return f64::INFINITY;
    }
    let junction = ret.path[0];
    let planned = &run.path;
    let mut best = 0.0;
    let mut acc = 0.0;
    for w in planned.windows(2) {
        acc += dist(w[0], w[1]);
        if dist(w[1], junction) < 1e-9 {
            best = acc;
        }
    }
    let planned_total: f64 = planned.windows(2).map(|w| dist(w[0], w[1])).sum();
    let share = if !planned.is_empty() && planned_total > 0.0 {
        best / planned_total
    } else {
        0.0
    };
    anim_total * share
}

/// Fold the plan into 5 s fixes (lng/lat/altitude/steps).
fn fold_fixes(
    plan: &crate::pacing::SpeedPlan,
    walked: &[(f64, f64)],
    alt_series: &[(f64, f64)],
    cmap: &CampusMap,
) -> Vec<Fix> {
    if walked.is_empty() {
        return vec![];
    }
    let mut fixes = vec![];
    let mut walked_dist = 0.0;
    for (i, &step_m) in plan.speed.iter().enumerate() {
        walked_dist += step_m;
        let xy = point_at(walked, walked_dist);
        let (lng, lat) = cmap.proj.lonlat(xy.0, xy.1);
        let alt = alt_at(alt_series, walked_dist);
        fixes.push(Fix {
            t: i as f64 * DT_SEC,
            lng,
            lat,
            alt,
            steps: plan.steps[i],
            receiver: None,
        });
    }
    fixes
}

fn point_at(pts: &[(f64, f64)], d: f64) -> (f64, f64) {
    let mut acc = 0.0;
    for w in pts.windows(2) {
        let seg = dist(w[0], w[1]);
        if acc + seg >= d {
            let f = if seg > 1e-9 { (d - acc) / seg } else { 0.0 };
            return (
                w[0].0 + (w[1].0 - w[0].0) * f,
                w[0].1 + (w[1].1 - w[0].1) * f,
            );
        }
        acc += seg;
    }
    pts[pts.len() - 1]
}

fn alt_at(alt_series: &[(f64, f64)], d: f64) -> Option<f64> {
    if alt_series.is_empty() {
        return None;
    }
    let hi = alt_series[alt_series.len() - 1].0;
    if d <= alt_series[0].0 {
        return Some(alt_series[0].1);
    }
    if d >= hi {
        return Some(alt_series[alt_series.len() - 1].1);
    }
    for w in alt_series.windows(2) {
        let ((s0, a0), (s1, a1)) = (w[0], w[1]);
        if s0 <= d && d <= s1 {
            let f = if s1 - s0 > 1e-9 { (d - s0) / (s1 - s0) } else { 0.0 };
            return Some(a0 + (a1 - a0) * f);
        }
    }
    None
}

fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    (b.0 - a.0).hypot(b.1 - a.1)
}
