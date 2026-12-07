//! Degenerate record construction: no road network, fence ring only.
//!
//! When no school mod is available the run cannot follow roads, so the
//! geometry falls back to ywc's retired track generator (api/track.rs): the
//! mandatory checkpoints in nearest-neighbour order, each leg bowed into a
//! shallow arc, one Chaikin pass, and a bounded lateral wander — everything
//! kept inside the fence. What a road-less run *cannot* have stays absent:
//! no navigation, no track bonus, no crossing slowdowns, no road-following
//! stroll.
//!
//! The speed, cadence, stamina and steps still come from the same
//! [`SpeedScheduler`] the mod path uses, so the record's time line is
//! emergent (target mileage in, duration out) and identical in shape to a
//! normal record. Altitude has no terrain to sample, so it uses the random
//! receiver shape (per-run base, ground swell, mean-reverting walk).
//!
//! Both paths — with and without a mod — end in the same receiver-column
//! pass ([`blend_row_shape`]): accuracy, satellites, GPS status, location
//! type, screen state and the latched step distance, drawn with the real
//! device's distributions. The geometry never carries these columns; they
//! ride on top of the finished points.

use crate::params::SimParams;
use crate::stroll::StrollRng;

/// Sampling interval of the official recorder (5 s fixes).
pub const DT_SEC: f64 = 5.0;

/// Official completion gates; a shorter run never reaches `save/record`.
/// `MIN_DURATION_SEC` is exported for the packet-assembly side (the caller
/// that stamps wall time on the fixes): the timeline here is emergent, so
/// the duration cannot be validated at plan time — the caller rejects a
/// record whose total duration lands under the gate. The distance gate is
/// checkable here and is.
pub const MIN_DURATION_SEC: f64 = 30.0;
pub const MIN_DISTANCE_M: f64 = 100.0;

/// A fence the fixes must stay inside (GCJ-02 lng/lat ring, closed).
pub const MIN_FENCE_VERTICES: usize = 3;

/// Lateral wander: two smooth position channels plus per-fix jitter, metres.
const WANDER_AMPLITUDE_M: f64 = 0.9;
const WANDER_WAVELENGTH_M: f64 = 80.0;
const WANDER_EAST_WAVELENGTH_M: f64 = 97.0;
const WANDER_JITTER_M: f64 = 0.3;

/// Route shape: the bow of a leg, the sampling of that bow, the per-lap drift.
const LEG_BEND_MIN_M: f64 = 6.0;
const LEG_BEND_MAX_M: f64 = 20.0;
const LEG_BEND_MAX_SHARE: f64 = 0.08;
const LEG_SAMPLE_M: f64 = 20.0;
const DRIFT_AMPLITUDE_M: f64 = 7.0;
const DRIFT_WAVELENGTH_M: f64 = 5300.0;

// The speed timeline is NOT drawn here: the same SpeedScheduler the mod
// path uses produces it (pace bands, stamina, run/walk), so this module
// keeps none of ywc's pace-leg constants — an 8000 m target yields its
// duration from the physio bag, not from a drawn band around a signed pace.

/// Barometric altitude, metres: the campus sits on a low coastal shelf, so
/// the base is in the mid teens. Swell = ground crossed, walk = barometer
/// drift, jitter = receiver.
const ALTITUDE_BASE_M: f64 = 16.0;
const ALTITUDE_BASE_SPREAD_M: f64 = 2.5;
const ALTITUDE_LOW_SWELL_M: f64 = 3.5;
const ALTITUDE_LOW_WAVELENGTH_M: f64 = 2400.0;
const ALTITUDE_WALK_STEP_M: f64 = 1.1;
const ALTITUDE_JITTER_M: f64 = 0.35;

/// `radius` of a moving fix, metres. The real distribution is not a band:
/// 70 % of the 12,480 rows are the AMap floor 3.79, the rest sit in
/// 3.8..10.2, and under 0.2 % are a long tail up to 260.45.
const RADIUS_FLOOR_M: f64 = 3.79;
const RADIUS_FLOOR_SHARE: f64 = 0.70;
const ACCURACY_MIN_M: f64 = 3.8;
const ACCURACY_MAX_M: f64 = 10.2;
const ACCURACY_LONG_TAIL_CHANCE: f64 = 0.002;
const ACCURACY_LONG_TAIL_MIN_M: f64 = 100.0;
const ACCURACY_LONG_TAIL_MAX_M: f64 = 260.45;

/// The start fix is a good lock, not a jittered one, and cannot earn the
/// speed points.
const START_ACCURACY_M: f64 = RADIUS_FLOOR_M;
const START_SATELLITES: i64 = 48;

/// `count` over the 12,480 real rows: min 0, median 48, max 82; the draw is
/// a Gaussian around 48 clamped to 6..82 rather than a uniform spread.
const SATELLITES_MIN: i64 = 6;
const SATELLITES_MAX: i64 = 82;
const SATELLITES_MEDIAN: f64 = 48.0;
const SATELLITES_SPREAD: f64 = 9.0;

/// `AMapLocation.getLocationType()`: 1 = GPS, 4 = network fix, 5 = offline.
const LOCATION_TYPE_GPS: i64 = 1;
const LOCATION_TYPE_NETWORK: i64 = 4;
const LOCATION_TYPE_OFFLINE: i64 = 5;

/// `MyLocation.state` (screen state): 1 on, 2 off, 3 unlocked. A run only
/// ever walks it forward, so it is written as three phases, not per fix.
const ROW_STATE_ON: i64 = 1;
const ROW_STATE_OFF: i64 = 2;
const ROW_STATE_UNLOCKED: i64 = 3;

/// `AMapLocation.getGpsAccuracyStatus()`: 1 = graded GPS fix, 0 = too weak
/// to grade (under four satellites), -1 = the receiver did not place.
const BDG_GOOD: i64 = 1;
const BDG_UNKNOWN: i64 = -1;
const BDG_NO_GRADE: i64 = 0;

/// Row types the shape pass writes (5/6 stay with the first/last fix).
const TYPE_REJECTED: i64 = -1;
const TYPE_TWO: i64 = 2;
const TYPE_OUT_OF_FENCE: i64 = 3;

/// Row-shape blend shares ported from the official client's track writer (yaw-world-protocol
/// `api/track.rs`, same values, same rules): rejected rows 1.13 % (bursts of 3..6 rows, of which
/// 40 % are GPS fixes and 20 % of those GPS fixes see only 2..3 satellites), type = 2 totalling
/// 1.0 %, type = 3 totalling 4.7 %, and a locked step distance on 8 % of runs.
const REJECTED_ROW_SHARE: f64 = 0.011;
const REJECTED_BURST_MIN: usize = 3;
const REJECTED_BURST_MAX: usize = 6;
const REJECTED_GPS_SHARE: f64 = 0.4;
const REJECTED_GPS_WEAK_SHARE: f64 = 0.2;
const REJECTED_GPS_SATELLITES_MIN: i64 = 4;
const REJECTED_GPS_SATELLITES_MAX: i64 = 12;
const WEAK_FIX_SATELLITES_MIN: i64 = 2;
const WEAK_FIX_SATELLITES_MAX: i64 = 3;
/// Below this satellite count a GPS fix carries no accuracy grade.
const WEAK_FIX_SATELLITES: i64 = 4;

impl ReceiverCols {
    /// The pre-shape defaults for fix `i` of `len`: the start fix is a good
    /// lock (floor accuracy, median satellites, row type 5), the finish row
    /// is typed 6, everything else waits for the draws.
    pub fn defaults(i: usize, len: usize) -> Self {
        let start = i == 0;
        Self {
            acc: if start { START_ACCURACY_M } else { 0.0 },
            speed: 0.0,
            sats: if start { START_SATELLITES } else { 0 },
            row_type: if start {
                5
            } else if i + 1 == len {
                6
            } else {
                0
            },
            bdg: BDG_GOOD,
            loc_type: LOCATION_TYPE_GPS,
            row_state: ROW_STATE_ON,
            step_distance: 0.0,
        }
    }
}
const REJECTED_GPS_RADIUS_MIN_M: f64 = 18.0;
const REJECTED_GPS_RADIUS_MAX_M: f64 = 36.0;
/// `radius` on a network fallback row: all 70 real rows carry 30.0.
const NETWORK_RADIUS_M: f64 = 30.0;
const TYPE_TWO_SHARE: f64 = 0.010;
const TYPE_OUT_OF_FENCE_SHARE: f64 = 0.047;
const STEP_DISTANCE_CHANCE: f64 = 0.08;
const STEP_DISTANCE_MIN: f64 = 8.0;
const STEP_DISTANCE_MAX: f64 = 100.0;

/// The receiver's per-fix columns — the upload rows carry these next to the
/// coordinates, and the collect engine's scoring reads three of them
/// (satellites, location type, speed). Drawn by [`blend_row_shape`] for
/// every record, the mod path and the degenerate path alike.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ReceiverCols {
    /// Horizontal accuracy (`radius`), metres.
    pub acc: f64,
    /// Speed over the hop ending at this fix, m/s; 0 on the start fix.
    pub speed: f64,
    /// Satellites (`count`) in the fix.
    pub sats: i64,
    /// Row type: 5 start, 6 finish, 0 normal; the shape pass writes -1/2/3.
    #[serde(rename = "type")]
    pub row_type: i64,
    /// `bdG`: 1 graded, 0 too weak to grade, -1 not placed.
    #[serde(rename = "bdG")]
    pub bdg: i64,
    /// `locType`: 1 GPS, 4 network, 5 offline cache.
    #[serde(rename = "locType")]
    pub loc_type: i64,
    /// Screen state 1 on / 2 off / 3 unlocked.
    #[serde(rename = "rowState")]
    pub row_state: i64,
    /// `stepDistance`: 0.0 unless the receiver latched one mid-run.
    #[serde(rename = "stepDistance")]
    pub step_distance: f64,
}

/// A receiver-reported fix: geometry plus [`ReceiverCols`].
///
/// Coordinates are GCJ-02 lng/lat. `t` is seconds since the run started
/// (the caller stamps absolute wall time on top when assembling the packet).
#[derive(Debug, Clone, serde::Serialize)]
pub struct DegenerateFix {
    pub t: f64,
    pub lng: f64,
    pub lat: f64,
    /// Barometric altitude, metres.
    pub alt: f64,
    /// The receiver's columns (see [`ReceiverCols`]).
    #[serde(flatten)]
    pub receiver: ReceiverCols,
    /// Distance run when this fix was taken (bookkeeping, not uploaded).
    #[serde(skip)]
    pub travelled: f64,
}

/// A degenerate-mode plan: the fence (required), the mandatory checkpoints
/// (required — a record without them cannot be valid), the target mileage
/// and the seeds. Coordinates are GCJ-02 `(lng, lat)`; `checkpoints_gcj02`
/// excludes the start (the start is the first checkpoint).
pub struct DegeneratePlan {
    /// The fence ring, closed (first vertex not repeated).
    pub fence_gcj02: Vec<(f64, f64)>,
    /// Mandatory checkpoints in any order; at least 2, in visit order.
    pub checkpoints_gcj02: Vec<(f64, f64)>,
    /// Target mileage in metres; must sit inside the rules' bounds, which
    /// the caller knows (no mod here to read them from).
    pub target_m: f64,
    pub seed: u64,
}

/// What one degenerate build produces: the fixes plus the scheduler's own
/// series, which the mod path also carries in its [`crate::pipeline::RunRecord`].
struct DegenerateParts {
    fixes: Vec<DegenerateFix>,
    speed: Vec<f64>,
    cadence: Vec<f64>,
    stamina: Vec<f64>,
    steps: Vec<i64>,
    total_m: f64,
    total_sec: f64,
}

/// Build one degenerate-mode record from a plan plus physio params.
///
/// The checkpoint tour is the geometry; the speed/cadence/stamina timeline
/// is the same [`crate::pacing::SpeedScheduler`] the mod path uses (the
/// schedule seed is `seed ^ 0x51C4`, matching the mod path's convention).
/// Raises when the fence or the checkpoints are unusable or the target is
/// under the completion gate.
pub fn build_degenerate(
    plan: &DegeneratePlan,
    params: &SimParams,
) -> Result<Vec<DegenerateFix>, String> {
    Ok(degenerate_parts(plan, params)?.fixes)
}

/// The same record in the upload pipeline's shape, so a road-less campus
/// produces a document the client's `simRun` parser already understands.
///
/// The plan carries no school or rule values; the caller passes what its
/// mod document says. `day_goal_m` is 0 when the mod carries no policy.
pub fn build_degenerate_record(
    plan: &DegeneratePlan,
    params: &SimParams,
    school: &str,
    sex: usize,
    day_goal_m: f64,
) -> Result<crate::pipeline::RunRecord, String> {
    let parts = degenerate_parts(plan, params)?;
    let fixes = parts
        .fixes
        .iter()
        .enumerate()
        .map(|(i, f)| crate::pipeline::Fix {
            t: f.t,
            lng: f.lng,
            lat: f.lat,
            alt: Some(f.alt),
            steps: parts.steps[i],
            receiver: Some(f.receiver.clone()),
        })
        .collect();
    Ok(crate::pipeline::RunRecord {
        school: school.to_string(),
        seed: plan.seed,
        total_m: parts.total_m,
        total_sec: parts.total_sec,
        fixes,
        pace_series: parts.speed.iter().map(|s| s / DT_SEC).collect(),
        cadence_series: parts.cadence,
        stamina_series: parts.stamina,
        points_ll: plan.checkpoints_gcj02.clone(),
        day_goal_m,
        sex,
        limit_state: String::new(),
        track_m: 0.0,
    })
}

fn degenerate_parts(
    plan: &DegeneratePlan,
    params: &SimParams,
) -> Result<DegenerateParts, String> {
    params.validate()?;
    if plan.fence_gcj02.len() < MIN_FENCE_VERTICES {
        return Err(format!(
            "the fence needs at least {MIN_FENCE_VERTICES} vertices, got {}",
            plan.fence_gcj02.len()
        ));
    }
    if plan.checkpoints_gcj02.len() < 2 {
        return Err(format!(
            "a scoring run needs at least 2 checkpoints, got {}",
            plan.checkpoints_gcj02.len()
        ));
    }
    if plan.target_m < MIN_DISTANCE_M {
        return Err(format!(
            "target {:.0} m is under the {MIN_DISTANCE_M:.0} m completion gate",
            plan.target_m
        ));
    }

    // Flat metric frame around the fence's first vertex.
    let (lon0, lat0) = plan.fence_gcj02[0];
    let proj = crate::geo::projection::LocalProjection::new(lon0, lat0);
    let ring: Vec<(f64, f64)> = plan
        .fence_gcj02
        .iter()
        .map(|&(lng, lat)| proj.xy(lng, lat))
        .collect();
    let checkpoints: Vec<(f64, f64)> = plan
        .checkpoints_gcj02
        .iter()
        .map(|&(lng, lat)| proj.xy(lng, lat))
        .collect();

    // The tour and the wander geometry (ywc track.rs's four layers).
    let tour = closed_loop(&ring, &checkpoints);
    let mut shape_rng = StrollRng::new(plan.seed ^ 0xA5F1);
    let loop_points = smooth_loop(&curved_loop(&tour, &ring, &mut shape_rng));
    let loop_length = polyline_length(&loop_points);
    if loop_length <= 0.0 {
        return Err("fence ring has zero length".to_string());
    }

    // One lap of the tour is usually shorter than the target, so the run
    // repeats the closed loop until it covers the target (the mod path's
    // track-cruise semantics, minus the track: the runner just keeps
    // lapping the checkpoint tour). Lap N starts at loop point 0 again —
    // the same closed polyline concatenated — and the scheduler sees one
    // long path, so stamina/rest/loiter carry across laps naturally. The
    // finish is pinned at the target so the runner stops there instead of
    // finishing the whole last lap.
    let laps = ((plan.target_m / loop_length).ceil() as usize).max(1);
    let mut course: Vec<(f64, f64)> = Vec::with_capacity(loop_points.len() * laps + 1);
    for _ in 0..laps {
        course.extend_from_slice(&loop_points);
    }
    course.push(loop_points[0]);

    // The speed plan: the same scheduler the mod path uses. No track ring
    // (the closure always answers false), no slow spots, no walk home — the
    // runner stops at the target mileage mid-course.
    let schedule_seed = plan.seed ^ 0x51C4;
    let mut sched = crate::pacing::SpeedScheduler::new(
        anchor_stations_of_loop(&loop_points, &checkpoints),
        Box::new(|_x: f64, _y: f64| false),
        vec![],
        schedule_seed,
        f64::INFINITY,   // walk_from_m: no walk-home leg
        plan.target_m,   // finish_at_m: stop at the target, mid-lap is fine
        1.0,
        params.to_physio(),
    );
    let speed_plan = sched.build(&course);

    // Altitude + receiver columns ride on top of the geometry.
    let mut col_rng = StrollRng::new(plan.seed ^ 0x3D77);
    let altitude_base = ALTITUDE_BASE_M + (col_rng.next_f64() * 2.0 - 1.0) * ALTITUDE_BASE_SPREAD_M;
    let altitude_phase_low = col_rng.next_f64() * std::f64::consts::TAU;
    let mut altitude_walk = col_rng.next_f64() * 6.0 - 3.0;
    let drift_phase_north = col_rng.next_f64() * std::f64::consts::TAU;
    let drift_phase_east = col_rng.next_f64() * std::f64::consts::TAU;

    let samples = speed_plan.speed.len();
    let course_length = polyline_length(&course);
    let mut fixes: Vec<DegenerateFix> = Vec::with_capacity(samples);
    let mut travelled = 0.0;
    for i in 0..samples {
        travelled += speed_plan.speed[i];
        let ideal = point_at(&course, travelled.min(course_length - 1e-6));
        let at = wander(
            &ring,
            travelled,
            &ideal,
            &mut col_rng,
            drift_phase_north,
            drift_phase_east,
        );
        let (lng, lat) = proj.lonlat(at.0, at.1);
        let start_fix = i == 0;
        let (acc, sats) = if start_fix {
            (START_ACCURACY_M, START_SATELLITES)
        } else {
            (radius_m(&mut col_rng), satellites_for(&mut col_rng))
        };
        let altitude = altitude_m(
            travelled,
            altitude_base,
            &mut altitude_walk,
            altitude_phase_low,
            &mut col_rng,
        );
        fixes.push(DegenerateFix {
            t: i as f64 * DT_SEC,
            lng,
            lat,
            alt: altitude,
            receiver: ReceiverCols {
                acc,
                // Filled in below, once the hop into the next fix is known.
                speed: 0.0,
                sats,
                row_type: 0,
                bdg: BDG_GOOD,
                loc_type: LOCATION_TYPE_GPS,
                row_state: ROW_STATE_ON,
                step_distance: 0.0,
            },
            travelled,
        });
    }

    // Speed over the hop into each fix, from the stored positions.
    for i in 1..fixes.len() {
        let (a, b) = (fixes[i - 1].clone(), fixes[i].clone());
        let hop = degree_hop_meters(a.lng, a.lat, b.lng, b.lat);
        fixes[i].receiver.speed = hop / DT_SEC;
    }
    fixes[0].receiver.row_type = 5;
    fixes[samples - 1].receiver.row_type = 6;

    // The official receiver shape rides on top of everything.
    blend_row_shape(&mut fixes, &mut col_rng);
    let total_m = speed_plan.total_m();
    let total_sec = speed_plan.total_sec();
    Ok(DegenerateParts {
        fixes,
        speed: speed_plan.speed,
        cadence: speed_plan.cadence,
        stamina: speed_plan.stamina,
        steps: speed_plan.steps,
        total_m,
        total_sec,
    })
}

/// The path the run follows: the checkpoints in nearest-neighbour order
/// closed back on themselves (ywc `closed_loop`; the fence ring is only the
/// containment boundary — checkpoints are required).
fn closed_loop(ring: &[(f64, f64)], checkpoints: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut remaining = checkpoints.to_vec();
    let mut ordered = Vec::with_capacity(remaining.len() + 1);
    // The tour starts at the ring's first vertex and returns to it.
    let mut cursor = ring[0];
    while !remaining.is_empty() {
        let mut best = 0;
        let mut best_d = f64::MAX;
        for (i, p) in remaining.iter().enumerate() {
            let d = dist(cursor, *p);
            if d < best_d {
                best_d = d;
                best = i;
            }
        }
        cursor = remaining.remove(best);
        ordered.push(cursor);
    }
    ordered
}

/// Replaces every straight leg of `tour` with a shallow arc (ywc
/// `curved_loop`). The bow is drawn per run, capped as a share of the leg,
/// and dropped wherever it would leave `ring`; each leg's first sample sits
/// on its tour vertex, which keeps every checkpoint on the path.
fn curved_loop(tour: &[(f64, f64)], ring: &[(f64, f64)], rng: &mut StrollRng) -> Vec<(f64, f64)> {
    // The tour closes back on the ring's first vertex.
    let mut full: Vec<(f64, f64)> = tour.to_vec();
    full.push(ring[0]);
    let mut out = Vec::with_capacity(full.len() * 8);
    for i in 0..full.len() {
        let a = full[i];
        let b = full[(i + 1) % full.len()];
        let leg = dist(a, b);
        if leg <= 0.0 {
            continue;
        }
        let bend = (LEG_BEND_MIN_M + rng.next_f64() * (LEG_BEND_MAX_M - LEG_BEND_MIN_M))
            .min(leg * LEG_BEND_MAX_SHARE)
            * if rng.next_f64() < 0.5 { 1.0 } else { -1.0 };
        let steps = ((leg / LEG_SAMPLE_M).round() as usize).max(2);
        let (bearing_n, bearing_e) = bearing_unit(a, b);
        // The bow's perpendicular.
        let (north, east) = (bearing_e, -bearing_n);
        for s in 0..steps {
            let t = s as f64 / steps as f64;
            let point = lerp(a, b, t);
            let lateral = bend * (std::f64::consts::PI * t).sin();
            let moved = (point.0 + east * lateral, point.1 + north * lateral);
            out.push(if ring_contains(ring, moved) { moved } else { point });
        }
    }
    out
}

/// One Chaikin pass over the closed loop (ywc `smooth_loop`). Halving every
/// edge rounds the joins between two arcs — also what a runner does at a
/// corner; a checkpoint ends up a few metres inside the rounded corner,
/// well within the 25 m the client accepts.
fn smooth_loop(loop_points: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut out = Vec::with_capacity(loop_points.len() * 2);
    for i in 0..loop_points.len() {
        let a = loop_points[i];
        let b = loop_points[(i + 1) % loop_points.len()];
        out.push(lerp(a, b, 0.25));
        out.push(lerp(a, b, 0.75));
    }
    out
}

/// `ideal` displaced by two smooth position channels, one per axis (ywc
/// `wander`). Both channels are functions of the distance run so far, so
/// the offset is continuous across lap wraps and corners. The offset is
/// halved, and finally dropped, where it would leave `ring`.
fn wander(
    ring: &[(f64, f64)],
    travelled: f64,
    ideal: &(f64, f64),
    rng: &mut StrollRng,
    phase_north: f64,
    phase_east: f64,
) -> (f64, f64) {
    let tau = std::f64::consts::TAU;
    let north = DRIFT_AMPLITUDE_M * (tau * travelled / DRIFT_WAVELENGTH_M + phase_north).sin()
        + WANDER_AMPLITUDE_M
            * (tau * travelled / WANDER_WAVELENGTH_M + phase_north * 1.7).sin()
        + (rng.next_f64() * 2.0 - 1.0) * WANDER_JITTER_M;
    let east = DRIFT_AMPLITUDE_M * (tau * travelled / DRIFT_WAVELENGTH_M + phase_east).sin()
        + WANDER_AMPLITUDE_M
            * (tau * travelled / WANDER_EAST_WAVELENGTH_M + phase_east * 1.3).sin()
        + (rng.next_f64() * 2.0 - 1.0) * WANDER_JITTER_M;
    // Halving rather than dropping the offset keeps this fix near the
    // previous one; a hard fallback would move the fix by the whole offset.
    for share in [1.0, 0.5] {
        let moved = (ideal.0 + east * share, ideal.1 + north * share);
        if ring_contains(ring, moved) {
            return moved;
        }
    }
    *ideal
}

/// Stations (metres along the loop) where a checkpoint sits — the anchors
/// the scheduler loiters at, computed on the bowed loop so the loiter
/// happens where the runner actually is.
fn anchor_stations_of_loop(loop_points: &[(f64, f64)], checkpoints: &[(f64, f64)]) -> Vec<f64> {
    let mut stations = vec![];
    let mut acc = 0.0;
    for w in loop_points.windows(2) {
        let seg = dist(w[0], w[1]);
        for c in checkpoints {
            if dist(w[0], *c) < 1e-6 {
                stations.push(acc);
            }
        }
        acc += seg;
    }
    // The loop's closing edge brings the tour back to the start vertex; the
    // first checkpoint (at station 0) is that vertex itself.
    stations.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    stations.dedup_by(|a, b| (*a - *b).abs() < 1.0);
    stations
}

/// `radius` of a moving fix (ywc `radius_meters`): the AMap floor most of
/// the time, a 3.8..10.2 draw otherwise, a one-in-five-hundred long tail.
pub fn radius_m(rng: &mut StrollRng) -> f64 {
    if rng.next_f64() < ACCURACY_LONG_TAIL_CHANCE {
        let tail = ACCURACY_LONG_TAIL_MIN_M
            + rng.next_f64() * (ACCURACY_LONG_TAIL_MAX_M - ACCURACY_LONG_TAIL_MIN_M);
        return round2(tail);
    }
    if rng.next_f64() < RADIUS_FLOOR_SHARE {
        return RADIUS_FLOOR_M;
    }
    round2(ACCURACY_MIN_M + rng.next_f64() * (ACCURACY_MAX_M - ACCURACY_MIN_M))
}

/// `count`: Gaussian around the real median 48, clamped to 6..82
/// (Box-Muller through two uniforms of the same stream).
pub fn satellites_for(rng: &mut StrollRng) -> i64 {
    let u1 = (1.0 - rng.next_f64()).max(1e-12);
    let u2 = rng.next_f64();
    let gauss = (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos();
    let drawn = (SATELLITES_MEDIAN + gauss * SATELLITES_SPREAD) as i64;
    drawn.clamp(SATELLITES_MIN, SATELLITES_MAX)
}

/// Barometric altitude for the fix `along` metres into the run (ywc
/// `altitude_meters`): a per-run base, a slow ground swell, a mean-reverting
/// walk and per-fix receiver jitter. One decimal, the resolution `bdA` has.
fn altitude_m(
    along: f64,
    base: f64,
    walk: &mut f64,
    phase_low: f64,
    rng: &mut StrollRng,
) -> f64 {
    *walk = 0.92 * *walk + (rng.next_f64() * 2.0 - 1.0) * ALTITUDE_WALK_STEP_M;
    let tau = std::f64::consts::TAU;
    let value = base
        + ALTITUDE_LOW_SWELL_M * (tau * along / ALTITUDE_LOW_WAVELENGTH_M + phase_low).sin()
        + *walk
        + (rng.next_f64() * 2.0 - 1.0) * ALTITUDE_JITTER_M;
    round1(value)
}

/// A fix the shape pass can write into: the geometry it may pin (network
/// fallback rows reuse the previous fix's coordinates) plus the receiver
/// columns it owns, and the hop formula its coordinates imply (the shape
/// pass recomputes per-fix speed after pinning coordinates). Implemented
/// by the degenerate fix and by the pipeline fix.
pub trait ShapeTarget {
    fn lat(&self) -> f64;
    fn lng(&self) -> f64;
    fn set_lat_lng(&mut self, lat: f64, lng: f64);
    fn receiver(&mut self) -> &mut ReceiverCols;
    /// Distance in metres between two of this fix type's coordinates.
    fn hop_meters(lng1: f64, lat1: f64, lng2: f64, lat2: f64) -> f64;
}

impl ShapeTarget for DegenerateFix {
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
    fn receiver(&mut self) -> &mut ReceiverCols {
        &mut self.receiver
    }
    fn hop_meters(lng1: f64, lat1: f64, lng2: f64, lat2: f64) -> f64 {
        degree_hop_meters(lng1, lat1, lng2, lat2)
    }
}

/// Blends in the official row shapes (yaw-world-protocol `blend_row_shape`, same shares, same
/// rules). A rejected row is not a newly inserted one: an existing fix is rewritten into a
/// rejected row. A network-fallback row pins its coordinates to the previous fix (so mileage
/// does not grow) and carries `count = 0`, `radius = 30.0`, `bdG = -1`; a rejected GPS row keeps
/// its own coordinates with `radius` 18..36 m — a receiver with only 2..3 satellites cannot
/// grade accuracy. Both kinds arrive in bursts of 3..6 rows. Rewriting instead of inserting:
/// the trajectory geometry and the 10-second windows are computed along the time axis, and an
/// inserted row would push the window phase off beat.
pub fn blend_row_shape<T: ShapeTarget>(fixes: &mut [T], rng: &mut StrollRng) {
    let size = fixes.len();
    if size < 12 {
        return;
    }

    // Screen state: monotonic within one run, 1 (screen on) -> 2 (screen off) -> 3 (unlocked),
    // never back.
    if rng.next_f64() < 0.5 {
        let interior = size - 2;
        let off_at = 1 + rng.randrange(0, ((interior * 4) / 5).max(1) as i64 - 1) as usize;
        let unlock_at = off_at + 2 + rng.randrange(0, 39) as usize;
        for (index, fix) in fixes.iter_mut().enumerate() {
            fix.receiver().row_state = if index < off_at {
                ROW_STATE_ON
            } else if index < unlock_at {
                ROW_STATE_OFF
            } else {
                ROW_STATE_UNLOCKED
            };
        }
    }

    let target = (((size as f64) * REJECTED_ROW_SHARE).round() as usize).max(1);
    let mut covered = 0;
    let mut cursor = 1;
    while covered < target && cursor < size - 1 {
        let span = rng.randrange(REJECTED_BURST_MIN as i64, REJECTED_BURST_MAX as i64) as usize;
        let end = (cursor + span).min(size - 1);
        if end <= cursor {
            break;
        }
        // The pinned coordinates follow the rows: each rejected row's
        // position becomes the next network fallback's anchor (ywc does
        // `pinned = fixes[index]` per row).
        let mut pinned_lat = fixes[cursor - 1].lat();
        let mut pinned_lng = fixes[cursor - 1].lng();
        for index in cursor..end {
            if rng.next_f64() < REJECTED_GPS_SHARE {
                let weak = rng.next_f64() < REJECTED_GPS_WEAK_SHARE;
                let satellites = if weak {
                    rng.randrange(WEAK_FIX_SATELLITES_MIN, WEAK_FIX_SATELLITES_MAX)
                } else {
                    rng.randrange(REJECTED_GPS_SATELLITES_MIN, REJECTED_GPS_SATELLITES_MAX)
                };
                let recv = fixes[index].receiver();
                recv.acc = REJECTED_GPS_RADIUS_MIN_M
                    + rng.next_f64() * (REJECTED_GPS_RADIUS_MAX_M - REJECTED_GPS_RADIUS_MIN_M);
                recv.sats = satellites;
                recv.speed = 0.0;
                recv.row_type = TYPE_REJECTED;
                recv.loc_type = LOCATION_TYPE_GPS;
                recv.bdg = if satellites < WEAK_FIX_SATELLITES {
                    BDG_NO_GRADE
                } else {
                    BDG_GOOD
                };
                pinned_lat = fixes[index].lat();
                pinned_lng = fixes[index].lng();
            } else {
                fixes[index].set_lat_lng(pinned_lat, pinned_lng);
                let recv = fixes[index].receiver();
                recv.acc = NETWORK_RADIUS_M;
                recv.sats = 0;
                recv.speed = 0.0;
                recv.row_type = TYPE_REJECTED;
                recv.loc_type = if rng.randrange(0, 3) == 0 {
                    LOCATION_TYPE_OFFLINE
                } else {
                    LOCATION_TYPE_NETWORK
                };
                recv.bdg = BDG_UNKNOWN;
                pinned_lat = fixes[index].lat();
                pinned_lng = fixes[index].lng();
            }
            covered += 1;
        }
        // Leave a few clean rows between bursts, or the fallbacks swallow the whole run.
        cursor = end + 1 + rng.randrange(0, 7) as usize;
    }

    // The fallbacks moved coordinates, so the stored `speed` must be recomputed: speed is the
    // displacement between neighbouring fixes, and a row whose position changed while its speed
    // did not contradicts itself. Network-fallback rows report no speed. The hop formula comes
    // from the trait (planar and geographic coordinates measure distance differently).
    for index in 1..size {
        if fixes[index].receiver().loc_type != LOCATION_TYPE_GPS {
            fixes[index].receiver().speed = 0.0;
            continue;
        }
        let hop = T::hop_meters(
            fixes[index - 1].lng(),
            fixes[index - 1].lat(),
            fixes[index].lng(),
            fixes[index].lat(),
        );
        fixes[index].receiver().speed = hop / DT_SEC;
    }

    // type = 2: on the captured device 13/1241 = 1.05% of rows, shaped like accepted rows.
    // Only rows no other rule has claimed get marked.
    let type_two_target = (((size as f64) * TYPE_TWO_SHARE).round() as usize).max(1);
    let mut marked = 0;
    let mut index = 1;
    while marked < type_two_target && index < size - 1 {
        if fixes[index].receiver().row_type == 0 {
            fixes[index].receiver().row_type = TYPE_TWO;
            marked += 1;
            index += 7 + rng.randrange(0, 19) as usize;
        } else {
            index += 1;
        }
    }

    // type = 3: on the captured device those rows really sat outside the fence, while this
    // trajectory always stays inside (the shrunk fence is a hard constraint), so only the column
    // value is written and the geometry stays untouched. Segment length follows the 4.7% share;
    // the start lands on a type = 0 row, and rows other rules claimed keep their type.
    let span = (((size as f64) * TYPE_OUT_OF_FENCE_SHARE).round() as usize).max(1);
    let from = 1 + rng.randrange(0, ((size - span - 1).max(1) - 1) as i64) as usize;
    let until = (from + span).min(size - 1);
    let mut marked_three = 0;
    for at in from..until {
        if fixes[at].receiver().row_type == 0 {
            fixes[at].receiver().row_type = TYPE_OUT_OF_FENCE;
            marked_three += 1;
        }
    }
    if marked_three == 0 {
        // The segment landed on rows other rules claimed; the captured device's type-3 run
        // still has rows, so fall back to the nearest type = 0.
        let fallback = (from..size - 1)
            .chain((1..from).rev())
            .find(|at| fixes[*at].receiver().row_type == 0);
        if let Some(at) = fallback {
            fixes[at].receiver().row_type = TYPE_OUT_OF_FENCE;
        }
    }

    // Locked step distance: on the captured device two runs lock into one value from some row on,
    // and another 22 runs read 0.0 for the whole session.
    if rng.next_f64() < STEP_DISTANCE_CHANCE {
        let draw = STEP_DISTANCE_MIN + rng.next_f64() * (STEP_DISTANCE_MAX - STEP_DISTANCE_MIN);
        let value = (draw * 100.0).round() / 100.0;
        let from = 2 + rng.randrange(0, (size / 8) as i64) as usize;
        for fix in fixes.iter_mut().skip(from) {
            fix.receiver().step_distance = value;
        }
    }
}

/// Distance over a GCJ-02 degree pair: flat local-frame Euclidean, the
/// same error budget the mod path carries at campus scale.
pub fn degree_hop_meters(lng1: f64, lat1: f64, lng2: f64, lat2: f64) -> f64 {
    const M_PER_DEG: f64 = 111_320.0;
    ((lng2 - lng1) * M_PER_DEG * lat1.to_radians().cos())
        .hypot((lat2 - lat1) * M_PER_DEG)
}

fn ring_contains(ring: &[(f64, f64)], p: (f64, f64)) -> bool {
    crate::geo::polygons::point_in_polygon(p.0, p.1, ring)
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

fn polyline_length(pts: &[(f64, f64)]) -> f64 {
    let mut total = 0.0;
    for i in 0..pts.len() {
        total += dist(pts[i], pts[(i + 1) % pts.len()]);
    }
    total
}

/// Unit vector (north, east) of the bearing `a` -> `b` in the flat frame.
fn bearing_unit(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let n = dx.hypot(dy);
    if n < 1e-9 {
        (1.0, 0.0)
    } else {
        (dy / n, dx / n)
    }
}

fn lerp(a: (f64, f64), b: (f64, f64), t: f64) -> (f64, f64) {
    (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)
}

fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    (b.0 - a.0).hypot(b.1 - a.1)
}

fn round1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

