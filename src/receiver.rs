//! The receiver's columns and the official row-shape blend every record passes through.
//!
//! The trajectory geometry is the pipeline's business; this module owns the per-fix facts a real
//! device writes beside the coordinates — horizontal accuracy, per-hop speed, satellites, GPS
//! status, location type, screen state and the latched step distance — and the pass that shapes a
//! fraction of the rows the way the captured device did (rejected bursts, type = 2, type = 3,
//! locked step distance).
//!
//! Both the geometry and these columns end up in the same `Fix`; keeping the blend here means the
//! distributions live in one place instead of being re-derived by every caller.

use crate::pacing::DT_SEC;
use crate::stroll::StrollRng;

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
/// every record.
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

/// A fix the shape pass can write into: the geometry it may pin (network
/// fallback rows reuse the previous fix's coordinates) plus the receiver
/// columns it owns, and the hop formula its coordinates imply (the shape
/// pass recomputes per-fix speed after pinning coordinates).
pub trait ShapeTarget {
    fn lat(&self) -> f64;
    fn lng(&self) -> f64;
    fn set_lat_lng(&mut self, lat: f64, lng: f64);
    fn receiver(&mut self) -> &mut ReceiverCols;
    /// Distance in metres between two of this fix type's coordinates.
    fn hop_meters(lng1: f64, lat1: f64, lng2: f64, lat2: f64) -> f64;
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
/// same error budget the pipeline carries at campus scale.
pub fn degree_hop_meters(lng1: f64, lat1: f64, lng2: f64, lat2: f64) -> f64 {
    const M_PER_DEG: f64 = 111_320.0;
    ((lng2 - lng1) * M_PER_DEG * lat1.to_radians().cos())
        .hypot((lat2 - lat1) * M_PER_DEG)
}

fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A bare fix for the shape pass: a point and the columns it writes into.
    struct TestFix {
        lat: f64,
        lng: f64,
        receiver: ReceiverCols,
    }

    impl ShapeTarget for TestFix {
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

    /// 200 fixes 8 m apart heading north, pre-shaped the way the pipeline does it.
    fn shaped(seed: u64) -> Vec<TestFix> {
        let len = 200;
        let mut rng = StrollRng::new(seed ^ 0x3D77);
        let mut fixes: Vec<TestFix> = (0..len)
            .map(|i| TestFix {
                lat: 22.47 + i as f64 * 8.0 / 111_320.0,
                lng: 113.41,
                receiver: ReceiverCols::defaults(i, len),
            })
            .collect();
        for fix in fixes.iter_mut().skip(1) {
            fix.receiver.acc = radius_m(&mut rng);
            fix.receiver.sats = satellites_for(&mut rng);
        }
        blend_row_shape(&mut fixes, &mut rng);
        fixes
    }

    #[test]
    fn the_row_shape_mix_lands_on_the_record() {
        for seed in [42u64, 1337, 20260412] {
            let fixes = shaped(seed);
            let interior = &fixes[1..fixes.len() - 1];
            // type 3: one contiguous span, at least one row.
            let three: Vec<usize> = interior
                .iter()
                .enumerate()
                .filter(|(_, f)| f.receiver.row_type == 3)
                .map(|(i, _)| i)
                .collect();
            assert!(!three.is_empty(), "seed {seed}: no type 3 row");
            assert!(
                three.windows(2).all(|w| w[1] == w[0] + 1),
                "seed {seed}: type 3 rows are not one span"
            );
            // Rejected rows exist, in both flavours.
            let rejected = fixes
                .iter()
                .filter(|f| f.receiver.row_type == -1)
                .count();
            assert!(rejected > 0, "seed {seed}: no rejected row");
            for (i, fix) in fixes.iter().enumerate() {
                let r = &fix.receiver;
                if r.row_type != -1 {
                    continue;
                }
                if r.loc_type == 1 {
                    assert!(
                        (18.0..=36.0).contains(&r.acc),
                        "seed {seed} row {i}: GPS rejected radius {}",
                        r.acc
                    );
                } else {
                    assert!(
                        [4, 5].contains(&r.loc_type),
                        "seed {seed} row {i}: locType {}",
                        r.loc_type
                    );
                    assert_eq!(r.acc, 30.0);
                    assert_eq!(r.sats, 0);
                    assert_eq!(r.bdg, -1);
                    // Network fallback pins the coordinates on the previous fix.
                    assert_eq!(fix.lat, fixes[i - 1].lat, "seed {seed} row {i}");
                    assert_eq!(fix.lng, fixes[i - 1].lng, "seed {seed} row {i}");
                    assert_eq!(r.speed, 0.0);
                }
            }
            // Screen state only walks forward.
            let states: Vec<i64> = fixes.iter().map(|f| f.receiver.row_state).collect();
            assert!(
                states.windows(2).all(|w| w[0] <= w[1]),
                "seed {seed}: screen state went backwards"
            );
            // stepDistance: all zero, or latched to one value from some row on.
            let distances: Vec<f64> = fixes.iter().map(|f| f.receiver.step_distance).collect();
            if let Some(from) = distances.iter().position(|d| *d != 0.0) {
                let value = distances[from];
                assert!(
                    distances[from..].iter().all(|d| *d == value),
                    "seed {seed}: stepDistance did not latch"
                );
            }
            // Accuracy on accepted moving rows sits in the real bands.
            for fix in &fixes[1..] {
                let r = &fix.receiver;
                if r.row_type == -1 {
                    continue;
                }
                assert!(
                    (3.79 - 1e-9..=10.2).contains(&r.acc)
                        || (100.0..=260.45).contains(&r.acc),
                    "seed {seed}: radius {}",
                    r.acc
                );
            }
        }
    }

    #[test]
    fn a_short_record_is_left_alone() {
        let len = 6;
        let mut rng = StrollRng::new(7);
        let mut fixes: Vec<TestFix> = (0..len)
            .map(|i| TestFix {
                lat: 22.47,
                lng: 113.41,
                receiver: ReceiverCols::defaults(i, len),
            })
            .collect();
        blend_row_shape(&mut fixes, &mut rng);
        assert_eq!(fixes[0].receiver.row_type, 5);
        assert_eq!(fixes[len - 1].receiver.row_type, 6);
        for fix in &fixes[1..len - 1] {
            assert_eq!(fix.receiver.row_type, 0);
            assert_eq!(fix.receiver.row_state, 1);
        }
    }
}
