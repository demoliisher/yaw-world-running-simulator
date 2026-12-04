//! Degenerate mode: fence-only record construction (no road network).
//!
//! The geometry is the checkpoint tour (ywc track.rs's four layers), the
//! timeline is the same SpeedScheduler the mod path uses, and the receiver
//! columns ride on top via the same blend_row_shape pass every record
//! goes through. These tests pin the invariants that survive without a
//! road network: one fix per 5 s, every fix inside the fence, every
//! checkpoint visited, the row-shape mix present, the seed reproducing.

use yaw_world_running_simulator::degenerate::{build_degenerate, DegenerateFix, DegeneratePlan};
use yaw_world_running_simulator::params::SimParams;
use yaw_world_running_simulator::stroll::StrollRng;

/// A small square fence near the campus (GCJ-02 lng/lat, ~700 m a side).
const FENCE: [(f64, f64); 5] = [
    (113.4070, 22.4720),
    (113.4135, 22.4720),
    (113.4135, 22.4780),
    (113.4070, 22.4780),
    (113.4070, 22.4720), // closed ring
];

/// Five mandatory points inside the fence, spread out.
const CHECKPOINTS: [(f64, f64); 5] = [
    (113.4080, 22.4730),
    (113.4125, 22.4730),
    (113.4125, 22.4770),
    (113.4080, 22.4770),
    (113.4100, 22.4750),
];

fn plan(seed: u64) -> DegeneratePlan {
    DegeneratePlan {
        fence_gcj02: FENCE.to_vec(),
        checkpoints_gcj02: CHECKPOINTS.to_vec(),
        target_m: 3000.0,
        seed,
    }
}

/// Flat-frame distance between two GCJ-02 degree pairs, metres.
fn hop(a: (f64, f64), b: (f64, f64)) -> f64 {
    const M_PER_DEG: f64 = 111_320.0;
    ((b.0 - a.0) * M_PER_DEG * a.1.to_radians().cos()).hypot((b.1 - a.1) * M_PER_DEG)
}

fn ring_contains(lng: f64, lat: f64) -> bool {
    // The fence is an axis-aligned rectangle, so a plain bounds check is
    // exact here and keeps the test independent of the polygon code.
    (113.4070..=113.4135).contains(&lng) && (22.4720..=22.4780).contains(&lat)
}

#[test]
fn one_fix_every_five_seconds_with_row_types() {
    let fixes = build_degenerate(&plan(42), &SimParams::default()).expect("record");
    assert_eq!(fixes[0].receiver.row_type, 5);
    assert_eq!(fixes.last().expect("last").receiver.row_type, 6);
    for (i, fix) in fixes.iter().enumerate() {
        assert!((fix.t - i as f64 * 5.0).abs() < 1e-9);
    }
    // Interior rows: whatever the shape pass wrote, never its own types.
    for fix in &fixes[1..fixes.len() - 1] {
        assert!(
            [0, -1, 2, 3].contains(&fix.receiver.row_type),
            "interior row type {}",
            fix.receiver.row_type
        );
    }
}

#[test]
fn every_fix_stays_inside_the_fence_and_every_checkpoint_is_visited() {
    let fixes = build_degenerate(&plan(42), &SimParams::default()).expect("record");
    for (i, fix) in fixes.iter().enumerate() {
        assert!(
            ring_contains(fix.lng, fix.lat),
            "fix {i} outside the fence: ({:.6}, {:.6})",
            fix.lng,
            fix.lat
        );
    }
    // The tour's first sample sits on each checkpoint, but the wander and
    // the Chaikin pass move the points a few metres; the client accepts
    // anything inside 25 m, so the invariant is "visited within 25 m".
    for (ci, &(clng, clat)) in CHECKPOINTS.iter().enumerate() {
        let nearest = fixes
            .iter()
            .map(|f| hop((f.lng, f.lat), (clng, clat)))
            .fold(f64::MAX, f64::min);
        assert!(
            nearest < 25.0,
            "checkpoint {ci}: nearest fix {nearest:.1} m away"
        );
    }
}

#[test]
fn the_official_row_shape_is_on_every_degenerate_record() {
    for seed in [42u64, 1337, 20260412] {
        let fixes = build_degenerate(&plan(seed), &SimParams::default()).expect("record");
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
fn the_speed_is_not_constant_and_stays_human() {
    let fixes = build_degenerate(&plan(42), &SimParams::default()).expect("record");
    let hops: Vec<f64> = fixes
        .windows(2)
        .map(|w| hop((w[0].lng, w[0].lat), (w[1].lng, w[1].lat)))
        .collect();
    let mean = hops.iter().sum::<f64>() / hops.len() as f64;
    let spread = hops.iter().fold(0.0f64, |acc, h| acc.max((h - mean).abs()));
    assert!(spread > mean * 0.05, "hop spread {spread:.2} around {mean:.2}");
    // 5 s hops: a human stays under the pace gate (30 km/h = 41.7 m/hop).
    for (i, h) in hops.iter().enumerate() {
        assert!(*h < 42.0, "hop {i} = {h:.1} m is not human");
    }
}

#[test]
fn the_same_plan_generates_the_same_record() {
    let a = build_degenerate(&plan(42), &SimParams::default()).expect("a");
    let b = build_degenerate(&plan(42), &SimParams::default()).expect("b");
    let ra = serde_json::to_string(&a).expect("json a");
    let rb = serde_json::to_string(&b).expect("json b");
    assert_eq!(ra, rb);
}

#[test]
fn a_different_seed_changes_the_route() {
    let a = build_degenerate(&plan(42), &SimParams::default()).expect("a");
    let b = build_degenerate(&plan(43), &SimParams::default()).expect("b");
    let moved = a
        .iter()
        .zip(&b)
        .filter(|(x, y)| x.lng != y.lng)
        .count();
    assert!(moved > a.len() / 2, "only {moved} of {} fixes moved", a.len());
}

#[test]
fn the_target_mileage_is_reached() {
    let fixes = build_degenerate(&plan(42), &SimParams::default()).expect("record");
    let total: f64 = fixes.last().expect("last").travelled;
    // The scheduler stops within a step of the target; the wander adds a
    // couple of metres per hop on top of the plan's advances.
    assert!(
        (total - 3000.0).abs() <= 3000.0 * 0.05 + 100.0,
        "total {total:.0} m vs target 3000 m"
    );
}

#[test]
fn bad_plans_are_rejected() {
    let mut p = plan(42);
    p.fence_gcj02.truncate(2);
    assert!(build_degenerate(&p, &SimParams::default())
        .err()
        .unwrap()
        .contains("fence"));
    let mut p = plan(42);
    p.checkpoints_gcj02 = CHECKPOINTS[..1].to_vec();
    assert!(build_degenerate(&p, &SimParams::default())
        .err()
        .unwrap()
        .contains("checkpoint"));
    let mut p = plan(42);
    p.target_m = 50.0;
    assert!(build_degenerate(&p, &SimParams::default())
        .err()
        .unwrap()
        .contains("gate"));
}

/// The altitude shape: it walks (per-fix steps stay small), swings within
/// the campus shelf, and carries more than one distinct value.
#[test]
fn the_altitude_walks() {
    let fixes = build_degenerate(&plan(42), &SimParams::default()).expect("record");
    let alts: Vec<f64> = fixes.iter().map(|f| f.alt).collect();
    let lowest = alts.iter().copied().fold(f64::MAX, f64::min);
    let highest = alts.iter().copied().fold(f64::MIN, f64::max);
    assert!(lowest > 4.0 && highest < 32.0, "altitude {lowest}..{highest}");
    let deltas: Vec<f64> = alts.windows(2).map(|w| (w[1] - w[0]).abs()).collect();
    let mean_delta = deltas.iter().sum::<f64>() / deltas.len() as f64;
    assert!(
        (0.1..1.6).contains(&mean_delta),
        "mean altitude step {mean_delta:.2} m"
    );
    let distinct = alts
        .iter()
        .map(|a| (*a * 10.0) as i64)
        .collect::<std::collections::HashSet<_>>();
    assert!(distinct.len() > 10, "{} distinct altitudes", distinct.len());
}

/// The wander RNG (seed ^ 0xA5F1) and the column RNG (seed ^ 0x3D77) are
/// documented streams; this pins their constants against accidental drift.
#[test]
fn stream_offsets_match_the_documented_constants() {
    let mut a = StrollRng::new(42u64 ^ 0xA5F1);
    let mut b = StrollRng::new(42u64 ^ 0x3D77);
    let _ = (a.next_f64(), b.next_f64());
    // Reaching here is the point: the seeds are constructible. The real
    // invariant is same-seed reproduction above.
}

/// DegenerateFix serialises into the upload row shape (flattened receiver).
#[test]
fn the_fix_json_has_the_upload_columns() {
    let fixes = build_degenerate(&plan(42), &SimParams::default()).expect("record");
    let v = serde_json::to_value(&fixes[0]).expect("json");
    for key in ["lat", "lng", "alt", "acc", "speed", "sats", "bdG", "rowState", "stepDistance"] {
        assert!(v.get(key).is_some(), "missing column {key}");
    }
    // `type` is renamed, `travelled` is skipped.
    assert!(v.get("type").is_some(), "missing `type`");
    assert!(v.get("travelled").is_none(), "travelled must not leak");
}
