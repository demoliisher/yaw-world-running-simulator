//! Integration: the real school mod through the whole simulate() pipeline and through the
//! JSON door the Android client calls.

use simulator::ffi::sim_run_json;
use simulator::moddata::SchoolMod;
use simulator::params::SimParams;
use simulator::pipeline::{simulate, simulate_with_points};
use simulator::SimCheckpoint;

const MOD_PATH: &str =
    r"D:\Projects\SportsWorldCrack\yaw-world-school-modules\collected\73d8d63.json";
const START_LL: (f64, f64) = (113.4127166, 22.47571269); // GCJ-02

/// Six road points probed off the real mod's network (GCJ-02, each within
/// a couple of metres of a road). Five make the run; the sixth is a spare.
const ROAD_POINTS: [(f64, f64); 6] = [
    (113.4127688, 22.4757168),
    (113.4140165, 22.4725387),
    (113.4136808, 22.4739459),
    (113.4163860, 22.4770309),
    (113.4155151, 22.4759785),
    (113.4173166, 22.4777850),
];

fn checkpoints_with_fixed_at(fixed_idx: usize) -> Vec<SimCheckpoint> {
    ROAD_POINTS
        .iter()
        .take(5)
        .enumerate()
        .map(|(i, &(lng, lat))| SimCheckpoint {
            id: i as i64 + 1,
            name: format!("Checkpoint {}", i + 1),
            gcj02: (lng, lat),
            radius_m: 25.0,
            is_fixed: i == fixed_idx,
        })
        .collect()
}

fn load_mod() -> Option<SchoolMod> {
    match SchoolMod::from_path(MOD_PATH) {
        Ok(m) => Some(m),
        Err(e) => {
            eprintln!("skipping: mod fixture unavailable ({e})");
            None
        }
    }
}

/// The fixture mod as the document the client fetched, for requests through the JSON door.
fn mod_document() -> Option<serde_json::Value> {
    let text = std::fs::read_to_string(MOD_PATH).ok()?;
    serde_json::from_str(&text).ok()
}

/// The JSON door's request for the road points, composed the way the client does: no
/// `radiusM`, so the door's own default applies.
fn door_request(
    m: &serde_json::Value,
    points: &[SimCheckpoint],
    extra: serde_json::Value,
) -> String {
    let mut request = serde_json::json!({
        "mod": m,
        "start": [START_LL.0, START_LL.1],
        "points": points
            .iter()
            .map(|p| serde_json::json!({
                "id": p.id,
                "name": p.name,
                "gcj02": [p.gcj02.0, p.gcj02.1],
                "isFixed": p.is_fixed
            }))
            .collect::<Vec<_>>(),
        "sex": 1,
        "targetM": 0.0,
        "seed": 42
    });
    request
        .as_object_mut()
        .expect("the request is an object")
        .extend(extra.as_object().expect("extras are an object").clone());
    request.to_string()
}

fn door_error(answer: &str) -> String {
    let answer: serde_json::Value = serde_json::from_str(answer).expect("the door answers JSON");
    answer["error"].as_str().unwrap_or_default().to_string()
}

/// Same mod, points, seed and defaults on both roads: the door must hand back exactly what the
/// typed API produces, which also pins its radius default to the 25 m the typed points carry.
#[test]
fn json_door_answers_what_the_typed_api_produces() {
    let (Some(m), Some(document)) = (load_mod(), mod_document()) else { return };
    let points = checkpoints_with_fixed_at(4);
    let answer = sim_run_json(&door_request(&document, &points, serde_json::json!({})));
    let answer: serde_json::Value = serde_json::from_str(&answer).expect("no refusal: {answer}");
    let typed = simulate_with_points(&m, &SimParams::default(), START_LL, &points, 42, 1, 0.0)
        .expect("injected points should plan");
    assert_eq!(answer, serde_json::to_value(&typed).unwrap());
}

#[test]
fn json_door_requires_exactly_one_fixed_point() {
    let (Some(_), Some(document)) = (load_mod(), mod_document()) else { return };
    let none_fixed: Vec<SimCheckpoint> = checkpoints_with_fixed_at(4)
        .into_iter()
        .map(|mut p| {
            p.is_fixed = false;
            p
        })
        .collect();
    let error = door_error(&sim_run_json(&door_request(
        &document,
        &none_fixed,
        serde_json::json!({}),
    )));
    assert!(error.contains("is_fixed"), "{error}");
}

/// A point dragged far off the network with no `radiusM` is refused: the default radius is
/// finite, the same 25 m the typed path judges with.
#[test]
fn json_door_default_radius_stays_finite() {
    let (Some(_), Some(document)) = (load_mod(), mod_document()) else { return };
    let mut points = checkpoints_with_fixed_at(4);
    points[4].gcj02 = (113.45, 22.50);
    let error = door_error(&sim_run_json(&door_request(
        &document,
        &points,
        serde_json::json!({}),
    )));
    assert!(error.contains("plannable"), "{error}");
}

/// The `params` document reaches the model: a faster cruise shortens the same plan.
#[test]
fn json_door_hands_params_to_the_model() {
    let (Some(_), Some(document)) = (load_mod(), mod_document()) else { return };
    let points = checkpoints_with_fixed_at(4);
    let seconds = |extra: serde_json::Value| -> f64 {
        let answer = sim_run_json(&door_request(&document, &points, extra));
        let answer: serde_json::Value = serde_json::from_str(&answer).expect("no refusal: {answer}");
        answer["total_sec"].as_f64().expect("total_sec is a number")
    };
    let default = seconds(serde_json::json!({}));
    let faster = seconds(serde_json::json!({"params": {"runSpeedMps": 2.6}}));
    assert!(faster < default, "faster {faster} s vs default {default} s");
}

#[test]
fn simulate_produces_a_qualifying_record() {
    let Some(m) = load_mod() else { return };
    let rec = simulate(&m, &SimParams::default(), START_LL, 42, 1, 0.0)
        .expect("simulate should plan");
    assert_eq!(rec.school, m.school);
    assert_eq!(rec.sex, 1);
    assert_eq!(rec.day_goal_m, 8000.0);
    assert!(rec.total_m > 1500.0, "above minDistance: {}", rec.total_m);
    assert!(rec.total_sec > 360.0, "above minRunTime: {}", rec.total_sec);
    let pace = rec.pace_min_per_km();
    assert!(pace > 0.0 && pace < 10.0, "effective pace {pace}");
    assert_eq!(rec.points_ll.len(), 5);
    assert!(!rec.fixes.is_empty());
    // Fix cadence: 5 s per fix, non-decreasing time.
    for (i, fix) in rec.fixes.iter().enumerate() {
        assert_eq!(fix.t, i as f64 * 5.0);
        assert!((113.0..113.5).contains(&fix.lng));
        assert!((22.0..23.0).contains(&fix.lat));
    }
    // Series lengths match the plan (one entry per 5 s step).
    let steps = (rec.total_sec / 5.0) as usize;
    assert_eq!(rec.pace_series.len(), steps);
    assert_eq!(rec.cadence_series.len(), steps);
    assert_eq!(rec.stamina_series.len(), steps);
}

#[test]
fn same_seed_reproduces_the_same_record() {
    let Some(m) = load_mod() else { return };
    let a = simulate(&m, &SimParams::default(), START_LL, 7, 1, 0.0).unwrap();
    let b = simulate(&m, &SimParams::default(), START_LL, 7, 1, 0.0).unwrap();
    assert!((a.total_m - b.total_m).abs() < 1e-6);
    assert!((a.total_sec - b.total_sec).abs() < 1e-6);
    let a_lng: Vec<f64> = a.fixes.iter().map(|f| f.lng).collect();
    let b_lng: Vec<f64> = b.fixes.iter().map(|f| f.lng).collect();
    assert_eq!(a_lng, b_lng);
    assert_eq!(a.cadence_series, b.cadence_series);
}

#[test]
fn different_seeds_diverge() {
    let Some(m) = load_mod() else { return };
    let a = simulate(&m, &SimParams::default(), START_LL, 1, 1, 0.0).unwrap();
    let b = simulate(&m, &SimParams::default(), START_LL, 2, 1, 0.0).unwrap();
    assert!((a.total_m - b.total_m).abs() > 1e-3);
}

#[test]
fn female_rules_change_the_cap() {
    let Some(m) = load_mod() else { return };
    let rec = simulate(&m, &SimParams::default(), START_LL, 3, 0, 0.0).unwrap();
    assert_eq!(rec.sex, 0);
    assert_eq!(rec.day_goal_m, 5000.0);
}

#[test]
fn unplannable_starts_fail_fast() {
    let Some(m) = load_mod() else { return };
    // Far away: the start guard rejects before any planning. (0,0) sits
    // outside the fence, so the road-distance cap applies.
    let err = simulate(&m, &SimParams::default(), (0.0, 0.0), 1, 1, 0.0)
        .unwrap_err();
    assert!(err.contains("from the nearest road"), "{err}");
}

/// A start inside the fence but far from any road must plan: the connector
/// leg absorbs the walk. The spot is a fence vertex pulled halfway to the
/// ring's centroid — inside by construction, off the road graph in practice.
#[test]
fn a_far_start_inside_the_fence_plans() {
    let Some(m) = load_mod() else { return };
    assert!(!m.fence_ll.is_empty(), "fixture mod carries a fence");
    let n = m.fence_ll.len() as f64;
    let (c_lat, c_lng) = (
        m.fence_ll.iter().map(|p| p.0).sum::<f64>() / n,
        m.fence_ll.iter().map(|p| p.1).sum::<f64>() / n,
    );
    let (f_lat, f_lng) = m.fence_ll[0];
    let lat = f_lat + (c_lat - f_lat) * 0.5;
    let lng = f_lng + (c_lng - f_lng) * 0.5;
    let rec = simulate_with_points(
        &m,
        &SimParams::default(),
        (lng, lat),
        &checkpoints_with_fixed_at(4),
        42,
        1,
        0.0,
    )
    .expect("a start inside the fence must plan regardless of road distance");
    assert!(rec.total_m > 1500.0, "above minDistance: {}", rec.total_m);
}

#[test]
fn injected_points_plan_through_them() {
    let Some(m) = load_mod() else { return };
    let points = checkpoints_with_fixed_at(4);
    let rec = simulate_with_points(&m, &SimParams::default(), START_LL, &points, 42, 1, 0.0)
        .expect("injected points should plan");
    assert_eq!(rec.points_ll.len(), 5);
    // The record's checkpoints are exactly the injected coordinates, in
    // visit order — the fixed point (index 4) moved to the end of the run.
    let mut expected: Vec<(f64, f64)> = ROAD_POINTS.iter().take(5).copied().collect();
    let fixed = expected.remove(4);
    expected.push(fixed);
    for (got, want) in rec.points_ll.iter().zip(expected.iter()) {
        assert!((got.0 - want.0).abs() < 1e-9 && (got.1 - want.1).abs() < 1e-9);
    }
    assert!(rec.total_m > 1500.0, "above minDistance: {}", rec.total_m);
    assert!(rec.total_sec > 360.0, "above minRunTime: {}", rec.total_sec);
    assert!(!rec.fixes.is_empty());
}

#[test]
fn injected_points_reject_off_road_checkpoints() {
    let Some(m) = load_mod() else { return };
    let mut points = checkpoints_with_fixed_at(4);
    // Last point dragged far off the network: beyond its 25 m radius.
    points[4].gcj02 = (113.45, 22.50);
    let err = simulate_with_points(&m, &SimParams::default(), START_LL, &points, 42, 1, 0.0)
        .unwrap_err();
    assert!(err.contains("plannable"), "{err}");
}

#[test]
fn injected_points_require_exactly_one_fixed() {
    let Some(m) = load_mod() else { return };
    let none_fixed: Vec<SimCheckpoint> = checkpoints_with_fixed_at(4)
        .into_iter()
        .map(|mut p| {
            p.is_fixed = false;
            p
        })
        .collect();
    let err = simulate_with_points(&m, &SimParams::default(), START_LL, &none_fixed, 42, 1, 0.0)
        .unwrap_err();
    assert!(err.contains("is_fixed"), "{err}");

    let mut two_fixed = checkpoints_with_fixed_at(4);
    two_fixed[0].is_fixed = true;
    let err = simulate_with_points(&m, &SimParams::default(), START_LL, &two_fixed, 42, 1, 0.0)
        .unwrap_err();
    assert!(err.contains("is_fixed"), "{err}");
}

#[test]
fn injected_points_same_seed_reproduces() {
    let Some(m) = load_mod() else { return };
    let points = checkpoints_with_fixed_at(4);
    let a = simulate_with_points(&m, &SimParams::default(), START_LL, &points, 9, 1, 0.0)
        .unwrap();
    let b = simulate_with_points(&m, &SimParams::default(), START_LL, &points, 9, 1, 0.0)
        .unwrap();
    assert!((a.total_m - b.total_m).abs() < 1e-6);
    assert!((a.total_sec - b.total_sec).abs() < 1e-6);
    let a_lng: Vec<f64> = a.fixes.iter().map(|f| f.lng).collect();
    let b_lng: Vec<f64> = b.fixes.iter().map(|f| f.lng).collect();
    assert_eq!(a_lng, b_lng);
}

#[test]
fn target_below_checkpoints_total_ends_early() {
    let Some(m) = load_mod() else { return };
    let points = checkpoints_with_fixed_at(4);
    // A target the checkpoint round alone already exceeds: no track leg,
    // and the plan ends with the walk home from the last checkpoint.
    let rec = simulate_with_points(&m, &SimParams::default(), START_LL, &points, 42, 1, 1600.0)
        .expect("a target within bounds should plan");
    // "over" (round alone met the target) or "transit" (the trip to the
    // track crossed it): either way the plan ends before any cruising.
    assert!(
        rec.limit_state == "over" || rec.limit_state == "transit",
        "target met before the track: {}",
        rec.limit_state
    );
    assert_eq!(rec.track_m, 0.0);
    assert!(rec.total_m >= 1600.0, "total {} reaches the target", rec.total_m);
}

#[test]
fn target_above_checkpoints_total_adds_track_cruise() {
    let Some(m) = load_mod() else { return };
    let points = checkpoints_with_fixed_at(4);
    // A target the round cannot reach: the runner cruises the track until
    // the target, then walks home (final mileage slightly above the pick).
    let rec = simulate_with_points(&m, &SimParams::default(), START_LL, &points, 42, 1, 6000.0)
        .expect("a track target should plan");
    assert_eq!(rec.limit_state, "track", "track cruise planned: {}", rec.limit_state);
    assert!(rec.total_m >= 6000.0, "total {} reaches the target", rec.total_m);
    assert!(rec.track_m > 0.0, "some distance on the track");
}

#[test]
fn target_outside_rules_bounds_fails_fast() {
    let Some(m) = load_mod() else { return };
    let points = checkpoints_with_fixed_at(4);
    let err = simulate_with_points(&m, &SimParams::default(), START_LL, &points, 42, 1, 500.0)
        .unwrap_err();
    assert!(err.contains("bounds"), "{err}");
    let err = simulate_with_points(&m, &SimParams::default(), START_LL, &points, 42, 1, 9000.0)
        .unwrap_err();
    assert!(err.contains("bounds"), "{err}");
}
