//! Integration: the real school mod through the whole simulate() pipeline.

use yaww_sim::moddata::SchoolMod;
use yaww_sim::params::SimParams;
use yaww_sim::pipeline::simulate;

const MOD_PATH: &str =
    r"D:\Projects\SportsWorldCrack\yaw-world-school-mods\collected\73d8d63.json";
const START_LL: (f64, f64) = (113.4127166, 22.47571269); // GCJ-02

fn load_mod() -> Option<SchoolMod> {
    match SchoolMod::from_path(MOD_PATH) {
        Ok(m) => Some(m),
        Err(e) => {
            eprintln!("skipping: mod fixture unavailable ({e})");
            None
        }
    }
}

#[test]
fn simulate_produces_a_qualifying_record() {
    let Some(m) = load_mod() else { return };
    let rec = simulate(&m, &SimParams::default(), START_LL, 42, "male", true)
        .expect("simulate should plan");
    assert_eq!(rec.school, m.school);
    assert_eq!(rec.gender, "male");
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
    let a = simulate(&m, &SimParams::default(), START_LL, 7, "male", true).unwrap();
    let b = simulate(&m, &SimParams::default(), START_LL, 7, "male", true).unwrap();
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
    let a = simulate(&m, &SimParams::default(), START_LL, 1, "male", true).unwrap();
    let b = simulate(&m, &SimParams::default(), START_LL, 2, "male", true).unwrap();
    assert!((a.total_m - b.total_m).abs() > 1e-3);
}

#[test]
fn female_rules_change_the_cap() {
    let Some(m) = load_mod() else { return };
    let rec = simulate(&m, &SimParams::default(), START_LL, 3, "female", true).unwrap();
    assert_eq!(rec.gender, "female");
    assert_eq!(rec.day_goal_m, 5000.0);
}

#[test]
fn unplannable_starts_fail_fast() {
    let Some(m) = load_mod() else { return };
    // Far away: the start guard rejects before any planning.
    let err = simulate(&m, &SimParams::default(), (0.0, 0.0), 1, "male", true)
        .unwrap_err();
    assert!(err.contains("from the nearest road"), "{err}");
}
