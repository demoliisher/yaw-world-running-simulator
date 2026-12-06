//! JSON helper layer under the JNI bridge — the `simRun` request and answer documents, as
//! UTF-8 JSON strings.

use serde_json::json;

/// Version string: `<package version>+<12 hex of the library source hash>`, injected by `build.rs`.
///
/// The JNI bridge returns this same constant. Two literals would let Rust and Kotlin disagree
/// about which source set the loaded `.so` was compiled from, which is the whole point of the
/// string: the `.so` is a checked-in artifact that no build task regenerates.
pub const SIMULATOR_VERSION: &str = env!("SIMULATOR_VERSION");

/// The JSON door the JNI `simRun` export and every other FFI caller share.
///
/// Request: `{"mod":<school mod JSON as fetched>,"start":[lng,lat],"points":[<SimCheckpoint>…],
/// "sex":<0 female|1 male>,"targetM":<metres>,"seed":<u64>}`. `points` is the server's
/// checkpoint answer parsed into the sim's `SimCheckpoint` shape (GCJ-02, exactly one
/// `is_fixed`); `start` is GCJ-02 `[lng, lat]`. The answer is the sim's `RunRecord` serialized
/// (fixes carry relative seconds in `t`; stamping the absolute clock is the caller's job), or
/// `{"error":..}` for a refused input.
pub fn sim_run_json(input: &str) -> String {
    let request: serde_json::Value = match serde_json::from_str(input) {
        Ok(value) => value,
        Err(error) => return err(&format!("invalid input: {error}")),
    };
    let mod_value = match request.get("mod") {
        Some(value @ serde_json::Value::Object(_)) => value.clone(),
        _ => return err("missing mod"),
    };
    let start = match request.get("start").and_then(serde_json::Value::as_array) {
        Some(pair) if pair.len() == 2 => match (pair[0].as_f64(), pair[1].as_f64()) {
            (Some(lng), Some(lat)) => (lng, lat),
            _ => return err("start is not two numbers"),
        },
        _ => return err("missing start"),
    };
    let points = match request.get("points").and_then(serde_json::Value::as_array) {
        Some(rows) => {
            let mut points = Vec::with_capacity(rows.len());
            for row in rows {
                let obj = match row.as_object() {
                    Some(obj) => obj,
                    None => return err("points rows must be objects"),
                };
                let id = match obj.get("id").and_then(serde_json::Value::as_i64) {
                    Some(id) => id,
                    None => return err("point missing id"),
                };
                let name = obj
                    .get("name")
                    .and_then(serde_json::Value::as_str)
                    .unwrap_or_default()
                    .to_string();
                let gcj02 = match obj.get("gcj02").and_then(serde_json::Value::as_array) {
                    Some(pair) if pair.len() == 2 => match (pair[0].as_f64(), pair[1].as_f64()) {
                        (Some(lng), Some(lat)) => (lng, lat),
                        _ => return err("point gcj02 is not two numbers"),
                    },
                    _ => return err("point missing gcj02"),
                };
                let radius = obj
                    .get("radiusM")
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(crate::DEFAULT_CHECKPOINT_RADIUS_M);
                let is_fixed = obj
                    .get("isFixed")
                    .and_then(serde_json::Value::as_bool)
                    .unwrap_or(false);
                points.push(crate::SimCheckpoint {
                    id,
                    name,
                    gcj02,
                    radius_m: radius,
                    is_fixed,
                });
            }
            points
        }
        None => return err("missing points"),
    };
    let sex = request
        .get("sex")
        .and_then(serde_json::Value::as_u64)
        .map(|value| value as usize)
        .unwrap_or(1);
    let target = request
        .get("targetM")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.0);
    let seed = request
        .get("seed")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(0);
    let params = match params_of(&request) {
        Ok(params) => params,
        Err(message) => return err(&message),
    };
    let record = match crate::SchoolMod::from_value(&mod_value) {
        Ok(m) => crate::simulate_with_points(&m, &params, start, &points, seed, sex, target),
        Err(error) => {
            if has_usable_roads(&mod_value) {
                return err(&format!("mod: {error}"));
            }
            // A campus without published roads: the fence tour over the checkpoints, assembled
            // in the same RunRecord shape the mod path answers with.
            degenerate_record(&mod_value, &params, &points, seed, sex, target)
        }
    };
    match record {
        Ok(record) => match serde_json::to_string(&record) {
            Ok(text) => text,
            Err(error) => err(&format!("record serialise: {error}")),
        },
        Err(error) => err(&error),
    }
}

/// Whether the mod document carries a non-empty `roads.features` array.
fn has_usable_roads(mod_value: &serde_json::Value) -> bool {
    mod_value
        .get("roads")
        .and_then(|roads| roads.get("features"))
        .and_then(|features| features.as_array())
        .map(|features| !features.is_empty())
        .unwrap_or(false)
}

/// The degenerate path's record out of a road-less mod: its fence and school name, the request's
/// checkpoints, target, seed and sex, and the mod's policy slot for the daily goal.
///
/// The start point is the mod path's; this path tours the checkpoints inside the fence and has no
/// road to start from, so the plan carries no start.
fn degenerate_record(
    mod_value: &serde_json::Value,
    params: &crate::SimParams,
    points: &[crate::SimCheckpoint],
    seed: u64,
    sex: usize,
    target: f64,
) -> Result<crate::pipeline::RunRecord, String> {
    let school = mod_value
        .get("meta")
        .and_then(|meta| meta.get("school"))
        .and_then(|school| school.as_str())
        .unwrap_or_default()
        .trim()
        .to_string();
    if school.is_empty() {
        return Err("mod has no meta.school name".to_string());
    }
    let fence = mod_value
        .get("fence")
        .and_then(|fence| fence.get("points"))
        .and_then(|points| points.as_array())
        .ok_or_else(|| "fence has no points".to_string())?;
    let mut fence_ll = Vec::with_capacity(fence.len());
    for point in fence {
        let arr = point
            .as_array()
            .filter(|arr| arr.len() >= 2)
            .ok_or_else(|| "fence points malformed".to_string())?;
        let lat = arr[0].as_f64().ok_or_else(|| "fence points malformed".to_string())?;
        let lng = arr[1].as_f64().ok_or_else(|| "fence points malformed".to_string())?;
        fence_ll.push((lng, lat));
    }
    let day_goal_m = mod_value
        .get("policy")
        .and_then(|policy| policy.as_array())
        .and_then(|policy| policy.get(sex))
        .and_then(|slot| crate::moddata::RunRules::from_value(slot).ok())
        .map(|rules| rules.day_goal_m)
        .unwrap_or(0.0);
    let plan = crate::degenerate::DegeneratePlan {
        fence_gcj02: fence_ll,
        checkpoints_gcj02: points.iter().map(|point| point.gcj02).collect(),
        target_m: target,
        seed,
    };
    crate::degenerate::build_degenerate_record(&plan, params, &school, sex, day_goal_m)
}

/// The sim's parameter overrides out of a `simRun` request, or the defaults when the caller sent
/// none. Each key is optional and each maps one knob of [`crate::SimParams`]; an out-of-band value
/// is an error naming the knob and its bounds (the sim's own `validate`, surfaced here so a
/// client slider cannot silently bend the model).
///
/// `checkpointLoiter` is the one two-value knob, `[lo, hi]` seconds — each checkpoint draws
/// uniformly from that band.
fn params_of(request: &serde_json::Value) -> Result<crate::SimParams, String> {
    let mut params = crate::SimParams::default();
    let Some(overrides) = request.get("params") else {
        return Ok(params);
    };
    let obj = overrides
        .as_object()
        .ok_or("params must be a JSON object")?;
    let number = |key: &str| -> Result<Option<f64>, String> {
        match obj.get(key) {
            None | Some(serde_json::Value::Null) => Ok(None),
            Some(value) => value
                .as_f64()
                .map(Some)
                .ok_or_else(|| format!("params.{key} is not a number")),
        }
    };
    if let Some(v) = number("runSpeedMps")? {
        params.run_speed_mps = v;
    }
    if let Some(v) = number("walkSpeedMps")? {
        params.walk_speed_mps = v;
    }
    if let Some(v) = number("staminaM")? {
        params.stamina_m = v;
    }
    if let Some(v) = number("trackBonus")? {
        params.track_bonus = v;
    }
    if let Some(v) = number("restSec")? {
        params.rest_sec = v;
    }
    if let Some(v) = number("staminaDecay")? {
        params.stamina_decay = v;
    }
    match obj.get("checkpointLoiter") {
        None | Some(serde_json::Value::Null) => {}
        Some(value) => {
            let pair = value.as_array().filter(|a| a.len() == 2).ok_or(
                "params.checkpointLoiter is [lo, hi]",
            )?;
            let lo = pair[0].as_f64().ok_or("params.checkpointLoiter[0] is not a number")?;
            let hi = pair[1].as_f64().ok_or("params.checkpointLoiter[1] is not a number")?;
            params.checkpoint_loiter = (lo, hi);
        }
    }
    params.validate().map_err(|error| format!("params: {error}"))?;
    Ok(params)
}

fn err(msg: &str) -> String {
    json!({ "error": msg }).to_string()
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::Value;

    /// A mod that passes `SchoolMod::from_value`; no plan is ever asked of it.
    fn mod_value() -> Value {
        json!({
            "meta": {"school": "Test School"},
            "policy": [
                {"dayGoal": 5000.0, "minDistance": 1000},
                {"dayGoal": 8000.0, "minDistance": 1500}
            ],
            "fence": {"points": [[22.4, 113.4], [22.5, 113.4], [22.5, 113.5]]},
            "roads": {"features": [
                {"type": "Feature", "properties": {"desc": "road"},
                 "geometry": {"type": "LineString",
                              "coordinates": [[113.40, 22.40], [113.41, 22.41]]}}
            ]}
        })
    }

    /// A request that carries every key except the ones a test removes.
    fn request() -> Value {
        json!({
            "mod": mod_value(),
            "start": [113.4127166, 22.47571269],
            "points": [
                {"id": 1, "name": "Checkpoint 1", "gcj02": [113.4127688, 22.4757168], "isFixed": false},
                {"id": 2, "name": "Checkpoint 2", "gcj02": [113.4140165, 22.4725387], "isFixed": true}
            ],
            "sex": 1,
            "targetM": 0,
            "seed": 42
        })
    }

    /// The door's answer as a document, with the `error` sentence when it refused.
    fn refusal(request: &Value) -> String {
        let answer: Value = serde_json::from_str(&sim_run_json(&request.to_string()))
            .expect("the door always answers one JSON document");
        answer
            .get("error")
            .and_then(Value::as_str)
            .unwrap_or_default()
            .to_string()
    }

    #[test]
    fn a_document_that_does_not_parse_is_refused() {
        for text in ["{", "", "not a request"] {
            let answer: Value = serde_json::from_str(&sim_run_json(text)).unwrap();
            let error = answer["error"].as_str().unwrap();
            assert!(error.starts_with("invalid input:"), "{text:?} -> {error}");
        }
    }

    #[test]
    fn refusals_name_the_missing_or_malformed_piece() {
        let cases: Vec<(Value, &str)> = vec![
            (json!({}), "missing mod"),
            (json!({"mod": 7}), "missing mod"),
            ({
                let mut r = request();
                r["mod"] = json!({"meta": {"school": "x"}});
                r
            }, "fence has no points"),
            ({
                let mut r = request();
                r.as_object_mut().unwrap().remove("start");
                r
            }, "missing start"),
            ({
                let mut r = request();
                r["start"] = json!([113.4]);
                r
            }, "missing start"),
            ({
                let mut r = request();
                r["start"] = json!(["113.4", "22.4"]);
                r
            }, "start is not two numbers"),
            ({
                let mut r = request();
                r.as_object_mut().unwrap().remove("points");
                r
            }, "missing points"),
            ({
                let mut r = request();
                r["points"] = json!([7]);
                r
            }, "points rows must be objects"),
            ({
                let mut r = request();
                r["points"][0] = json!({"gcj02": [113.4, 22.4]});
                r
            }, "point missing id"),
            ({
                let mut r = request();
                r["points"][0] = json!({"id": 1});
                r
            }, "point missing gcj02"),
            ({
                let mut r = request();
                r["points"][0] = json!({"id": 1, "gcj02": [113.4, "22.4"]});
                r
            }, "point gcj02 is not two numbers"),
        ];
        for (request, expected) in cases {
            assert_eq!(refusal(&request), expected, "request: {request}");
        }
    }

    #[test]
    fn a_road_less_mod_runs_the_degenerate_tour() {
        let mut request = request();
        // No roads: the degenerate path takes over (fence + checkpoints).
        request["mod"].as_object_mut().unwrap().remove("roads");
        request["targetM"] = json!(1500.0);
        let answer: Value = serde_json::from_str(&sim_run_json(&request.to_string()))
            .expect("the door answers one JSON document");
        assert!(answer.get("error").is_none(), "answer: {answer}");
        let fixes = answer["fixes"].as_array().expect("fixes");
        assert!(fixes.len() > 1);
        assert!(fixes[0]["steps"].is_i64(), "fixes carry cumulative steps");
        assert!(
            answer["total_m"].as_f64().unwrap() > 1000.0,
            "the tour reaches the target"
        );
        assert_eq!(answer["school"], "Test School");
        assert_eq!(answer["day_goal_m"].as_f64().unwrap(), 8000.0);
    }

    #[test]
    fn params_out_of_band_name_the_knob_and_its_bounds() {
        let cases: Vec<(Value, &str)> = vec![
            (json!(null), "params must be a JSON object"),
            (json!(7), "params must be a JSON object"),
            (json!({"runSpeedMps": 99.0}), "params: run_speed_mps=99 outside ["),
            (json!({"walkSpeedMps": "brisk"}), "params.walkSpeedMps is not a number"),
            (json!({"checkpointLoiter": 5.0}), "params.checkpointLoiter is [lo, hi]"),
            (
                json!({"checkpointLoiter": [5.0]}),
                "params.checkpointLoiter is [lo, hi]"
            ),
            (
                json!({"checkpointLoiter": [5.0, "x"]}),
                "params.checkpointLoiter[1] is not a number"
            ),
            (
                json!({"checkpointLoiter": [30.0, 5.0]}),
                "params: checkpoint_loiter=(30.0, 5.0) band invalid"
            ),
        ];
        for (params, expected) in cases {
            let mut r = request();
            r["params"] = params;
            let answer = refusal(&r);
            assert!(answer.starts_with(expected), "expected {expected:?}, got {answer:?}");
        }
    }

    /// Every knob in a fixed order: the six scalars, then the loiter band's two ends.
    fn knobs(p: &crate::SimParams) -> [f64; 8] {
        [
            p.run_speed_mps,
            p.walk_speed_mps,
            p.stamina_m,
            p.track_bonus,
            p.rest_sec,
            p.stamina_decay,
            p.checkpoint_loiter.0,
            p.checkpoint_loiter.1,
        ]
    }

    #[test]
    fn params_default_when_the_key_is_absent() {
        let defaults = knobs(&crate::SimParams::default());
        assert_eq!(knobs(&params_of(&request()).unwrap()), defaults);
    }

    #[test]
    fn params_override_every_knob() {
        let mut r = request();
        r["params"] = json!({
            "runSpeedMps": 2.5,
            "walkSpeedMps": 1.1,
            "staminaM": 3000.0,
            "trackBonus": 1.05,
            "restSec": 90.0,
            "staminaDecay": 0.8,
            "checkpointLoiter": [12.0, 20.0]
        });
        assert_eq!(
            knobs(&params_of(&r).unwrap()),
            [2.5, 1.1, 3000.0, 1.05, 90.0, 0.8, 12.0, 20.0]
        );
    }
}
