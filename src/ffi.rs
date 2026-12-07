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

// ---------------------------------------------------------------------------------------------
// The preview door (`simPreview`): the six stats and their red states the record page shows.
//
// The page used to re-derive them in Kotlin (`SimRecordBuilder`'s averages plus
// `SimulatorViewModel`'s band/window/credited arithmetic). Now the record answers for itself:
// the caller sends the record `simRun` just answered with, the mod it paced against, and the
// two facts the library cannot know — the wall clock to stamp the run's start onto, and how
// much the server has already credited today (that number is the protocol core's to produce,
// fed through the client; this library and the core stay strangers by design).
// ---------------------------------------------------------------------------------------------

/// One `{"start":"HH:mm:ss","end":"HH:mm:ss"}` window as seconds-of-day; both edges kept.
fn clock_span(span: &serde_json::Value) -> Option<(i64, i64)> {
    let seconds = |key: &str| -> Option<i64> {
        let text = span.get(key)?.as_str()?;
        let mut parts = text.splitn(3, ':');
        let hour: i64 = parts.next()?.parse().ok()?;
        let minute: i64 = parts.next()?.parse().ok()?;
        let second: i64 = parts.next()?.parse().ok()?;
        if parts.next().is_some()
            || !(0..=23).contains(&hour)
            || !(0..=59).contains(&minute)
            || !(0..=59).contains(&second)
        {
            return None;
        }
        Some(hour * 3600 + minute * 60 + second)
    };
    Some((seconds("start")?, seconds("end")?))
}

/// Days from 1970-01-01 to a civil date (Howard Hinnant's `days_from_civil`). A `validDate`
/// edge parses to one of these day counts, so season membership is two integer comparisons.
fn days_from_civil(year: i64, month: i64, day: i64) -> i64 {
    let y = year - i64::from(month <= 2);
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let doy = (153 * (month + if month > 2 { -3 } else { 9 }) + 2) / 5 + day - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

/// `"2026-09-15"` → the day count, refusing anything else — the shape is strict (exactly
/// `YYYY-MM-DD`, zero-padded, the way `LocalDate.parse` accepted it where the Kotlin original
/// would have thrown), and a malformed date is the door's error.
fn date_string_to_day(text: &str) -> Option<i64> {
    let bytes = text.as_bytes();
    if bytes.len() != 10 || bytes[4] != b'-' || bytes[7] != b'-' {
        return None;
    }
    let number = |range: std::ops::Range<usize>| -> Option<i64> { text.get(range)?.parse().ok() };
    let year = number(0..4)?;
    let month = number(5..7)?;
    let day = number(8..10)?;
    if !(1..=12).contains(&month) || !(1..=31).contains(&day) {
        return None;
    }
    Some(days_from_civil(year, month, day))
}

/// Body of the JNI `simPreview` export.
///
/// Request: `{"raw":<the simRun answer>,"mod":<school mod JSON>,"sex":<0|1>,"nowMillis":<the
/// wall clock>,"alreadyToday":<metres already credited today>,"zoneOffsetSeconds":<UTC offset>,
/// "inValidTime"?:<bool>,"inValidDate"?:<bool>}`. The answer is the page's six cells and their
/// verdicts:
/// `{"distanceMeters","durationSeconds","paceSecondsPerKm","cadenceSpm","creditedMeters",
/// "startEpochMillis","paceTooSlow","paceTooFast","cadenceTooLow","cadenceTooHigh",
/// "outsideValidTime","outsideValidDate","qualified"}`, or `{"error":..}` — which also carries
/// the record's own refusal through when `raw` was itself a refusal.
///
/// The rules, verbatim from the Kotlin the numbers came from: pace and cadence compare against
/// the mod's `policy[sex]` bands (`speedTop`/`speedBottom` min/km floats ×60 into s/km,
/// `stepTop`/`stepBottom` spm; a missing or zero value means no threshold); the start is judged
/// against `policy[0].validTime` windows and the season `validDate` (first slot that carries
/// one), start only, both edges inclusive; the credited mileage is the distance with a failing
/// band or window scoring 0, the floor (`minDistance`) scoring 0 under it, and the day's
/// remaining budget (`dayGoal` − already credited) capping the rest. A mod that does not parse
/// imposes nothing — the same reading the page had while its mod was still loading.
///
/// The two `inValid*` keys are the window/season verdicts arriving **as facts** instead of a
/// second rule read: the protocol core's `modCovers` door is the one implementation of that
/// rule, and this library stays a stranger to it by design, so the caller computes them there
/// and hands them in. Both arrive together or neither does; when neither does, the mod's own
/// windows are parsed here (the self-sufficient fallback, with the strict-refusal semantics).
pub fn sim_preview_json(input: &str) -> String {
    let request: serde_json::Value = match serde_json::from_str(input) {
        Ok(value) => value,
        Err(error) => return err(&format!("invalid input: {error}")),
    };
    let raw = match request.get("raw").and_then(serde_json::Value::as_str) {
        Some(raw) => raw,
        None => return err("missing raw"),
    };
    let now_millis = match request.get("nowMillis").and_then(serde_json::Value::as_i64) {
        Some(millis) => millis,
        None => return err("missing nowMillis"),
    };
    let zone_offset = match request.get("zoneOffsetSeconds").and_then(serde_json::Value::as_i64) {
        Some(offset) => offset,
        None => return err("missing zoneOffsetSeconds"),
    };
    let already_today = request
        .get("alreadyToday")
        .and_then(serde_json::Value::as_i64)
        .unwrap_or(0);
    let sex = request.get("sex").and_then(serde_json::Value::as_u64).unwrap_or(1) as usize;
    let raw: serde_json::Value = match serde_json::from_str(raw) {
        Ok(value) => value,
        Err(error) => return err(&format!("raw is not valid JSON: {error}")),
    };
    if let Some(error) = raw.get("error").and_then(serde_json::Value::as_str) {
        return err(error);
    }
    let record: crate::pipeline::RunRecord = match serde_json::from_value(raw) {
        Ok(record) => record,
        Err(error) => return err(&format!("raw is not a RunRecord: {error}")),
    };

    // The record's own numbers, exactly `SimRecordBuilder.parse`'s: the totals off the
    // document, the pace from the rounded seconds over the unrounded metres.
    let distance_meters = record.total_m.round() as i64;
    let duration_seconds = record.total_sec.round() as i64;
    let pace_seconds = if record.total_m > 0.0 && duration_seconds > 0 {
        (duration_seconds as f64 * 1000.0 / record.total_m).round() as i64
    } else {
        0
    };
    let mut cadence_sum = 0.0;
    let mut cadence_count = 0i64;
    for value in &record.cadence_series {
        if *value > 0.0 {
            cadence_sum += value;
            cadence_count += 1;
        }
    }
    let cadence_spm = if cadence_count > 0 {
        (cadence_sum / cadence_count as f64).round() as i64
    } else {
        0
    };
    // The submission chain's stamp: start = the caller's clock − the run's truncated length
    // (`toLong()`, not the rounded total the pace displays — the Kotlin original stamped
    // truncated and displayed rounded, and the stamp is what the windows judge).
    let start_epoch_millis = now_millis - (record.total_sec as i64) * 1000;

    // The rule band and windows, read leniently: an unparsable mod imposes nothing.
    let band = request
        .get("mod")
        .and_then(serde_json::Value::as_str)
        .and_then(|text| serde_json::from_str::<serde_json::Value>(text).ok());
    let slot = band
        .as_ref()
        .and_then(|mod_value| mod_value.get("policy"))
        .and_then(serde_json::Value::as_array)
        .and_then(|policy| policy.get(sex));
    let number =
        |key: &str| slot.and_then(|slot| slot.get(key)).and_then(serde_json::Value::as_f64);
    // min/km floats ×60 → seconds per kilometre, truncated (`Double.toInt()`), like the page.
    let pace_bottom = number("speedBottom").filter(|value| *value > 0.0).map(|value| (value * 60.0) as i64);
    let pace_top = number("speedTop").filter(|value| *value > 0.0).map(|value| (value * 60.0) as i64);
    let cadence_bottom = number("stepBottom").filter(|value| *value > 0.0).map(|value| value as i64);
    let cadence_top = number("stepTop").filter(|value| *value > 0.0).map(|value| value as i64);
    let min_distance = number("minDistance").map(|value| value as i64).unwrap_or(0);
    let day_goal = number("dayGoal").map(|value| value as i64).unwrap_or(0);

    let pace_too_slow = pace_bottom.is_some_and(|bottom| pace_seconds > bottom);
    let pace_too_fast = pace_top.is_some_and(|top| pace_seconds < top);
    let cadence_too_low = cadence_bottom.is_some_and(|bottom| cadence_spm < bottom);
    let cadence_too_high = cadence_top.is_some_and(|top| cadence_spm > top);

    // The admission verdicts: in as facts when the caller computed them through the protocol
    // core's `modCovers` (the one rule read); parsed here only when neither key came in.
    let passed_in_time = request.get("inValidTime").and_then(serde_json::Value::as_bool);
    let passed_in_date = request.get("inValidDate").and_then(serde_json::Value::as_bool);
    let verdicts: Result<(Option<bool>, Option<bool>), String> = match (passed_in_time, passed_in_date) {
        (Some(time), Some(date)) => Ok((Some(time), Some(date))),
        (None, None) => {
            // Windows: start only, both edges inclusive, the device's offset applied. A window
            // that cannot parse is refused — the page had no reading for one either.
            let time_of_day = (start_epoch_millis + zone_offset * 1000).rem_euclid(86_400_000) / 1000;
            let local_day = (start_epoch_millis + zone_offset * 1000).div_euclid(86_400_000);
            let windows: Result<Vec<(i64, i64)>, String> = band
                .as_ref()
                .and_then(|mod_value| mod_value.get("policy"))
                .and_then(serde_json::Value::as_array)
                .and_then(|policy| policy.first())
                .and_then(|slot| slot.get("validTime"))
                .and_then(serde_json::Value::as_array)
                .map(|spans| {
                    spans
                        .iter()
                        .map(|span| {
                            clock_span(span).ok_or_else(|| {
                                "validTime span is not {\"start\":\"HH:mm:ss\",\"end\":\"HH:mm:ss\"}".to_string()
                            })
                        })
                        .collect()
                })
                .unwrap_or(Ok(Vec::new()));
            let windows = match windows {
                Ok(windows) => windows,
                Err(cause) => return err(&cause),
            };
            let inside_valid_time = if windows.is_empty() {
                None
            } else {
                Some(windows.iter().any(|(start, end)| time_of_day >= *start && time_of_day <= *end))
            };
            let season: Result<Option<(i64, i64)>, String> = band
                .as_ref()
                .and_then(|mod_value| mod_value.get("policy"))
                .and_then(serde_json::Value::as_array)
                .map(|policy| {
                    let mut found = None;
                    for slot in policy {
                        let Some(span) = slot.get("validDate") else { continue };
                        let start = span
                            .get("start")
                            .and_then(serde_json::Value::as_str)
                            .ok_or("validDate.start is missing")?;
                        let end = span
                            .get("end")
                            .and_then(serde_json::Value::as_str)
                            .ok_or("validDate.end is missing")?;
                        let start = date_string_to_day(start)
                            .ok_or_else(|| format!("validDate.start is not YYYY-MM-DD: {start}"))?;
                        let end = date_string_to_day(end)
                            .ok_or_else(|| format!("validDate.end is not YYYY-MM-DD: {end}"))?;
                        found = Some((start, end));
                        break;
                    }
                    Ok::<Option<(i64, i64)>, String>(found)
                })
                .unwrap_or(Ok(None));
            let season = match season {
                Ok(season) => season,
                Err(cause) => return err(&cause),
            };
            let inside_valid_date = season.map(|(start, end)| local_day >= start && local_day <= end);
            Ok((inside_valid_time, inside_valid_date))
        }
        _ => return err("inValidTime and inValidDate come together"),
    };
    let (inside_valid_time, inside_valid_date) = match verdicts {
        Ok(pair) => pair,
        Err(cause) => return err(&cause),
    };
    let outside_valid_time = inside_valid_time == Some(false);
    let outside_valid_date = inside_valid_date == Some(false);

    // The credited mileage: a failing band or window scores nothing, then the floor, then the
    // day's remaining budget (`SimulatorViewModel.creditedMeters`, line for line).
    let disqualified = pace_too_slow
        || pace_too_fast
        || cadence_too_low
        || cadence_too_high
        || outside_valid_time
        || outside_valid_date;
    let credited = if disqualified {
        0
    } else if min_distance > 0 && distance_meters < min_distance {
        0
    } else if day_goal <= 0 {
        distance_meters
    } else {
        distance_meters.min((day_goal - already_today).max(0))
    };

    json!({
        "distanceMeters": distance_meters,
        "durationSeconds": duration_seconds,
        "paceSecondsPerKm": pace_seconds,
        "cadenceSpm": cadence_spm,
        "creditedMeters": credited,
        "startEpochMillis": start_epoch_millis,
        "paceTooSlow": pace_too_slow,
        "paceTooFast": pace_too_fast,
        "cadenceTooLow": cadence_too_low,
        "cadenceTooHigh": cadence_too_high,
        "outsideValidTime": outside_valid_time,
        "outsideValidDate": outside_valid_date,
        "qualified": !disqualified,
    })
    .to_string()
}


#[cfg(test)]
mod preview_tests {
    use super::*;
    use serde_json::{json, Value};

    const OFFSET: i64 = 8 * 3600; // UTC+8

    /// Days from 1970-01-01 to a civil date (same formula the door uses).
    fn days_from_civil(year: i64, month: i64, day: i64) -> i64 {
        let y = year - i64::from(month <= 2);
        let era = y.div_euclid(400);
        let yoe = y - era * 400;
        let doy = (153 * (month + if month > 2 { -3 } else { 9 }) + 2) / 5 + day - 1;
        let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
        era * 146_097 + doe - 719_468
    }

    /// `2026-12-06T<time>` in UTC+8, as epoch millis.
    fn at(time: &str) -> i64 {
        let mut parts = time.split(':');
        let hour: i64 = parts.next().unwrap().parse().unwrap();
        let minute: i64 = parts.next().unwrap().parse().unwrap();
        let second: i64 = parts.next().unwrap_or("0").parse().unwrap();
        days_from_civil(2026, 12, 6) * 86_400_000 - OFFSET * 1000
            + (hour * 3600 + minute * 60 + second) * 1000
    }

    fn mod_value() -> Value {
        json!({
            "meta": {"school": "Test School"},
            "policy": [
                {"dayGoal": 5000.0, "minDistance": 1000,
                 "speedTop": 2.17, "speedBottom": 10.0, "stepTop": 300, "stepBottom": 60,
                 "validDate": {"start": "2026-09-15", "end": "2026-12-27"},
                 "validTime": [{"start": "06:00:00", "end": "21:00:00"}]},
                {"dayGoal": 8000.0, "minDistance": 1500,
                 "speedTop": 2.0, "speedBottom": 9.0, "stepTop": 280, "stepBottom": 70,
                 "validDate": {"start": "2026-09-15", "end": "2026-12-27"},
                 "validTime": [{"start": "06:00:00", "end": "21:00:00"}]}
            ],
            "fence": {"points": [[22.4, 113.4], [22.5, 113.4], [22.5, 113.5]]},
            "roads": {"features": [
                {"type": "Feature", "properties": {"desc": "road"},
                 "geometry": {"type": "LineString",
                              "coordinates": [[113.40, 22.40], [113.41, 22.41]]}}
            ]}
        })
    }

    /// One finished-looking record: 5 km in 30:00 = 360 s/km, cadence per case.
    fn raw_record(total_m: f64, total_sec: f64, cadence: Value) -> String {
        json!({
            "school": "Test School",
            "seed": 42u64,
            "total_m": total_m,
            "total_sec": total_sec,
            "fixes": [
                {"t": 0.0, "lng": 113.41, "lat": 22.47, "steps": 0},
                {"t": 5.0, "lng": 113.4101, "lat": 22.4701, "steps": 40}
            ],
            "pace_series": [2.0],
            "cadence_series": cadence,
            "stamina_series": [1.0],
            "points_ll": [[113.41, 22.47]],
            "day_goal_m": 8000.0,
            "sex": 1,
            "limit_state": "",
            "track_m": 0.0
        })
        .to_string()
    }

    fn preview(raw: String, mod_text: &str, sex: usize, now: i64, already: i64) -> Value {
        let request = json!({
            "raw": raw,
            "mod": mod_text,
            "sex": sex,
            "nowMillis": now,
            "alreadyToday": already,
            "zoneOffsetSeconds": OFFSET,
        });
        serde_json::from_str(&sim_preview_json(&request.to_string())).expect("one JSON document")
    }

    #[test]
    fn a_clean_run_qualifies_with_every_cell_filled() {
        let now = at("14:00:00");
        // 30:00 over 5 km = 360 s/km pace; cadence 170; start = 14:00 − 30:00 = 13:30.
        let answer = preview(
            raw_record(5000.0, 1800.0, json!([160.0, 180.0])),
            &mod_value().to_string(),
            1,
            now,
            0,
        );
        assert_eq!(answer["distanceMeters"], 5000);
        assert_eq!(answer["durationSeconds"], 1800);
        assert_eq!(answer["paceSecondsPerKm"], 360);
        assert_eq!(answer["cadenceSpm"], 170);
        assert_eq!(answer["creditedMeters"], 5000);
        assert_eq!(answer["startEpochMillis"], at("13:30:00"));
        assert_eq!(answer["qualified"], true);
        assert_eq!(answer["outsideValidTime"], false);
        assert_eq!(answer["outsideValidDate"], false);
    }

    #[test]
    fn the_daily_cap_clips_against_what_is_already_credited() {
        let now = at("14:00:00");
        let raw = raw_record(5000.0, 1800.0, json!([170.0]));
        // Male cap 8000 − 4000 already today.
        let answer = preview(raw.clone(), &mod_value().to_string(), 1, now, 4000);
        assert_eq!(answer["creditedMeters"], 4000);
        // Sex 0's cap is 5000: 5000 − 4000 leaves 1000.
        let answer = preview(raw, &mod_value().to_string(), 0, now, 4000);
        assert_eq!(answer["creditedMeters"], 1000);
    }

    #[test]
    fn the_floor_scores_a_short_run_nothing() {
        let now = at("14:00:00");
        // Male floor 1500: 1499 m scores 0 — but the run still qualifies; the button greys on
        // credited 0 while the cells keep their ink.
        let answer = preview(raw_record(1499.0, 600.0, json!([170.0])), &mod_value().to_string(), 1, now, 0);
        assert_eq!(answer["creditedMeters"], 0);
        assert_eq!(answer["qualified"], true);
    }

    #[test]
    fn a_failing_band_scores_zero_and_flags_the_cell() {
        let now = at("14:00:00");
        let mod_text = mod_value().to_string();
        // 60:00 over 5 km = 720 s/km, slower than the male slow bound 9.0 ×60 = 540.
        let answer = preview(raw_record(5000.0, 3600.0, json!([170.0])), &mod_text, 1, now, 0);
        assert_eq!(answer["paceTooSlow"], true);
        assert_eq!(answer["qualified"], false);
        assert_eq!(answer["creditedMeters"], 0);
        // 500 s over 5 km = 100 s/km, faster than the fast bound 2.0 ×60 = 120.
        let answer = preview(raw_record(5000.0, 500.0, json!([170.0])), &mod_text, 1, now, 0);
        assert_eq!(answer["paceTooFast"], true);
        // Cadence 50/55 → 52, under the male bottom 70.
        let answer = preview(raw_record(5000.0, 1800.0, json!([50.0, 55.0])), &mod_text, 1, now, 0);
        assert_eq!(answer["cadenceTooLow"], true);
        // Cadence 290 above the male top 280.
        let answer = preview(raw_record(5000.0, 1800.0, json!([290.0])), &mod_text, 1, now, 0);
        assert_eq!(answer["cadenceTooHigh"], true);
    }

    #[test]
    fn the_windows_judge_the_start_only() {
        let mod_text = mod_value().to_string();
        // Start 05:59:59 (run ends 06:29:59): outside the 06:00 window.
        let answer = preview(raw_record(5000.0, 1800.0, json!([170.0])), &mod_text, 1, at("06:29:59"), 0);
        assert_eq!(answer["outsideValidTime"], true);
        assert_eq!(answer["creditedMeters"], 0);
        // Start exactly 06:00:00: both edges inclusive.
        let answer = preview(raw_record(5000.0, 1800.0, json!([170.0])), &mod_text, 1, at("06:30:00"), 0);
        assert_eq!(answer["outsideValidTime"], false);
        // Season: 2026-12-06 is inside 09-15..12-27; a start on 2026-12-28 is not.
        let now = at("06:30:00") + 22 * 86_400_000;
        let answer = preview(raw_record(5000.0, 1800.0, json!([170.0])), &mod_text, 1, now, 0);
        assert_eq!(answer["outsideValidDate"], true);
    }

    #[test]
    fn a_missing_mod_imposes_nothing() {
        let now = at("14:00:00");
        let answer = preview(raw_record(5000.0, 1800.0, json!([170.0])), "", 1, now, 0);
        assert_eq!(answer["creditedMeters"], 5000);
        assert_eq!(answer["qualified"], true);
        assert_eq!(answer["outsideValidTime"], false);
    }

    #[test]
    fn the_records_own_refusal_carries_through() {
        let request = json!({
            "raw": json!({"error": "start outside the fence"}).to_string(),
            "mod": mod_value().to_string(),
            "sex": 1,
            "nowMillis": at("14:00:00"),
            "alreadyToday": 0,
            "zoneOffsetSeconds": OFFSET,
        });
        let answer: Value = serde_json::from_str(&sim_preview_json(&request.to_string())).unwrap();
        assert_eq!(answer["error"], "start outside the fence");
    }

    #[test]
    fn malformed_windows_and_dates_are_refused_not_swallowed() {
        let now = at("14:00:00");
        let raw = raw_record(5000.0, 1800.0, json!([170.0]));
        let mut broken = mod_value();
        broken["policy"][0]["validTime"] = json!([{"start": "6am", "end": "21:00:00"}]);
        let request = json!({
            "raw": raw, "mod": broken.to_string(), "sex": 1,
            "nowMillis": now, "alreadyToday": 0, "zoneOffsetSeconds": OFFSET,
        });
        let answer: Value = serde_json::from_str(&sim_preview_json(&request.to_string())).unwrap();
        assert!(answer["error"].as_str().unwrap().contains("validTime"));
        let mut broken = mod_value();
        broken["policy"][0]["validDate"] = json!({"start": "2026-9-15", "end": "2026-12-27"});
        let request = json!({
            "raw": raw, "mod": broken.to_string(), "sex": 1,
            "nowMillis": now, "alreadyToday": 0, "zoneOffsetSeconds": OFFSET,
        });
        let answer: Value = serde_json::from_str(&sim_preview_json(&request.to_string())).unwrap();
        assert!(answer["error"].is_string(), "a malformed date is the door's error");
    }

    #[test]
    fn missing_required_keys_name_themselves() {
        for (request, expected) in [
            (json!({}), "missing raw"),
            (json!({"raw": "{}"}), "missing nowMillis"),
            (json!({"raw": "{}", "nowMillis": 0}), "missing zoneOffsetSeconds"),
        ] {
            let answer: Value = serde_json::from_str(&sim_preview_json(&request.to_string())).unwrap();
            assert_eq!(answer["error"], expected, "request: {request}");
        }
    }

    /// The verdicts can arrive as facts from the protocol core's `modCovers` — then the mod's
    /// own windows are never parsed here, even when they would refuse.
    #[test]
    fn passed_in_verdicts_replace_the_mod_read() {
        let now = at("14:00:00");
        let raw = raw_record(5000.0, 1800.0, json!([170.0]));
        let mod_text = mod_value().to_string();
        let request = json!({
            "raw": raw, "mod": mod_text, "sex": 1,
            "nowMillis": now, "alreadyToday": 0, "zoneOffsetSeconds": OFFSET,
            "inValidTime": false, "inValidDate": true,
        });
        let answer: Value = serde_json::from_str(&sim_preview_json(&request.to_string())).unwrap();
        assert_eq!(answer["outsideValidTime"], true);
        assert_eq!(answer["outsideValidDate"], false);
        assert_eq!(answer["creditedMeters"], 0);
        assert_eq!(answer["qualified"], false);
        // Tri-state in: `null` (no threshold) is not outside.
        let request = json!({
            "raw": raw, "mod": mod_text, "sex": 1,
            "nowMillis": now, "alreadyToday": 0, "zoneOffsetSeconds": OFFSET,
            "inValidTime": true, "inValidDate": true,
        });
        let answer: Value = serde_json::from_str(&sim_preview_json(&request.to_string())).unwrap();
        assert_eq!(answer["outsideValidTime"], false);
        assert_eq!(answer["qualified"], true);
        assert_eq!(answer["creditedMeters"], 5000);
    }

    #[test]
    fn a_lone_passed_in_verdict_is_a_request_error() {
        let request = json!({
            "raw": raw_record(5000.0, 1800.0, json!([170.0])), "mod": mod_value().to_string(), "sex": 1,
            "nowMillis": at("14:00:00"), "alreadyToday": 0, "zoneOffsetSeconds": OFFSET,
            "inValidTime": true,
        });
        let answer: Value = serde_json::from_str(&sim_preview_json(&request.to_string())).unwrap();
        assert_eq!(answer["error"], "inValidTime and inValidDate come together");
    }
}
