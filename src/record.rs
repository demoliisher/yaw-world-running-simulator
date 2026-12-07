//! The app-record shape door (`simRecord`): a finished `RunRecord` into the samples and the two
//! 10-second column arrays the client's record store and upload chain speak.
//!
//! Ported from the client's `data/run/track/SimRecordBuilder.kt` (`parse` + `aggregateRows`),
//! which was the one place the sim's conventions — relative seconds in `fixes[].t`, a
//! **cumulative** step counter, 5-second fixes — became the app's wall-clock samples and
//! per-window increments. The Kotlin original's ten-second aggregation rules carry over line for
//! line, including the two that are easy to get wrong when re-deriving them:
//!
//! - a hop belongs to the window its **end** fell in (`(elapsed - 1) / 10_000`, coerced), so a
//!   fix at exactly a boundary closes that window;
//! - a window with no fix inherits the running step total, because the counter belongs to the
//!   whole run, and the increment is diffed against the **last** count seen in the previous
//!   window.
//!
//! The rows' `queueNum` comes from the same two pieces the Kotlin original used — the
//! `SegmentClock` state machine over the sample stream and the `queueNumAt` read-back — and the
//! sim path always runs them with `timeInterval = 0` (the rule snapshot rides the upload
//! context, not the samples), which keeps every number at 0.

use serde_json::json;

/// `entity/RunRuleModel.timeInterval`'s floor: below it the official client runs no segmentation
/// plugin at all, so the counter never moves (`RunRuleModel.java:9`, `OooO0O0.java:25`).
const MIN_ANALYSIS_SEGMENT_SECONDS: i32 = 10;

/// `TEN_SECOND_INTERVAL_MILLIS`: one stored row per 10 running seconds.
const TEN_SECOND_INTERVAL_MILLIS: i64 = 10_000;

/// `GeoMath.distanceMeters`: great-circle distance in metres (haversine, R = 6 371 008.8),
/// accurate to ~0.5 % at campus scale — the same earth model the client's aggregation used, so
/// the window distances cannot drift from what the Kotlin chain computed for the same fixes.
fn haversine_meters(a: (f64, f64), b: (f64, f64)) -> f64 {
    const EARTH_RADIUS_METERS: f64 = 6_371_008.8;
    let lat1 = a.1.to_radians();
    let lat2 = b.1.to_radians();
    let d_lat = lat2 - lat1;
    let d_lng = (b.0 - a.0).to_radians();
    let h = (d_lat / 2.0).sin().powi(2) + lat1.cos() * lat2.cos() * (d_lng / 2.0).sin().powi(2);
    2.0 * EARTH_RADIUS_METERS * h.sqrt().min(1.0).asin()
}

/// `SegmentClock`: the official `queueNum` advancer — the number advances on the first fix that
/// crosses an interval since the last anchor, and the row written at that instant still carries
/// the old number. Under the 10 s floor the official client runs no plugin: the number is 0.
struct SegmentClock {
    interval_seconds: i32,
    last_anchor_seconds: i64,
    queue_num: i32,
}

impl SegmentClock {
    fn next(&mut self, running_seconds: i64) -> i32 {
        if self.interval_seconds < MIN_ANALYSIS_SEGMENT_SECONDS {
            return 0;
        }
        let current = self.queue_num;
        if running_seconds - self.last_anchor_seconds >= i64::from(self.interval_seconds) {
            self.last_anchor_seconds = running_seconds;
            self.queue_num += 1;
        }
        current
    }
}

/// `queueNumAt`: the counter's value at the moment a 10-second row was written — the row after a
/// switch already sees the advanced number, so this reads one row ahead of the crossing row.
fn queue_num_at(points: &[(i64, i64, i32)], wall_millis: i64, interval_seconds: i32) -> i32 {
    if interval_seconds < MIN_ANALYSIS_SEGMENT_SECONDS || points.is_empty() {
        return 0;
    }
    if let Some(next) = points.iter().find(|point| point.0 > wall_millis) {
        return next.2;
    }
    let mut anchor = 0i64;
    for index in 0..points.len() - 1 {
        if points[index + 1].2 != points[index].2 {
            anchor = points[index].1;
        }
    }
    let last = points.last().unwrap();
    last.2 + i32::from(last.1 - anchor >= i64::from(interval_seconds))
}

/// The record-shaped document a `simRecord` call answers with.
fn record_json(record: &crate::pipeline::RunRecord, start_epoch_millis: i64, interval_seconds: i32) -> serde_json::Value {
    let stamps: Vec<i64> = record.fixes.iter().map(|fix| start_epoch_millis + fix.t.round() as i64 * 1000).collect();

    // Per-fix facts the Kotlin original copied verbatim off the receiver columns; `null` is the
    // "the platform did not say" spelling of the Kotlin `NaN` (JSON has no NaN).
    let mut samples = Vec::with_capacity(record.fixes.len());
    for (index, fix) in record.fixes.iter().enumerate() {
        let receiver = fix.receiver.as_ref();
        let number = |value: Option<f64>| -> serde_json::Value {
            match value {
                Some(value) if value.is_finite() => json!(value),
                _ => serde_json::Value::Null,
            }
        };
        let loc_type = receiver.map(|receiver| receiver.loc_type).unwrap_or(1);
        samples.push(json!({
            "latitude": fix.lat,
            "longitude": fix.lng,
            "timestampMillis": stamps[index],
            "accuracyMeters": number(receiver.map(|receiver| receiver.acc)),
            "altitudeMeters": number(fix.alt),
            "satellites": receiver.map(|receiver| receiver.sats).unwrap_or(0),
            "provider": if loc_type == 1 { "gps" } else { "network" },
            "speedMetersPerSecond": receiver.map(|receiver| receiver.speed).unwrap_or(0.0),
            "rowType": receiver.map(|receiver| receiver.row_type).unwrap_or(0),
            "locType": loc_type,
            "rowState": receiver.map(|receiver| receiver.row_state).unwrap_or(1),
            "stepDistanceMeters": receiver.map(|receiver| receiver.step_distance).unwrap_or(0.0),
        }));
    }

    // The totals, exactly `SimRecordBuilder.parse`'s: rounded seconds over unrounded metres for
    // the pace, the document's own `total_m`/`total_sec` preferred over any re-derivation.
    let total_meters = record.total_m;
    let total_seconds = record.total_sec.round() as i64;
    let pace_seconds = if total_meters > 0.0 && total_seconds > 0 {
        (total_seconds as f64 * 1000.0 / total_meters).round() as i64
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
    let avg_cadence = if cadence_count > 0 { (cadence_sum / cadence_count as f64).round() as i64 } else { 0 };

    // The ten-second aggregation, `SimRecordBuilder.aggregateRows` line for line. Fewer than two
    // samples (or a sub-window run) makes no rows, and no steps.
    let mut steps_rows: Vec<serde_json::Value> = Vec::new();
    let mut speed_rows: Vec<serde_json::Value> = Vec::new();
    let mut total_steps = 0i64;
    if stamps.len() >= 2 {
        let start = stamps[0];
        let duration_millis = stamps[stamps.len() - 1] - start;
        let window_count = (duration_millis / TEN_SECOND_INTERVAL_MILLIS) as usize;
        if window_count > 0 {
            let window_of = |elapsed: i64| -> usize {
                (((elapsed - 1) / TEN_SECOND_INTERVAL_MILLIS) as usize).min(window_count - 1)
            };
            let mut window_meters = vec![0.0f64; window_count];
            let mut cumulative_meters = vec![0.0f64; stamps.len()];
            for index in 1..stamps.len() {
                let hop = haversine_meters(
                    (record.fixes[index - 1].lng, record.fixes[index - 1].lat),
                    (record.fixes[index].lng, record.fixes[index].lat),
                );
                window_meters[window_of(stamps[index] - start)] += hop;
                cumulative_meters[index] = cumulative_meters[index - 1] + hop;
            }
            // Cumulative steps → per-window increments, diffed against the last count each
            // window saw; a window with no fix inherits the running total.
            let mut last_count_in_window = vec![-1i64; window_count];
            for (index, fix) in record.fixes.iter().enumerate() {
                last_count_in_window[window_of(stamps[index] - start)] = fix.steps;
            }
            let mut increments = vec![0i64; window_count];
            let mut previous_cumulative = 0i64;
            for window in 0..window_count {
                let cumulative = if last_count_in_window[window] >= 0 {
                    last_count_in_window[window]
                } else {
                    previous_cumulative
                };
                increments[window] = (cumulative - previous_cumulative).max(0);
                previous_cumulative = cumulative;
            }
            // The point stream the row read-back runs over: each sample's running seconds and the
            // `SegmentClock` number its run_data row would have been written under.
            let mut clock = SegmentClock { interval_seconds, last_anchor_seconds: 0, queue_num: 0 };
            let mut points: Vec<(i64, i64, i32)> = Vec::with_capacity(stamps.len());
            for stamp in &stamps {
                let running_seconds = (*stamp - start) / 1_000;
                let queue_num = clock.next(running_seconds);
                points.push((*stamp, running_seconds, queue_num));
            }
            // The rows, keyed from 1, `flag` the constant start stamp the Kotlin original wrote.
            for window in 0..window_count {
                let window_start = window as i64 * TEN_SECOND_INTERVAL_MILLIS;
                let window_end = window_start + TEN_SECOND_INTERVAL_MILLIS;
                let steps_num = increments[window];
                total_steps += steps_num;
                let queue_num = queue_num_at(&points, start + window_end, interval_seconds);
                steps_rows.push(json!({
                    "avgDiff": 0.0, "beginTime": start + window_start, "endTime": start + window_end,
                    "flag": start, "id": window as i64 + 1, "maxDiff": 0.0, "minDiff": 1000.0,
                    "queueNum": queue_num, "state": 0, "stepsNum": steps_num,
                }));
                speed_rows.push(json!({
                    "beginTime": start + window_start, "distance": window_meters[window],
                    "endTime": start + window_end, "flag": start, "id": window as i64 + 1,
                    "queueNum": queue_num, "state": 0,
                }));
            }
        }
    }

    json!({
        "samples": samples,
        "stepsPerTenSec": steps_rows,
        "speedPerTenSec": speed_rows,
        "totalSteps": total_steps,
        "distanceMeters": total_meters.round() as i64,
        "durationSeconds": total_seconds,
        "paceSecondsPerKm": pace_seconds,
        "avgCadenceSpm": avg_cadence,
        "startPoint": record.fixes.first().map(|fix| json!({"latitude": fix.lat, "longitude": fix.lng})),
    })
}

fn err(msg: &str) -> String {
    json!({ "error": msg }).to_string()
}

/// Body of the JNI `simRecord` export.
///
/// Request: `{"raw":<the simRun answer>,"startEpochMillis":<the wall clock the relative seconds
/// are stamped onto>,"timeIntervalSeconds"?:<the run's rule snapshot, 0 when it carried none>}`.
/// The answer is the app-record shape the client's store and upload chain speak:
/// `{"samples":[{latitude,longitude,timestampMillis,accuracyMeters,altitudeMeters,satellites,
/// provider,speedMetersPerSecond,rowType,locType,rowState,stepDistanceMeters}…],
/// "stepsPerTenSec":[…],"speedPerTenSec":[…],"totalSteps","distanceMeters","durationSeconds",
/// "paceSecondsPerKm","avgCadenceSpm","startPoint"}`, or `{"error":..}` — which also carries the
/// record's own refusal through when `raw` was itself a refusal. A `null` accuracy or altitude
/// is the JSON spelling of the Kotlin `NaN` ("the platform did not say"); a `startPoint` of
/// `null` is a record with no fixes at all.
pub fn sim_record_json(input: &str) -> String {
    let request: serde_json::Value = match serde_json::from_str(input) {
        Ok(value) => value,
        Err(error) => return err(&format!("invalid input: {error}")),
    };
    let raw = match request.get("raw").and_then(serde_json::Value::as_str) {
        Some(raw) => raw,
        None => return err("missing raw"),
    };
    let start_epoch_millis = match request.get("startEpochMillis").and_then(serde_json::Value::as_i64) {
        Some(start) => start,
        None => return err("missing startEpochMillis"),
    };
    let interval_seconds = request.get("timeIntervalSeconds").and_then(serde_json::Value::as_i64).unwrap_or(0) as i32;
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
    record_json(&record, start_epoch_millis, interval_seconds).to_string()
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::{json, Value};

    /// One shaped record: seven fixes at the 5 s grid over 30 s, ~10.3 m per 0.0001° hop at
    /// latitude 22.4, cumulative steps 5 per fix. No receiver columns — the oldest raw shape.
    fn raw_record() -> String {
        json!({
            "school": "Test School", "seed": 42u64,
            "total_m": 62.0, "total_sec": 30.0,
            "fixes": (0..7).map(|index| json!({
                "t": index as f64 * 5.0,
                "lng": 113.40 + index as f64 * 0.0001,
                "lat": 22.40 + index as f64 * 0.0001,
                "steps": index as i64 * 5,
            })).collect::<Vec<_>>(),
            "pace_series": [2.0], "cadence_series": [160.0, 180.0], "stamina_series": [1.0],
            "points_ll": [[113.40, 22.40]], "day_goal_m": 8000.0, "sex": 1,
            "limit_state": "", "track_m": 0.0,
        })
        .to_string()
    }

    fn shape(raw: &str, start: i64, interval: i32) -> Value {
        let request = json!({"raw": raw, "startEpochMillis": start, "timeIntervalSeconds": interval});
        serde_json::from_str(&sim_record_json(&request.to_string())).expect("one JSON document")
    }

    #[test]
    fn the_shape_carries_the_document_totals_and_the_sample_stream() {
        let start = 1_760_000_000_000i64;
        let answer = shape(&raw_record(), start, 0);
        assert_eq!(answer["distanceMeters"], 62);
        assert_eq!(answer["durationSeconds"], 30);
        assert_eq!(answer["paceSecondsPerKm"], 484, "30 000 / 62 rounds to 484");
        assert_eq!(answer["avgCadenceSpm"], 170);
        assert_eq!(answer["startPoint"]["latitude"], 22.40);
        let samples = answer["samples"].as_array().unwrap();
        assert_eq!(samples.len(), 7);
        // The stamp: relative seconds onto the caller's clock.
        assert_eq!(samples[0]["timestampMillis"], start);
        assert_eq!(samples[3]["timestampMillis"], start + 15_000);
        // No receiver columns: the "not said" spellings come out, the Kotlin NaN defaults.
        assert!(samples[0]["accuracyMeters"].is_null());
        assert!(samples[0]["altitudeMeters"].is_null());
        assert_eq!(samples[0]["satellites"], 0);
        assert_eq!(samples[0]["provider"], "gps");
        assert_eq!(samples[0]["rowType"], 0);
        assert_eq!(samples[0]["locType"], 1);
        assert_eq!(samples[0]["rowState"], 1);
    }

    /// Thirty seconds makes three full windows; the steps diff against the last count each
    /// window saw, and a hop belongs to the window its end fell in.
    #[test]
    fn the_windows_aggregate_hops_and_step_increments() {
        let start = 1_760_000_000_000i64;
        let answer = shape(&raw_record(), start, 0);
        let steps = answer["stepsPerTenSec"].as_array().unwrap();
        let speeds = answer["speedPerTenSec"].as_array().unwrap();
        assert_eq!(steps.len(), 3);
        assert_eq!(speeds.len(), 3);
        assert_eq!(answer["totalSteps"], 30, "the counter's last value");
        // Fixes at 0/5/10/15/20/25/30 s: the first window saw counts 0,5,10 (last = 10), the
        // second 15,20 (last = 20), the third 25,30.
        assert_eq!(steps[0]["stepsNum"], 10);
        assert_eq!(steps[1]["stepsNum"], 10);
        assert_eq!(steps[2]["stepsNum"], 10);
        // Rows keyed from 1, `flag` the constant start stamp, `queueNum` 0 under the 10 s floor.
        assert_eq!(steps[0]["id"], 1);
        assert_eq!(speeds[2]["id"], 3);
        assert_eq!(steps[0]["flag"], start);
        assert_eq!(steps[0]["queueNum"], 0);
        assert_eq!(speeds[0]["queueNum"], 0);
        // Hops across the fixture's own coordinates (the haversine reads the hop's starting
        // latitude, so consecutive hops are not exactly equal): the three windows split the six
        // hops two by two, and each pair sums to its own two legs.
        let hops: Vec<f64> = (1..7)
            .map(|index| {
                haversine_meters(
                    (113.40 + (index - 1) as f64 * 0.0001, 22.40 + (index - 1) as f64 * 0.0001),
                    (113.40 + index as f64 * 0.0001, 22.40 + index as f64 * 0.0001),
                )
            })
            .collect();
        let distance: f64 = (0..3).map(|index| speeds[index]["distance"].as_f64().unwrap()).sum();
        assert!((distance - hops.iter().sum::<f64>()).abs() < 1e-9);
        assert!((speeds[0]["distance"].as_f64().unwrap() - (hops[0] + hops[1])).abs() < 1e-9);
        assert!((speeds[2]["distance"].as_f64().unwrap() - (hops[4] + hops[5])).abs() < 1e-9);
    }

    /// With a live rule snapshot the counter runs: the `SegmentClock` advances on the first fix
    /// past an interval and the row written there still carries the old number.
    #[test]
    fn a_live_time_interval_runs_the_segment_clock() {
        let start = 1_760_000_000_000i64;
        let answer = shape(&raw_record(), start, 30);
        // Fixes at running seconds 0..30 step 5; the first fix past 30 s never comes, so the
        // counter stays 0 through the run and every row reads 0 — but the run_data stream
        // carried 0s too, so the read-back agrees.
        let steps = answer["stepsPerTenSec"].as_array().unwrap();
        assert_eq!(steps[0]["queueNum"], 0);
        // A 20 s interval: the fix at running second 20 (index 4) advances the counter to 1
        // after its row; the 10-second row ending at 20_000 reads the *next* point's number (1).
        let answer = shape(&raw_record(), start, 20);
        let steps = answer["stepsPerTenSec"].as_array().unwrap();
        assert_eq!(steps[0]["queueNum"], 0, "the row ending at 10 s reads the next point (15 s, still 0)");
        assert_eq!(steps[1]["queueNum"], 1, "the row ending at 20 s reads the next point (20 s → 1)");
        assert_eq!(steps[2]["queueNum"], 1);
    }

    #[test]
    fn refusals_and_the_records_own_error_carry_through() {
        let request = json!({"raw": json!({"error": "no such plan"}).to_string(), "startEpochMillis": 1});
        let answer: Value = serde_json::from_str(&sim_record_json(&request.to_string())).unwrap();
        assert_eq!(answer["error"], "no such plan");
        for (request, expected) in [
            (json!({}), "missing raw"),
            (json!({"raw": "{}"}), "missing startEpochMillis"),
            (
                json!({"raw": "not json", "startEpochMillis": 1}),
                "raw is not valid JSON: expected ident at line 1 column 2",
            ),
            (
                json!({"raw": json!({"fixes": "no"}).to_string(), "startEpochMillis": 1}),
                "raw is not a RunRecord: invalid type: string \"no\", expected a sequence",
            ),
        ] {
            let answer: Value = serde_json::from_str(&sim_record_json(&request.to_string())).unwrap();
            assert_eq!(answer["error"], expected, "request: {request}");
        }
    }

    #[test]
    fn a_sub_window_run_makes_no_rows_and_the_default_interval_is_zero() {
        let request = json!({"raw": raw_record(), "startEpochMillis": 1_760_000_000_000i64});
        let answer: Value = serde_json::from_str(&sim_record_json(&request.to_string())).unwrap();
        assert!(answer["stepsPerTenSec"].as_array().unwrap().is_empty() == false, "30 s still fills the windows");
        // A run under one window: no rows, but the totals and samples still answer.
        let mut raw: Value = serde_json::from_str(&raw_record()).unwrap();
        raw["total_sec"] = json!(9.0);
        raw["fixes"] = json!([
            {"t": 0.0, "lng": 113.40, "lat": 22.40, "steps": 0},
            {"t": 5.0, "lng": 113.4001, "lat": 22.4001, "steps": 5},
        ]);
        let request = json!({"raw": raw.to_string(), "startEpochMillis": 1_760_000_000_000i64});
        let answer: Value = serde_json::from_str(&sim_record_json(&request.to_string())).unwrap();
        assert!(answer["stepsPerTenSec"].as_array().unwrap().is_empty());
        assert_eq!(answer["totalSteps"], 0);
        assert_eq!(answer["samples"].as_array().unwrap().len(), 2);
    }
}
