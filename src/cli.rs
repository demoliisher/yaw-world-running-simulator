//! CLI shell over the yaw-world-running-simulator library: mod + start + seed in, RunRecord
//! JSON out. The GUI (and any client) drives the simulation through this
//! binary until it embeds the crate directly.

use std::io::Write;

use simulator::degenerate::{build_degenerate, DegeneratePlan};
use simulator::moddata::SchoolMod;
use simulator::params::SimParams;
use simulator::pipeline::{simulate, simulate_with_points};
use simulator::{DEFAULT_CHECKPOINT_RADIUS_M, SimCheckpoint};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut mod_path: Option<String> = None;
    let mut start: Option<(f64, f64)> = None;
    let mut seed: u64 = 0;
    let mut sex = 1usize;
    // Mileage target in metres; 0 = run the checkpoints only (no track
    // cruising). Validated against the rules' bounds inside the pipeline.
    let mut target_m: f64 = 0.0;
    let mut out_path: Option<String> = None;
    let mut points_path: Option<String> = None;
    // Degenerate mode: fence + checkpoints instead of a mod.
    let mut fence_path: Option<String> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--mod" => {
                mod_path = Some(args.get(i + 1).cloned().unwrap_or_default());
                i += 2;
            }
            "--fence" => {
                // Degenerate mode: JSON file {"fence": [[lng,lat],…],
                // "checkpoints": [[lng,lat],…], "target": metres}.
                fence_path = Some(args.get(i + 1).cloned().unwrap_or_default());
                i += 2;
            }
            "--start" => {
                // lng,lat (GCJ-02)
                start = args.get(i + 1).and_then(|s| parse_start(s));
                i += 2;
            }
            "--points" => {
                // JSON file: [{id, name, gcj02: [lng, lat], radius_m, is_fixed}, …]
                points_path = Some(args.get(i + 1).cloned().unwrap_or_default());
                i += 2;
            }
            "--seed" => {
                seed = args.get(i + 1).and_then(|s| s.parse().ok()).unwrap_or(0);
                i += 2;
            }
            "--gender" => {
                sex = match args.get(i + 1).map(String::as_str) {
                    Some("female") => 0,
                    _ => 1,
                };
                i += 2;
            }
            "--target" => {
                target_m = args.get(i + 1).and_then(|s| s.parse().ok()).unwrap_or(0.0);
                i += 2;
            }
            "--out" => {
                out_path = Some(args.get(i + 1).cloned().unwrap_or_default());
                i += 2;
            }
            "--help" | "-h" => {
                print_help();
                return;
            }
            other => {
                eprintln!("unknown argument: {other}");
                std::process::exit(2);
            }
        }
    }

    // Degenerate mode: no mod, fence ring + mandatory checkpoints + target.
    if let Some(path) = fence_path {
        run_degenerate(&path, seed, &out_path);
        return;
    }

    let mod_path = mod_path.unwrap_or_else(|| {
        eprintln!("--mod <path> (or --fence <path>) is required");
        std::process::exit(2);
    });
    let start = start.unwrap_or_else(|| {
        eprintln!("--start lng,lat is required");
        std::process::exit(2);
    });

    let m = match SchoolMod::from_path(&mod_path) {
        Ok(m) => m,
        Err(e) => {
            eprintln!("mod load failed: {e}");
            std::process::exit(1);
        }
    };
    // --points switches to the upload-facing path (server-issued points,
    // parsed ahead of the call); without it the bench RNG plans the round
    // and the record must not be uploaded.
    let record = if let Some(path) = points_path {
        let points = match load_points(&path) {
            Ok(p) => p,
            Err(e) => {
                eprintln!("points load failed: {e}");
                std::process::exit(1);
            }
        };
        match simulate_with_points(&m, &SimParams::default(), start, &points, seed, sex, target_m) {
            Ok(r) => r,
            Err(e) => {
                eprintln!("simulate failed: {e}");
                std::process::exit(1);
            }
        }
    } else {
        match simulate(&m, &SimParams::default(), start, seed, sex, target_m) {
            Ok(r) => r,
            Err(e) => {
                eprintln!("simulate failed: {e}");
                std::process::exit(1);
            }
        }
    };

    let json = serde_json::to_string_pretty(&record).expect("record serialises");
    match out_path {
        Some(path) => {
            if let Err(e) = std::fs::write(&path, &json) {
                eprintln!("write failed: {e}");
                std::process::exit(1);
            }
            eprintln!(
                "wrote {} ({} m, {:.1} min, {} fixes)",
                path,
                record.total_m as i64,
                record.total_sec / 60.0,
                record.fixes.len()
            );
        }
        None => {
            let mut stdout = std::io::stdout();
            let _ = stdout.write_all(json.as_bytes());
            let _ = stdout.write_all(b"\n");
        }
    }
}

fn parse_start(s: &str) -> Option<(f64, f64)> {
    let (a, b) = s.split_once(',')?;
    let lng = a.trim().parse().ok()?;
    let lat = b.trim().parse().ok()?;
    Some((lng, lat))
}

/// Degenerate mode: read the fence document, build the fixes, write them.
///
/// `{"fence": [[lng,lat],…], "checkpoints": [[lng,lat],…], "target": 3000}`
/// — the fence ring closed or open (either is accepted), the mandatory
/// checkpoints in visit order, the mileage target. The output is the fix
/// array itself (relative-t timestamps in seconds); the caller stamps
/// absolute wall time when assembling the packet.
fn run_degenerate(path: &str, seed: u64, out_path: &Option<String>) {
    #[derive(serde::Deserialize)]
    struct RawFence {
        fence: Vec<(f64, f64)>,
        checkpoints: Vec<(f64, f64)>,
        target: f64,
    }
    let text = match std::fs::read_to_string(path) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("fence load failed: {path}: {e}");
            std::process::exit(1);
        }
    };
    let raw: RawFence = match serde_json::from_str(&text) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("fence parse failed: {e}");
            std::process::exit(1);
        }
    };
    // Accept a closed ring (first vertex repeated) by dropping the dupe.
    let mut fence = raw.fence;
    if fence.len() > 1 {
        let first = fence[0];
        let last = fence[fence.len() - 1];
        if (first.0 - last.0).abs() < 1e-9 && (first.1 - last.1).abs() < 1e-9 {
            fence.pop();
        }
    }
    let plan = DegeneratePlan {
        fence_gcj02: fence,
        checkpoints_gcj02: raw.checkpoints,
        target_m: raw.target,
        seed,
    };
    match build_degenerate(&plan, &SimParams::default()) {
        Ok(fixes) => {
            let json = serde_json::to_string_pretty(&fixes).expect("fixes serialise");
            match out_path {
                Some(out) => {
                    if let Err(e) = std::fs::write(out, &json) {
                        eprintln!("write failed: {e}");
                        std::process::exit(1);
                    }
                    eprintln!(
                        "wrote {out} ({} fixes, {:.1} min)",
                        fixes.len(),
                        fixes.len() as f64 * 5.0 / 60.0
                    );
                }
                None => {
                    let mut stdout = std::io::stdout();
                    let _ = stdout.write_all(json.as_bytes());
                    let _ = stdout.write_all(b"\n");
                }
            }
        }
        Err(e) => {
            eprintln!("degenerate build failed: {e}");
            std::process::exit(1);
        }
    }
}

/// The --points file shape: a bare array of the client's parsed checkpoints.
/// One `is_fixed: true` per round; `gcj02` is `[lng, lat]`.
fn load_points(path: &str) -> Result<Vec<SimCheckpoint>, String> {
    #[derive(serde::Deserialize)]
    struct RawPoint {
        #[serde(default)]
        id: i64,
        #[serde(default)]
        name: String,
        gcj02: (f64, f64),
        #[serde(default = "default_radius")]
        radius_m: f64,
        #[serde(default)]
        is_fixed: bool,
    }
    fn default_radius() -> f64 {
        DEFAULT_CHECKPOINT_RADIUS_M
    }
    let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
    let raw: Vec<RawPoint> =
        serde_json::from_str(&text).map_err(|e| format!("{path}: {e}"))?;
    Ok(raw
        .into_iter()
        .enumerate()
        .map(|(i, p)| SimCheckpoint {
            id: p.id,
            name: if p.name.trim().is_empty() {
                format!("Checkpoint {}", i + 1)
            } else {
                p.name
            },
            gcj02: p.gcj02,
            radius_m: p.radius_m,
            is_fixed: p.is_fixed,
        })
        .collect())
}

fn print_help() {
    println!(
        "yaw-world-running-simulator-cli -- school mod scoring-run simulator\n\
         \n\
         Options:\n\
         \x20 --mod <path>          the collected mod JSON (required without --fence)\n\
         \x20 --start lng,lat       GCJ-02 start point (required without --fence)\n\
         \x20 --points <path>       checkpoint JSON (upload-facing); omit for the bench RNG\n\
         \x20 --fence <path>        degenerate mode: no mod, fence-only geometry. The file is\n\
         \x20                       {{\"fence\": [[lng,lat],…], \"checkpoints\": [[lng,lat],…],\n\
         \x20                       \"target\": metres}}; the output is the fix array with\n\
         \x20                       relative-t seconds (stamp wall time at packet assembly)\n\
         \x20 --seed <u64>          the record's seed (default 0)\n\
         \x20 --gender male|female  default male (mapped to the server's sex: female=0, male=1)\n\
         \x20 --target <metres>    mileage target (rules bounds checked; 0 = checkpoints only)\n\
         \x20 --out <path>          write the RunRecord JSON here (default stdout)\n\
         \n\
         Without --points the checkpoints are drawn locally (bench mode): the\n\
         record looks right but carries points the server never issued — it\n\
         must NOT be uploaded. With --points the file is a JSON array of\n\
         {{\"id\": 1, \"name\": \"Checkpoint\", \"gcj02\": [lng, lat], \"radius_m\": 25.0,\n\
         \"is_fixed\": false}}, exactly one is_fixed per round."
    );
}
