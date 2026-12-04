//! CLI shell over the yaww-sim library: mod + start + seed in, RunRecord
//! JSON out. The GUI (and any client) drives the simulation through this
//! binary until it embeds the crate directly.

use std::io::Write;

use yaww_sim::moddata::SchoolMod;
use yaww_sim::params::SimParams;
use yaww_sim::pipeline::simulate;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut mod_path: Option<String> = None;
    let mut start: Option<(f64, f64)> = None;
    let mut seed: u64 = 0;
    let mut gender = "male".to_string();
    let mut run_limit = true;
    let mut out_path: Option<String> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--mod" => {
                mod_path = Some(args.get(i + 1).cloned().unwrap_or_default());
                i += 2;
            }
            "--start" => {
                // lng,lat (GCJ-02)
                start = args.get(i + 1).and_then(|s| parse_start(s));
                i += 2;
            }
            "--seed" => {
                seed = args.get(i + 1).and_then(|s| s.parse().ok()).unwrap_or(0);
                i += 2;
            }
            "--gender" => {
                gender = args.get(i + 1).cloned().unwrap_or_else(|| "male".into());
                i += 2;
            }
            "--no-run-limit" => {
                run_limit = false;
                i += 1;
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

    let mod_path = mod_path.unwrap_or_else(|| {
        eprintln!("--mod <path> is required");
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
    let record = match simulate(&m, &SimParams::default(), start, seed, &gender, run_limit) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("simulate failed: {e}");
            std::process::exit(1);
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

fn print_help() {
    println!(
        "yaww-sim-cli -- school mod scoring-run simulator\n\
         \n\
         Options:\n\
         \x20 --mod <path>          the collected mod JSON (required)\n\
         \x20 --start lng,lat       GCJ-02 start point (required)\n\
         \x20 --seed <u64>          the record's seed (default 0)\n\
         \x20 --gender male|female  default male\n\
         \x20 --no-run-limit        skip the daily-cap track extension\n\
         \x20 --out <path>          write the RunRecord JSON here (default stdout)"
    );
}
