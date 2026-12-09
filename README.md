# yaw-world-running-simulator

The realistic-trajectory library of [Yaw World](https://github.com/ShizkMoon/Yaw-World-Android), a
third-party Android client for the Sports World Campus running app (**Rust**): feed it a school mod
(roads / fence / rules) + simulation parameters (a built-in default table, overridable per key) +
one random seed, and it produces an uploadable running record (`RunRecord`).

**Pure library**: no network, no config file, no GUI. Fetching the mod (manifest parsing, CDN
download, caching) is the caller's job; hand the JSON document to `SchoolMod::from_value`.

## The two sources of checkpoints

In the real flow the checkpoint list comes down from the Sports World server
(`v560/get/{key}/distance/{minDistance}`, its `pointsResModels[]`). The library handles it through
two paths:

| Entry | Checkpoint source | Use |
| --- | --- | --- |
| `simulate_with_points` / CLI `--points` | **Caller-supplied**: the `SimCheckpoint` array parsed from the server response (GCJ-02, exactly one `is_fixed`) | The production path; its output is uploadable |
| `simulate` / CLI default | **Random scatter from the library RNG** (bench behavior) | Offline inspection bench: the output has the right shape but carries points the server never issued, so it is **not uploadable** |

`SimCheckpoint` fields: `id / name / gcj02: (lng, lat) / radius_m / is_fixed`, field-for-field the
same as the Android client's parsed `RunCheckpoint` (`data/runarea/CampusZone.kt`). The two
coordinate pairs of the raw response (`lon/lat` and `glon/glat`) are reconciled in the client's
parsing layer; this library takes GCJ-02 only. `is_fixed` points sort last (the finish checkpoint).

## Deliverables

| Artifact | Use |
| --- | --- |
| `simulator` lib crate | Rust programs depend on it directly with `cargo` (e.g. the desktop yaw-world-windows) |
| `libsimulator.so` + the app's `NativeSimulator` | The Android client yaw-world-android: the JNI door built with `--features jni-bridge`, entries `simRun` and `version`; the request/answer documents are documented in `src/ffi.rs`. A mod without a roads segment is refused (`mod: mod has no roads`): the record generator needs a road network to plan through |
| `yaw-world-running-simulator-cli` binary | Scripted use: `--mod + --start + --seed` in, RunRecord JSON out |

## CLI usage

```bash
# Bench mode (checkpoints scattered locally, not uploadable)
yaw-world-running-simulator-cli --mod collected/73d8d63.json \
             --start "113.4127166,22.47571269" \
             --seed 42 --gender male \
             --out record.json

# Production mode (checkpoints from the server, uploadable)
yaw-world-running-simulator-cli --mod collected/73d8d63.json \
             --start "113.4127166,22.47571269" \
             --points points.json \
             --seed 42 --gender male \
             --out record.json
```

`points.json` is a `SimCheckpoint` array:

```json
[
  {"id": 1, "name": "Checkpoint 1", "gcj02": [113.4127, 22.4757], "radius_m": 25.0, "is_fixed": false},
  {"id": 2, "name": "Checkpoint 2", "gcj02": [113.4201, 22.4802], "radius_m": 25.0, "is_fixed": true}
]
```

A release build produces one record in under 0.4 s (8.2 km / 78 min / 935 five-second fixes).

## Library usage (Rust)

```rust
use simulator::{SchoolMod, SimParams, SimCheckpoint, simulate_with_points};

let m = SchoolMod::from_path("collected/73d8d63.json")?;
let points = vec![
    SimCheckpoint { id: 1, name: "Checkpoint 1".into(), gcj02: (113.4127, 22.4757), radius_m: 25.0, is_fixed: false },
    SimCheckpoint { id: 2, name: "Checkpoint 2".into(), gcj02: (113.4201, 22.4802), radius_m: 25.0, is_fixed: true },
];
let record = simulate_with_points(&m, &SimParams::default(),
                      (113.4127166, 22.47571269), &points, 42, "male", true)?;
println!("{} m, {:.2} min/km", record.total_m, record.pace_min_per_km());
```

The same `(mod, params, points, start, seed)` combination reproduces one record exactly — the
randomness beyond the checkpoints (strolling, speed ramps, checkpoint loiter, finish truncation)
derives from the single seed; on the production path the checkpoints themselves are a fact the
server issued and take no part in the randomness. Note: the Rust and Python RNG streams differ, so
the same seed is not bit-identical across the two; cross-checking compares statistical shape
(distance/duration/pace distributions).

## Module map (Python reference implementation -> Rust)

| Python (the original `src/yaww_sim/`, deleted) | Rust (`src/`) | Contents |
| --- | --- | --- |
| `geo/` | `geo/` | Projection, polygon tests, polyline tools |
| `routing/models.py` | `models.rs` | Edge / Area / RouteResult / PointRun |
| `routing/dijkstra.py` | `dijkstra.rs` | Shortest paths (one-way constraints) |
| `routing/campus_map.py` | `campus_map.rs` | Graph building, routing, checkpoints, laps, speed-factor zones (`plan_point_run` not ported: retired mode) |
| `routing/stroll.py` | `stroll.rs` | Right-lane strolling, corner arcs, track lane assignment |
| `routing/pacing.py` | `pacing.rs` | Speed scheduling, stamina, speed ramps, cadence |
| `routing/altitude.py` | `altitude.rs` | Elevation profile + device jitter + road camber |
| `routing/immersive.py` | `immersive.rs` | The point-by-point reveal state machine of a scoring run (`start` scatters bench checkpoints / `start_from_points` injects the server's) |
| `pipeline.py` | `pipeline.rs` | The `simulate` facade + `RunRecord` |
| `mod.py` / `params.py` | `moddata.rs` / `params.rs` | The mod contract, the parameter default table |

Every behavioral constant of the model (speeds, stamina, ramp bands, slow points, track lanes, …)
lives in the constant blocks of `pacing.rs` / `stroll.rs`, from the same source as the retired
campus-nav-alg repository's `docs/model-constants.md` (the delivery checklist); that document was
retired with the repository, and the constants' provenance sits in the workspace-root TODO's bench
section (local planning notes, not published).

## Relationship to the other repositories

- **yaw-world-school-modules**: the mod data source (delivered over jsDelivr); this library only
  consumes its parsed result.
- **yaw-world-protocol**: the two repositories each ship one `.so` and do not depend on each other.
  The protocol crate asks the server for the checkpoints; the Android client parses them and feeds
  them in through `simRun`'s request document.

## Development

```bash
cargo test          # 64 tests: unit + real-mod integration
cargo build --release

# Android artifact (working directory: this repository); the artifact contract and version-string
# sync live in yaw-world-android's .agents/knowledge/core-artifact-contract.md
cargo ndk -t arm64-v8a \
  -o <yaw-world-android>/app/src/main/jniLibs build --release --features jni-bridge
```

The integration test reads the workspace's `yaw-world-school-modules/collected/73d8d63.json` and
skips automatically when the file is missing. `--features jni-bridge` is not a default feature; a
`.so` built without it carries no `NativeSimulator_` symbols at all.

## License

PolyForm Noncommercial 1.0.0 — see [LICENSE](LICENSE).
