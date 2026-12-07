//! yaw-world-running-simulator: realistic campus scoring-run simulation library.
//!
//! The library consumes a school mod (roads / fence / rules, fetched by
//! the caller) plus simulation parameters (built-in defaults, overridable
//! per call) and one seed, and returns one frozen [`RunRecord`] — the
//! upload-facing series and everything charts need. No network, no config
//! files: the client owns all of those.
//!
//! The Python implementation (the repo's earlier form) is the reference;
//! module docs, constant names, and behaviour match it one for one so the
//! two can be diffed against each other.
//!
//! Android reaches the library through its own `.so`: `ffi.rs` is the JSON
//! door (`simRun`'s request and answer documents) and `jni.rs` the JNI
//! export over it, compiled only with the `jni-bridge` feature.

pub mod geo;
pub mod models;
pub mod dijkstra;
pub mod campus_map;
pub mod stroll;
pub mod pacing;
pub mod altitude;
pub mod immersive;
pub mod pipeline;
pub mod params;
pub mod moddata;
pub mod degenerate;
pub mod record;
pub mod ffi;
#[cfg(feature = "jni-bridge")]
mod jni;

pub use campus_map::CampusMap;
pub use immersive::ImmersiveSession;
pub use moddata::SchoolMod;
pub use models::{DEFAULT_CHECKPOINT_RADIUS_M, SimCheckpoint};
pub use params::SimParams;
pub use pipeline::{simulate, simulate_full, simulate_with_points, RunRecord};
pub use degenerate::{build_degenerate, DegenerateFix, DegeneratePlan};
