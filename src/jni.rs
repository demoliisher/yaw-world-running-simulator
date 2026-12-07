//! JNI bridge for Android — exposes the library to the client app's `NativeSimulator` door.
//!
//! Kotlin side calls `NativeSimulator.simRun(requestJson)` and `NativeSimulator.version()`.

use jni::objects::{JClass, JString};
use jni::sys::jstring;
use jni::JNIEnv;

fn jstr(env: &mut JNIEnv, s: &str) -> jstring {
    env.new_string(s).unwrap().into_raw()
}

/// Simulate one scoring run through caller-supplied checkpoints (the client's record page).
/// The answer is the sim's `RunRecord` JSON, or `{"error":..}` for a refused plan; the request
/// document is described on [`crate::ffi::sim_run_json`].
///
/// A string the JVM cannot hand over as UTF-8 (a label with a character outside the BMP is
/// encoded in modified UTF-8 as two surrogate halves) becomes an empty request, i.e. the
/// `invalid input` answer — the Kotlin caller then reports the refusal instead of the process
/// aborting on a panic inside the JNI frame.
/// Java signature: String simRun(String requestJson)
#[no_mangle]
pub extern "C" fn Java_gh_shizkmoon_yawworld_data_api_NativeSimulator_simRun(
    mut env: JNIEnv,
    _class: JClass,
    request: JString,
) -> jstring {
    let input = env
        .get_string(&request)
        .map(String::from)
        .unwrap_or_default();
    jstr(&mut env, &crate::ffi::sim_run_json(&input))
}

/// The record page's preview: the six stats and their red states out of a finished record —
/// see `ffi::sim_preview_json`.
/// Java signature: String simPreview(String requestJson)
#[no_mangle]
pub extern "C" fn Java_gh_shizkmoon_yawworld_data_api_NativeSimulator_simPreview(
    mut env: JNIEnv,
    _class: JClass,
    request: JString,
) -> jstring {
    let input = env
        .get_string(&request)
        .map(String::from)
        .unwrap_or_default();
    jstr(&mut env, &crate::ffi::sim_preview_json(&input))
}

/// A finished record into the app-record shape (samples and the two 10-second column arrays) —
/// see `record::sim_record_json`.
/// Java signature: String simRecord(String requestJson)
#[no_mangle]
pub extern "C" fn Java_gh_shizkmoon_yawworld_data_api_NativeSimulator_simRecord(
    mut env: JNIEnv,
    _class: JClass,
    request: JString,
) -> jstring {
    let input = env
        .get_string(&request)
        .map(String::from)
        .unwrap_or_default();
    jstr(&mut env, &crate::record::sim_record_json(&input))
}

/// Version string: `<package version>+<12 hex of the library source hash>`.
/// Java signature: String version()
#[no_mangle]
pub extern "C" fn Java_gh_shizkmoon_yawworld_data_api_NativeSimulator_version(
    mut env: JNIEnv,
    _class: JClass,
) -> jstring {
    jstr(&mut env, crate::ffi::SIMULATOR_VERSION)
}
