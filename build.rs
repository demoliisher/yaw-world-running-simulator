//! Stamps `SIMULATOR_VERSION` = `<package version>+<12 hex of the library source hash>`.
//!
//! The `libsimulator.so` is built by hand and checked into the Android client's `jniLibs/`; no
//! Gradle task ever compiles it, so the package version alone cannot tell an artifact built
//! today from one built five source edits ago. This string names the source those bytes came
//! from, and the client compares it with its pinned copy at launch.

use sha2::{Digest, Sha256};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

fn main() {
    let root = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    let src = root.join("src");

    let mut files = Vec::new();
    collect_rust_sources(&src, &src, &mut files);
    // `cli.rs` is the CLI binary's source; the library artifact does not carry it.
    files.retain(|rel| rel != "cli.rs");
    files.sort();

    let mut hasher = Sha256::new();
    for rel in &files {
        let path = src.join(rel);
        let bytes = std::fs::read(&path)
            .unwrap_or_else(|e| panic!("build.rs: cannot read {}: {e}", path.display()));
        // Line endings are **not** part of the source. A checkout with `core.autocrlf=true`
        // (Windows) has CRLF on disk, one with `false` has LF, and both are the same commit, so
        // the digest is taken over the normalised bytes.
        let normalized = normalize_line_endings(bytes);
        // Path, separator, length, bytes: a rename or a byte swap changes the digest, so two
        // different trees cannot hash to the same value by reordering files.
        hasher.update(rel.as_bytes());
        hasher.update([0u8]);
        hasher.update((normalized.len() as u64).to_le_bytes());
        hasher.update(&normalized);
    }

    let mut hex = String::with_capacity(64);
    for byte in hasher.finalize() {
        write!(hex, "{byte:02x}").expect("write to String");
    }

    let version = std::env::var("CARGO_PKG_VERSION").expect("CARGO_PKG_VERSION");
    println!("cargo:rustc-env=SIMULATOR_VERSION={version}+{}", &hex[..12]);

    // A directory path here means "watch this whole subtree", which is what keeps the version
    // string from silently describing the previous source set after an edit under src/.
    println!("cargo:rerun-if-changed=src");
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=CARGO_PKG_VERSION");
}

/// `bytes` with every CRLF turned into LF, and a lone CR left alone (it is not a line ending this
/// project produces, and rewriting it would hide a genuinely different file).
fn normalize_line_endings(bytes: Vec<u8>) -> Vec<u8> {
    let mut out = Vec::with_capacity(bytes.len());
    let mut index = 0;
    while index < bytes.len() {
        if bytes[index] == b'\r' && bytes.get(index + 1) == Some(&b'\n') {
            index += 1;
        } else {
            out.push(bytes[index]);
            index += 1;
        }
    }
    out
}

/// Push every `*.rs` under `dir` as a `/`-separated path relative to `root`, sorted by the caller.
fn collect_rust_sources(root: &Path, dir: &Path, out: &mut Vec<String>) {
    let entries = std::fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("build.rs: cannot read_dir {}: {e}", dir.display()));
    for entry in entries {
        let entry = entry.expect("build.rs: unreadable dir entry");
        let path = entry.path();
        if entry
            .file_type()
            .expect("build.rs: unreadable file type")
            .is_dir()
        {
            collect_rust_sources(root, &path, out);
        } else if path.extension().is_some_and(|ext| ext == "rs") {
            let rel = path
                .strip_prefix(root)
                .expect("build.rs: source outside src/")
                .to_string_lossy()
                .replace('\\', "/");
            out.push(rel);
        }
    }
}
