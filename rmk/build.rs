#[path = "./build_common.rs"]
mod common;

use std::path::{Path, PathBuf};
use std::process::Command;

fn main() {
    let mut cfgs = common::CfgSet::new();
    common::set_target_cfgs(&mut cfgs);

    let commit = Command::new("git")
        .args(["log", "-1", "--format=%H", "--", "."])
        .output()
        .map(|out| String::from_utf8_lossy(&out.stdout).trim().to_string())
        .unwrap_or_default();
    println!("cargo:rustc-env=RMK_COMMIT={commit}");

    // `RMK_STORAGE_SOURCE` and `RMK_FEATURES` go into the storage schema hash;
    // when either changes, the storage is erased. `RMK_STORAGE_SOURCE` is a hash
    // of the sources that decide how stored bytes are framed (see
    // `STORAGE_SOURCES`), so a commit that touches none of them keeps the
    // user's keymap. Without those files at hand, the commit stands in.
    let storage_source = storage_source_hash().unwrap_or_else(|| commit.clone());
    println!("cargo:rustc-env=RMK_STORAGE_SOURCE={storage_source}");
    // Only these decide what this script prints (besides the features and the
    // target, which cargo tracks itself); `../rmk-types` is outside this package.
    for path in ["src", "Cargo.toml", "build.rs", "build_common.rs"]
        .iter()
        .chain(STORAGE_SOURCES)
    {
        println!("cargo:rerun-if-changed={path}");
    }

    let mut features: Vec<String> = std::env::vars()
        .filter_map(|(key, _)| key.strip_prefix("CARGO_FEATURE_").map(str::to_lowercase))
        .collect();
    features.sort();
    println!("cargo:rustc-env=RMK_FEATURES={}", features.join(","));
}

/// Files and folders, relative to this crate, whose contents decide how stored
/// bytes are framed: the storage code with its keys and values, the stored
/// types (`rmk-types`: key actions, combos, forks, morse, connection type), the
/// BLE bond and split peer records, and the manifests (versions, features).
const STORAGE_SOURCES: &[&str] = &[
    "src/storage",
    "src/ble/profile.rs",
    "src/split/ble/mod.rs",
    "Cargo.toml",
    "../rmk-types/src",
    "../rmk-types/Cargo.toml",
];

/// FNV-1a (64 bit) over the relative path and the contents of every file under
/// `STORAGE_SOURCES`, in path order, with carriage returns left out so that a
/// checkout with CRLF line ends gives the same value. `None` if one is missing.
fn storage_source_hash() -> Option<String> {
    let root = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").ok()?);
    let mut files = Vec::new();
    for source in STORAGE_SOURCES {
        let path = root.join(source);
        if !path.exists() {
            return None;
        }
        collect_files(&path, &mut files);
    }
    files.sort();
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut feed = |bytes: &[u8]| {
        for &byte in bytes {
            hash = (hash ^ byte as u64).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    for file in &files {
        let relative = file.strip_prefix(&root).unwrap_or(file);
        feed(relative.to_string_lossy().replace('\\', "/").as_bytes());
        feed(&[0]);
        let contents = std::fs::read(file).ok()?;
        let contents: Vec<u8> = contents.into_iter().filter(|&b| b != b'\r').collect();
        feed(&(contents.len() as u64).to_le_bytes());
        feed(&contents);
    }
    Some(format!("{hash:016x}"))
}

fn collect_files(path: &Path, files: &mut Vec<PathBuf>) {
    if path.is_dir() {
        if let Ok(entries) = std::fs::read_dir(path) {
            for entry in entries.flatten() {
                collect_files(&entry.path(), files);
            }
        }
    } else {
        files.push(path.to_path_buf());
    }
}
