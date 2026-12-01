//! Bakes the git revision into the binary as env G5_GIT_REV (used in run meta.json):
//! `git rev-parse --short HEAD`, plus "-dirty" when tracked files have changes; "unknown"
//! when git is missing or this is not a checkout. Never fails the build.
//! A G5_GIT_REV already set in the build environment wins (builds from a tarball).
use std::process::Command;

fn git(args: &[&str]) -> Option<String> {
    let dir = std::env::var("CARGO_MANIFEST_DIR").ok()?;
    let out = Command::new("git")
        .args(args)
        .current_dir(dir)
        .output()
        .ok()?;
    out.status
        .success()
        .then(|| String::from_utf8_lossy(&out.stdout).trim().to_string())
}

fn main() {
    println!("cargo:rerun-if-env-changed=G5_GIT_REV");
    let rev = match std::env::var("G5_GIT_REV") {
        Ok(v) if !v.is_empty() => v,
        _ => match git(&["rev-parse", "--short", "HEAD"]) {
            Some(rev) if !rev.is_empty() => {
                let dirty = git(&["status", "--porcelain", "--untracked-files=no"])
                    .is_some_and(|s| !s.is_empty());
                if dirty { format!("{rev}-dirty") } else { rev }
            }
            _ => "unknown".to_string(),
        },
    };
    // Re-run when HEAD moves or the index changes (commit, checkout, add).
    if let Some(gd) = git(&["rev-parse", "--absolute-git-dir"]) {
        println!("cargo:rerun-if-changed={gd}/HEAD");
        println!("cargo:rerun-if-changed={gd}/index");
        if let Some(r) = git(&["symbolic-ref", "-q", "HEAD"]) {
            println!("cargo:rerun-if-changed={gd}/{r}");
        }
    }
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rustc-env=G5_GIT_REV={rev}");
}
