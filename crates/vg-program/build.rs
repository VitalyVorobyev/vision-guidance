//! Asks git for the commit of the sources.

use std::path::Path;
use std::process::Command;

/// What the programs are built from, relative to the root of the repository.
const SOURCES: [&str; 6] = [
    ".cargo",
    "crates",
    "assets",
    "Cargo.toml",
    "Cargo.lock",
    "rust-toolchain.toml",
];

fn main() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    // Whether there are changes depends on every source, and the commit on the files of git.
    // Cargo repeats the script in every build if it waits for a file that is not there. That is
    // why the repository has a `.cargo/config.toml` without settings. Not seen are settings
    // outside the repository: in a folder above it, in the home folder, or in the environment.
    for path in SOURCES.map(|s| root.join(s)) {
        if path.exists() {
            println!("cargo::rerun-if-changed={}", path.display());
        }
    }
    for file in ["HEAD", "logs/HEAD"] {
        let path = git(&root, &["rev-parse", "--git-path", file]).map(|p| root.join(p));
        if let Some(path) = path.filter(|p| p.exists()) {
            println!("cargo::rerun-if-changed={}", path.display());
        }
    }
    let version = env!("CARGO_PKG_VERSION");
    let program = match commit(&root) {
        Some(commit) => format!("{version} ({commit})"),
        None => version.to_owned(),
    };
    println!("cargo::rustc-env=VG_PROGRAM={program}");
}

/// `None` if git cannot tell, or if the sources are only a folder in another repository.
fn commit(root: &Path) -> Option<String> {
    let top = git(root, &["rev-parse", "--show-toplevel"])?;
    if Path::new(&top).canonicalize().ok()? != root.canonicalize().ok()? {
        return None;
    }
    let commit = git(root, &["rev-parse", "--short=12", "HEAD"])?;
    // Cargo takes a new `build.rs` or `src/bin/x.rs` without a change of any other file.
    let mut status = vec!["status", "--porcelain", "--untracked-files=normal", "--"];
    status.extend(SOURCES);
    let changes = git(root, &status)?;
    let dirty = if changes.is_empty() { "" } else { "-dirty" };
    Some(format!("{commit}{dirty}"))
}

fn git(root: &Path, args: &[&str]) -> Option<String> {
    // Without a lock, a build does not disturb a git command that runs beside it.
    let mut run = Command::new("git");
    run.arg("--no-optional-locks").args(args);
    // In a git hook, these name the repository that the hook runs for.
    for name in ["GIT_DIR", "GIT_WORK_TREE", "GIT_INDEX_FILE"] {
        run.env_remove(name);
    }
    let out = run.current_dir(root).output().ok()?;
    let text = String::from_utf8(out.stdout).ok()?;
    out.status.success().then(|| text.trim().to_owned())
}
