//! The pinned upstream revisions in `vg_eval` match the committed `Cargo.lock`.

use std::collections::BTreeSet;
use std::path::PathBuf;

use vg_eval::{UPSTREAM_CRATE_PINS, UPSTREAM_GIT_PINS, UPSTREAM_PINS};

fn workspace_file(name: &str) -> String {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(name);
    std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("read {}: {e}", path.display()))
}

/// `(repository, revision)` of every `git+` source in `Cargo.lock`.
fn locked_git_sources() -> BTreeSet<(String, String)> {
    workspace_file("Cargo.lock")
        .lines()
        .filter_map(|l| l.strip_prefix("source = \"git+"))
        .map(|src| {
            let src = src.trim_end_matches('"');
            let (url, rev) = src
                .split_once('#')
                .expect("locked git source has a #revision");
            let repo = url
                .split('?')
                .next()
                .and_then(|u| u.trim_end_matches(".git").rsplit('/').next())
                .expect("repository name");
            (repo.to_owned(), rev.to_owned())
        })
        .collect()
}

#[test]
fn git_pins_match_the_lockfile_exactly() {
    let locked = locked_git_sources();
    let pinned: BTreeSet<(String, String)> = UPSTREAM_GIT_PINS
        .iter()
        .map(|(r, v)| ((*r).to_owned(), (*v).to_owned()))
        .collect();
    assert_eq!(
        locked, pinned,
        "UPSTREAM_GIT_PINS must list every Git source of Cargo.lock at its locked revision"
    );
    let manifest = workspace_file("Cargo.toml");
    for (repo, rev) in UPSTREAM_GIT_PINS {
        assert!(
            manifest.contains(&format!("{repo}.git\", rev = \"{rev}\"")),
            "root Cargo.toml does not pin {repo} at {rev}"
        );
    }
}

#[test]
fn crate_pins_match_the_manifest_and_the_lockfile() {
    let (manifest, lock) = (workspace_file("Cargo.toml"), workspace_file("Cargo.lock"));
    for (name, version) in UPSTREAM_CRATE_PINS {
        assert!(
            manifest.contains(&format!("{name} = \"={version}\"")),
            "root Cargo.toml does not pin {name} at exactly {version}"
        );
        let entries: Vec<&str> = lock
            .split("[[package]]")
            .filter(|p| p.contains(&format!("name = \"{name}\"\n")))
            .collect();
        assert_eq!(entries.len(), 1, "{name} must be locked once");
        assert!(entries[0].contains(&format!("version = \"{version}\"")));
    }
}

/// Invariant 3: two nalgebra versions would split the geometry types.
#[test]
fn nalgebra_is_locked_once() {
    assert_eq!(
        workspace_file("Cargo.lock")
            .matches("name = \"nalgebra\"\n")
            .count(),
        1
    );
}

#[test]
fn the_logged_pin_string_names_every_pin() {
    let mut expected: Vec<String> = UPSTREAM_GIT_PINS
        .iter()
        .map(|(repo, rev)| format!("{repo}@{}", &rev[..7]))
        .chain(UPSTREAM_CRATE_PINS.iter().map(|(n, v)| format!("{n}@{v}")))
        .collect();
    let mut logged: Vec<&str> = UPSTREAM_PINS.split(',').collect();
    expected.sort();
    logged.sort_unstable();
    assert_eq!(logged, expected);
}
