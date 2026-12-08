//! The pinned upstream revisions in `vg_eval` match the committed `Cargo.lock`.

use std::collections::BTreeSet;
use std::path::PathBuf;

use vg_eval::{UPSTREAM_GIT_PINS, UPSTREAM_PINS};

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
fn logged_pin_string_abbreviates_the_git_pins() {
    for entry in UPSTREAM_PINS.split(',') {
        let (repo, short) = entry.split_once('@').expect("name@rev");
        let (_, full) = UPSTREAM_GIT_PINS
            .iter()
            .find(|(r, _)| *r == repo)
            .unwrap_or_else(|| panic!("{repo} is logged but not pinned"));
        assert!(
            full.starts_with(short) && short.len() >= 7,
            "{entry} does not abbreviate {full}"
        );
    }
}
