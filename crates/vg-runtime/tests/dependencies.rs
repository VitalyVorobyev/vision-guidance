//! The online part must not reach the simulator: that one knows the truth.

use std::collections::BTreeSet;
use std::process::Command;

use serde_json::Value;

/// Names of the crates that `vg-runtime` is built from, direct or not.
fn normal_dependencies() -> BTreeSet<String> {
    let output = Command::new(env!("CARGO"))
        .args(["metadata", "--format-version", "1", "--offline", "--locked"])
        .current_dir(env!("CARGO_MANIFEST_DIR"))
        .output()
        .expect("cargo runs");
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let metadata: Value = serde_json::from_slice(&output.stdout).expect("JSON");
    let list = |value: &Value| value.as_array().expect("a list").clone();
    let packages = list(&metadata["packages"]);
    let name = |id: &Value| {
        let package = packages.iter().find(|p| p["id"] == *id);
        package.expect("a package")["name"]
            .as_str()
            .expect("a name")
            .to_owned()
    };
    let nodes = list(&metadata["resolve"]["nodes"]);
    let root = nodes.iter().find(|n| name(&n["id"]) == "vg-runtime");
    let mut open = vec![root.expect("this crate")["id"].clone()];
    let mut found = BTreeSet::new();
    while let Some(id) = open.pop() {
        let node = nodes.iter().find(|n| n["id"] == id).expect("a node");
        for dep in list(&node["deps"]) {
            let normal = list(&dep["dep_kinds"]).iter().any(|k| k["kind"].is_null());
            if normal && found.insert(name(&dep["pkg"])) {
                open.push(dep["pkg"].clone());
            }
        }
    }
    found
}

#[test]
fn the_online_part_does_not_depend_on_the_simulator() {
    let found = normal_dependencies();
    // The search works.
    for name in ["vg-core", "vg-perception", "vg-control", "nalgebra"] {
        assert!(found.contains(name), "{name} is missing in {found:?}");
    }
    for name in ["vg-sim", "vg-eval", "vg-studies", "vg-program"] {
        assert!(!found.contains(name), "vg-runtime depends on {name}");
    }
}
