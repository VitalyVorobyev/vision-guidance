//! `vg-cli cell <file>`: the three answers and their exit codes.

use std::path::{Path, PathBuf};
use std::process::Command;

use serde_json::{Value, json};

const CELLS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/cells");

/// Run the program on `file`; its exit code and what it prints.
fn check(file: &Path) -> (i32, String) {
    let program = env!("CARGO_BIN_EXE_vg-cli");
    let output = Command::new(program).arg("cell").arg(file).output();
    let output = output.expect("runs");
    let text = String::from_utf8(output.stdout).expect("text");
    (output.status.code().expect("exit code"), text)
}

/// The built-in cell after `edit`, in a folder of its own with the files of its robot.
fn edited(name: &str, edit: impl FnOnce(&mut Value)) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::create_dir_all(&folder).expect("folder");
    let cells = Path::new(CELLS);
    let text = std::fs::read_to_string(cells.join("ur5e-bench.json")).expect("built-in cell");
    let mut document: Value = serde_json::from_str(&text).expect("JSON");
    let manifest = &mut document["scene"]["robots"][0]["manifest"];
    let robot = cells.join(manifest.as_str().expect("path"));
    let robot = robot.parent().expect("folder of the robot");
    for file in ["robot.json", "robot.urdf"] {
        std::fs::copy(robot.join(file), folder.join(file)).expect("copied");
    }
    *manifest = json!("robot.json");
    edit(&mut document);
    let file = folder.join("cell.json");
    std::fs::write(&file, document.to_string()).expect("written");
    file
}

#[test]
fn a_valid_cell_that_the_simulator_can_run() {
    for file in [
        Path::new(CELLS).join("ur5e-bench.json"),
        edited("copy", |_| {}),
    ] {
        let (code, text) = check(&file);
        assert_eq!(code, 0, "{text}");
        assert!(text.starts_with("valid: "), "{text}");
        assert!(text.contains("the simulator can run this cell"), "{text}");
    }
}

#[test]
fn a_cell_that_is_not_valid() {
    let file = edited("not-valid", |d| {
        for sigma in ["position_sigma_mm", "rotation_sigma_deg"] {
            for camera in ["wrist_camera", "external_camera"] {
                d["uncertainty"][camera][sigma] = json!(-1.0);
            }
        }
        for i in 0..4 {
            d["arm_capsules"][i]["radius_m"] = json!(5.0);
        }
        d["table_size_m"] = json!([99.0, 99.0]);
        d["pedestal_size_m"] = json!([99.0, 99.0]);
    });
    let (code, text) = check(&file);
    assert_eq!(code, 1, "{text}");
    assert!(text.starts_with("not valid: "), "{text}");
    assert!(text.contains("table_size_m[0]: must be"), "{text}");
    assert!(text.ends_with("  and 2 more\n"), "{text}");
    assert_eq!(text.lines().count(), 12, "{text}");
    assert!(!text.contains("simulator"), "{text}");

    let (code, text) = check(Path::new("no-such-cell.json"));
    assert_eq!(code, 1, "{text}");
    assert!(text.contains("cannot read"), "{text}");
}

#[test]
fn a_valid_cell_that_the_simulator_cannot_run_yet() {
    let file = edited("not-yet", |d| d["uncertainty"]["table"] = Value::Null);
    let (code, text) = check(&file);
    assert_eq!(code, 2, "{text}");
    assert!(text.starts_with("valid: "), "{text}");
    assert!(text.contains("cannot run this cell yet"), "{text}");
    assert!(text.contains("uncertainty.table: null"), "{text}");
}
