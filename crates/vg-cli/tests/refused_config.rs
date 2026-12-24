//! `vg-cli run --config <file>` with a configuration that cannot be run.

use std::path::Path;
use std::process::Command;

use vg_eval::{ScenarioConfig, ScenarioId};

/// Every problem, in the words of `ScenarioConfig::validate`, in one line.
#[test]
fn every_problem_is_printed_with_its_setting_and_the_allowed_range() {
    let mut config = ScenarioConfig::preset(ScenarioId::E0PbvsConverge);
    config.dt_s = 1.0;
    config.timing.jitter_s = -1.0;
    config.part_elevation_mm = 10.0;
    let file = Path::new(env!("CARGO_TARGET_TMPDIR")).join("refused.json");
    std::fs::write(&file, serde_json::to_string(&config).expect("JSON")).expect("written");
    let program = env!("CARGO_BIN_EXE_vg-cli");
    let output = Command::new(program)
        .args(["run", "--config"])
        .arg(&file)
        .output()
        .expect("runs");
    assert_eq!(output.status.code(), Some(1));
    let text = String::from_utf8(output.stderr).expect("text");
    let expected = "Error: invalid ScenarioConfig: \
        dt_s must be finite and within [0.001, 0.1] s; \
        timing.jitter_s must be finite and >= 0; \
        part_elevation_mm and part_tilt_deg have no effect in an analytical run, whose part lies \
        flat on the table: contour runs with fidelity synthetic_image and pose reach use them";
    assert_eq!(text.trim_end(), expected);
}
