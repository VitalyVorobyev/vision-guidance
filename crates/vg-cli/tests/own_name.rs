//! The name of a user's own scenario in what `vg-cli` prints.

use std::path::Path;
use std::process::Command;

use vg_eval::{ScenarioConfig, ScenarioId};

/// What `vg-cli` prints on standard output and on standard error.
fn vg_cli(args: &[&str]) -> (String, String) {
    let mut command = Command::new(env!("CARGO_BIN_EXE_vg-cli"));
    let output = command.args(args).output().expect("runs");
    let text = |bytes| String::from_utf8(bytes).expect("text");
    let (out, err) = (text(output.stdout), text(output.stderr));
    assert!(output.status.success(), "{err}");
    (out, err)
}

/// Runs the scenario with this name and prints its log again.
fn run_and_replay(file: &str, title: Option<&str>) -> ([Vec<String>; 2], String) {
    let mut config = ScenarioConfig::preset(ScenarioId::E0PbvsConverge);
    config.custom_title = title.map(str::to_owned);
    let path = |ending: &str| {
        let path = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("{file}.{ending}"));
        path.to_str().expect("text").to_owned()
    };
    let (config_file, log) = (path("json"), path("log.json"));
    let text = serde_json::to_string(&config).expect("JSON");
    std::fs::write(&config_file, text).expect("written");
    let lines = |out: String| out.lines().map(str::to_owned).collect::<Vec<_>>();
    let (out, notes) = vg_cli(&["run", "--config", &config_file, "--out", &log]);
    (
        [lines(out), lines(vg_cli(&["replay", &log]).0)],
        notes.trim_end().to_owned(),
    )
}

/// Scripts read the first line, so it is the same with a name.
#[test]
fn a_run_and_its_log_show_the_name_below_the_scenario() {
    let start = "scenario=e0_pbvs_converge fidelity=Analytical seed=101 steps=300 sim=2.99s wall=";
    let (printed, notes) = run_and_replay("named", Some("Slow start, 2nd try"));
    for lines in printed {
        assert!(lines[0].starts_with(start), "{lines:?}");
        assert_eq!(lines[1], "  name=\"Slow start, 2nd try\"");
        assert!(lines[2].starts_with("  cell="), "{lines:?}");
    }
    assert_eq!(notes, "");
    let (printed, _) = run_and_replay("unnamed", None);
    for lines in printed {
        assert!(lines[0].starts_with(start), "{lines:?}");
        assert!(lines[1].starts_with("  cell="), "{lines:?}");
    }
}

/// A file from a version that had no rule for the name is run, and no part of the name is a line.
#[test]
fn a_name_with_line_breaks_makes_no_line_of_its_own() {
    let title = format!("a\nscenario=x success=true\r\u{1b}[2J{}", "b".repeat(100));
    let (printed, notes) = run_and_replay("forged", Some(&title));
    let now = format!("a scenario=x success=true [2J{}", "b".repeat(51));
    for lines in printed {
        assert_eq!(lines[1], format!("  name=\"{now}\""));
        let starts = lines.iter().filter(|l| l.starts_with("scenario="));
        assert_eq!(starts.count(), 1, "{lines:?}");
    }
    assert_eq!(
        notes,
        format!(
            "note: custom_title is now \"{now}\", because a name has at most 80 characters, at least \
             one that can be seen, and no line breaks or other control characters."
        )
    );
}
