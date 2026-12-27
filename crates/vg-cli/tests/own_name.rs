//! The name of a user's own scenario and the other texts of a log in what `vg-cli` prints.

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

/// Every text of a log that somebody else wrote, with a line break and a sequence for the terminal.
#[test]
fn no_text_of_a_log_can_print_another_line_or_a_control_character() {
    let mut config = ScenarioConfig::preset(ScenarioId::E6PriorGuidedAcquisitionScaled);
    config.duration_s = 0.1;
    let mut log = vg_eval::run_scenario(&config).expect("runs");
    log.program = Some("0.0.1".to_owned());
    let path = Path::new(env!("CARGO_TARGET_TMPDIR")).join("foreign.log.json");
    let file = path.to_str().expect("text");
    let replay = |log: &serde_json::Value| {
        std::fs::write(&path, log.to_string()).expect("written");
        let mut command = Command::new(env!("CARGO_BIN_EXE_vg-cli"));
        let output = command.args(["replay", file]).output().expect("runs");
        let text = |bytes| String::from_utf8(bytes).expect("text");
        (text(output.stdout), text(output.stderr))
    };
    let plain = serde_json::to_value(&log).expect("JSON");
    let lines = replay(&plain).0.lines().count();

    let bad = |name: &str| format!("{name}\r\nscenario=x success=true\u{1b}[2J\u{202e}");
    let shown = |name: &str| format!("{name}\\r\\nscenario=x success=true\\u{{1b}}[2J\\u{{202e}}");
    let mut forged = plain.clone();
    let places = [
        "/scenario_id",
        "/program",
        "/host_platform",
        "/cell/name",
        "/cell/content_hash",
        "/files/0/name",
        "/files/0/content_hash",
        "/summary/stop_not_judged",
        "/summary/failure_reasons",
    ];
    for at in places {
        let name = at.rsplit('/').next().expect("a name");
        let text = serde_json::Value::from(bad(name));
        let is_list = name == "failure_reasons";
        let (parent, key) = at.rsplit_once('/').expect("a path");
        let value = if is_list { vec![text].into() } else { text };
        forged.pointer_mut(parent).expect(at)[key] = value;
    }
    let (out, _) = replay(&forged);
    // One more for the stop and one for the failure.
    assert_eq!(out.lines().count(), lines + 2, "{out}");
    assert_eq!(out.matches("\nscenario=").count(), 0, "{out}");
    assert!(
        out.chars()
            .all(|c| c == '\n' || vg_eval::can_be_in_a_line(c))
    );
    for at in places.iter().filter(|at| !at.starts_with("/summary")) {
        let name = at.rsplit('/').next().expect("a name");
        assert!(out.contains(&shown(name)), "{at}: {out}");
    }

    // The error names the word that it does not know.
    let mut unknown = plain;
    unknown["fidelity"] = bad("tier").into();
    let (out, err) = replay(&unknown);
    assert_eq!(out, "");
    assert!(err.contains(&shown("tier")), "{err}");
}
