//! `vg-cli run` with a configuration that cannot be run, or that does not do what one may think.

use std::path::Path;
use std::process::Command;

use serde_json::{Value, json};
use vg_eval::{ScenarioConfig, ScenarioId};

#[path = "../../vg-eval/tests/older_form/mod.rs"]
mod older_form;

/// What `vg-cli run --config` prints on standard error for a file with this text, and whether it
/// ran.
fn run(name: &str, text: &str) -> (bool, String) {
    let file = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("{name}.json"));
    std::fs::write(&file, text).expect("written");
    let output = Command::new(env!("CARGO_BIN_EXE_vg-cli"))
        .args(["run", "--config"])
        .arg(&file)
        .output()
        .expect("runs");
    let text = String::from_utf8(output.stderr).expect("text");
    (output.status.success(), text.trim_end().to_owned())
}

/// The notes are those of the configuration that runs, with the changes of the command line.
#[test]
fn a_changed_controller_runs_and_says_what_it_does() {
    let run = |args: &[&str]| {
        let mut command = Command::new(env!("CARGO_BIN_EXE_vg-cli"));
        let output = command.arg("run").args(args).output().expect("runs");
        let text = String::from_utf8(output.stderr).expect("text");
        assert!(output.status.success(), "{text}");
        text
    };
    // A file of version 0.2.0 whose controller is changed: it has no task and names no line.
    let mut old =
        older_form::without_task(&ScenarioConfig::preset(ScenarioId::E1ExternalLineOpenLoop));
    old["external_prior_mode"] = json!({ "mode": "coarse_mask_only" });
    old["fidelity"] = "analytical".into();
    let file = Path::new(env!("CARGO_TARGET_TMPDIR")).join("old-line.json");
    std::fs::write(&file, old.to_string()).expect("written");
    let file = file.to_str().expect("text");
    let text = run(&["--config", file, "--controller", "pbvs"]);
    assert!(
        text.contains("note: external_prior_mode coarse_mask_only is replaced"),
        "{text}"
    );
    assert!(
        text.contains("note: external_prior_mode is left out: the changed controller"),
        "{text}"
    );
    assert!(!text.contains("has no effect"), "{text}");
    let text = run(&["--config", file]);
    assert!(
        text.contains("note: external_prior_mode straight_line has no effect"),
        "{text}"
    );

    // What the task of the file does not use stays out if the new task would have used it.
    let mut old = older_form::without_task(&ScenarioConfig::preset(ScenarioId::E0PbvsConverge));
    old["contour"]["nominal_speed_m_s"] = 0.031.into();
    let file = Path::new(env!("CARGO_TARGET_TMPDIR")).join("old-point.json");
    std::fs::write(&file, old.to_string()).expect("written");
    let file = file.to_str().expect("text");
    let left_out = "note: contour.nominal_speed_m_s is left out: this configuration has the form of \
                    an older version, and as it is written its run is of the task set_point, which \
                    does not use it.\n";
    let stays = "note: what the file has for the task planar_contour stays left out";
    let text = run(&["--config", file]);
    assert!(text.contains(left_out) && !text.contains(stays), "{text}");
    let text = run(&["--config", file, "--controller", "contour_closed_loop"]);
    assert!(text.contains(left_out) && text.contains(stays), "{text}");

    let text = run(&["e4_eye_in_hand_contour_follow", "--controller", "ibvs"]);
    assert!(text.contains("take no picture"), "{text}");
    assert_eq!(run(&["e0_pbvs_converge"]), "");
}

/// Every problem, in the words of `ScenarioConfig::validate`, in one line.
#[test]
fn every_problem_is_printed_with_its_setting_and_the_allowed_range() {
    let mut config = ScenarioConfig::preset(ScenarioId::E0LineFollowDisturbance);
    config.dt_s = 1.0;
    config.timing.jitter_s = -1.0;
    config.planar_mut().unwrap().part_elevation_mm = 10.0;
    let (ran, text) = run("refused", &serde_json::to_string(&config).expect("JSON"));
    assert!(!ran);
    let expected = "Error: invalid ScenarioConfig: \
        dt_s must be finite and within [0.001, 0.1] s; \
        timing.jitter_s must be finite and >= 0; \
        part_elevation_mm and part_tilt_deg have no effect in an analytical run, whose part lies \
        flat on the table: contour runs with fidelity synthetic_image and pose reach use them";
    assert_eq!(text, expected);
}

/// `serde` skips these below a name that it does not know.
#[test]
fn a_value_that_cannot_be_checked_is_an_error_with_the_file() {
    let config = ScenarioConfig::preset(ScenarioId::E0PbvsConverge);
    let config = serde_json::to_string(&config).expect("JSON");
    let deep = format!("{}{}", "[".repeat(300), "]".repeat(300));
    for (name, value) in [("large", "1e999"), ("half", r#""\ud800""#), ("deep", &deep)] {
        let (ran, text) = run(name, &format!(r#"{{"tool_gap": {value}, {}"#, &config[1..]));
        assert!(!ran, "{name} was run");
        assert!(text.contains(&format!("{name}.json")), "{text}");
    }
}

/// A setting that nothing reads would change nothing, and the user would not notice.
#[test]
fn a_setting_that_does_not_exist_is_refused_by_its_path() {
    let preset = |id| serde_json::to_value(ScenarioConfig::preset(id)).expect("JSON");
    let start = preset(ScenarioId::E0LineFollowDisturbance);
    let (ran, text) = run("known", &start.to_string());
    assert!(ran, "{text}");
    let refused = |name: &str, edit: &dyn Fn(&mut Value)| {
        let mut config = start.clone();
        edit(&mut config);
        let (ran, text) = run(name, &config.to_string());
        assert!(!ran, "{name} was run");
        let start = "Error: invalid ScenarioConfig: ";
        text.strip_prefix(start).expect(&text).to_owned()
    };
    let unknown = "is not a setting that this version knows";
    assert_eq!(
        refused("top-level", &|c| c["tool_gap"] = 5.0.into()),
        format!("tool_gap {unknown} (did you mean task.tool_gap_mm?)")
    );
    assert_eq!(
        refused("nested", &|c| c["gate"]["max_tilt_rms_dg"] = 1.0.into()),
        format!("gate.max_tilt_rms_dg {unknown} (did you mean max_tilt_rms_deg?)")
    );
    let spot = json!({ "center_obj_mm": [0, 0], "radius_mm": 5, "peak_dn": 90 });
    let mut wrong = spot.clone();
    wrong["specular_lobe_deg"] = 10.into();
    assert_eq!(
        refused("list", &|c| c["render"]["glare_spots"] =
            json!([spot, wrong])),
        format!(
            "render.glare_spots[1].specular_lobe_deg {unknown} (did you mean specular_lobe_rad?)"
        )
    );
    assert_eq!(
        refused("two", &|c| {
            c["warp_drive"] = Value::Null;
            c["timing"]["clock_ofset_s"] = 0.1.into();
        }),
        format!(
            "timing.clock_ofset_s {unknown} (did you mean clock_offset_s?); warp_drive {unknown}"
        )
    );
    // The object of this scenario stands still, so it has no velocity.
    assert_eq!(
        refused("other-kind", &|c| c["object_motion"]["vx_mm_s"] = 9.into()),
        format!("object_motion.vx_mm_s {unknown}")
    );
    // In an older form this one stood beside the block.
    let reach = ScenarioConfig::preset(ScenarioId::G1PoseReachNominal);
    let mut old = older_form::with_word(&reach);
    old["pose_reach"]["part_tilt_deg"] = json!([3, 0]);
    let (ran, text) = run("old-block", &old.to_string());
    assert!(!ran);
    assert_eq!(
        text,
        "Error: invalid ScenarioConfig: pose_reach.part_tilt_deg is in the wrong place: a \
         configuration of this older form has part_tilt_deg beside pose_reach, not in it"
    );
    let many = refused("many", &|c| {
        let fields = c.as_object_mut().expect("fields");
        fields.extend((0..21).map(|i| (format!("zz{i:02}"), i.into())));
    });
    assert_eq!(many.matches(unknown).count(), 20, "{many}");
    assert!(many.contains("only the first 20"), "{many}");
}
