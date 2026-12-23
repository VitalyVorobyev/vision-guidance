//! How a run differs from the scenario that it names.

use serde_json::Value;
use vg_eval::{ScenarioConfig, fit_to_tool, with_editable_fields};
use vg_sim::Cell;

/// Texts of one run. A configuration that has little to do with the scenario is not listed whole.
const MAX_TEXTS: usize = 12;
/// Longest value that a text shows.
const MAX_VALUE_CHARS: usize = 40;

/// What the Studio calls a value. Others have the name that they have in the configuration.
const NAMES: &[(&str, &str)] = &[
    ("seed", "Seed"),
    ("duration_s", "Duration (s)"),
    ("shape_preset", "Target geometry"),
    ("controller", "Controller mode"),
    ("object_motion", "Motion of the part"),
    ("object_motion.delta_y_mm", "Step shift ΔY (mm)"),
    ("object_motion.delta_yaw_deg", "Step shift Δψ (deg)"),
    ("object_motion.at_s", "Time of the step shift (s)"),
    ("timing.delay_s", "Transport delay (s)"),
    ("timing.pipeline_latency", "Staged latency"),
    ("timing.dropout_windows", "Dropped frames (s)"),
    ("render_occlusion_window", "Occlusion (s)"),
    ("calibration_mismatch.eih_dy_mm", "Hand-eye ΔY (mm)"),
    ("calibration_mismatch.eih_dz_mm", "Hand-eye ΔZ (mm)"),
    ("calibration_mismatch.eih_dyaw_deg", "Hand-eye Δψ (deg)"),
    ("contour.bound_mpc.enabled", "BoundMPC speed governor"),
    ("stereo_rig", "Stereo camera rig"),
    ("part_elevation_mm", "Part elevation (mm)"),
    ("part_tilt_deg", "Part roll and pitch (deg)"),
    ("pose_reach.law", "Guidance law"),
    ("pose_reach.use_estimator", "Target pose filter"),
    ("pose_reach.fov_governor.enabled", "FOV governor"),
    ("object_follow.follow.fov.enabled", "FOV governor"),
    ("object_follow.follow.feedforward", "Velocity feedforward"),
];

/// One text for each value of `cfg` that differs from the scenario that it names, as that
/// scenario runs in `cell`. Empty for the scenario as it is.
///
/// Without the cell nothing is said of the values that its tool decides.
pub(crate) fn changes(cell: Option<&Cell>, cfg: &ScenarioConfig) -> Vec<String> {
    let mut preset = ScenarioConfig::preset(cfg.id);
    if let Some(cell) = cell {
        preset = fit_to_tool(cell, preset);
    } else {
        preset.contour.desired_standoff_m = cfg.contour.desired_standoff_m;
        preset.laser.control.desired_standoff_m = cfg.laser.control.desired_standoff_m;
        preset.laser.control.tool_lookahead_m = cfg.laser.control.tool_lookahead_m;
        preset.tool_gap_mm = cfg.tool_gap_mm;
    }
    // A name that the user gave changes nothing.
    let mut run = cfg.clone();
    run.custom_title = None;
    // Geometry that one of them leaves to the program is the same as when it is written out. A
    // configuration that does not fit the cell has none, so then both stay as they are.
    let full = |cfg: &ScenarioConfig| with_editable_fields(cell?, cfg.clone()).ok();
    if let Some((r, p)) = full(&run).zip(full(&preset)) {
        (run, preset) = (r, p);
    }
    let json = |cfg: &ScenarioConfig| serde_json::to_value(cfg).unwrap_or_default();
    let mut out = Vec::new();
    compare("", &json(&run), &json(&preset), &mut out);
    if out.len() > MAX_TEXTS {
        let more = out.len() - MAX_TEXTS;
        out.truncate(MAX_TEXTS);
        out.push(format!("{more} other values"));
    }
    out
}

fn compare(path: &str, run: &Value, scenario: &Value, out: &mut Vec<String>) {
    if run == scenario {
        return;
    }
    if let (Value::Object(a), Value::Object(b)) = (run, scenario)
        && a.get("type") == b.get("type")
    {
        let more = b.keys().filter(|k| !a.contains_key(*k));
        for key in a.keys().chain(more) {
            let path = if path.is_empty() {
                key.clone()
            } else {
                format!("{path}.{key}")
            };
            let of = |v: &serde_json::Map<String, Value>| v.get(key).cloned().unwrap_or_default();
            compare(&path, &of(a), &of(b), out);
        }
        return;
    }
    let name = NAMES.iter().find(|(p, _)| *p == path).map_or(path, |n| n.1);
    out.push(format!(
        "{name}: {} (scenario: {})",
        text(run),
        text(scenario)
    ));
}

fn text(value: &Value) -> String {
    match value {
        Value::Null => "none".to_owned(),
        Value::Bool(on) => if *on { "on" } else { "off" }.to_owned(),
        Value::String(s) => s.replace('_', " "),
        Value::Object(map) => map
            .get("type")
            .and_then(Value::as_str)
            .map_or_else(|| "set".to_owned(), |kind| kind.replace('_', " ")),
        other => {
            let text = other.to_string();
            if text == "[]" {
                "none".to_owned()
            } else if text.chars().count() > MAX_VALUE_CHARS {
                "another list".to_owned()
            } else {
                text
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vg_eval::{ScenarioId, ScenarioOverrides, list_scenarios};

    fn of(cfg: &ScenarioConfig) -> Vec<String> {
        changes(Some(Cell::built_in()), cfg)
    }

    #[test]
    fn a_scenario_as_it_is_has_no_changes_also_with_its_geometry_written_out() {
        for d in list_scenarios() {
            let cfg = ScenarioConfig::preset(d.id);
            assert_eq!(of(&cfg), Vec::<String>::new(), "{}", d.slug);
            let full = with_editable_fields(Cell::built_in(), cfg).unwrap();
            assert_eq!(of(&full), Vec::<String>::new(), "{}", d.slug);
        }
    }

    #[test]
    fn a_run_from_a_cell_that_is_not_here_is_not_blamed_for_the_tool_of_that_cell() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E5LapJointLaser);
        cfg.laser.control.desired_standoff_m = None;
        cfg.tool_gap_mm = Some(5.0);
        // The built-in cell has no tool, so this run does not fit it and its panel is not known.
        assert!(with_editable_fields(Cell::built_in(), cfg.clone()).is_err());
        let texts = of(&cfg);
        assert_eq!(texts.len(), 2, "{texts:?}");
        assert!(!texts.iter().any(|t| t.contains("surface_3d")), "{texts:?}");
        assert_eq!(changes(None, &cfg), Vec::<String>::new());
        cfg.seed += 1;
        assert_eq!(changes(None, &cfg).len(), 1);
    }

    #[test]
    fn a_change_names_the_value_of_the_run_and_that_of_the_scenario() {
        let mut cfg = ScenarioOverrides {
            seed: Some(504),
            disturbance_mm: Some(0.0),
            ..ScenarioOverrides::default()
        }
        .build(ScenarioId::E5SpatterAndMovingSeam)
        .unwrap();
        cfg.contour.nominal_speed_m_s = 0.5;
        cfg.custom_title = Some("Mine".to_owned());
        let speed = ScenarioConfig::preset(cfg.id).contour.nominal_speed_m_s;
        let mut expected = vec![
            "Seed: 504 (scenario: 512)".to_owned(),
            "Motion of the part: static (scenario: constant velocity)".to_owned(),
            format!("contour.nominal_speed_m_s: 0.5 (scenario: {speed})"),
        ];
        let mut texts = of(&cfg);
        expected.sort();
        texts.sort();
        assert_eq!(texts, expected);
    }
}
