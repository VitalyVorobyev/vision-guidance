//! What `ScenarioConfig::validate` says when one setting of a preset is wrong.

use std::collections::BTreeSet;

use serde_json::Value;
use vg_eval::{SCENARIOS, ScenarioConfig, editable_preset};

/// The dot paths of the numbers, switches, words and absent settings below `value`.
fn leaves(value: &Value, at: &str, out: &mut Vec<String>) {
    let below = |key: &str| {
        if at.is_empty() {
            key.to_owned()
        } else {
            format!("{at}.{key}")
        }
    };
    match value {
        Value::Object(fields) => fields.iter().for_each(|(k, v)| leaves(v, &below(k), out)),
        Value::Array(items) if !items.is_empty() => {
            let items = items.iter().enumerate();
            items.for_each(|(i, v)| leaves(v, &below(&i.to_string()), out));
        }
        _ => out.push(at.to_owned()),
    }
}

/// `config` with `value` at the dot path `at`.
fn with(config: &Value, at: &str, value: &Value) -> Value {
    let mut changed = config.clone();
    let pointer = format!("/{}", at.replace('.', "/"));
    *changed.pointer_mut(&pointer).unwrap() = value.clone();
    changed
}

/// Calls `visit` with the path of the changed setting and every configuration that differs from a
/// preset in one setting, or in one group of settings that comes from another preset.
fn each_changed_preset(mut visit: impl FnMut(&str, &ScenarioConfig)) {
    // With the surface of a laser run written out, as the Editor gets it.
    let presets: Vec<Value> = SCENARIOS
        .iter()
        .map(|s| {
            serde_json::to_value(
                editable_preset(ScenarioConfig::preset(s.id).own_cell().unwrap(), s.id).unwrap(),
            )
            .unwrap()
        })
        .collect();
    let mut try_one = |at: &str, config: Value| {
        // A value of the wrong type is refused when the configuration is read.
        if let Ok(config) = serde_json::from_value(config) {
            visit(at, &config);
        }
    };
    let numbers = [-1e9, -0.5, 0.0, 3.0, 1e9].map(Value::from);
    let integers = [0, 1_000_000_000].map(Value::from);
    for preset in &presets {
        let mut paths = Vec::new();
        leaves(preset, "", &mut paths);
        for at in &paths {
            for value in numbers.iter().chain(&integers) {
                try_one(at, with(preset, at, value));
            }
        }
        if preset["task"].get("fidelity").is_some() {
            for tier in ["analytical", "synthetic_image", "live_physical"] {
                try_one("task.fidelity", with(preset, "task.fidelity", &tier.into()));
            }
        }
        try_one(
            "render.shading",
            with(preset, "render.shading", &"flat".into()),
        );
        for group in ["calibration_mismatch", "object_motion", "task"] {
            for other in presets.iter().filter_map(|p| p.get(group)) {
                let mut changed = preset.clone();
                changed[group] = other.clone();
                try_one(group, changed);
            }
        }
        for setting in ["controller", "external_prior_mode"] {
            let others = presets.iter().filter_map(|p| p["task"].get(setting));
            for other in others.filter(|_| preset["task"].get(setting).is_some()) {
                let mut changed = preset.clone();
                changed["task"][setting] = other.clone();
                try_one(&format!("task.{setting}"), changed);
            }
        }
        if preset["task"]["kind"] == "part_following" {
            for part in ["occluder", "scene", "static_camera"] {
                for other in presets.iter().filter_map(|p| p["task"].get(part)) {
                    let mut changed = preset.clone();
                    changed["task"][part] = other.clone();
                    try_one(&format!("task.{part}"), changed);
                }
            }
            for x in [0.0, 2.0] {
                let mut changed = preset.clone();
                changed["task"]["station"] =
                    serde_json::json!({"x_m": x, "y_m": 0.0, "yaw_rad": 0.0});
                try_one("task.station", changed);
            }
        }
        for gate in [
            "max_cross_track_rms_mm",
            "max_final_pos_mm",
            "max_yaw_rms_deg",
            "max_tilt_rms_deg",
            "max_normal_rms_deg",
            "max_standoff_rms_mm",
            "max_final_standoff_mm",
            "max_cross_track_before_event_mm",
            "max_yaw_before_event_deg",
            "min_progress_frac",
            "max_height_approach_frac",
            "min_tracking_coverage_pct",
            "min_watchdog_evaluated_frac",
        ] {
            let mut changed = preset.clone();
            changed["gate"][gate] = (-1.0).into();
            try_one(&format!("gate.{gate}"), changed);
        }
        if preset["task"]["kind"] == "planar_contour" {
            for (setting, value) in [
                ("tool_gap_mm", (-1.0).into()),
                ("tool_error_mm_deg", vec![90.0; 6].into()),
            ] {
                let mut changed = preset.clone();
                changed["task"][setting] = value;
                try_one(&format!("task.{setting}"), changed);
            }
            for setting in ["max_part_speed_m_s", "max_part_turn_rate_rad_s"] {
                let mut changed = preset.clone();
                changed["task"]["contour"]["delay_filter"][setting] = (-1.0).into();
                try_one(&format!("task.contour.delay_filter.{setting}"), changed);
            }
        }
        let mut changed = preset.clone();
        changed["render_occlusion_window"] = vec![2.0, 1.0].into();
        try_one("render_occlusion_window", changed);
        // Two settings that a preset without them does not write.
        let mut changed = preset.clone();
        changed["calibration_mismatch"]["ext_d_mm"] = vec![1.0, 0.0, 0.0].into();
        try_one("calibration_mismatch.ext_d_mm", changed);
        if preset["task"]["kind"] == "seam" {
            for other in presets.iter().filter_map(|p| p["task"].get("surface_3d")) {
                let mut changed = preset.clone();
                changed["task"]["surface_3d"] = other.clone();
                try_one("task.surface_3d", changed);
            }
            let mut changed = preset.clone();
            changed["task"]["surface_3d"]["yaw_deg"] = 200.0.into();
            try_one("task.surface_3d.yaw_deg", changed);
            let mut changed = preset.clone();
            changed["task"]["seam_kind"] = "lap_joint_seam".into();
            try_one("task.seam_kind", changed);
            let mut changed = preset.clone();
            changed["task"]["surface_3d"] = serde_json::Value::Null;
            try_one("task.surface_3d", changed);
        }
        let mut changed = preset.clone();
        changed["timing"]["dropout_windows"] = serde_json::json!([[0.0, 1.0], [2.0, 1.0]]);
        try_one("timing.dropout_windows", changed);
    }
}

/// `text` without the depth to which a platform goes, of which every preset has its own.
fn without_depth(text: &str) -> &str {
    text.split_once(" it to ")
        .map_or(text, |(before, _)| before)
}

/// Every message that one wrong setting can cause, with its path. The words reach users of the
/// CLI, of the Studio and of saved logs, so a change of them is a change of this list.
#[test]
fn the_messages_and_their_paths_are_those_of_the_list() {
    let mut found = BTreeSet::new();
    each_changed_preset(|_, config| {
        for error in config.validate().err().unwrap_or_default() {
            found.insert(format!("{} | {}", error.path, without_depth(&error.text)));
        }
    });
    let list = include_str!("golden/validation_messages.txt");
    let list: BTreeSet<String> = list.lines().map(str::to_owned).collect();
    let new: Vec<_> = found.difference(&list).collect();
    let gone: Vec<_> = list.difference(&found).collect();
    assert!(
        new.is_empty() && gone.is_empty(),
        "new: {new:#?}, gone: {gone:#?}"
    );
}

/// A form shows an error at the setting that `path` names, so the path has to lead to a setting or
/// to a group of settings of the configuration.
#[test]
fn every_path_leads_to_a_setting() {
    each_changed_preset(|at, config| {
        let Err(errors) = config.validate() else {
            return;
        };
        let config = serde_json::to_value(config).unwrap();
        for error in &errors {
            let pointer = format!("/{}", error.path.replace('.', "/"));
            let known = error.path.is_empty() || config.pointer(&pointer).is_some();
            assert!(known, "{at}: {error:?}");
        }
        // One of the errors is about what was changed, or about settings of several groups.
        let about = |path: &str| at.starts_with(path) || path.starts_with(at);
        let elsewhere = ["object_motion", "fidelity", "controller", "render", "task"];
        let known = errors.iter().any(|e| about(&e.path))
            || elsewhere.iter().any(|group| at.starts_with(group));
        assert!(known, "{at}: {errors:?}");
    });
}
