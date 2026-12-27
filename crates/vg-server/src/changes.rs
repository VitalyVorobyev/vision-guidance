//! How a run differs from the scenario that it names.

use serde_json::{Map, Value};
use vg_eval::{ScenarioConfig, fit_to_tool, with_editable_fields};
use vg_sim::Cell;

/// How a run differs from its scenario.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct Changes {
    /// One text for each value, and one more for the values after the first [`MAX_TEXTS`].
    pub texts: Vec<String>,
    /// How many values differ.
    pub total: usize,
}

/// Texts of one run. A configuration that has little to do with the scenario is not listed whole.
const MAX_TEXTS: usize = 12;
/// Longest value that a text shows.
const MAX_VALUE_CHARS: usize = 40;

/// Said when a run cannot be compared whole because its cell is not known.
pub(crate) const NOT_COMPARED: &str = "Without the cell of the run it is not known whether its \
     stand-off, look-ahead, tool gap and seam panel are those of the scenario.";

/// What the Studio calls a value. Others have the name that they have in the configuration.
const NAMES: &[(&str, &str)] = &[
    ("task", "Task"),
    ("seed", "Seed"),
    ("duration_s", "Duration (s)"),
    ("task.shape_preset", "Target geometry"),
    ("task.controller", "Controller mode"),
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
    ("task.contour.bound_mpc.enabled", "BoundMPC speed governor"),
    ("stereo_rig", "Stereo camera rig"),
    ("task.part_elevation_mm", "Part elevation (mm)"),
    ("task.part_tilt_deg", "Part roll and pitch (deg)"),
    ("task.law", "Guidance law"),
    ("task.use_estimator", "Target pose filter"),
    ("task.fov_governor.enabled", "FOV governor"),
    ("task.follow.fov.enabled", "FOV governor"),
    ("task.follow.feedforward", "Velocity feedforward"),
    ("task.scene.distractors", "Distractors"),
];

/// One text for each value of `cfg` that differs from the scenario that it names, as that
/// scenario runs in `cell`. Empty for the scenario as it is.
///
/// Without the cell nothing is said of the values that depend on it; see [`depends_on_cell`].
pub(crate) fn changes(cell: Option<&Cell>, cfg: &ScenarioConfig) -> Changes {
    let preset = ScenarioConfig::preset(cfg.id);
    let mut preset = match cell {
        Some(cell) => fit_to_tool(cell, preset),
        None => with_values_of_cell(preset, cfg),
    };
    let mut run = cfg.clone();
    // A name that the user gave changes nothing, and neither does a shape that nothing draws.
    run.custom_title = None;
    if !run.draws_shape_preset()
        && let (Some(run), Some(preset)) = (run.planar_mut(), preset.planar())
    {
        run.shape_preset = preset.shape_preset;
    }
    // Geometry that one of them leaves to the program is the same as when it is written out. A
    // configuration that does not fit the cell has none, so then both stay as they are.
    let full = |cfg: &ScenarioConfig| with_editable_fields(cell?, cfg.clone()).ok();
    if let Some((r, p)) = full(&run).zip(full(&preset)) {
        (run, preset) = (r, p);
    }
    let json = |cfg: &ScenarioConfig| serde_json::to_value(cfg).unwrap_or_default();
    let (mut run, mut preset) = (json(&run), json(&preset));
    let mut out = Vec::new();
    // First, because a long list is cut.
    compare(
        "task",
        &run["task"].take(),
        &preset["task"].take(),
        &mut out,
    );
    compare("", &run, &preset, &mut out);
    let total = out.len();
    if total > MAX_TEXTS {
        out.truncate(MAX_TEXTS);
        out.push(format!("{} other values", total - MAX_TEXTS));
    }
    Changes { texts: out, total }
}

/// `preset` with the values of `cfg` that depend on the cell: those of the tool, and the panel,
/// whose place a scenario leaves to the program.
fn with_values_of_cell(mut preset: ScenarioConfig, cfg: &ScenarioConfig) -> ScenarioConfig {
    if let (Some(preset), Some(run)) = (preset.planar_mut(), cfg.planar()) {
        preset.contour.desired_standoff_m = run.contour.desired_standoff_m;
        preset.tool_gap_mm = run.tool_gap_mm;
    }
    if let (Some(preset), Some(seam)) = (preset.seam_mut(), cfg.seam()) {
        let (control, given) = (&mut preset.laser.control, &seam.laser.control);
        control.desired_standoff_m = given.desired_standoff_m;
        control.tool_lookahead_m = given.tool_lookahead_m;
        if preset.surface_3d.is_none() && seam.surface_3d.is_some() {
            preset.surface_3d.clone_from(&seam.surface_3d);
            // The panel says it, too.
            preset.seam_kind = seam.seam_kind;
        }
    }
    preset
}

/// Whether `cfg` differs from its scenario in a value that depends on the cell, so that
/// [`changes`] without the cell leaves something out.
pub(crate) fn depends_on_cell(cfg: &ScenarioConfig) -> bool {
    let json = |cfg: &ScenarioConfig| serde_json::to_value(cfg).unwrap_or_default();
    let preset = ScenarioConfig::preset(cfg.id);
    json(&preset) != json(&with_values_of_cell(preset, cfg))
}

fn compare(path: &str, run: &Value, scenario: &Value, out: &mut Vec<String>) {
    if run == scenario {
        return;
    }
    if let (Value::Object(a), Value::Object(b)) = (run, scenario)
        && word_of(a) == word_of(b)
    {
        let more = b.keys().filter(|k| !a.contains_key(*k));
        for key in a.keys().chain(more) {
            let path = if path.is_empty() {
                key.clone()
            } else {
                format!("{path}.{key}")
            };
            let of = |v: &Map<String, Value>| v.get(key).cloned().unwrap_or_default();
            compare(&path, &of(a), &of(b), out);
        }
        return;
    }
    let name = NAMES.iter().find(|(p, _)| *p == path).map_or(path, |n| n.1);
    if let (Value::Array(a), Value::Array(b)) = (run, scenario)
        && a.len() == b.len()
    {
        if a.iter().chain(b).any(Value::is_object) {
            for (i, (a, b)) in a.iter().zip(b).enumerate() {
                compare(&format!("{path}[{i}]"), a, b, out);
            }
            return;
        }
        if is_long(run) || is_long(scenario) {
            let n = a.len();
            out.push(format!(
                "{name}: list of {n} with other values than in the scenario"
            ));
            return;
        }
    }
    out.push(format!(
        "{name}: {} (scenario: {})",
        text(run),
        text(scenario)
    ));
}

/// Which of several kinds of settings a block holds. Blocks of two kinds have no fields to compare.
fn word_of(block: &Map<String, Value>) -> Option<&str> {
    let word = block.get("type").or_else(|| block.get("kind"));
    word.and_then(Value::as_str)
}

fn text(value: &Value) -> String {
    match value {
        Value::Null => "none".to_owned(),
        Value::Bool(on) => if *on { "on" } else { "off" }.to_owned(),
        Value::String(s) => s.replace('_', " "),
        Value::Object(map) => {
            word_of(map).map_or_else(|| "set".to_owned(), |word| word.replace('_', " "))
        }
        Value::Array(list) if list.is_empty() => "none".to_owned(),
        Value::Array(list) if is_long(value) => format!("list of {}", list.len()),
        other => other.to_string(),
    }
}

fn is_long(value: &Value) -> bool {
    value.to_string().chars().count() > MAX_VALUE_CHARS
}

#[cfg(test)]
mod tests {
    use super::*;
    use vg_eval::object_scene::DistractorSpec;
    use vg_eval::{ScenarioId, ScenarioOverrides, ShapePreset, list_scenarios};

    fn of(cfg: &ScenarioConfig) -> Vec<String> {
        let found = changes(Some(Cell::built_in()), cfg);
        assert_eq!(found.total, found.texts.len());
        found.texts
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
        let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
        let run = cfg.planar_mut().unwrap();
        run.contour.desired_standoff_m = None;
        run.tool_gap_mm = Some(5.0);
        let texts = of(&cfg);
        assert_eq!(texts.len(), 2, "{texts:?}");
        assert_eq!(changes(None, &cfg), Changes::default());
        assert!(depends_on_cell(&cfg));

        // Also with the panel of a seam written out, as the editor does it.
        let seam = ScenarioConfig::preset(ScenarioId::E5LapJointLaser);
        cfg = with_editable_fields(Cell::built_in(), seam).unwrap();
        assert!(cfg.seam().unwrap().surface_3d.is_some());
        assert_eq!(changes(None, &cfg), Changes::default());
        assert!(depends_on_cell(&cfg));
        assert!(!depends_on_cell(&ScenarioConfig::preset(cfg.id)));
        cfg.seed += 1;
        assert_eq!(changes(None, &cfg).total, 1);
    }

    #[test]
    fn a_long_list_is_cut_and_the_number_of_changes_is_not() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
        cfg.seed += 1;
        cfg.duration_s = 1.5;
        cfg.dt_s = 0.02;
        cfg.actuator.velocity_scale = 0.45;
        cfg.timing.camera_fps = 31.0;
        cfg.timing.delay_s = 0.011;
        cfg.timing.jitter_s = 0.0017;
        cfg.render.noise_std_dn = 3.5;
        cfg.render.bg_dn = 41.0;
        cfg.render.fg_dn = 151.0;
        cfg.calibration_mismatch.eih_dx_mm = 0.1;
        cfg.calibration_mismatch.eih_dy_mm = 0.1;
        cfg.calibration_mismatch.eih_dz_mm = 0.1;
        cfg.calibration_mismatch.eih_dyaw_deg = 0.1;
        let found = changes(Some(Cell::built_in()), &cfg);
        assert_eq!(found.total, 14, "{found:?}");
        assert_eq!(found.texts.len(), MAX_TEXTS + 1);
        assert_eq!(found.texts.last().unwrap(), "2 other values");
    }

    #[test]
    fn a_shape_is_named_only_where_it_is_drawn() {
        for (id, expected) in [
            (ScenarioId::E4EyeInHandContourFollow, 1),
            (ScenarioId::E0LineFollowDisturbance, 0),
        ] {
            let mut cfg = ScenarioConfig::preset(id);
            let shape = &mut cfg.planar_mut().unwrap().shape_preset;
            assert_ne!(*shape, ShapePreset::BracketL);
            *shape = ShapePreset::BracketL;
            assert_eq!(of(&cfg).len(), expected, "{id:?}");
        }
    }

    #[test]
    fn a_change_in_a_list_names_its_entry_or_the_number_of_values() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::G7ClutterProposals);
        let distractors = |cfg: &mut ScenarioConfig, edit: fn(&mut Vec<DistractorSpec>)| {
            let scene = cfg.object_follow_mut().unwrap().scene.as_mut();
            edit(&mut scene.unwrap().distractors);
        };
        distractors(&mut cfg, |list| list[2].count += 1);
        let entry = "task.scene.distractors[2].count: 2 (scenario: 1)";
        assert_eq!(of(&cfg), [entry]);
        distractors(&mut cfg, |list| list.truncate(1));
        let text = of(&cfg).join("; ");
        assert!(
            text.starts_with("Distractors: list of 1 (scenario: list of "),
            "{text}"
        );
        let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
        cfg.planar_mut().unwrap().false_proposal_times_s = vec![1.5; 20];
        let times = ["task.false_proposal_times_s: list of 20 (scenario: [0.9,1.8,2.7])"];
        assert_eq!(of(&cfg), times);
    }

    #[test]
    fn a_change_names_the_value_of_the_run_and_that_of_the_scenario() {
        let mut cfg = ScenarioOverrides {
            seed: Some(504),
            disturbance_mm: Some(0.0),
            ..ScenarioOverrides::default()
        }
        .build(ScenarioId::E3DynamicConstantVelocity)
        .unwrap();
        cfg.planar_mut().unwrap().contour.nominal_speed_m_s = 0.5;
        cfg.custom_title = Some("Mine".to_owned());
        let speed = ScenarioConfig::preset(cfg.id)
            .planar()
            .unwrap()
            .contour
            .nominal_speed_m_s;
        let mut expected = vec![
            "Seed: 504 (scenario: 301)".to_owned(),
            "Motion of the part: static (scenario: constant velocity)".to_owned(),
            format!("task.contour.nominal_speed_m_s: 0.5 (scenario: {speed})"),
        ];
        let mut texts = of(&cfg);
        expected.sort();
        texts.sort();
        assert_eq!(texts, expected);
    }
}
