//! Fields of a configuration that have no meaning, against the presets and the changes that users
//! make to them.

use serde_json::{Value, json};
use vg_eval::{SCENARIOS, ScenarioConfig, ScenarioId, editable_preset, unknown_fields};
use vg_sim::Cell;

fn exported(id: ScenarioId) -> Value {
    let config = editable_preset(Cell::built_in(), id).expect("a preset for the built-in cell");
    serde_json::to_value(config).expect("JSON")
}

/// `None` if the configuration cannot be read, so that a test does not pass because of that.
fn names(config: &Value) -> Option<Vec<String>> {
    serde_json::from_value::<ScenarioConfig>(config.clone()).ok()?;
    let unknown = unknown_fields(config);
    assert!(!unknown.more);
    Some(unknown.fields.into_iter().map(|f| f.name).collect())
}

fn known(config: &Value, what: &str) {
    assert_eq!(names(config), Some(vec![]), "{what}");
}

fn only(config: &Value, name: &str) {
    assert_eq!(names(config), Some(vec![name.to_owned()]));
}

#[test]
fn every_exported_preset_has_only_known_fields() {
    for spec in SCENARIOS {
        let mut config = exported(spec.id);
        known(&config, spec.slug);
        config["warp_drive"] = Value::Null;
        only(&config, "warp_drive");
    }
}

/// The changes of `scripts/seam_scenes.py`.
#[test]
fn a_seam_scene_has_only_known_fields() {
    let tilt = json!({ "tilt_x_deg": 3.5, "tilt_y_deg": -8.0 });
    let wavy = json!({ "lateral_amp_m": -0.009, "lateral_wavelength_m": 0.25 });
    let motion = json!({ "vx_mm_s": 1.5, "vy_mm_s": -6.0, "omega_deg_s": 0.7 });
    let clean = json!({ "ghost_reflection_strength": 0.0, "spatter_blob_count": 0 });
    let gap = ScenarioId::E5VariableGapAdaptiveSpeed;
    let moving = ScenarioId::E5SpatterAndMovingSeam;
    let curved = ScenarioId::E5CurvedSurfaceSeam;
    for (id, block, change) in [
        (gap, "/task/surface_3d", &tilt),
        (gap, "/task/surface_3d", &wavy),
        (
            curved,
            "/task/surface_3d",
            &json!({ "roll_deg": 4.0, "radius_m": 0.18 }),
        ),
        (moving, "/task/surface_3d", &tilt),
        (moving, "/object_motion", &motion),
        (moving, "/task/laser/hazards", &clean),
        (ScenarioId::E5TiltedPlaneLaser, "/task/surface_3d", &tilt),
        (ScenarioId::E5LapJointLaser, "/task/surface_3d", &tilt),
        (ScenarioId::E5FilletCornerLaser, "/task/surface_3d", &tilt),
        (ScenarioId::E5BlindSearchAndLock, "/task/surface_3d", &tilt),
    ] {
        let mut config = exported(id);
        let fields = config.pointer_mut(block).and_then(Value::as_object_mut);
        let change = change.as_object().expect("fields").clone();
        fields.expect(block).extend(change);
        config["task"]["laser"]["panel_pose_offset_mm_deg"] = json!([1.0, -4.0, 6.0]);
        config["task"]["laser"]["initial_search_offset_mm_deg"] = json!([0.0, 80.0, -8.0, 8.0]);
        known(&config, id.slug());
        // A flat panel has no radius.
        if id == ScenarioId::E5TiltedPlaneLaser {
            config["task"]["surface_3d"]["radius_m"] = 0.2.into();
            only(&config, "task.surface_3d.radius_m");
        }
    }
}

/// Former names, blocks that are `null`, and values that this version leaves out when it writes.
#[test]
fn a_field_that_is_written_in_another_way_is_known() {
    let mut config = exported(ScenarioId::E4EyeInHandContourFollow);
    let contour = config["task"]["contour"].as_object_mut().expect("contour");
    let on = contour.remove("use_delay_filter").expect("the switch");
    let filter = contour.remove("delay_filter").expect("the filter");
    contour.insert("use_ekf_delay_comp".to_owned(), on);
    contour.insert("ekf".to_owned(), filter);
    for block in ["pose_reach", "object_follow", "surface_3d"] {
        config[block] = Value::Null;
    }
    config["task"]["custom_scene"] = Value::Null;
    config["timing"]["burst_drop"] = Value::Null;
    config["render_occlusion_window"] = json!([0.5, 0.7]);
    config["gate"]["expect_stopped"] = false.into();
    config["gate"]["expect_calibration_fault"] = false.into();
    config["calibration_mismatch"]["ext_d_mm"] = json!([0, 0, 0]);
    known(&config, "former names");
    config["task"]["contour"]["ekf"]["typo"] = 1.into();
    only(&config, "task.contour.ekf.typo");
}

#[test]
fn a_field_in_an_added_block_or_in_a_list_is_found() {
    let mut config = exported(ScenarioId::E4EyeInHandContourFollow);
    config["task"] = exported(ScenarioId::G1PoseReachNominal)["task"].clone();
    known(&config, "a block of another scenario");
    config["task"]["start_box"]["xy_m"] = 0.1.into();
    only(&config, "task.start_box.xy_m");

    let mut config = exported(ScenarioId::E4EyeInHandContourFollow);
    let part = json!({ "kind": "straight_edge", "half_length_mm": 40, "half_width_mm": 9 });
    let mut wrong = part.clone();
    wrong["radius_m"] = 0.02.into();
    let others = json!([[part, [50, 0]], [wrong, [0, 50]]]);
    config["task"]["custom_scene"] = json!({ "primary": part, "distractors": others });
    only(&config, "task.custom_scene.distractors[1][0].radius_m");
}

/// The fields of a block can also be read from a list of its values, whose names nobody sees.
#[test]
fn a_block_written_as_a_list_is_not_passed_over() {
    let mut config = exported(ScenarioId::E4EyeInHandContourFollow);
    config["task"]["initial_object_pose"] = json!([0.0, 0.0, 0.0]);
    known(&config, "a list without names");
    let contour = config["task"]["contour"].clone();
    let values = [
        "nominal_speed_m_s",
        "desired_lateral_offset_mm",
        "desired_standoff_m",
        "gain_lateral",
        "gain_standoff",
        "gain_yaw",
        "curvature_slowdown_mm",
        "use_delay_filter",
        "delay_filter",
        "bound_mpc",
        "safety",
        "dls",
    ];
    assert_eq!(
        contour.as_object().map(serde_json::Map::len),
        Some(values.len())
    );
    config["task"]["contour"] = values.map(|name| contour[name].clone()).into();
    // Known in the block before it.
    config["task"]["contour"][11]["max_stale_s"] = 0.1.into();
    let read = serde_json::from_value::<ScenarioConfig>(config.clone());
    assert!(read.is_ok(), "{read:?}");
    let why = unknown_fields(&config).unchecked.expect("not checked");
    assert!(
        why.starts_with("task.contour is written in another way"),
        "{why}"
    );

    // A block again, but in another form than the word that this version writes.
    let mut config = exported(ScenarioId::E4EyeInHandContourFollow);
    config["task"]["shape_preset"] = json!({ "plate": null });
    let read = serde_json::from_value::<ScenarioConfig>(config.clone());
    assert!(read.is_ok(), "{read:?}");
    let why = unknown_fields(&config).unchecked.expect("not checked");
    assert!(
        why.starts_with("task.shape_preset is written in another way"),
        "{why}"
    );
}

/// A name with a slash in it is not the way to a field.
#[test]
fn a_name_that_looks_like_a_path_is_unknown() {
    let mut config = exported(ScenarioId::E4EyeInHandContourFollow);
    config["gate"]["max_height_approach_frac"] = Value::Null;
    known(&config, "a limit that is not set");
    config["gate/max_height_approach_frac"] = 5.into();
    only(&config, "gate/max_height_approach_frac");
}

#[test]
fn a_configuration_that_cannot_be_read_again_is_not_passed_over() {
    let mut config = exported(ScenarioId::E4EyeInHandContourFollow);
    // More than its single-precision type can hold.
    config["task"]["contour_offset_mm"] = 1e300.into();
    config["warp_drive"] = 9.into();
    assert!(serde_json::from_value::<ScenarioConfig>(config.clone()).is_ok());
    let why = unknown_fields(&config).unchecked.expect("not checked");
    assert!(why.contains("too large"), "{why}");
    config["task"]["contour_offset_mm"] = "wide".into();
    let why = unknown_fields(&config).unchecked.expect("not checked");
    assert!(why.contains("cannot be read"), "{why}");
}

/// A request can hold a list of many thousand items, and the server answers it before it checks how
/// long the list may be. Counted in trials, each of which reads all of it, this would take minutes.
#[test]
fn a_long_list_is_searched_once_for_each_kind_of_item() {
    let mut config = exported(ScenarioId::E4EyeInHandContourFollow);
    let plate = json!({ "kind": "plate", "width_mm": 9, "height_mm": 9, "corner_radius_mm": 1 });
    let hole = json!({
        "kind": "plate_with_hole", "width_mm": 9, "height_mm": 9, "hole_radius_mm": 1,
        "hole_offset_mm": [0, 0],
    });
    let mut others = vec![json!([hole, [50, 0]]); 1000];
    let spot = json!({
        "center_obj_mm": [0, 0], "radius_mm": 5, "peak_dn": 90, "specular_lobe_rad": null,
    });
    config["render"]["glare_spots"] = vec![spot; 10_000].into();
    config["task"]["custom_scene"] = json!({ "primary": plate, "distractors": others });
    known(&config, "a long list");
    // Known in the other items of the list, which have another kind.
    others[700][0] = plate.clone();
    others[700][0]["hole_radius_mm"] = 1.into();
    config["task"]["custom_scene"]["distractors"] = others.into();
    only(
        &config,
        "task.custom_scene.distractors[700][0].hole_radius_mm",
    );
}
