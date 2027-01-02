//! Every setting of a configuration changes the run, is refused or named in a note, or is in a list
//! here with the reason why it does none of that. A user who changes a setting and sees no
//! difference must be able to find out why.
//!
//! The settings come from the schema, so a new one is tried without a change here. The short test
//! has short runs and few values; a setting that shows its effect only later is in [`LATER`], and
//! the long test tries all of them. Neither exists without the feature `schema`, which a build of
//! the whole workspace has.

#![cfg(feature = "schema")]

use std::collections::{BTreeMap, BTreeSet};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Mutex, OnceLock};

use serde_json::{Value, json};
use vg_eval::golden::ScenarioRun;
use vg_eval::{ScenarioConfig, ScenarioId, editable_preset, list_scenarios, scenario_schema};
use vg_sim::{Cell, ExternalCameraOverride};

/// The kinds of run that read different settings.
const LINE: &str = "contour without images";
const CONTOUR: &str = "contour on images";
const POINT: &str = "set point";
const SEAM: &str = "seam";
const REACH: &str = "pose reach without images";
const REACH_IMAGES: &str = "pose reach on images";
const WRIST: &str = "part under the wrist camera";
const STATIC: &str = "part under a static camera";
const ALL: &[&str] = &[
    LINE,
    CONTOUR,
    POINT,
    SEAM,
    REACH,
    REACH_IMAGES,
    WRIST,
    STATIC,
];

/// Settings that change nothing in these kinds of run, without a word to the user, and why that is
/// right. A path stands for everything below it.
const SILENT: &[(&[&str], &[&str], &str)] = &[
    (
        ALL,
        &["actuator.position_margin_rad"],
        "only a joint near its limit meets it, and a start within the margin is refused",
    ),
    (
        &[LINE],
        &[
            "task.contour.bound_mpc.horizon_s",
            "task.contour.curvature_slowdown_mm",
        ],
        "only a curve needs them, and this run follows a straight line",
    ),
    (
        &[WRIST, STATIC],
        &["task.render_threads"],
        "the images do not depend on the number of threads",
    ),
    (
        &[STATIC],
        &["task.tracker.detect_hidden_lines"],
        "a run with a fixed camera always leaves the hidden lines out",
    ),
    (
        &[STATIC],
        &[
            "task.tracker.degraded_in_view_ratio",
            "task.tracker.lost_in_view_ratio",
        ],
        "only a part that leaves the image meets them, and none does in the starts below",
    ),
];

/// Settings whose effect only the long test shows.
const LATER: &[(&[&str], &[&str])] = &[
    (
        &[CONTOUR],
        &[
            "task.contour.delay_filter.max_predict_s",
            "task.contour.safety.min_hold_s",
            "task.contour.safety.stale_clear_margin_s",
            "task.false_proposal_times_s",
            "task.global_reloc_delay_s",
            "task.global_reloc_fps",
            "task.inject_false_proposals",
            "task.reject_glare_stations",
        ],
    ),
    (
        &[REACH_IMAGES],
        &[
            "task.filter",
            "task.ibvs",
            "task.pbvs.converge_pos_mm",
            "task.pbvs.converge_rot_deg",
            "task.pbvs.dls.lambda_max",
            "task.pbvs.dls.manipulability_threshold",
            "task.pbvs.safety.min_hold_s",
            "task.pbvs.safety.stale_clear_margin_s",
            "task.perception.min_contrast_dn",
            "task.perception.refine_iters",
        ],
    ),
    (
        &[SEAM],
        &[
            "task.laser.control.dls.lambda_max",
            "task.laser.control.dls.manipulability_threshold",
            "task.laser.control.lock_frames_required",
            "task.laser.control.max_speed_m_s",
            "task.laser.control.min_speed_m_s",
            "task.laser.control.nominal_groove_area_mm2",
            "task.laser.control.safety.min_hold_s",
            "task.laser.control.safety.stale_clear_margin_s",
            "task.laser.control.search_sweep_amp_m",
            "task.laser.control.search_sweep_speed_m_s",
            "task.laser.control.search_timeout_s",
            "task.laser.control.watchdog_fault_frames",
            "task.laser.control.watchdog_max_residual_px",
            "task.laser.hazards",
            "task.seam_kind",
        ],
    ),
    (
        &[WRIST, STATIC],
        &[
            "task.follow.degraded_cov_inflation",
            "task.follow.filter.reinit_after_rejects",
            "task.gates.forbid_stop",
            "task.gates.max_fov_exit_steps",
            "task.gates.max_lost_frame_frac",
            "task.gates.max_symmetry_flips",
            "task.redetect_after_lost",
            "task.tracker.degraded_in_view_ratio",
            "task.tracker.degraded_inlier_ratio",
            "task.tracker.lost_inlier_ratio",
            "task.tracker.max_samples",
        ],
    ),
    (
        &[WRIST],
        &[
            "render.bg_dn",
            "task.follow.dls.lambda_max",
            "task.follow.dls.manipulability_threshold",
            "task.follow.fov.dls.lambda_max",
            "task.follow.fov.dls.manipulability_threshold",
            "task.occluder",
        ],
    ),
    (
        &[STATIC],
        &[
            "gate.min_tracking_coverage_pct",
            "object_motion.heave_freq_hz",
            "object_motion.pivot_height_mm",
            "object_motion.ramp_s",
            "object_motion.start_s",
            "object_motion.wobble_freq_hz",
            "object_motion.wobble_pitch_phase_deg",
            "task.follow.max_coast_s",
            "task.follow.max_dropout_s",
            "task.gates.max_lock_time_s",
            "task.static_camera.mask",
            "task.tracker.detect_step_m",
            "task.tracker.min_scale_px",
            "task.tracker.refine_radius_px",
        ],
    ),
];

fn preset(id: ScenarioId) -> Value {
    let cell = ScenarioConfig::preset(id).own_cell().unwrap();
    serde_json::to_value(editable_preset(cell, id).unwrap()).unwrap()
}

/// `config` with other values at these paths.
fn with(mut config: Value, changes: &[(&str, Value)]) -> Value {
    for (at, value) in changes {
        set(&mut config, at, value.clone());
    }
    config
}

/// A run in which settings may show their effect.
struct Start {
    kind: &'static str,
    config: Value,
    duration_s: f64,
    /// Whether the short test has it too.
    short: bool,
}

/// The part jumps early in the run.
fn step_shift() -> Value {
    json!({
        "type": "step_shift",
        "at_s": 0.1,
        "delta_x_mm": 4.0,
        "delta_y_mm": 3.0,
        "delta_yaw_deg": 2.0,
    })
}

/// A conveyor starts at full speed, so that the filter refuses some views and then starts again.
fn sudden_conveyor(speed_mm_s: f64, nis_gate: f64) -> [(&'static str, Value); 3] {
    let motion = json!({
        "type": "rigid6_dof",
        "start_s": 0.3,
        "base_height_mm": 70.0,
        "conveyor_vx_mm_s": speed_mm_s,
    });
    [
        ("object_motion", motion),
        ("task.follow.filter.nis_gate", json!(nis_gate)),
        ("task.follow.filter.init_vel_sigma_m_s", json!(0.05)),
    ]
}

fn starts() -> Vec<Start> {
    use ScenarioId as S;
    let mut starts = Vec::new();
    let mut add = |kind, short, id: ScenarioId, changes: &[(&str, Value)]| {
        let config: ScenarioConfig = serde_json::from_value(with(preset(id), changes)).unwrap();
        let duration_s = config.duration_s.min(match (short, kind) {
            (true, LINE | POINT | REACH) => 0.5,
            (true, _) => 0.2,
            (false, WRIST | STATIC) => 0.9,
            (false, _) => 1.0,
        });
        starts.push(Start {
            kind,
            config: serde_json::to_value(config).unwrap(),
            duration_s,
            short,
        });
    };
    let late = ("timing.delay_s", json!(0.03));
    let textures = [
        ("render.fg_texture_amp_dn", json!(8.0)),
        ("render.bg_texture_amp_dn", json!(8.0)),
    ];
    let governed = [
        ("task.contour.bound_mpc.corridor_lat_mm", json!(20.0)),
        ("task.contour.bound_mpc.enabled", json!(true)),
        ("task.contour.use_delay_filter", json!(true)),
        ("object_motion", step_shift()),
        late.clone(),
    ];

    // The view is lost until the end.
    let long = ("timing.dropout_windows", json!([[0.2, 9.0]]));
    let long_hidden = ("render_occlusion_window", json!([0.2, 9.0]));
    // Every frame gets too old, and the next one ends the hold.
    let slow = [
        ("timing.camera_fps", json!(5.0)),
        ("timing.delay_s", json!(0.1)),
    ];

    let line = S::E0LineFollowDisturbance;
    add(LINE, true, line, &governed);
    // Outside the narrow corridor, so it goes at the lowest speed.
    let narrow = ("task.contour.bound_mpc.corridor_lat_mm", json!(0.1));
    add(
        LINE,
        true,
        line,
        &[&slow[..], &[governed[1].clone(), narrow]].concat(),
    );
    let near = ("task.contour.dls.manipulability_threshold", json!(0.5));
    let stop = [long.clone(), near, governed[2].clone()];
    add(LINE, true, S::E0LostObservationStop, &stop);

    let contour = S::E4EyeInHandContourFollow;
    add(CONTOUR, true, contour, &[&governed[..], &textures].concat());
    add(
        CONTOUR,
        false,
        contour,
        &[("stereo_rig", json!("dual_stereo"))],
    );
    add(
        CONTOUR,
        false,
        contour,
        &[("stereo_rig", json!("ceiling_stereo"))],
    );
    add(CONTOUR, false, contour, &slow);
    let filtered = [long_hidden.clone(), governed[2].clone()];
    add(CONTOUR, false, S::E4OcclusionHoldStop, &filtered);
    let proposals = [
        ("task.false_proposal_times_s", json!([0.3])),
        ("task.global_reloc_fps", json!(10.0)),
    ];
    add(CONTOUR, false, S::E3FalseProposalRejection, &proposals);
    for id in [
        S::E3MultirateOcclusionRecovery,
        S::E3DynamicSinusoidal,
        S::E6PriorGuidedAcquisitionScaled,
        S::E4PhotometricCrossPolarized,
        S::E4SpecularGlare,
        S::E4ServoLagBurstLoss,
    ] {
        add(CONTOUR, false, id, &[]);
    }
    let look = [
        (
            "task.external_prior_mode",
            json!({ "mode": "straight_line", "use_render": true }),
        ),
        ("render.fg_dn", json!(150.0)),
    ];
    add(CONTOUR, false, S::E1ExternalLineOpenLoop, &look);
    add(CONTOUR, false, S::E1ExternalLineOpenLoop, &[]);

    for id in [S::E0PbvsConverge, S::E0IbvsConverge] {
        add(POINT, true, id, std::slice::from_ref(&late));
        add(POINT, true, id, &slow);
        add(POINT, true, id, std::slice::from_ref(&long));
        // Near the goal, so that it gets there.
        let near = ("task.initial_offset_mm_deg", json!([0.3, 0.3, 0.0, 0.0]));
        add(POINT, true, id, &[near]);
    }
    for (kind, tier) in [(REACH, "analytical"), (REACH_IMAGES, "synthetic_image")] {
        let images = kind == REACH_IMAGES;
        for law in ["pbvs", "ibvs", "look_then_move", "hybrid_2_5d"] {
            let start = [
                ("task.fidelity", json!(tier)),
                ("task.law", json!(law)),
                ("task.use_estimator", json!(law != "pbvs")),
                ("task.fov_governor.enabled", json!(true)),
                ("task.fov_governor.margin_px", json!(250.0)),
                ("task.fov_governor.dls.manipulability_threshold", json!(0.5)),
                late.clone(),
            ];
            let reach = S::G1PoseReachWideStart;
            let near = json!({ "xy_mm": 0.0, "z_mm": [0.0, 0.0], "yaw_deg": 0.0, "tilt_deg": 0.0 });
            let near = [start[0].clone(), start[1].clone(), ("task.start_box", near)];
            add(kind, !images, reach, &near);
            let mut more = start.to_vec();
            if images {
                more.extend(textures.clone());
            }
            add(kind, !images || law == "pbvs", reach, &more);
            add(kind, !images, reach, &[&start[..], &slow].concat());
            add(
                kind,
                !images,
                reach,
                &[&start[..], std::slice::from_ref(&long)].concat(),
            );
        }
        if images {
            for rig in ["wrist_stereo", "ceiling_stereo"] {
                add(
                    kind,
                    false,
                    S::G1PoseReachNominal,
                    &[("stereo_rig", json!(rig))],
                );
            }
            add(
                kind,
                false,
                S::G1PoseReachNominal,
                std::slice::from_ref(&long_hidden),
            );
        }
    }

    add(
        SEAM,
        true,
        S::E5CurvedSurfaceSeam,
        std::slice::from_ref(&late),
    );
    let near = (
        "task.laser.control.dls.manipulability_threshold",
        json!(0.5),
    );
    add(
        SEAM,
        false,
        S::E5TiltedPlaneLaser,
        &[&slow[..], &[near]].concat(),
    );
    add(
        SEAM,
        false,
        S::E5TiltedPlaneLaser,
        std::slice::from_ref(&long),
    );
    let named = [
        ("task.surface_3d", Value::Null),
        ("task.seam_kind", json!("lap_joint_seam")),
    ];
    add(SEAM, false, S::E5LapJointLaser, &named);
    for spec in list_scenarios() {
        if preset(spec.id)["task"]["kind"] == "seam" {
            add(SEAM, false, spec.id, &[]);
        }
    }
    let rig = [("stereo_rig", json!("ceiling_stereo"))];
    add(SEAM, false, S::E5OverheadGuidedLaserLock, &rig);

    let occluder =
        json!({ "start_s": 0.4, "end_s": 0.7, "rect_frac": [0.0, 0.0, 0.6, 1.0], "dn": 20 });
    let dome = S::G7DomeConveyorWobble;
    // Small images, for the short test.
    add(WRIST, true, dome, &[("task.eih_scale", json!(0.5))]);
    // At the border of the image, with a governor that acts early.
    let border = [
        ("task.start_offset_mm_deg", json!([70.0, 40.0, 0.0, 0.0])),
        ("task.detect_half_extent_mm", json!(90.0)),
        ("task.follow.fov.margin_px", json!(200.0)),
        ("task.tracker.degraded_in_view_ratio", json!(0.98)),
    ];
    add(WRIST, false, dome, &border);
    let doubtful = [
        ("task.occluder", occluder),
        ("task.tracker.degraded_inlier_ratio", json!(0.97)),
    ];
    add(WRIST, false, dome, &doubtful);
    let strict = [
        ("task.follow.filter.nis_gate", json!(0.05)),
        ("task.follow.fov.margin_px", json!(400.0)),
        ("task.follow.fov.dls.manipulability_threshold", json!(0.5)),
    ];
    add(WRIST, false, dome, &strict);
    let stop = [
        ("task.follow.max_coast_s", json!(0.1)),
        ("task.follow.max_dropout_s", json!(0.25)),
    ];
    add(
        WRIST,
        false,
        dome,
        &[&stop[..], std::slice::from_ref(&long_hidden)].concat(),
    );
    let near = [
        ("task.start_offset_mm_deg", json!([30.0, 20.0, -170.0, 0.0])),
        ("task.follow.fov.margin_px", json!(300.0)),
        ("task.follow.fov.dls.manipulability_threshold", json!(0.5)),
    ];
    add(WRIST, false, dome, &near);
    add(WRIST, false, dome, &sudden_conveyor(100.0, 3.0));
    let taught = [("task.scene.appearance", json!({}))];
    add(WRIST, false, S::G7ClutterProposals, &taught);
    add(WRIST, false, S::G7ClutterClassical, &[]);
    add(WRIST, false, S::G7HousingTurntablePhotometric, &[]);

    // The short test has small images ([`cell_of`]).
    add(STATIC, true, S::G8StaticGuide, &[]);
    add(STATIC, false, S::G8StaticGuide, &[]);
    add(
        STATIC,
        false,
        S::G8StaticGuide,
        &[&doubtful[1..], &strict].concat(),
    );
    // A part that may move is not hidden for more than a second.
    let seen_often = [
        ("task.follow.max_coast_s", json!(1.0)),
        ("task.follow.max_dropout_s", json!(5.0)),
    ];
    let sudden = [&sudden_conveyor(60.0, 10.0)[..], &seen_often].concat();
    add(STATIC, false, S::G8StaticGuide, &sudden);
    // The arm between the camera and the part.
    let hidden = [(
        "task.static_camera.start_q",
        json!([0.0, -1.4, 1.38, -1.55, -1.57, 1.54]),
    )];
    add(STATIC, false, S::G8StaticMeasure, &hidden);
    let motion = preset(dome)["object_motion"].clone();
    let motion = [
        ("object_motion", motion),
        ("object_motion.base_height_mm", json!(70.0)),
    ];
    add(STATIC, false, S::G8StaticGuideOccluded, &motion);
    add(
        STATIC,
        false,
        S::G8StaticGuide,
        &[&stop[..], &[long_hidden]].concat(),
    );
    starts
}

/// Sets `config` at the dot path `at`.
fn set(config: &mut Value, at: &str, value: Value) {
    // The two must be equal.
    let twin = match at {
        "task.contour_offset_mm" => Some("task.contour.desired_lateral_offset_mm"),
        "task.contour.desired_lateral_offset_mm" => Some("task.contour_offset_mm"),
        _ => None,
    };
    for at in std::iter::once(at).chain(twin) {
        let mut block = &mut *config;
        for key in at.split('.') {
            block = match key.parse::<usize>() {
                Ok(i) if block.is_array() => &mut block[i],
                _ => &mut block[key],
            };
        }
        *block = value.clone();
    }
}

/// The schema of `node` for `value`: behind its references, without the variants of another kind.
fn shapes<'a>(root: &'a Value, node: &'a Value, value: &Value) -> Vec<&'a Value> {
    let fields = node["properties"].as_object().into_iter().flatten();
    let mut tags = fields.filter_map(|(key, field)| Some((key, field.get("const")?)));
    if tags.any(|(key, tag)| value.get(key) != Some(tag)) {
        return Vec::new();
    }
    let definition = node["$ref"]
        .as_str()
        .and_then(|at| root.pointer(at.strip_prefix('#')?));
    let variants = ["anyOf", "oneOf", "allOf"].map(|choice| node[choice].as_array());
    let behind = definition
        .into_iter()
        .chain(variants.into_iter().flatten().flatten());
    let mut all = vec![node];
    all.extend(behind.flat_map(|s| shapes(root, s, value)));
    all
}

/// Collects the settings of `value` with the values to try, as dot paths.
fn settings(
    root: &Value,
    node: &Value,
    value: &Value,
    at: &str,
    elsewhere: &[Value],
    out: &mut BTreeMap<String, Vec<Value>>,
) {
    let shapes = shapes(root, node, value);
    let mut fields = BTreeMap::new();
    for shape in &shapes {
        fields.extend(shape["properties"].as_object().into_iter().flatten());
    }
    let tagged = fields.values().any(|field| field.get("const").is_some());
    if value.is_object() && !fields.is_empty() {
        for (key, field) in fields {
            if field.get("const").is_some() {
                continue;
            }
            let at = if at.is_empty() {
                key.clone()
            } else {
                format!("{at}.{key}")
            };
            settings(root, field, &value[key], &at, elsewhere, out);
        }
        if !tagged {
            return;
        }
    }
    // The scenario itself, and the title that a user gives it. What a run reads of its cell has a
    // test of its own.
    if ["", "id", "cell", "custom_title", "task"].contains(&at) {
        return;
    }
    let pointer = format!("/{}", at.replace('.', "/"));
    let mut others: Vec<Value> = Vec::new();
    for other in elsewhere
        .iter()
        .filter_map(|config| config.pointer(&pointer))
    {
        if other != value && !other.is_null() && !others.contains(other) {
            others.push(other.clone());
        }
    }
    others.truncate(4);
    let words = shapes.iter().filter_map(|s| s.get("const"));
    let words = words.chain(shapes.iter().flat_map(|s| s["enum"].as_array()).flatten());
    let mut values = own_values(at);
    // A limit that a run does not reach shows with a value far below, or far above.
    if at.contains("gate") && !value.is_boolean() {
        let mut limits = [1e-6, 1.0, 100.0].map(Value::from);
        if at.contains("min_") {
            limits.reverse();
        }
        values.extend(limits);
    }
    values.extend(words.filter(|w| *w != value).cloned());
    values.extend(changed(value));
    if value.is_null() {
        let is = |kind: &str| {
            shapes.iter().any(|s| {
                s["type"] == kind
                    || s["type"]
                        .as_array()
                        .is_some_and(|k| k.contains(&kind.into()))
            })
        };
        if is("boolean") {
            values.push(true.into());
        }
        if is("number") || is("integer") {
            values.extend([0.31, 3.0, 1e-6].map(Value::from));
            values.push(1.into());
        }
    }
    values.extend(others);
    values.retain(|v| v != value);
    out.insert(at.to_owned(), values);
}

/// Values near `old`, and one far from it.
fn changed(old: &Value) -> Vec<Value> {
    match old {
        Value::Bool(b) => vec![json!(!b)],
        Value::Number(n) if n.is_u64() => {
            let n = n.as_u64().unwrap();
            vec![json!(n * 2 + 3), json!(n / 4), json!(n + 1), json!(n * 50)]
        }
        Value::Number(n) => match n.as_f64().unwrap() {
            0.0 => vec![json!(3.0), json!(0.013), json!(1.0)],
            x => vec![
                json!(x * 1e-3),
                json!(x * 1.23),
                json!(x * 0.71),
                json!(x * 50.0),
                json!(-x),
            ],
        },
        Value::Array(items) if !items.is_empty() && items.iter().all(Value::is_number) => {
            let each = |scale: f64, shift: f64| {
                let item = |x: &Value| x.as_f64().unwrap() * scale + shift;
                Value::from(items.iter().map(item).collect::<Vec<_>>())
            };
            vec![each(1.2, 0.02), each(1.0, 2.0), each(0.8, -0.01)]
        }
        _ => Vec::new(),
    }
}

/// Values of settings that no preset states and whose type does not say one.
fn own_values(at: &str) -> Vec<Value> {
    match at {
        "timing.dropout_windows" => vec![json!([[0.05, 0.2]])],
        "render_occlusion_window" => vec![json!([0.05, 0.2])],
        "task.false_proposal_times_s" => vec![json!([0.1])],
        "task.custom_scene" => vec![json!({
            "primary": { "kind": "straight_edge", "half_length_mm": 60, "half_width_mm": 12 },
            "distractors": [],
        })],
        "calibration_mismatch.ext_d_mm" | "calibration_mismatch.ext_drot_deg" => {
            vec![json!([1.5, -2.0, 1.0])]
        }
        "task.external_prior_mode.path" => vec![json!("assets/priors/e2_textured_prior.json")],
        "actuator.joint_bias_rad" => vec![json!(vec![0.002; 6])],
        "actuator.velocity_scale" => vec![json!(0.02)],
        "object_motion" => vec![step_shift()],
        "task.contour.curvature_slowdown_mm" => vec![json!(500.0)],
        "task.contour.delay_filter.max_predict_s" => vec![json!(2.0)],
        // Below the speed of every part.
        "task.contour.delay_filter.max_part_speed_m_s"
        | "task.contour.delay_filter.max_part_turn_rate_rad_s" => vec![json!(1e-6)],
        "task.follow.filter.reinit_after_rejects" => vec![json!(9)],
        // As many as `max_samples`, and no image has so many.
        "task.tracker.min_samples" => vec![json!(400)],
        "task.scene.appearance.check.min_pixels" => vec![json!(1_000_000)],
        _ if at.ends_with("safety.min_hold_s") => vec![json!(0.3)],
        _ if at.ends_with("safety.stale_clear_margin_s") => vec![json!(0.24)],
        "task.follow.fov.horizon_s" => vec![json!(2.0)],
        "task.tracker.lost_inlier_ratio" => vec![json!(0.95)],
        "task.tracker.lost_in_view_ratio" => vec![json!(0.99)],
        "task.tracker.sample_spacing_px" => vec![json!(40.0)],
        "task.static_camera.mask.min_visible_fraction" => vec![json!(1.0)],
        "task.laser.control.min_speed_m_s" => vec![json!(0.05)],
        "task.laser.control.max_speed_m_s" => vec![json!(0.02)],
        "task.occluder" => vec![
            json!({ "start_s": 0.2, "end_s": 0.7, "rect_frac": [0.0, 0.0, 0.8, 1.0], "dn": 20 }),
        ],
        "task.perception.min_area_px" => vec![json!(500_000)],
        "task.perception.min_support" => vec![json!(100_000), json!(1.0)],
        "task.scene.distractors" => vec![json!([])],
        "task.scene.appearance" => vec![json!({})],
        "render.occlusion_rect_px" => vec![json!([200, 100, 700, 600])],
        "calibration_mismatch.eih_dtilt_deg" => vec![json!([0.4, -0.3])],
        "task.station" => vec![json!({ "x_m": 0.01, "y_m": -0.01, "yaw_rad": 0.1 })],
        "task.static_camera.start_q" => vec![json!([0.1, -1.5, 1.5, -1.6, -1.5, 0.1])],
        "task.tool_error_mm_deg" => vec![json!(vec![1.0; 6])],
        _ => Vec::new(),
    }
}

/// What a change of a setting does.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
enum Effect {
    /// Every value has another type.
    Unread,
    /// Every value is refused, which the user reads.
    Refused,
    /// The same run, without a word.
    None,
    /// The same run, and a note says that the setting has no effect.
    Named,
    /// Another run.
    Changes,
    /// Another run, although a note says that the setting has no effect.
    FalseNote,
}

/// Whether one of `notes` says that the setting `at` has no effect.
fn is_named(notes: &[String], at: &str) -> bool {
    let sentences = notes.iter().filter_map(|note| {
        note.split_once(" has no effect")
            .or(note.split_once(" have no effect"))
    });
    let names = sentences.flat_map(|(names, _)| names.split(", ").flat_map(|n| n.split(" and ")));
    names.into_iter().any(|name| {
        // `external_prior_mode straight_line` is a setting with its value.
        let name = name.split(' ').next().unwrap();
        let below = |at: &str| {
            at.strip_prefix(name)
                .is_some_and(|p| p.is_empty() || p.starts_with('.'))
        };
        below(at) || at.strip_prefix("task.").is_some_and(below)
    })
}

type Notes = fn(&ScenarioConfig) -> Vec<String>;

/// The cell of `config`. A run with the fixed camera that is shorter than half a second gets the
/// same camera with a quarter of the pixels in each direction.
fn cell_of(config: &ScenarioConfig) -> Result<&'static Cell, String> {
    static SMALL: OnceLock<Cell> = OnceLock::new();
    let cell = config.own_cell().map_err(|e| e.to_string())?;
    let follow = config.object_follow();
    if config.duration_s > 0.5 || follow.is_none_or(|f| f.static_camera.is_none()) {
        return Ok(cell);
    }
    Ok(SMALL.get_or_init(|| {
        let set = cell.assumed_calibration().unwrap();
        let mut camera = set.external_camera().unwrap().clone();
        camera.resolution = camera.resolution.map(|n| n / 4);
        let k = &mut camera.params.intrinsics;
        for value in [&mut k.fx, &mut k.fy, &mut k.cx, &mut k.cy] {
            *value *= 0.25;
        }
        let small = ExternalCameraOverride {
            params: camera.params,
            resolution: camera.resolution,
            table_se3_camera: set.world_se3_table().unwrap().inverse() * camera.parent_se3_camera,
        };
        cell.with_external_camera(&small).unwrap()
    }))
}

/// The hash of the run of `config`, or why there is none.
fn hash(config: &ScenarioConfig) -> Result<String, String> {
    let cell = cell_of(config)?;
    let run = ScenarioRun::run(cell, config).map_err(|e| format!("{e:#}"))?;
    Ok(format!("{:?}", run.golden_hashes().unwrap()))
}

/// The effect of the first `most` values of the setting `at` that the run accepts. A value that a
/// note calls without effect is run, too.
fn effect(
    (config, before): (&Value, &str),
    at: &str,
    values: &[Value],
    most: usize,
    notes: Notes,
) -> Effect {
    let mut strongest = Effect::Unread;
    let mut same = 0;
    for value in values {
        let changed = with(config.clone(), &[(at, value.clone())]);
        // A value of another type, or outside its range.
        let Ok(changed) = serde_json::from_value::<ScenarioConfig>(changed) else {
            continue;
        };
        let is_named = is_named(&notes(&changed), at);
        let after = changed.validate().ok().and_then(|()| hash(&changed).ok());
        let effect = match after {
            None => Effect::Refused,
            Some(after) if after != before && is_named => return Effect::FalseNote,
            Some(after) if after != before => return Effect::Changes,
            Some(_) if is_named => Effect::Named,
            Some(_) => Effect::None,
        };
        strongest = strongest.max(effect);
        same += usize::from([Effect::None, Effect::Named].contains(&effect));
        if same == most {
            break;
        }
    }
    strongest
}

/// The settings that a note calls without effect in this run, although they change it. All are
/// changed at once, and one by one only if that gives another run.
fn false_notes(
    (config, before): (&Value, &str),
    settings: &[(&str, &[Value])],
    notes: Notes,
) -> Vec<String> {
    let mut all = config.clone();
    let mut named: Vec<(&str, Value)> = Vec::new();
    for (at, values) in settings {
        let next = values.iter().find_map(|value| {
            let next = with(all.clone(), &[(at, value.clone())]);
            let changed = serde_json::from_value::<ScenarioConfig>(next.clone()).ok()?;
            changed.validate().ok()?;
            let notes = notes(&changed);
            let ats = named.iter().map(|(at, _)| *at).chain([*at]);
            (next != all && ats.into_iter().all(|at| is_named(&notes, at))).then_some((next, value))
        });
        if let Some((next, value)) = next {
            all = next;
            named.push((at, value.clone()));
        }
    }
    let differs = |changed: Value| {
        let changed = serde_json::from_value(changed).unwrap();
        hash(&changed).ok().as_deref() != Some(before)
    };
    if named.is_empty() || !differs(all) {
        return Vec::new();
    }
    let alone =
        |change: &&(&str, Value)| differs(with(config.clone(), std::slice::from_ref(change)));
    let found: Vec<_> = named
        .iter()
        .filter(alone)
        .map(|(at, _)| (*at).to_owned())
        .collect();
    assert!(!found.is_empty(), "together they change the run: {named:?}");
    found
}

/// The settings of each kind of run with their strongest effect in any of its runs.
fn effects(short: bool) -> BTreeMap<(&'static str, String), Effect> {
    let root = scenario_schema();
    let elsewhere: Vec<Value> = list_scenarios().iter().map(|d| preset(d.id)).collect();
    let mut starts = starts();
    starts.retain(|start| !short || start.short);
    let mut jobs = Vec::new();
    let mut unknown = BTreeSet::new();
    let mut names = BTreeSet::new();
    for (i, start) in starts.iter_mut().enumerate() {
        start.config["duration_s"] = start.duration_s.into();
        let mut found = BTreeMap::new();
        settings(&root, &root, &start.config, "", &elsewhere, &mut found);
        for (at, values) in found {
            names.insert((start.kind, at.clone()));
            if values.is_empty() {
                unknown.insert(at);
            } else if !short || !later(start.kind, &at) {
                jobs.push((start.kind, at, i, values));
            }
        }
    }
    assert!(
        unknown.is_empty(),
        "add values of these to `own_values`: {unknown:?}"
    );
    let silent_entries = SILENT.iter().map(|(kinds, paths, _)| (kinds, paths));
    for (kinds, paths) in LATER.iter().map(|(k, p)| (k, p)).chain(silent_entries) {
        for (kind, path) in kinds.iter().flat_map(|k| paths.iter().map(move |p| (k, p))) {
            let named = |(of, at): &(&str, String)| listed(&[kind], &[path], of, at);
            assert!(names.iter().any(named), "{kind} has no setting {path}");
        }
    }
    let bases: Vec<String> = starts
        .iter()
        .enumerate()
        .map(|(i, start)| {
            let cfg = serde_json::from_value(start.config.clone()).unwrap();
            hash(&cfg).unwrap_or_else(|why| panic!("{}, start {i}: {why}", start.kind))
        })
        .collect();
    // A note must be true in every run.
    let in_start = |i: usize| jobs.iter().filter(move |job| job.2 == i);
    let changes: Vec<Vec<(&str, &[Value])>> = (0..starts.len())
        .map(|i| {
            in_start(i)
                .map(|(_, at, _, values)| (at.as_str(), values.as_slice()))
                .collect()
        })
        .collect();
    let next = AtomicUsize::new(0);
    let wrong = Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for _ in 0..4 {
            scope.spawn(|| {
                loop {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    let Some(start) = starts.get(i) else { break };
                    let run = (&start.config, bases[i].as_str());
                    let found = false_notes(run, &changes[i], ScenarioConfig::notes);
                    wrong
                        .lock()
                        .unwrap()
                        .extend(found.into_iter().map(|at| (start.kind, at)));
                }
            });
        }
    });
    // Every run of one setting after the other: the first in which it has an effect is enough.
    jobs.sort_by(|a, b| (a.0, &a.1, a.2).cmp(&(b.0, &b.1, b.2)));
    let groups: Vec<_> = jobs.chunk_by(|a, b| (a.0, &a.1) == (b.0, &b.1)).collect();
    let next = AtomicUsize::new(0);
    let out = Mutex::new(BTreeMap::new());
    std::thread::scope(|scope| {
        for _ in 0..4 {
            scope.spawn(|| {
                while let Some(group) = groups.get(next.fetch_add(1, Ordering::Relaxed)) {
                    let mut strongest = Effect::Unread;
                    for (_, at, i, values) in *group {
                        let start = &starts[*i];
                        let most = 2 - usize::from(short || silent(start.kind, at));
                        let run = (&start.config, bases[*i].as_str());
                        let found = effect(run, at, values, most, ScenarioConfig::notes);
                        strongest = strongest.max(found);
                        if strongest >= Effect::Named {
                            break;
                        }
                    }
                    let (kind, at, ..) = &group[0];
                    out.lock().unwrap().insert((*kind, at.clone()), strongest);
                }
            });
        }
    });
    let mut out = out.into_inner().unwrap();
    let wrong = wrong.into_inner().unwrap();
    out.extend(wrong.into_iter().map(|key| (key, Effect::FalseNote)));
    out
}

/// Whether the setting `at` of this kind of run is in an entry for `kinds` and `paths`.
fn listed(kinds: &[&str], paths: &[&str], kind: &str, at: &str) -> bool {
    let below =
        |path: &&str| at == *path || at.strip_prefix(path).is_some_and(|p| p.starts_with('.'));
    kinds.contains(&kind) && paths.iter().any(below)
}

fn later(kind: &str, at: &str) -> bool {
    LATER
        .iter()
        .any(|(kinds, paths)| listed(kinds, paths, kind, at))
}

fn silent(kind: &str, at: &str) -> bool {
    SILENT
        .iter()
        .any(|(kinds, paths, _)| listed(kinds, paths, kind, at))
}

/// The settings that contradict [`SILENT`].
fn faults(found: &BTreeMap<(&'static str, String), Effect>) -> Vec<String> {
    let fault = |((kind, at), effect): (&(&str, String), &Effect)| match (effect, silent(kind, at))
    {
        (Effect::None, false) => Some(format!("{kind}: {at} changes nothing, and nobody says so")),
        (Effect::Changes, true) => {
            Some(format!("{kind}: {at} changes the run, so it is not silent"))
        }
        (Effect::FalseNote, _) => Some(format!(
            "{kind}: a note says that {at} has no effect, but it changes the run"
        )),
        (Effect::Unread, _) => Some(format!("{kind}: no value for {at} has its type")),
        _ => None,
    };
    found.iter().filter_map(fault).collect()
}

#[track_caller]
fn check(short: bool) {
    let found = effects(short);
    let faults = faults(&found);
    let (n, of) = (faults.len(), found.len());
    assert!(faults.is_empty(), "{n} of {of}:\n{}", faults.join("\n"));
}

#[test]
fn a_silent_setting_is_found_and_so_is_a_wrong_reason() {
    let config = with(
        preset(ScenarioId::E0PbvsConverge),
        &[("duration_s", json!(0.2))],
    );
    let before = hash(&serde_json::from_value(config.clone()).unwrap()).unwrap();
    let run = (&config, before.as_str());
    let effect_with = |notes, at: &str, value| effect(run, at, &[value], 1, notes);
    let effect = |at: &str, value| effect_with(ScenarioConfig::notes, at, value);
    let [never, seed, look, step] = [
        // The value that it has.
        effect("task.ibvs.gain", json!(2.2)),
        effect("seed", json!(7)),
        effect("render.fg_dn", json!(9.0)),
        effect("dt_s", json!(-1.0)),
    ];
    assert_eq!(
        [never, seed, look, step],
        [
            Effect::None,
            Effect::Changes,
            Effect::Named,
            Effect::Refused
        ]
    );
    let false_note: Notes =
        |_| vec!["seed and task.pbvs.gain_pos have no effect: a mistake.".to_owned()];
    let (seed, gain) = ([json!(7)], [json!(1.1)]);
    assert_eq!(effect_with(false_note, "seed", json!(7)), Effect::FalseNote);
    // One of them has no effect in this run.
    let settings: [(&str, &[Value]); 3] = [
        ("seed", &seed),
        ("task.pbvs.gain_pos", &gain),
        ("task.ibvs.gain", &gain),
    ];
    let mistakes: Notes = |_| {
        let names = "seed, task.pbvs.gain_pos and task.ibvs.gain";
        vec![format!("{names} have no effect: a mistake.")]
    };
    assert_eq!(
        false_notes(run, &settings, mistakes),
        ["seed", "task.pbvs.gain_pos"]
    );
    assert!(false_notes(run, &settings, ScenarioConfig::notes).is_empty());
    let found = |at: &str, effect| faults(&BTreeMap::from([((WRIST, at.to_owned()), effect)]));
    assert_eq!(found("task.new_setting", Effect::None).len(), 1);
    assert_eq!(found("task.new_setting", Effect::FalseNote).len(), 1);
    assert_eq!(found("task.render_threads", Effect::None).len(), 0);
    assert_eq!(found("task.render_threads", Effect::Changes).len(), 1);
}

#[test]
fn a_setting_changes_a_short_run_or_somebody_says_why_not() {
    check(true);
}

#[test]
#[ignore = "runs a scenario for each setting and task; use --release and --ignored"]
fn a_setting_changes_the_run_or_somebody_says_why_not() {
    check(false);
}
