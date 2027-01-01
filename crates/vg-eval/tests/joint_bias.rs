use vg_core::DeterministicRng;
use vg_eval::{
    CapturedEihFrame, RunOptions, ScenarioConfig, ScenarioId, run_scenario, run_scenario_with,
    scene_shape_for_config,
};
use vg_sim::{
    Cell, PhotometricLightRig, RayCache, arm_capsules_for, render_planar_image_with_occluders,
};

#[test]
fn hidden_joint_bias_produces_uncompensated_offset() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    cfg.duration_s = 1.5;
    cfg.actuator.joint_bias_rad = vec![0.015, 0.0, 0.0, 0.0, 0.0, 0.0];
    let biased = run_scenario(&cfg).unwrap();

    let mut clean_cfg = cfg.clone();
    clean_cfg.actuator.joint_bias_rad = Vec::new();
    let clean = run_scenario(&clean_cfg).unwrap();

    assert!(
        biased.summary.cross_track_rms_mm.unwrap()
            > clean.summary.cross_track_rms_mm.unwrap() + 2.0
    );
}

/// The arm that shadows the part in the wrist image stands where the joints truly are, not
/// where the encoders say.
#[test]
fn the_rendered_arm_uses_the_true_joint_angles() {
    let bias = 0.08;
    let mut cfg = ScenarioConfig::preset(ScenarioId::E4PhotometricMetallicGlare);
    cfg.duration_s = 0.2;
    // Light from above, so that the arm throws its shadow into the view.
    cfg.render.photometric.light_rig = PhotometricLightRig::OverheadPanel;
    cfg.render.photometric.total_optical_power_w = 6.0;
    cfg.actuator.joint_bias_rad = vec![0.0, bias, -bias, 0.0, 0.0, 0.0];
    let mut frames: Vec<CapturedEihFrame> = Vec::new();
    let log = run_scenario_with(
        Cell::built_in(),
        &cfg,
        RunOptions::with_frame_sink(&mut frames),
    )
    .unwrap();
    let step = &log.steps[frames[0].step_index];

    let cell = vg_eval::scenario_workcell(Cell::built_in(), &cfg).unwrap();
    let cam = cell.true_calibration().inner().wrist_camera().unwrap();
    let cache = RayCache::build(&cam.params, cam.resolution).unwrap();
    let mean_diff = |q: &[f64]| {
        let image = render_planar_image_with_occluders(
            &cache,
            cell.render_context(),
            &step.true_world_se3_cam,
            &step.true_world_se3_object,
            &scene_shape_for_config(cfg.planar().unwrap()),
            &cfg.render,
            [0.0; 3],
            0.0,
            &arm_capsules_for(&cell, &cfg.render, q),
            &mut DeterministicRng::new(1),
        );
        let seen = frames[0].image.data();
        seen.iter()
            .zip(image.data())
            .map(|(a, b)| f64::from(a.abs_diff(*b)))
            .sum::<f64>()
            / seen.len() as f64
    };
    let true_q: Vec<f64> = step
        .q
        .iter()
        .zip(&cfg.actuator.joint_bias_rad)
        .map(|(q, b)| q + b)
        .collect();
    let (with_true, with_encoder) = (mean_diff(&true_q), mean_diff(&step.q));
    assert!(
        with_true < 0.8 * with_encoder,
        "mean difference to the captured image: {with_true:.3} DN with the arm at the true \
         angles, {with_encoder:.3} DN at the encoder angles"
    );
}
