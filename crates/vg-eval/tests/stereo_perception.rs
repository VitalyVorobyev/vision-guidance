//! Tier B integration tests exercising `vg-perception::stereo` over `vg-sim` workcell
//! synthesis (`render_planar_image`, `Workcell`, `CalibrationMismatch`).

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use vg_core::frames::m_to_mm;
use vg_core::{DeterministicRng, ObservationStatus, StereoEyeMode};
use vg_perception::{
    PartModel, StereoEdgeConfig, StereoEdgeTracker, StereoPartPoseConfig, measure_stereo_part_pose,
};
use vg_sim::workcell::DEFAULT_INITIAL_Q;
use vg_sim::{
    CalibrationMismatch, GlareSpot, PlanarShape, RayCache, RenderConfig, SceneShapeSpec, Workcell,
    render_planar_image,
};
use vision_metrology::Point2f;
use vision_metrology::curve::Curve;

fn planar_kidney_model() -> PartModel {
    let shape = PlanarShape::default_kidney();
    let outline_mm = shape.outline_mm(1.5).outer;
    let step = (outline_mm.len() / 4).max(1);
    let feature_points_m = outline_mm
        .iter()
        .step_by(step)
        .take(4)
        .map(|p| [p[0] * 1e-3, p[1] * 1e-3, 0.0])
        .collect();
    PartModel {
        outline_mm,
        feature_points_m,
    }
}

#[test]
fn stereo_part_pose_recovers_elevated_and_tilted_part_without_table_assumption() {
    let cell = Workcell::new(&CalibrationMismatch::default()).unwrap();
    let poses = cell.resolve_true_poses(&DEFAULT_INITIAL_Q);
    let model = planar_kidney_model();
    let shape = SceneShapeSpec::single(PlanarShape::default_kidney());

    // Elevate +22 mm above table and tilt 8 deg roll, -6 deg pitch, +18 deg yaw.
    let true_table_se3_part = Isometry3::from_parts(
        Translation3::new(0.012, -0.008, 0.022),
        UnitQuaternion::from_euler_angles(
            8.0_f64.to_radians(),
            -6.0_f64.to_radians(),
            18.0_f64.to_radians(),
        ),
    );
    let true_world_se3_part = poses.world_se3_table * true_table_se3_part;
    let render_cfg = RenderConfig {
        noise_std_dn: 1.5,
        ..RenderConfig::default()
    };

    let truth = cell.true_calibration().inner();
    let assumed = cell.assumed_calibration().inner();
    let ext_rig_true = truth.stereo_ext.as_ref().unwrap();
    let ext_rig_assumed = assumed.stereo_ext.as_ref().unwrap();
    let cache_ext_l =
        RayCache::build(&ext_rig_true.left.params, ext_rig_true.left.resolution).unwrap();
    let cache_ext_r =
        RayCache::build(&ext_rig_true.right.params, ext_rig_true.right.resolution).unwrap();
    let mut rng = DeterministicRng::new(404);
    let img_ext_l = render_planar_image(
        &cache_ext_l,
        cell.render_context(),
        &poses.world_se3_cam_ext_stereo.unwrap().0,
        &true_world_se3_part,
        &shape,
        &render_cfg,
        &mut rng,
    );
    let img_ext_r = render_planar_image(
        &cache_ext_r,
        cell.render_context(),
        &poses.world_se3_cam_ext_stereo.unwrap().1,
        &true_world_se3_part,
        &shape,
        &render_cfg,
        &mut rng,
    );

    let meas_ext = measure_stereo_part_pose(
        &img_ext_l,
        &img_ext_r,
        &model,
        ext_rig_assumed,
        &ext_rig_assumed.left.parent_se3_camera,
        &StereoPartPoseConfig::default(),
    )
    .expect("ceiling stereo 6-DOF pose");

    let pos_err_mm = m_to_mm(
        (meas_ext.world_se3_part.translation.vector - true_world_se3_part.translation.vector)
            .norm(),
    );
    let true_n_cam = (poses.world_se3_cam_ext_stereo.unwrap().0.inverse().rotation
        * (true_world_se3_part.rotation * Vector3::z()))
    .normalize();
    let meas_n_cam = Vector3::from_row_slice(&meas_ext.surface_normal_cam).normalize();
    let normal_err_deg = true_n_cam
        .dot(&meas_n_cam)
        .clamp(-1.0, 1.0)
        .acos()
        .to_degrees();
    let rot_err_deg = meas_ext
        .world_se3_part
        .rotation
        .angle_to(&true_world_se3_part.rotation)
        .to_degrees();
    assert!(
        pos_err_mm < 1.0,
        "ceiling stereo 3D position error {pos_err_mm:.3} mm >= 1.0 mm"
    );
    assert!(
        normal_err_deg < 1.2,
        "ceiling stereo normal error {normal_err_deg:.3} deg >= 1.2 deg"
    );
    assert!(
        rot_err_deg < 1.5,
        "ceiling stereo total 3D rotation error {rot_err_deg:.3} deg >= 1.5 deg"
    );
    for (i, &fp) in model.feature_points_m.iter().enumerate() {
        let p_true_cam = poses.world_se3_cam_ext_stereo.unwrap().0.inverse()
            * (true_world_se3_part * Point3::from_slice(&fp));
        let depth_err_mm = m_to_mm((meas_ext.feature_depths_m[i] - p_true_cam.z).abs());
        assert!(
            depth_err_mm < 1.0,
            "feature {i} depth error {depth_err_mm:.3} mm >= 1.0 mm"
        );
    }

    // Also verify WristStereo recovers the same elevated/tilted pose cleanly.
    let eih_rig_true = truth.stereo_eih.as_ref().unwrap();
    let eih_rig_assumed = assumed.stereo_eih.as_ref().unwrap();
    let (assumed_eih_l, _) = cell
        .assumed_world_se3_cam_eih_stereo(&DEFAULT_INITIAL_Q)
        .unwrap();
    let cache_eih_l =
        RayCache::build(&eih_rig_true.left.params, eih_rig_true.left.resolution).unwrap();
    let cache_eih_r =
        RayCache::build(&eih_rig_true.right.params, eih_rig_true.right.resolution).unwrap();
    let img_eih_l = render_planar_image(
        &cache_eih_l,
        cell.render_context(),
        &poses.world_se3_cam_eih_stereo.unwrap().0,
        &true_world_se3_part,
        &shape,
        &render_cfg,
        &mut rng,
    );
    let img_eih_r = render_planar_image(
        &cache_eih_r,
        cell.render_context(),
        &poses.world_se3_cam_eih_stereo.unwrap().1,
        &true_world_se3_part,
        &shape,
        &render_cfg,
        &mut rng,
    );
    let meas_eih = measure_stereo_part_pose(
        &img_eih_l,
        &img_eih_r,
        &model,
        eih_rig_assumed,
        &assumed_eih_l,
        &StereoPartPoseConfig::default(),
    )
    .expect("wrist stereo 6-DOF pose");
    let pos_err_eih_mm = m_to_mm(
        (meas_eih.world_se3_part.translation.vector - true_world_se3_part.translation.vector)
            .norm(),
    );
    assert!(
        pos_err_eih_mm < 1.0,
        "wrist stereo 3D position error {pos_err_eih_mm:.3} mm >= 1.0 mm"
    );
}

#[test]
fn stereo_edge_tracker_falls_back_to_clean_eye_under_directional_glare() {
    let cell = Workcell::new(&CalibrationMismatch::default()).unwrap();
    let poses = cell.resolve_true_poses(&DEFAULT_INITIAL_Q);
    let truth = cell.true_calibration().inner();
    let assumed = cell.assumed_calibration().inner();
    let eih_true = truth.stereo_eih.as_ref().unwrap();
    let eih_assumed = assumed.stereo_eih.as_ref().unwrap();
    let (assumed_eih_l, _) = cell
        .assumed_world_se3_cam_eih_stereo(&DEFAULT_INITIAL_Q)
        .unwrap();

    // On `Plate(90, 70)`, `s = 0` starts at the `+X` boundary (`x_obj = +45 mm, y_obj = 0`).
    // Shift the plate so `[+45, 0]` sits directly under the Left eye in the table plane,
    // with directional glare coaxial to Left while Right is 80 mm (12.9 deg) off-lobe.
    let plate = PlanarShape::Plate {
        width_mm: 90.0,
        height_mm: 70.0,
        corner_radius_mm: 2.0,
    };
    let shape = SceneShapeSpec::single(plate.clone());
    let prior_curve = Curve::closed(
        plate
            .outline_mm(1.5)
            .outer
            .into_iter()
            .map(|p| Point2f::new(p[0] as f32, p[1] as f32))
            .collect(),
    )
    .unwrap();
    let cam_l_in_table = poses.world_se3_table.inverse()
        * Point3::from(poses.world_se3_cam_eih_stereo.unwrap().0.translation.vector);
    let world_se3_obj = poses.world_se3_table
        * Isometry3::translation(cam_l_in_table.x - 0.045, cam_l_in_table.y, 0.0);

    let cache_l = RayCache::build(&eih_true.left.params, eih_true.left.resolution).unwrap();
    let cache_r = RayCache::build(&eih_true.right.params, eih_true.right.resolution).unwrap();
    let render_cfg = RenderConfig {
        noise_std_dn: 1.5,
        glare_spots: vec![GlareSpot {
            center_obj_mm: [45.0, 0.0],
            radius_mm: 32.0,
            peak_dn: 260.0,
            specular_lobe_rad: Some(0.075),
        }],
        ..RenderConfig::default()
    };
    let mut rng = DeterministicRng::new(71);
    let img_l = render_planar_image(
        &cache_l,
        cell.render_context(),
        &poses.world_se3_cam_eih_stereo.unwrap().0,
        &world_se3_obj,
        &shape,
        &render_cfg,
        &mut rng,
    );
    let img_r = render_planar_image(
        &cache_r,
        cell.render_context(),
        &poses.world_se3_cam_eih_stereo.unwrap().1,
        &world_se3_obj,
        &shape,
        &render_cfg,
        &mut rng,
    );

    let mut tracker = StereoEdgeTracker::new(StereoEdgeConfig::default(), Some(world_se3_obj));
    let out = tracker
        .track(
            &img_l,
            &img_r,
            eih_assumed,
            &assumed_eih_l,
            &assumed.world_se3_table,
            &prior_curve,
            0.0,
            &assumed.uncertainty,
        )
        .expect("stereo edge tracking");
    assert_eq!(out.status, ObservationStatus::Valid);
    assert_eq!(
        out.diagnostics.eye_mode,
        StereoEyeMode::RightOnly,
        "expected clean Right eye fallback under coaxial Left glare"
    );
    let obs = out.observation.expect("valid fallback observation");
    let p_obj_m = world_se3_obj.inverse() * Point3::from_slice(&obs.edge_point_world_m);
    let edge_err_mm = plate.sdf_mm([m_to_mm(p_obj_m.x), m_to_mm(p_obj_m.y)]).abs();
    assert!(
        edge_err_mm < 0.35,
        "right-eye fallback boundary SDF error {edge_err_mm:.3} mm >= 0.35 mm"
    );
}
