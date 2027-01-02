//! The range of every setting with which a guide or a perceiver is made.
//!
//! A limit that is not a number switches its check off without a word, because every comparison with it
//! is false. So does one that is infinite. Those settings are refused when the object is made.

use nalgebra::Point3;
use vg_control::{
    BoundMpcConfig, ContourControlConfig, DlsConfig, EdgeFilterConfig, FovGovernorConfig,
    GuidanceLawKind, GuidedPoint, ObjectFollowConfig, SafetyConfig, Se3FilterConfig,
    Surface3dControlConfig, TargetFilterConfig,
};
use vg_core::frames::m_to_mm;
use vg_core::{CameraCalibration, CameraProjection};
use vg_perception::{
    LaserSeamTrackerConfig, LocalTrackerConfig, ObjectTrackerConfig, PartPoseConfig,
    PerceptionError, ReacquireConfig, SupportPlaneHint,
};

use crate::error::{Result, RuntimeError};
use crate::part_follow::ArmMask;
use crate::pose_reach::PoseReachControl;

/// Longest time for which a command may hold (s). The arm goes on with it when the host hangs.
const MAX_VALIDITY_S: f64 = 1.0;
/// Longest time for which the filter of an edge may predict without an image (s), twice the largest
/// age of an image.
const MAX_PREDICT_S: f64 = 2.0;
/// Longest approach or search (s), during which the arm moves without seeing a seam.
const MAX_SEARCH_S: f64 = 60.0;
/// Smallest depth of a groove or height of a step that is taken for a seam (m). Below it, the noise of a
/// line on a flat plate is one.
const MIN_PROMINENCE_M: f64 = 1e-4;
/// Fewest points of a laser line: its filter against spatter takes the median of 15 and leaves a
/// shorter line as it is.
const MIN_LINE_POINTS: usize = 15;
/// Longest time for which the arm may follow a part that the wrist camera does not see (s).
const MAX_COAST_S: f64 = 1.0;
/// The same with a fixed camera (s), which the arm can hide the part from until it has arrived.
const MAX_HIDDEN_S: f64 = 60.0;
/// How far a part may be from its predicted place (m, one sigma) at the end of a time without a view that
/// is longer than [`MAX_COAST_S`].
const MAX_HIDDEN_DRIFT_M: f64 = 0.02;
/// Farthest ahead that the pose of a part may be predicted for the lag of the robot (s).
const MAX_LOOKAHEAD_S: f64 = 1.0;
/// Fewest views that start the track of a part anew. With one, a single wrong view moves the arm.
const MIN_REINIT_VIEWS: u32 = 2;
/// Most positions that one search for a part tries (places times turns).
const MAX_SEARCH_POSITIONS: usize = 1_000_000;
/// Farthest place of a search for a part from the origin of the world (m), and largest half of its size.
const MAX_PLACE_M: f64 = 5.0;
const MAX_HALF_AREA_M: f64 = 0.5;
/// Largest radius, half size and margin of a body of the arm (m).
const MAX_BODY_M: f64 = 1.0;
/// Longest length in an image that a tracker or a mask may have (px).
const MAX_IMAGE_LENGTH_PX: f64 = 1000.0;

fn refuse(why: String) -> Result<()> {
    Err(RuntimeError::InvalidSetting(why))
}

/// Above 0 and at most `max`. `f64::MAX` stands for any finite number.
fn positive(name: &str, value: impl Into<f64>, max: f64) -> Result<()> {
    let value = value.into();
    if value > 0.0 && value <= max {
        return Ok(());
    }
    refuse(format!("{name} is {value}, {}", range("above 0", max)))
}

/// From 0 to `max`.
fn not_negative(name: &str, value: impl Into<f64>, max: f64) -> Result<()> {
    let value = value.into();
    if value >= 0.0 && value <= max {
        return Ok(());
    }
    refuse(format!("{name} is {value}, {}", range("at least 0", max)))
}

fn range(from: &str, max: f64) -> String {
    if max == f64::MAX {
        format!("and has to be {from} and finite")
    } else {
        format!("and has to be {from} and at most {max}")
    }
}

/// The stop rules of the guides that have a [`SafetyConfig`].
pub(crate) fn check_safety(safety: &SafetyConfig) -> Result<()> {
    safety
        .check()
        .or_else(|(name, range)| refuse(format!("{name} {range}")))
}

/// What every guide has: the limits of the joint velocities, and the time for which a command holds.
pub(crate) fn check_motion(dls: &DlsConfig, command_validity_s: f64) -> Result<()> {
    check_dls(dls)?;
    if !(command_validity_s > 0.0 && command_validity_s <= MAX_VALIDITY_S) {
        return refuse(format!(
            "a command cannot be valid for {command_validity_s} s (at most {MAX_VALIDITY_S} s)"
        ));
    }
    Ok(())
}

fn check_dls(dls: &DlsConfig) -> Result<()> {
    not_negative("lambda_min", dls.lambda_min, f64::MAX)?;
    not_negative("lambda_max", dls.lambda_max, f64::MAX)?;
    let threshold = dls.manipulability_threshold;
    not_negative("manipulability_threshold", threshold, f64::MAX)?;
    positive("velocity_scale", dls.velocity_scale, 1.0)?;
    positive("max_linear_speed_m_s", dls.max_linear_speed_m_s, f64::MAX)?;
    let turn = dls.max_angular_speed_rad_s;
    positive("max_angular_speed_rad_s", turn, f64::MAX)
}

/// The height at which the camera is guided. With one that is negative the arm goes into the part.
pub(crate) fn check_guided_point(point: &GuidedPoint) -> Result<()> {
    match point {
        GuidedPoint::Camera { standoff_m } => positive("standoff_m", *standoff_m, f64::MAX),
        GuidedPoint::Tip { .. } => Ok(()),
    }
}

pub(crate) fn check_contour_control(control: &ContourControlConfig) -> Result<()> {
    for (name, value) in [
        ("nominal_speed_m_s", control.nominal_speed_m_s),
        ("gain_lateral", control.gain_lateral),
        ("gain_standoff", control.gain_standoff),
        ("gain_yaw", control.gain_yaw),
        ("curvature_slowdown_mm", control.curvature_slowdown_mm),
    ] {
        not_negative(name, value, f64::MAX)?;
    }
    if !control.desired_lateral_offset_mm.is_finite() {
        return refuse("desired_lateral_offset_mm is not finite".to_owned());
    }
    if control.use_delay_filter {
        check_edge_filter(&control.delay_filter)?;
    }
    if control.bound_mpc.enabled {
        check_corridor(&control.bound_mpc)?;
    }
    Ok(())
}

fn check_edge_filter(filter: &EdgeFilterConfig) -> Result<()> {
    not_negative("max_predict_s", filter.max_predict_s, MAX_PREDICT_S)?;
    positive("chi2_gate", filter.chi2_gate, f64::MAX)?;
    for (name, value) in [
        ("sigma_accel_mm_s2", filter.sigma_accel_mm_s2),
        ("sigma_alpha_deg_s2", filter.sigma_alpha_deg_s2),
        ("max_part_speed_m_s", filter.max_part_speed_m_s),
        ("max_part_turn_rate_rad_s", filter.max_part_turn_rate_rad_s),
    ] {
        not_negative(name, value, f64::MAX)?;
    }
    Ok(())
}

fn check_corridor(corridor: &BoundMpcConfig) -> Result<()> {
    not_negative("min_speed_scale", corridor.min_speed_scale, 1.0)?;
    for (name, value) in [
        ("corridor_lat_mm", corridor.corridor_lat_mm),
        ("corridor_yaw_deg", corridor.corridor_yaw_deg),
        ("horizon_s", corridor.horizon_s),
        ("integral_gain", corridor.integral_gain),
        ("integral_clamp_mm", corridor.integral_clamp_mm),
        ("lat_damping_weight", corridor.lat_damping_weight),
    ] {
        not_negative(name, value, f64::MAX)?;
    }
    Ok(())
}

/// The settings of the chosen law, of the filter and of the governor. [`check_motion`] comes on top.
pub(crate) fn check_pose_reach_control(control: &PoseReachControl) -> Result<()> {
    let laws = &control.laws;
    let (gains, limits) = match control.law {
        GuidanceLawKind::LookThenMove => {
            let law = &laws.look_then_move;
            (
                [("gain_pos", law.gain_pos), ("gain_rot", law.gain_rot)],
                [
                    ("converge_pos_mm", law.converge_pos_mm),
                    ("converge_rot_deg", law.converge_rot_deg),
                ],
            )
        }
        GuidanceLawKind::Pbvs => {
            let law = &laws.pbvs;
            (
                [("gain_pos", law.gain_pos), ("gain_rot", law.gain_rot)],
                [
                    ("converge_pos_mm", law.converge_pos_mm),
                    ("converge_rot_deg", law.converge_rot_deg),
                ],
            )
        }
        GuidanceLawKind::Ibvs => {
            let law = &laws.ibvs;
            (
                [
                    ("gain", law.gain),
                    ("interaction_damping", law.interaction_damping),
                ],
                [
                    ("converge_pixel_rms", law.converge_pixel_rms),
                    ("assumed_depth_m", law.assumed_depth_m),
                ],
            )
        }
        GuidanceLawKind::Hybrid25d => {
            let law = &laws.hybrid;
            (
                [("gain_pos", law.gain_pos), ("gain_rot", law.gain_rot)],
                [
                    ("converge_pixel_rms", law.converge_pixel_rms),
                    ("converge_rot_deg", law.converge_rot_deg),
                ],
            )
        }
    };
    for (name, value) in gains {
        not_negative(name, value, f64::MAX)?;
    }
    for (name, value) in limits {
        positive(name, value, f64::MAX)?;
    }
    if let Some(filter) = &control.filter {
        check_target_filter(filter)?;
    }
    if control.fov_governor.enabled {
        check_governor(&control.fov_governor)?;
    }
    Ok(())
}

fn check_target_filter(filter: &TargetFilterConfig) -> Result<()> {
    positive("alpha", filter.alpha, 1.0)?;
    positive("reset_pos_mm", filter.reset_pos_mm, f64::MAX)?;
    positive("reset_yaw_deg", filter.reset_yaw_deg, f64::MAX)
}

fn check_governor(governor: &FovGovernorConfig) -> Result<()> {
    for (name, value) in [
        ("margin_px", governor.margin_px),
        ("horizon_s", governor.horizon_s),
        ("centering_gain", governor.centering_gain),
        ("retreat_z_gain", governor.retreat_z_gain),
    ] {
        not_negative(name, value, f64::MAX)?;
    }
    positive("fallback_depth_m", governor.fallback_depth_m, f64::MAX)?;
    check_dls(&governor.dls)
}

pub(crate) fn check_seam_control(control: &Surface3dControlConfig) -> Result<()> {
    for (name, value) in [
        ("desired_standoff_m", control.camera_standoff_m()),
        ("max_linear_m_s", control.max_linear_m_s),
        ("max_angular_rad_s", control.max_angular_rad_s),
        ("max_pos_sigma_mm", control.max_pos_sigma_mm),
    ] {
        positive(name, value, f64::MAX)?;
    }
    for (name, value) in [
        ("nominal_speed_m_s", control.nominal_speed_m_s),
        ("gain_pos", control.gain_pos),
        ("gain_ori", control.gain_ori),
        ("tool_lookahead_m", control.lookahead_m()),
        ("nominal_groove_area_mm2", control.nominal_groove_area_mm2),
        ("min_speed_m_s", control.min_speed_m_s),
        ("max_speed_m_s", control.max_speed_m_s),
        ("search_sweep_amp_m", control.search_sweep_amp_m),
        ("search_sweep_speed_m_s", control.search_sweep_speed_m_s),
    ] {
        not_negative(name, value, f64::MAX)?;
    }
    not_negative("search_timeout_s", control.search_timeout_s, MAX_SEARCH_S)?;
    if control.lock_frames_required == 0 {
        return refuse("lock_frames_required is 0, and has to be at least 1".to_owned());
    }
    // `clamp` panics then.
    if control.adaptive_speed_enabled && control.min_speed_m_s > control.max_speed_m_s {
        return refuse("min_speed_m_s is above max_speed_m_s".to_owned());
    }
    Ok(())
}

pub(crate) fn check_seam_tracker(tracker: &LaserSeamTrackerConfig) -> Result<()> {
    positive("min_score", tracker.min_score, f64::MAX)?;
    positive("min_width", tracker.min_width, f64::MAX)?;
    positive("max_width", tracker.max_width, f64::MAX)?;
    let incidence_deg = tracker.min_incidence_deg;
    if !(0.0..90.0).contains(&incidence_deg) {
        return refuse(format!(
            "min_incidence_deg is {incidence_deg}, and has to be at least 0 and below 90"
        ));
    }
    not_negative("max_grazing_fraction", tracker.max_grazing_fraction, 1.0)?;
    positive("pixel_sigma_px", tracker.pixel_sigma_px, f64::MAX)?;
    positive("normal_ema_alpha", tracker.normal_ema_alpha, 1.0)?;
    positive("max_profile_jump_m", tracker.max_profile_jump_m, f64::MAX)?;
    let prominence_m = tracker.min_seam_prominence_m;
    if !(prominence_m.is_finite() && prominence_m >= MIN_PROMINENCE_M) {
        return refuse(format!(
            "min_seam_prominence_m is {prominence_m}, and has to be at least {MIN_PROMINENCE_M}"
        ));
    }
    if tracker.min_valid_points < MIN_LINE_POINTS {
        return refuse(format!(
            "min_valid_points is {}, and has to be at least {MIN_LINE_POINTS}",
            tracker.min_valid_points
        ));
    }
    Ok(())
}

pub(crate) fn check_edge_tracker(tracker: &LocalTrackerConfig) -> Result<()> {
    positive("window_half_len_mm", tracker.window_half_len_mm, f64::MAX)?;
    positive("sample_step_mm", tracker.sample_step_mm, f64::MAX)?;
    positive("min_support", tracker.min_support, 1.0)?;
    positive("max_residual_rms_px", tracker.max_residual_rms_px, f64::MAX)?;
    positive("max_offset_px", tracker.max_offset_px, f64::MAX)?;
    not_negative("margin_px", tracker.margin_px, f64::MAX)
}

/// The check of a proposal of a fixed camera in a wrist image that may be `max_frame_age_s` old.
pub(crate) fn check_proposals(
    frame_period_s: f64,
    max_frame_age_s: f64,
    gate: &ReacquireConfig,
) -> Result<()> {
    positive("frame_period_s", frame_period_s, f64::MAX)?;
    positive(
        "max_frame_age_s",
        max_frame_age_s,
        SafetyConfig::LONGEST_STALE_S,
    )?;
    not_negative("min_shape_score", gate.min_shape_score, 1.0)?;
    positive("gate_min_support", gate.gate_min_support, 1.0)?;
    let rms_px = gate.gate_max_residual_rms_px;
    positive("gate_max_residual_rms_px", rms_px, f64::MAX)?;
    positive("gate_max_jump_mm", gate.gate_max_jump_mm, f64::MAX)
}

/// `rdp_eps_px` is not among them: a measurement with a wrong one is an error.
pub(crate) fn check_part_search(part: &PartPoseConfig) -> Result<()> {
    not_negative("min_area_px", part.min_area_px, f64::MAX)?;
    not_negative("min_contrast_dn", part.min_contrast_dn, f64::MAX)?;
    positive("min_support", part.min_support, f64::MAX)?;
    positive("sample_spacing_mm", part.sample_spacing_mm, f64::MAX)?;
    positive("max_residual_rms_mm", part.max_residual_rms_mm, f64::MAX)?;
    positive("max_scale_deviation", part.max_scale_deviation, f64::MAX)
}

/// The law that follows a part. [`check_motion`] comes on top.
pub(crate) fn check_part_follow_control(
    control: &ObjectFollowConfig,
    has_fixed_camera: bool,
) -> Result<()> {
    let (longest_coast_s, longest_dropout_s) = if has_fixed_camera {
        (MAX_HIDDEN_S, MAX_HIDDEN_S)
    } else {
        (MAX_COAST_S, SafetyConfig::LONGEST_DROPOUT_S)
    };
    positive("max_coast_s", control.max_coast_s, longest_coast_s)?;
    positive("max_dropout_s", control.max_dropout_s, longest_dropout_s)?;
    not_negative("gain_pos", control.gain_pos, f64::MAX)?;
    not_negative("gain_rot", control.gain_rot, f64::MAX)?;
    not_negative("lookahead_s", control.lookahead_s, MAX_LOOKAHEAD_S)?;
    let inflation = control.degraded_cov_inflation;
    if !(inflation.is_finite() && inflation >= 1.0) {
        return refuse(format!(
            "degraded_cov_inflation is {inflation}, and has to be at least 1 and finite"
        ));
    }
    check_part_filter(&control.filter)?;
    check_hidden_drift(control)?;
    if control.fov.enabled && !has_fixed_camera {
        check_governor(&control.fov)?;
    }
    Ok(())
}

/// The arm goes by the prediction while it hides the part. For a long time that is good only for a part
/// that the filter takes as standing still.
fn check_hidden_drift(control: &ObjectFollowConfig) -> Result<()> {
    let hidden_s = control.max_coast_s;
    if hidden_s <= MAX_COAST_S {
        return Ok(());
    }
    let Se3FilterConfig {
        init_vel_sigma_m_s,
        accel_psd,
        ..
    } = control.filter;
    let from_speed_m = init_vel_sigma_m_s * hidden_s;
    let drift_m = (from_speed_m.powi(2) + accel_psd * hidden_s.powi(3) / 3.0).sqrt();
    if drift_m > MAX_HIDDEN_DRIFT_M {
        return refuse(format!(
            "max_coast_s is {hidden_s}, and by init_vel_sigma_m_s and accel_psd of the filter the part may \
             be {:.0} mm from its predicted place by then (one sigma, at most {:.0} mm). More than \
             {MAX_COAST_S} s is for a part that stands still",
            m_to_mm(drift_m),
            m_to_mm(MAX_HIDDEN_DRIFT_M),
        ));
    }
    Ok(())
}

fn check_part_filter(filter: &Se3FilterConfig) -> Result<()> {
    positive("nis_gate", filter.nis_gate, f64::MAX)?;
    for (name, value) in [
        ("accel_psd", filter.accel_psd),
        ("ang_accel_psd", filter.ang_accel_psd),
        ("init_vel_sigma_m_s", filter.init_vel_sigma_m_s),
        ("init_ang_vel_sigma_rad_s", filter.init_ang_vel_sigma_rad_s),
        ("extra_pos_sigma_m", filter.extra_pos_sigma_m),
        ("extra_rot_sigma_rad", filter.extra_rot_sigma_rad),
    ] {
        not_negative(name, value, f64::MAX)?;
    }
    if filter.reinit_after_rejects < MIN_REINIT_VIEWS {
        return refuse(format!(
            "reinit_after_rejects is {}, and has to be at least {MIN_REINIT_VIEWS}",
            filter.reinit_after_rejects
        ));
    }
    Ok(())
}

pub(crate) fn check_part_tracker(tracker: &ObjectTrackerConfig) -> Result<()> {
    for (name, count, most) in [
        ("max_samples", tracker.max_samples, 10_000),
        ("passes", tracker.passes, 100),
        ("iterations", tracker.iterations, 100),
        ("min_samples", tracker.min_samples, tracker.max_samples),
        ("detect_yaw_steps", tracker.detect_yaw_steps, 360),
        ("detect_refine_top", tracker.detect_refine_top, 100),
    ] {
        if !(1..=most).contains(&count) {
            return refuse(format!("{name} is {count}, and has to be from 1 to {most}"));
        }
    }
    for (name, value, max) in [
        ("sample_spacing_px", tracker.sample_spacing_px, f64::MAX),
        (
            "search_radius_px",
            tracker.search_radius_px,
            MAX_IMAGE_LENGTH_PX,
        ),
        (
            "refine_radius_px",
            tracker.refine_radius_px,
            MAX_IMAGE_LENGTH_PX,
        ),
        ("huber_k", tracker.huber_k, f64::MAX),
        ("tukey_c", tracker.tukey_c, f64::MAX),
        ("min_scale_px", tracker.min_scale_px, f64::MAX),
        ("covariance_scale", tracker.covariance_scale, f64::MAX),
        (
            "degraded_residual_px",
            tracker.degraded_residual_px,
            f64::MAX,
        ),
        ("verify_spacing_px", tracker.verify_spacing_px, f64::MAX),
        ("verify_tolerance_px", tracker.verify_tolerance_px, f64::MAX),
    ] {
        positive(name, value, max)?;
    }
    for (name, value, max) in [
        ("min_gradient", tracker.min_gradient, f64::MAX),
        ("floor_pos_m", tracker.floor_pos_m, f64::MAX),
        ("floor_rot_rad", tracker.floor_rot_rad, f64::MAX),
        ("degraded_inlier_ratio", tracker.degraded_inlier_ratio, 1.0),
        ("lost_inlier_ratio", tracker.lost_inlier_ratio, 1.0),
        (
            "degraded_in_view_ratio",
            tracker.degraded_in_view_ratio,
            1.0,
        ),
        ("lost_in_view_ratio", tracker.lost_in_view_ratio, 1.0),
        (
            "min_choice_log10_odds",
            tracker.min_choice_log10_odds,
            f64::MAX,
        ),
    ] {
        not_negative(name, value, max)?;
    }
    Ok(())
}

/// Where a part is searched for. `fixed` is the camera that has to see the middle of the area.
pub(crate) fn check_search_area(
    area: &SupportPlaneHint,
    tracker: &ObjectTrackerConfig,
    fixed: Option<&CameraCalibration>,
) -> Result<()> {
    let [x, y] = area.search_center_m;
    for (name, value) in [
        ("search_center_m", x),
        ("search_center_m", y),
        ("world_z_m", area.world_z_m),
    ] {
        if !value.is_finite() || value.abs() > MAX_PLACE_M {
            return refuse(format!(
                "{name} is {value}, and has to be in metres and at most {MAX_PLACE_M} from the origin"
            ));
        }
    }
    for half_m in area.search_half_extent_m {
        positive("search_half_extent_m", half_m, MAX_HALF_AREA_M)?;
    }
    if !area.axes_yaw_rad.is_finite() {
        return refuse("axes_yaw_rad is not finite".to_owned());
    }
    positive("detect_step_m", tracker.detect_step_m, f64::MAX)?;
    let positions = tracker.search_positions(area.search_half_extent_m);
    if positions > MAX_SEARCH_POSITIONS {
        return refuse(format!(
            "the search would try {positions} positions (at most {MAX_SEARCH_POSITIONS}); take a smaller \
             area or a larger detect_step_m"
        ));
    }
    let Some(camera) = fixed else {
        return Ok(());
    };
    let lens = CameraProjection::new(camera).map_err(PerceptionError::from)?;
    let middle = camera.parent_se3_camera.inverse() * Point3::new(x, y, area.world_z_m);
    let pixel = lens.project(&middle.coords);
    if pixel.is_some_and(|pixel| lens.inside(pixel, 0.0)) {
        Ok(())
    } else {
        refuse("the fixed camera does not see the middle of the search area".to_owned())
    }
}

/// The names of the links are checked with the robot.
pub(crate) fn check_arm_mask(arm: &ArmMask) -> Result<()> {
    if arm.capsules.is_empty() && arm.held.is_none() {
        return refuse("the shape of the arm has no body".to_owned());
    }
    for capsule in &arm.capsules {
        positive("radius_m", capsule.radius_m, MAX_BODY_M)?;
    }
    if let Some(held) = &arm.held {
        for half_m in held.half_extents_m {
            positive("half_extents_m", half_m, MAX_BODY_M)?;
        }
        let pose = held.flange_se3_box.to_matrix();
        let length_m = held.flange_se3_box.translation.vector.norm();
        if !(pose.iter().all(|v| v.is_finite()) && length_m <= MAX_BODY_M) {
            return refuse(format!(
                "the box that is held is {length_m} m from the flange (at most {MAX_BODY_M} m)"
            ));
        }
    }
    not_negative("margin_m", arm.margin_m, MAX_BODY_M)?;
    not_negative("margin_px", arm.margin_px, MAX_IMAGE_LENGTH_PX)?;
    not_negative("min_visible_fraction", arm.min_visible_fraction, 1.0)
}
