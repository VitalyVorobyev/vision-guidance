//! E5: laser stripe following a seam. [`tilted_plane_laser`] is the family base; the 3D
//! surface of each scenario is the one of its [`SeamKind`], see `laser_runner::seam_surface`.

use vg_core::StopCause;
use vg_sim::{LaserCalibrationMismatch, LaserRenderHazards, ObjectMotion};

use super::e4;
use crate::scenarios::{
    AcceptanceGate, LaserSensorMode, ScenarioConfig, ScenarioId, SeamKind, SeamSpec, Task,
};

/// A laser-seam gate on cross-track, orientation and stand-off RMS, for a run that covers at
/// least 40 % of the seam. The angle limits the surface-normal error and the rotation about the
/// normal alike.
const fn seam_gate(cross_track_mm: f64, angle_deg: f64, standoff_mm: f64) -> AcceptanceGate {
    AcceptanceGate {
        max_cross_track_rms_mm: Some(cross_track_mm),
        max_final_pos_mm: None,
        max_yaw_rms_deg: Some(angle_deg),
        max_tilt_rms_deg: None,
        max_normal_rms_deg: Some(angle_deg),
        max_standoff_rms_mm: Some(standoff_mm),
        max_final_standoff_mm: None,
        max_height_approach_frac: None,
        expect_stopped: None,
        view_lost_from_start: false,
        max_cross_track_before_event_mm: None,
        max_yaw_before_event_deg: None,
        min_progress_frac: Some(0.4),
        min_tracking_coverage_pct: None,
        min_watchdog_evaluated_frac: None,
        expect_calibration_fault: false,
    }
}

/// A gate that only requires the controller to stop because it sees nothing from the start.
const STOP_GATE: AcceptanceGate = AcceptanceGate {
    expect_stopped: Some(StopCause::ObservationLost),
    view_lost_from_start: true,
    ..AcceptanceGate::NONE
};

/// `base` re-identified as `id` with its own seed and duration.
fn derived(mut base: ScenarioConfig, id: ScenarioId, seed: u64, duration_s: f64) -> ScenarioConfig {
    base.id = id;
    base.seed = seed;
    base.duration_s = duration_s;
    base
}

/// The settings of the task in a preset of this family.
fn seam(cfg: &mut ScenarioConfig) -> &mut SeamSpec {
    cfg.seam_mut()
        .expect("every preset here is made from a seam preset")
}

pub(crate) fn tilted_plane_laser() -> ScenarioConfig {
    let mut cfg = derived(
        e4::eye_in_hand_contour_follow(),
        ScenarioId::E5TiltedPlaneLaser,
        501,
        3.2,
    );
    cfg.task = Task::Seam(Box::new(SeamSpec {
        seam_kind: Some(SeamKind::TiltedPlaneSeam),
        ..SeamSpec::default()
    }));
    cfg.object_motion = ObjectMotion::Static;
    cfg.gate = seam_gate(0.60, 2.5, 0.60);
    cfg
}

pub(crate) fn curved_surface_seam() -> ScenarioConfig {
    let mut cfg = derived(
        tilted_plane_laser(),
        ScenarioId::E5CurvedSurfaceSeam,
        502,
        3.5,
    );
    seam(&mut cfg).seam_kind = Some(SeamKind::CylindricalFilletSeam);
    cfg.gate = seam_gate(1.0, 3.5, 1.0);
    cfg
}

pub(crate) fn laser_calib_mismatch() -> ScenarioConfig {
    let mut cfg = tilted_plane_laser();
    cfg.id = ScenarioId::E5LaserCalibMismatch;
    cfg.seed = 503;
    seam(&mut cfg).laser_mismatch = LaserCalibrationMismatch {
        normal_tilt_deg: 1.5,
        offset_mm: 2.2,
        force_grazing_incidence: false,
    };
    cfg.gate = seam_gate(6.0, 6.0, 1.0);
    cfg
}

pub(crate) fn grazing_ray_guard() -> ScenarioConfig {
    let mut cfg = derived(
        tilted_plane_laser(),
        ScenarioId::E5GrazingRayGuard,
        504,
        2.5,
    );
    seam(&mut cfg).laser_mismatch = LaserCalibrationMismatch {
        force_grazing_incidence: true,
        ..LaserCalibrationMismatch::default()
    };
    cfg.gate = STOP_GATE;
    cfg
}

pub(crate) fn lap_joint_laser() -> ScenarioConfig {
    let mut cfg = derived(tilted_plane_laser(), ScenarioId::E5LapJointLaser, 506, 3.4);
    seam(&mut cfg).laser.control.tool_lookahead_m = Some(0.025);
    seam(&mut cfg).seam_kind = Some(SeamKind::LapJointSeam);
    cfg.gate = seam_gate(0.75, 2.5, 0.75);
    cfg
}

pub(crate) fn fillet_corner_laser() -> ScenarioConfig {
    let mut cfg = derived(
        tilted_plane_laser(),
        ScenarioId::E5FilletCornerLaser,
        507,
        3.4,
    );
    seam(&mut cfg).laser.control.tool_lookahead_m = Some(0.025);
    seam(&mut cfg).seam_kind = Some(SeamKind::FilletCornerSeam);
    cfg.gate = seam_gate(0.85, 3.0, 0.85);
    cfg
}

pub(crate) fn variable_gap_adaptive_speed() -> ScenarioConfig {
    let mut cfg = derived(
        tilted_plane_laser(),
        ScenarioId::E5VariableGapAdaptiveSpeed,
        508,
        4.2,
    );
    let c = &mut seam(&mut cfg).laser.control;
    c.tool_lookahead_m = Some(0.018);
    c.adaptive_speed_enabled = true;
    c.nominal_groove_area_mm2 = 28.0;
    c.min_speed_m_s = 0.014;
    c.max_speed_m_s = 0.055;
    seam(&mut cfg).seam_kind = Some(SeamKind::CurvedVariableGapSeam);
    cfg.gate = seam_gate(1.60, 4.5, 0.95);
    cfg
}

pub(crate) fn blind_search_and_lock() -> ScenarioConfig {
    let mut cfg = derived(
        tilted_plane_laser(),
        ScenarioId::E5BlindSearchAndLock,
        509,
        5.4,
    );
    seam(&mut cfg).laser.sensor_mode = LaserSensorMode::WristOnly;
    seam(&mut cfg).laser.initial_search_offset_mm_deg = [0.0, 92.0, 10.0, 6.0];
    let c = &mut seam(&mut cfg).laser.control;
    c.search_enabled = true;
    c.search_sweep_amp_m = 0.105;
    c.search_sweep_speed_m_s = 0.12;
    c.search_timeout_s = 4.2;
    c.lock_frames_required = 3;
    cfg.gate = seam_gate(0.80, 3.0, 0.80);
    cfg
}

pub(crate) fn overhead_guided_laser_lock() -> ScenarioConfig {
    let mut cfg = derived(
        tilted_plane_laser(),
        ScenarioId::E5OverheadGuidedLaserLock,
        510,
        4.5,
    );
    seam(&mut cfg).laser.sensor_mode = LaserSensorMode::OverheadGuided;
    seam(&mut cfg).laser.panel_pose_offset_mm_deg = [50.0, -78.0, 8.0];
    let c = &mut seam(&mut cfg).laser.control;
    c.search_enabled = true;
    c.search_sweep_amp_m = 0.050;
    c.search_sweep_speed_m_s = 0.095;
    c.search_timeout_s = 3.8;
    c.lock_frames_required = 3;
    cfg.gate = seam_gate(0.90, 3.5, 0.90);
    cfg
}

pub(crate) fn cross_sensor_calib_watchdog() -> ScenarioConfig {
    let mut cfg = derived(
        laser_calib_mismatch(),
        ScenarioId::E5CrossSensorCalibWatchdog,
        511,
        2.8,
    );
    seam(&mut cfg).laser.sensor_mode = LaserSensorMode::OverheadWatchdog;
    seam(&mut cfg).laser.control.watchdog_max_residual_px = 3.0;
    seam(&mut cfg).laser.control.watchdog_fault_frames = 3;
    cfg.gate = AcceptanceGate {
        // Every reading: the overhead view of this cell shows the whole panel and no arm, so
        // nothing can hide the stripe.
        min_watchdog_evaluated_frac: Some(1.0),
        expect_calibration_fault: true,
        expect_stopped: Some(StopCause::CalibrationFault),
        ..AcceptanceGate::NONE
    };
    cfg
}

pub(crate) fn spatter_and_moving_seam() -> ScenarioConfig {
    let mut cfg = derived(
        tilted_plane_laser(),
        ScenarioId::E5SpatterAndMovingSeam,
        512,
        3.6,
    );
    cfg.object_motion = ObjectMotion::ConstantVelocity {
        vx_mm_s: 0.0,
        vy_mm_s: 5.0,
        omega_deg_s: 1.2,
    };
    seam(&mut cfg).laser.hazards = LaserRenderHazards {
        ghost_reflection_strength: 0.55,
        ghost_offset_px: 18.0,
        spatter_blob_count: 6,
        spatter_peak_dn: 230.0,
    };
    cfg.gate = seam_gate(1.65, 3.5, 1.0);
    cfg
}
