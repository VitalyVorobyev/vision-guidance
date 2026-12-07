//! Independent workpiece motion, timing perturbations, and deliberate calibration mismatch.

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::mm_to_m;
use vg_core::{CalibrationSet, Pose2D, StereoRigCalibration};

/// Independent motion / disturbance of the workpiece in the table plane (`z = 0`).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ObjectMotion {
    /// Stationary target at `initial_pose`.
    #[default]
    Static,
    /// Instantaneous step disturbance at `at_s` (mm and deg in table XY plane).
    StepShift {
        /// Simulation time when the shift occurs (s).
        at_s: f64,
        /// Lateral/X shift in table frame (mm).
        delta_x_mm: f64,
        /// Lateral/Y shift in table frame (mm).
        delta_y_mm: f64,
        /// Yaw shift around `+Z` (deg).
        delta_yaw_deg: f64,
    },
    /// Constant planar drift velocity in the table frame.
    ConstantVelocity {
        /// Velocity along table X (mm/s).
        vx_mm_s: f64,
        /// Velocity along table Y (mm/s).
        vy_mm_s: f64,
        /// Angular velocity around `+Z` (deg/s).
        omega_deg_s: f64,
    },
    /// Sinusoidal lateral oscillation starting at `start_s`.
    Sinusoidal {
        /// Lateral Y amplitude (mm).
        amp_y_mm: f64,
        /// Oscillation frequency (Hz).
        freq_hz: f64,
        /// Start time (s).
        start_s: f64,
    },
}

impl ObjectMotion {
    /// Evaluate `table_se3_object(t)` given `initial_pose` in the table plane.
    #[must_use]
    pub fn table_se3_object(&self, initial_pose: &Pose2D, t_s: f64) -> Isometry3<f64> {
        let mut p = *initial_pose;
        match *self {
            Self::Static => {}
            Self::StepShift {
                at_s,
                delta_x_mm,
                delta_y_mm,
                delta_yaw_deg,
            } if t_s >= at_s => {
                p.x_m += mm_to_m(delta_x_mm);
                p.y_m += mm_to_m(delta_y_mm);
                p.yaw_rad += delta_yaw_deg.to_radians();
            }
            Self::StepShift { .. } => {}
            Self::ConstantVelocity {
                vx_mm_s,
                vy_mm_s,
                omega_deg_s,
            } => {
                p.x_m += mm_to_m(vx_mm_s * t_s);
                p.y_m += mm_to_m(vy_mm_s * t_s);
                p.yaw_rad += omega_deg_s.to_radians() * t_s;
            }
            Self::Sinusoidal {
                amp_y_mm,
                freq_hz,
                start_s,
            } if t_s >= start_s => {
                let phase = 2.0 * std::f64::consts::PI * freq_hz * (t_s - start_s);
                p.y_m += mm_to_m(amp_y_mm * phase.sin());
            }
            Self::Sinusoidal { .. } => {}
        }
        p.to_isometry()
    }
}

/// Staged perception and transport latency distribution (seconds).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PipelineLatencyModel {
    /// Camera sensor exposure time (s).
    #[serde(default)]
    pub exposure_s: f64,
    /// Sensor readout and frame transfer time (s).
    #[serde(default)]
    pub readout_transfer_s: f64,
    /// Mean perception inference time (s).
    #[serde(default)]
    pub inference_mean_s: f64,
    /// Uniform half-range jitter of inference time (s).
    #[serde(default)]
    pub inference_jitter_s: f64,
    /// Command/observation transport delay (s).
    #[serde(default)]
    pub transport_s: f64,
}

/// 2-state Markov burst frame-loss model.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct BurstDropModel {
    /// Probability of entering a burst-drop state on any captured frame in `[0, 1]`.
    pub enter_drop_prob: f64,
    /// Probability of recovering from a burst-drop state on the next frame in `(0, 1]`.
    pub recover_prob: f64,
}

impl Default for BurstDropModel {
    fn default() -> Self {
        Self {
            enter_drop_prob: 0.0,
            recover_prob: 1.0,
        }
    }
}

/// Camera frame rate, transport delay, jitter, dropout windows, and pixel noise.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TimingPerturbations {
    /// Camera capture rate (Hz).
    pub camera_fps: f64,
    /// Mean transport/processing delay from capture to controller arrival (s).
    pub delay_s: f64,
    /// Uniform half-range timing jitter around `delay_s` (s).
    pub jitter_s: f64,
    /// Explicit `[start_s, end_s]` intervals during which camera frames are dropped.
    pub dropout_windows: Vec<(f64, f64)>,
    /// Independent per-frame random dropout probability in `[0, 1]`.
    pub random_dropout_prob: f64,
    /// Gaussian pixel coordinate / sensor noise standard deviation (px).
    pub pixel_noise_std_px: f64,
    /// Optional staged pipeline latency breakdown (overrides scalar `delay_s`/`jitter_s` when `Some`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pipeline_latency: Option<PipelineLatencyModel>,
    /// Optional Markov burst frame-loss model.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub burst_drop: Option<BurstDropModel>,
    /// Unmodeled camera-to-robot clock offset (seconds, `F10`). Default `0.0`.
    #[serde(default)]
    pub clock_offset_s: f64,
    /// Unmodeled camera clock drift relative to robot clock (ppm, `F10`). Default `0.0`.
    #[serde(default)]
    pub clock_drift_ppm: f64,
}

impl Default for TimingPerturbations {
    fn default() -> Self {
        Self {
            camera_fps: 25.0,
            delay_s: 0.0,
            jitter_s: 0.0,
            dropout_windows: Vec::new(),
            random_dropout_prob: 0.0,
            pixel_noise_std_px: 0.15,
            pipeline_latency: None,
            burst_drop: None,
            clock_offset_s: 0.0,
            clock_drift_ppm: 0.0,
        }
    }
}

/// Deliberate mismatch injected into the ground-truth eye-in-hand calibration
/// relative to `AssumedCalibration`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CalibrationMismatch {
    /// True hand-eye offset along tool0 X relative to assumed (mm).
    pub eih_dx_mm: f64,
    /// True hand-eye offset along tool0 Y relative to assumed (mm).
    pub eih_dy_mm: f64,
    /// True hand-eye offset along tool0 Z relative to assumed (mm).
    pub eih_dz_mm: f64,
    /// True hand-eye yaw offset around tool0 Z relative to assumed (deg).
    pub eih_dyaw_deg: f64,
}

impl CalibrationMismatch {
    /// Apply this physical mismatch to produce the simulator's `TrueCalibration`
    /// while leaving `AssumedCalibration` untouched.
    #[must_use]
    pub fn apply_to_true(&self, assumed: &CalibrationSet) -> CalibrationSet {
        let mut out = assumed.clone();
        let delta = Isometry3::from_parts(
            Translation3::new(
                mm_to_m(self.eih_dx_mm),
                mm_to_m(self.eih_dy_mm),
                mm_to_m(self.eih_dz_mm),
            ),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), self.eih_dyaw_deg.to_radians()),
        );
        out.eye_in_hand.parent_se3_camera *= delta;
        if let Some(ref mut rig) = out.stereo_eih {
            let rig_se3_left =
                assumed.eye_in_hand.parent_se3_camera.inverse() * rig.left.parent_se3_camera;
            rig.left.parent_se3_camera = out.eye_in_hand.parent_se3_camera * rig_se3_left;
            rig.right.parent_se3_camera = rig.left.parent_se3_camera * rig.left_se3_right;
        }
        out.version = format!("{}+true-mismatch", assumed.version);
        out
    }
}

fn perturb_stereo_rig(
    rig: &mut StereoRigCalibration,
    baseline_mm: f64,
    pitch_deg: f64,
    vergence_deg: f64,
    roll_deg: f64,
) {
    let t = rig.left_se3_right.translation.vector;
    let axis = if t.norm() > 1e-12 {
        t.normalize()
    } else {
        Vector3::x()
    };
    let t_new = t + axis * mm_to_m(baseline_mm);
    let rot_delta = UnitQuaternion::from_euler_angles(
        pitch_deg.to_radians(),
        vergence_deg.to_radians(),
        roll_deg.to_radians(),
    );
    rig.left_se3_right = Isometry3::from_parts(
        Translation3::from(t_new),
        rig.left_se3_right.rotation * rot_delta,
    );
    rig.right.parent_se3_camera = rig.left.parent_se3_camera * rig.left_se3_right;
}

/// Deliberate mismatch injected into the ground-truth stereo rig extrinsics (`left_se3_right`)
/// relative to `AssumedCalibration`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct StereoCalibrationMismatch {
    /// Wrist stereo baseline error along baseline axis (mm).
    pub eih_baseline_mm: f64,
    /// Wrist stereo vergence/yaw error around right camera Y axis (deg).
    pub eih_vergence_deg: f64,
    /// Wrist stereo pitch error around right camera X axis (deg, breaks epipolar rows).
    pub eih_pitch_deg: f64,
    /// Wrist stereo roll error around right camera Z axis (deg).
    pub eih_roll_deg: f64,
    /// Ceiling stereo baseline error along baseline axis (mm).
    pub ext_baseline_mm: f64,
    /// Ceiling stereo vergence/yaw error around right camera Y axis (deg).
    pub ext_vergence_deg: f64,
    /// Ceiling stereo pitch error around right camera X axis (deg, breaks epipolar rows).
    pub ext_pitch_deg: f64,
    /// Ceiling stereo roll error around right camera Z axis (deg).
    pub ext_roll_deg: f64,
}

impl StereoCalibrationMismatch {
    /// Apply this physical stereo extrinsic mismatch to `base` for `TrueCalibration`,
    /// leaving `AssumedCalibration` untouched.
    #[must_use]
    pub fn apply_to_true(&self, base: &CalibrationSet) -> CalibrationSet {
        let mut out = base.clone();
        if let Some(ref mut rig) = out.stereo_eih {
            perturb_stereo_rig(
                rig,
                self.eih_baseline_mm,
                self.eih_pitch_deg,
                self.eih_vergence_deg,
                self.eih_roll_deg,
            );
        }
        if let Some(ref mut rig) = out.stereo_ext {
            perturb_stereo_rig(
                rig,
                self.ext_baseline_mm,
                self.ext_pitch_deg,
                self.ext_vergence_deg,
                self.ext_roll_deg,
            );
        }
        out
    }
}

/// Deliberate mismatch between true physical laser light sheet and `AssumedCalibration::laser_plane`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LaserCalibrationMismatch {
    /// Pitch/tilt mismatch of true laser plane normal around camera Y axis (deg).
    pub normal_tilt_deg: f64,
    /// True laser plane distance offset mismatch relative to assumed (mm).
    pub offset_mm: f64,
    /// When `true`, rotate the laser plane into near-grazing incidence (`~1.2 deg`) for safety testing.
    #[serde(default)]
    pub force_grazing_incidence: bool,
}

impl LaserCalibrationMismatch {
    /// Apply laser plane mismatch (and optionally grazing geometry) to `cal`.
    #[must_use]
    pub fn apply_to_set(&self, base: &CalibrationSet) -> CalibrationSet {
        let mut out = base.clone();
        if self.force_grazing_incidence {
            // Near-parallel to optical viewing ray at X_cam ~ 18 mm -> |n · r| ~ 0.02 (~1.1 deg).
            let nx = -0.9997_f64;
            let nz = 0.024_f64;
            let offset_m = -(nx * 0.018 + nz * 0.35);
            out.laser_plane = vg_core::LaserPlaneCalibration {
                normal_cam: [nx, 0.0, nz],
                offset_m,
            };
            return out;
        }
        let rot =
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), self.normal_tilt_deg.to_radians());
        let n_orig = Vector3::new(
            base.laser_plane.normal_cam[0],
            base.laser_plane.normal_cam[1],
            base.laser_plane.normal_cam[2],
        );
        let n_rot = (rot * n_orig).normalize();
        out.laser_plane = vg_core::LaserPlaneCalibration {
            normal_cam: [n_rot.x, n_rot.y, n_rot.z],
            offset_m: (base.laser_plane.offset_m + mm_to_m(self.offset_mm)).max(0.02),
        };
        out
    }
}
