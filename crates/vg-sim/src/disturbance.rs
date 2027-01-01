//! Independent workpiece motion, timing perturbations, and deliberate calibration mismatch.

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::mm_to_m;
use vg_core::{
    CalibrationSet, CameraCalibration, MissingRole, ObservationTimings, Pose2D,
    StereoRigCalibration,
};

/// Independent motion / disturbance of the workpiece in the table plane (`z = 0`).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ObjectMotion {
    /// The object rests at `initial_object_pose`.
    #[default]
    Static,
    /// The object jumps once, at `at_s`, in the plane of the table.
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
    /// The object moves on a platform in all six degrees of freedom: a conveyor, a turntable, a
    /// wobble about a pivot and a vertical heave.
    Rigid6Dof(Motion6Dof),
}

/// Closed-form 6-DoF platform motion (G7).
///
/// With `τ = max(0, t − start_s)`:
/// `table_se3_object(t) = Trans(x0 + vx·τ, y0 + vy·τ, base + heave(τ)) · Rz(yaw0 + ω·τ) ·
/// Trans(0, 0, pivot) · Rx(roll(τ)) · Ry(pitch(τ)) · Trans(0, 0, −pivot)`, where
/// `roll = e(τ)·A_r·sin(2πfτ)`, `pitch = e(τ)·A_p·sin(2πfτ + φ)` and
/// `heave = A_h·sin(2πf_hτ)`, with a smoothstep envelope `e` that ramps the wobble in over
/// `ramp_s` so the object starts level. Equal roll and pitch amplitudes with `φ = 90°` give a
/// conical wobble.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct Motion6Dof {
    /// Time when the motion starts (s); the object rests at its initial pose before.
    pub start_s: f64,
    /// Height of the object underside above the work plane at rest (mm).
    pub base_height_mm: f64,
    /// Conveyor velocity along table X (mm/s).
    pub conveyor_vx_mm_s: f64,
    /// Conveyor velocity along table Y (mm/s).
    pub conveyor_vy_mm_s: f64,
    /// Turntable yaw rate about `+Z` (deg/s).
    pub turntable_deg_s: f64,
    /// Roll amplitude about the object X axis (deg).
    pub wobble_roll_deg: f64,
    /// Pitch amplitude about the object Y axis (deg).
    pub wobble_pitch_deg: f64,
    /// Wobble frequency (Hz).
    pub wobble_freq_hz: f64,
    /// Phase of the pitch oscillation relative to roll (deg).
    pub wobble_pitch_phase_deg: f64,
    /// Height of the wobble pivot above the object underside (mm).
    pub pivot_height_mm: f64,
    /// Time after `start_s` in which the wobble grows smoothly to its full size (s, 0 = at once).
    /// With 0 and a pitch phase the part is tilted from the first step.
    pub ramp_s: f64,
    /// Vertical heave amplitude (mm).
    pub heave_amp_mm: f64,
    /// Heave frequency (Hz).
    pub heave_freq_hz: f64,
}

impl Default for Motion6Dof {
    fn default() -> Self {
        Self {
            start_s: 0.0,
            base_height_mm: 40.0,
            conveyor_vx_mm_s: 0.0,
            conveyor_vy_mm_s: 0.0,
            turntable_deg_s: 0.0,
            wobble_roll_deg: 0.0,
            wobble_pitch_deg: 0.0,
            wobble_freq_hz: 0.25,
            wobble_pitch_phase_deg: 90.0,
            pivot_height_mm: 20.0,
            ramp_s: 1.0,
            heave_amp_mm: 0.0,
            heave_freq_hz: 0.2,
        }
    }
}

/// The carrier slab under a 6-DoF object: it moves with the object and its top face is the
/// object underside (object frame `z = 0`).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PlatformSpec {
    /// Half extent along object X (mm).
    pub half_x_mm: f64,
    /// Half extent along object Y (mm).
    pub half_y_mm: f64,
    /// Slab thickness below the object underside (mm).
    pub thickness_mm: f64,
    /// Albedo of the slab top (relative, `[0, 1]`).
    pub albedo: f64,
}

impl Default for PlatformSpec {
    fn default() -> Self {
        Self {
            half_x_mm: 90.0,
            half_y_mm: 90.0,
            thickness_mm: 12.0,
            albedo: 0.55,
        }
    }
}

impl PlatformSpec {
    /// The eight slab corners in the object frame (metres).
    #[must_use]
    pub fn corners_obj_m(&self) -> [Vector3<f64>; 8] {
        let (x, y, z) = (
            mm_to_m(self.half_x_mm),
            mm_to_m(self.half_y_mm),
            -mm_to_m(self.thickness_mm),
        );
        [
            Vector3::new(-x, -y, 0.0),
            Vector3::new(x, -y, 0.0),
            Vector3::new(x, y, 0.0),
            Vector3::new(-x, y, 0.0),
            Vector3::new(-x, -y, z),
            Vector3::new(x, -y, z),
            Vector3::new(x, y, z),
            Vector3::new(-x, y, z),
        ]
    }
}

/// Why a 6-DoF motion setting is rejected.
#[derive(Clone, Debug, PartialEq)]
pub enum MotionValidationError {
    /// A setting of the motion is not finite or out of range.
    Motion {
        /// Field of [`Motion6Dof`].
        field: &'static str,
        /// What the field has to satisfy.
        rule: &'static str,
    },
    /// A size of the platform is not finite or out of range.
    Platform {
        /// Field of [`PlatformSpec`].
        field: &'static str,
        /// What the field has to satisfy.
        rule: &'static str,
    },
    /// The platform can reach the work plane: lowest slab point (mm) below the clearance.
    PlatformPenetration {
        /// Worst-case height of the lowest slab corner above the work plane (mm).
        lowest_mm: f64,
    },
}

impl std::fmt::Display for MotionValidationError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match *self {
            Self::Motion { field, rule } | Self::Platform { field, rule } => {
                write!(f, "{field} {rule}")
            }
            Self::PlatformPenetration { lowest_mm } => write!(
                f,
                "the lowest corner of the platform must stay at least {} mm above the table, but \
                 the motion can bring it to {lowest_mm:.1} mm: raise base_height_mm, or reduce the \
                 wobble, the heave or the size of the platform",
                Motion6Dof::MIN_CLEARANCE_MM
            ),
        }
    }
}

impl std::error::Error for MotionValidationError {}

impl Motion6Dof {
    /// Minimum clearance between the platform and the work plane (mm).
    pub const MIN_CLEARANCE_MM: f64 = 2.0;

    /// Whether the carrier never moves (no conveyor, turntable, wobble or heave).
    #[must_use]
    pub fn is_still(&self) -> bool {
        [
            self.conveyor_vx_mm_s,
            self.conveyor_vy_mm_s,
            self.turntable_deg_s,
            self.wobble_roll_deg,
            self.wobble_pitch_deg,
            self.heave_amp_mm,
        ]
        .iter()
        .all(|v| *v == 0.0)
    }

    /// Upper bound of the tilt angle between the object `+Z` axis and the table `+Z` (rad).
    #[must_use]
    pub fn max_tilt_rad(&self) -> f64 {
        self.wobble_roll_deg
            .to_radians()
            .hypot(self.wobble_pitch_deg.to_radians())
    }

    /// Reject settings that are non-finite or would drive the platform through the work plane.
    ///
    /// The check is a worst case over all times: every slab corner is tilted by the largest
    /// tilt angle about the pivot towards the table, and the heave is at its lowest.
    ///
    /// # Errors
    /// [`MotionValidationError`] naming the offending parameter or the penetration depth.
    pub fn validate(&self, platform: &PlatformSpec) -> Result<(), MotionValidationError> {
        let fields = [
            ("start_s", self.start_s),
            ("base_height_mm", self.base_height_mm),
            ("conveyor_vx_mm_s", self.conveyor_vx_mm_s),
            ("conveyor_vy_mm_s", self.conveyor_vy_mm_s),
            ("turntable_deg_s", self.turntable_deg_s),
            ("wobble_roll_deg", self.wobble_roll_deg),
            ("wobble_pitch_deg", self.wobble_pitch_deg),
            ("wobble_freq_hz", self.wobble_freq_hz),
            ("wobble_pitch_phase_deg", self.wobble_pitch_phase_deg),
            ("pivot_height_mm", self.pivot_height_mm),
            ("ramp_s", self.ramp_s),
            ("heave_amp_mm", self.heave_amp_mm),
            ("heave_freq_hz", self.heave_freq_hz),
        ];
        if let Some((field, _)) = fields.iter().find(|(_, v)| !v.is_finite()) {
            return Err(MotionValidationError::Motion {
                field,
                rule: "must be finite",
            });
        }
        for (field, value) in [("start_s", self.start_s), ("ramp_s", self.ramp_s)] {
            if value < 0.0 {
                return Err(MotionValidationError::Motion {
                    field,
                    rule: "must be >= 0 s",
                });
            }
        }
        for (field, value) in [
            ("wobble_freq_hz", self.wobble_freq_hz),
            ("heave_freq_hz", self.heave_freq_hz),
        ] {
            if value < 0.0 {
                return Err(MotionValidationError::Motion {
                    field,
                    rule: "must be >= 0 Hz",
                });
            }
        }
        for (field, value) in [
            ("wobble_roll_deg", self.wobble_roll_deg),
            ("wobble_pitch_deg", self.wobble_pitch_deg),
        ] {
            if value.abs() > 30.0 {
                return Err(MotionValidationError::Motion {
                    field,
                    rule: "must be within [-30, 30] deg",
                });
            }
        }
        for (field, value) in [
            ("half_x_mm", platform.half_x_mm),
            ("half_y_mm", platform.half_y_mm),
        ] {
            if value <= 0.0 || value.is_nan() {
                return Err(MotionValidationError::Platform {
                    field,
                    rule: "must be > 0 mm",
                });
            }
        }
        if platform.thickness_mm < 0.0 || platform.thickness_mm.is_nan() {
            return Err(MotionValidationError::Platform {
                field: "thickness_mm",
                rule: "must be >= 0 mm",
            });
        }
        let theta = self.max_tilt_rad();
        let pivot = Vector3::new(0.0, 0.0, self.pivot_height_mm);
        let pivot_z = self.base_height_mm - self.heave_amp_mm.abs() + self.pivot_height_mm;
        let lowest = platform
            .corners_obj_m()
            .iter()
            .map(|c| {
                let r = c * 1e3 - pivot;
                let n = r.norm();
                if n < 1e-12 {
                    return 0.0;
                }
                let phi = (r.z / n).clamp(-1.0, 1.0).acos();
                n * (phi + theta).min(std::f64::consts::PI).cos()
            })
            .fold(f64::INFINITY, f64::min)
            + pivot_z;
        if lowest < Self::MIN_CLEARANCE_MM {
            return Err(MotionValidationError::PlatformPenetration { lowest_mm: lowest });
        }
        Ok(())
    }

    /// `table_se3_object(t)` for an object resting at `initial_pose` (table plane) at `t = 0`.
    #[must_use]
    pub fn table_se3_object(&self, initial_pose: &Pose2D, t_s: f64) -> Isometry3<f64> {
        let tau = (t_s - self.start_s).max(0.0);
        let two_pi = 2.0 * std::f64::consts::PI;
        let w = two_pi * self.wobble_freq_hz * tau;
        let envelope = if self.ramp_s > 0.0 {
            let x = (tau / self.ramp_s).min(1.0);
            x * x * (3.0 - 2.0 * x)
        } else {
            1.0
        };
        let roll = envelope * self.wobble_roll_deg.to_radians() * w.sin();
        let pitch = envelope
            * self.wobble_pitch_deg.to_radians()
            * (w + self.wobble_pitch_phase_deg.to_radians()).sin();
        let heave = self.heave_amp_mm * (two_pi * self.heave_freq_hz * tau).sin();
        let translation = Translation3::new(
            initial_pose.x_m + mm_to_m(self.conveyor_vx_mm_s * tau),
            initial_pose.y_m + mm_to_m(self.conveyor_vy_mm_s * tau),
            mm_to_m(self.base_height_mm + heave),
        );
        let yaw = UnitQuaternion::from_axis_angle(
            &Vector3::z_axis(),
            initial_pose.yaw_rad + self.turntable_deg_s.to_radians() * tau,
        );
        let pivot = Vector3::new(0.0, 0.0, mm_to_m(self.pivot_height_mm));
        let tilt = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), roll)
            * UnitQuaternion::from_axis_angle(&Vector3::y_axis(), pitch);
        let about_pivot = Isometry3::from_parts(Translation3::from(pivot - tilt * pivot), tilt);
        Isometry3::from_parts(translation, yaw) * about_pivot
    }
}

impl ObjectMotion {
    /// Whether the object jumps after `before_s` and not later than `now_s`.
    #[must_use]
    pub fn jumps_between(&self, before_s: f64, now_s: f64) -> bool {
        matches!(*self, Self::StepShift { at_s, .. } if before_s < at_s && at_s <= now_s)
    }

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
            Self::Rigid6Dof(m) => return m.table_se3_object(initial_pose, t_s),
        }
        p.to_isometry()
    }
}

/// Staged perception and transport latency distribution (seconds).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PipelineLatencyModel {
    /// Exposure time (s). It sets the motion blur, not the brightness; half of it counts as delay.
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
    /// Time from the end of the computation to the arrival of the result at the controller (s).
    /// Commands have their own delay, `command_delay_steps`.
    #[serde(default)]
    pub transport_s: f64,
}

impl PipelineLatencyModel {
    /// The stages of a frame whose inference takes `jitter_s` longer than the mean.
    #[must_use]
    pub fn stages(&self, jitter_s: f64) -> ObservationTimings {
        ObservationTimings {
            exposure_s: self.exposure_s.max(0.0),
            readout_s: self.readout_transfer_s.max(0.0),
            inference_s: (self.inference_mean_s + jitter_s).max(0.0),
            transport_s: self.transport_s.max(0.0),
        }
    }
}

/// 2-state Markov burst frame-loss model.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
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
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct TimingPerturbations {
    /// Images per second, from 1 to 200 Hz. A run takes at most one image per simulation step.
    pub camera_fps: f64,
    /// Mean transport/processing delay from capture to controller arrival (s).
    pub delay_s: f64,
    /// Uniform half-range timing jitter around `delay_s` (s).
    pub jitter_s: f64,
    /// Intervals `[start, end]` in which the detector finds nothing in the frames of the camera (s).
    /// The controller gets each of them in time, with the status `Lost`. This is not a camera or a
    /// network that goes silent: the controller would hear nothing then, and go on with the newest
    /// observation until it is too old. The random and the burst losses below are of the same kind.
    pub dropout_windows: Vec<(f64, f64)>,
    /// Independent per-frame random dropout probability in `[0, 1]`.
    pub random_dropout_prob: f64,
    /// Random error of every measured image point, as a standard deviation (px). Only runs without
    /// images use it; images have `noise_std_dn`.
    pub pixel_noise_std_px: f64,
    /// Delay in stages, from the exposure to the arrival of the result. It replaces `delay_s` and
    /// `jitter_s`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pipeline_latency: Option<PipelineLatencyModel>,
    /// Model that loses several frames in a row. Absent: no bursts.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub burst_drop: Option<BurstDropModel>,
    /// How far the time stamps of the camera are ahead of the clock of the robot at the start (s).
    /// The controller does not know it.
    #[serde(default)]
    pub clock_offset_s: f64,
    /// How fast the clock of the camera gains on that of the robot (ppm). The controller does not
    /// know it.
    #[serde(default)]
    pub clock_drift_ppm: f64,
}

impl TimingPerturbations {
    /// Give every frame the delay `delay_s`, in place of staged latencies, which would hide it.
    pub fn set_delay(&mut self, delay_s: f64) {
        self.delay_s = delay_s;
        self.pipeline_latency = None;
    }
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
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct CalibrationMismatch {
    /// True hand-eye offset along the assumed camera's X (mm).
    pub eih_dx_mm: f64,
    /// True hand-eye offset along the assumed camera's Y (mm).
    pub eih_dy_mm: f64,
    /// True hand-eye offset along the assumed camera's Z (mm).
    pub eih_dz_mm: f64,
    /// True hand-eye turn about the assumed camera's Z (deg).
    pub eih_dyaw_deg: f64,
    /// True hand-eye tilt relative to assumed: rotation vector about the camera's X and Y
    /// (deg), applied after the yaw.
    #[serde(default, skip_serializing_if = "is_zero2")]
    pub eih_dtilt_deg: [f64; 2],
    /// True position of the overhead camera relative to the assumed one, along the X, Y, Z of the
    /// assumed camera (mm). Only for runs that use the single overhead camera.
    ///
    /// `true = assumed · Δ` for `world_se3_camera`.
    #[serde(default, skip_serializing_if = "is_zero3")]
    pub ext_d_mm: [f64; 3],
    /// True rotation of the overhead camera relative to the assumed one, as a rotation vector about
    /// the X, Y, Z of the assumed camera (deg). Only for runs that use the single overhead camera.
    #[serde(default, skip_serializing_if = "is_zero3")]
    pub ext_drot_deg: [f64; 3],
}

fn is_zero2(v: &[f64; 2]) -> bool {
    v.iter().all(|x| *x == 0.0)
}

#[allow(clippy::trivially_copy_pass_by_ref)]
fn is_zero3(v: &[f64; 3]) -> bool {
    v.iter().all(|x| *x == 0.0)
}

impl CalibrationMismatch {
    /// Whether an eye-to-hand (external camera) error is set.
    #[must_use]
    pub fn has_external(&self) -> bool {
        !is_zero3(&self.ext_d_mm) || !is_zero3(&self.ext_drot_deg)
    }

    /// The eye-to-hand error `assumed_camera_se3_true_camera`.
    #[must_use]
    pub fn external_delta(&self) -> Isometry3<f64> {
        Isometry3::from_parts(
            Translation3::new(
                mm_to_m(self.ext_d_mm[0]),
                mm_to_m(self.ext_d_mm[1]),
                mm_to_m(self.ext_d_mm[2]),
            ),
            UnitQuaternion::from_scaled_axis(Vector3::from(self.ext_drot_deg.map(f64::to_radians))),
        )
    }

    /// Apply this physical mismatch to produce the simulator's `TrueCalibration`
    /// while leaving `AssumedCalibration` untouched.
    ///
    /// # Errors
    /// [`MissingRole`] without a wrist camera, or without an external camera that has an error here.
    pub fn apply_to_true(&self, assumed: &CalibrationSet) -> Result<CalibrationSet, MissingRole> {
        let mut out = assumed.clone();
        let mut delta = Isometry3::from_parts(
            Translation3::new(
                mm_to_m(self.eih_dx_mm),
                mm_to_m(self.eih_dy_mm),
                mm_to_m(self.eih_dz_mm),
            ),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), self.eih_dyaw_deg.to_radians()),
        );
        if !is_zero2(&self.eih_dtilt_deg) {
            let [x, y] = self.eih_dtilt_deg.map(f64::to_radians);
            delta.rotation *= UnitQuaternion::from_scaled_axis(Vector3::new(x, y, 0.0));
        }
        let assumed_wrist = assumed.wrist_camera()?;
        let true_wrist_pose = assumed_wrist.parent_se3_camera * delta;
        out.wrist_camera = Some(CameraCalibration {
            parent_se3_camera: true_wrist_pose,
            ..assumed_wrist.clone()
        });
        if let Some(ref mut rig) = out.wrist_stereo {
            let rig_se3_left =
                assumed_wrist.parent_se3_camera.inverse() * rig.left.parent_se3_camera;
            rig.left.parent_se3_camera = true_wrist_pose * rig_se3_left;
            rig.right.parent_se3_camera = rig.left.parent_se3_camera * rig.left_se3_right;
        }
        if self.has_external() {
            // Only the monocular external camera moves; the ceiling stereo rig keeps its pose.
            let camera = assumed.external_camera()?;
            out.external_camera = Some(CameraCalibration {
                parent_se3_camera: camera.parent_se3_camera * self.external_delta(),
                ..camera.clone()
            });
        }
        out.version = format!("{}+true-mismatch", assumed.version);
        Ok(out)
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
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct StereoCalibrationMismatch {
    /// Distance between the cameras of the wrist pair, true minus assumed (mm). Only when that pair
    /// is used.
    pub eih_baseline_mm: f64,
    /// Turn of the right camera of the wrist pair about its Y axis, true minus assumed (deg). Only
    /// when that pair is used.
    pub eih_vergence_deg: f64,
    /// Turn of the right camera of the wrist pair about its X axis, true minus assumed (deg). It
    /// shifts the rows of the two images against each other. Only when that pair is used.
    pub eih_pitch_deg: f64,
    /// Turn of the right camera of the wrist pair about its Z axis, true minus assumed (deg). Only
    /// when that pair is used.
    pub eih_roll_deg: f64,
    /// Distance between the cameras of the overhead pair, true minus assumed (mm). Only when that
    /// pair is used.
    pub ext_baseline_mm: f64,
    /// Turn of the right camera of the overhead pair about its Y axis, true minus assumed (deg).
    /// Only when that pair is used.
    pub ext_vergence_deg: f64,
    /// Turn of the right camera of the overhead pair about its X axis, true minus assumed (deg). It
    /// shifts the rows of the two images against each other. Only when that pair is used.
    pub ext_pitch_deg: f64,
    /// Turn of the right camera of the overhead pair about its Z axis, true minus assumed (deg).
    /// Only when that pair is used.
    pub ext_roll_deg: f64,
}

impl StereoCalibrationMismatch {
    /// Apply this physical stereo extrinsic mismatch to `base` for `TrueCalibration`,
    /// leaving `AssumedCalibration` untouched.
    #[must_use]
    pub fn apply_to_true(&self, base: &CalibrationSet) -> CalibrationSet {
        let mut out = base.clone();
        if let Some(ref mut rig) = out.wrist_stereo {
            perturb_stereo_rig(
                rig,
                self.eih_baseline_mm,
                self.eih_pitch_deg,
                self.eih_vergence_deg,
                self.eih_roll_deg,
            );
        }
        if let Some(ref mut rig) = out.external_stereo {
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
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct LaserCalibrationMismatch {
    /// Angle by which the true laser plane is turned about the camera's Y axis against the assumed
    /// one (deg).
    pub normal_tilt_deg: f64,
    /// How much farther the true laser plane lies from the optical centre of the camera than the
    /// assumed one (mm).
    pub offset_mm: f64,
}

impl LaserCalibrationMismatch {
    /// `base` with this error of the laser plane. A cell without a
    /// laser plane is returned unchanged. The result can lie behind the camera, which
    /// [`Workcell::from_cell`](crate::Workcell::from_cell) refuses.
    #[must_use]
    pub fn apply_to_set(&self, base: &CalibrationSet) -> CalibrationSet {
        let mut out = base.clone();
        let Some(plane) = base.laser_plane else {
            return out;
        };
        let rot =
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), self.normal_tilt_deg.to_radians());
        let n_orig = Vector3::from_row_slice(&plane.normal_cam);
        let n_rot = (rot * n_orig).normalize();
        out.laser_plane = Some(vg_core::LaserPlaneCalibration {
            normal_cam: [n_rot.x, n_rot.y, n_rot.z],
            offset_m: plane.offset_m + mm_to_m(self.offset_mm),
        });
        out
    }
}

#[cfg(test)]
mod motion6dof_tests {
    use super::*;

    fn wobble() -> Motion6Dof {
        Motion6Dof {
            conveyor_vx_mm_s: 15.0,
            turntable_deg_s: 6.0,
            wobble_roll_deg: 4.0,
            wobble_pitch_deg: 4.0,
            heave_amp_mm: 3.0,
            ..Motion6Dof::default()
        }
    }

    #[test]
    fn rests_at_the_initial_pose_until_start_and_moves_after() {
        let m = Motion6Dof {
            start_s: 0.5,
            ..wobble()
        };
        let p0 = Pose2D {
            x_m: 0.6,
            y_m: -0.1,
            yaw_rad: 0.3,
        };
        let a = m.table_se3_object(&p0, 0.0);
        let b = m.table_se3_object(&p0, 0.5);
        assert!((a.translation.vector - b.translation.vector).norm() < 1e-15);
        assert!((a.translation.z - 0.040).abs() < 1e-12, "{a:?}");
        assert!(
            (a.rotation
                .angle_to(&UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 0.3)))
            .abs()
                < 1e-12
        );
        let c = m.table_se3_object(&p0, 2.5);
        assert!((c.translation.x - a.translation.x - 0.030).abs() < 2e-3);
        // Wrapped in the enum, evaluation is the same function.
        let e = ObjectMotion::Rigid6Dof(m).table_se3_object(&p0, 2.5);
        assert_eq!(e, c);
    }

    #[test]
    fn tilt_stays_within_the_bound_and_the_platform_never_reaches_the_work_plane() {
        let m = wobble();
        let platform = PlatformSpec::default();
        m.validate(&platform).expect("nominal wobble is valid");
        let bound = m.max_tilt_rad();
        let p0 = Pose2D::from_mm_deg(500.0, 0.0, 0.0);
        for i in 0..4000 {
            let t = f64::from(i) * 0.005;
            let pose = m.table_se3_object(&p0, t);
            let z_axis = pose.rotation * Vector3::z();
            assert!(z_axis.z.clamp(-1.0, 1.0).acos() <= bound + 1e-9);
            for c in platform.corners_obj_m() {
                let w = pose * nalgebra::Point3::from(c);
                assert!(
                    w.z * 1e3 >= Motion6Dof::MIN_CLEARANCE_MM - 1e-9,
                    "t={t} z={}",
                    w.z
                );
            }
        }
    }

    #[test]
    fn penetrating_or_invalid_settings_are_rejected() {
        let platform = PlatformSpec::default();
        let low = Motion6Dof {
            base_height_mm: 14.0,
            ..wobble()
        };
        assert!(matches!(
            low.validate(&platform),
            Err(MotionValidationError::PlatformPenetration { .. })
        ));
        let nan = Motion6Dof {
            turntable_deg_s: f64::NAN,
            ..wobble()
        };
        assert_eq!(
            nan.validate(&platform),
            Err(MotionValidationError::Motion {
                field: "turntable_deg_s",
                rule: "must be finite",
            })
        );
        let backwards = Motion6Dof {
            ramp_s: -1.0,
            ..wobble()
        };
        let refused = backwards.validate(&platform).unwrap_err();
        assert_eq!(refused.to_string(), "ramp_s must be >= 0 s");
    }

    #[test]
    fn rigid_variant_round_trips_through_serde() {
        let m = ObjectMotion::Rigid6Dof(wobble());
        let text = serde_json::to_string(&m).unwrap();
        assert!(text.contains("\"type\":\"rigid6_dof\"") || text.contains("rigid"));
        let back: ObjectMotion = serde_json::from_str(&text).unwrap();
        assert_eq!(back, m);
    }
}
