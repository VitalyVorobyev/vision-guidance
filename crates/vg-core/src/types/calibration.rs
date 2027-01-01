//! What is known about the cell: cameras, stereo pairs, laser plane, table and their
//! uncertainties, with the true and the assumed values as separate types.

use etendue_core::calibration::CameraParams;
use nalgebra::Isometry3;
use serde::{Deserialize, Serialize};

use crate::calibration_covariance::{CalibrationCovariance, RobotUncertainty};

/// Logical camera identifier.
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(tag = "kind", content = "name", rename_all = "snake_case")]
pub enum CameraId {
    /// Camera mounted on the robot's tool link.
    EyeInHand,
    /// Left camera of the robot-mounted stereo rig, on the robot's tool link.
    EyeInHandLeft,
    /// Right camera of the robot-mounted stereo rig, on the robot's tool link.
    EyeInHandRight,
    /// Fixed overhead workcell camera in `world`.
    External,
    /// Left camera of the fixed overhead stereo rig in `world`.
    ExternalLeft,
    /// Right camera of the fixed overhead stereo rig in `world`.
    ExternalRight,
    /// Named auxiliary camera.
    Named(String),
}

/// Active calibrated stereo rig configuration across guidance tasks.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum StereoRigMode {
    /// One camera on the wrist and one overhead.
    #[default]
    Mono,
    /// A calibrated stereo pair on the wrist and one camera overhead.
    WristStereo,
    /// One camera on the wrist and a calibrated stereo pair overhead.
    CeilingStereo,
    /// Calibrated stereo pairs on the wrist and overhead.
    DualStereo,
}

impl StereoRigMode {
    /// Whether the robot-mounted wrist stereo rig is active.
    #[must_use]
    pub const fn has_wrist_stereo(self) -> bool {
        matches!(self, Self::WristStereo | Self::DualStereo)
    }

    /// Whether the overhead ceiling stereo rig is active.
    #[must_use]
    pub const fn has_ceiling_stereo(self) -> bool {
        matches!(self, Self::CeilingStereo | Self::DualStereo)
    }
}

fn default_pixel_noise_floor() -> f64 {
    0.15
}

fn default_eih_pos_sigma() -> f64 {
    0.15
}

fn default_eih_rot_sigma() -> f64 {
    0.05
}

fn default_table_z_sigma() -> f64 {
    0.20
}

/// Prior calibration uncertainty model (noise floors & hand-eye SE(3) 1-sigma bounds).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct CalibrationUncertainty {
    /// Minimum pixel localization 1-sigma noise floor (px).
    #[serde(default = "default_pixel_noise_floor")]
    pub pixel_noise_floor_px: f64,
    /// Assumed eye-in-hand translation uncertainty 1-sigma per axis (mm).
    #[serde(default = "default_eih_pos_sigma")]
    pub eih_pos_sigma_mm: f64,
    /// Assumed eye-in-hand rotation uncertainty 1-sigma (deg).
    #[serde(default = "default_eih_rot_sigma")]
    pub eih_rot_sigma_deg: f64,
    /// Assumed worktable plane Z uncertainty 1-sigma (mm).
    #[serde(default = "default_table_z_sigma")]
    pub table_z_sigma_mm: f64,
    /// Optional focal-length calibration 1-sigma uncertainty (px, `F9`). Default `0.0`.
    #[serde(default)]
    pub focal_sigma_px: f64,
    /// Optional principal-point calibration 1-sigma uncertainty (px, `F9`). Default `0.0`.
    #[serde(default)]
    pub principal_sigma_px: f64,
}

impl Default for CalibrationUncertainty {
    fn default() -> Self {
        Self {
            pixel_noise_floor_px: default_pixel_noise_floor(),
            eih_pos_sigma_mm: default_eih_pos_sigma(),
            eih_rot_sigma_deg: default_eih_rot_sigma(),
            table_z_sigma_mm: default_table_z_sigma(),
            focal_sigma_px: 0.0,
            principal_sigma_px: 0.0,
        }
    }
}

/// Calibrated laser light-sheet plane `n · X_cam + offset_m = 0` in the eye-in-hand camera frame.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LaserPlaneCalibration {
    /// Unit normal vector expressed in the eye-in-hand camera frame (pointing from sheet toward camera).
    pub normal_cam: [f64; 3],
    /// Distance from camera optical centre to the laser sheet in SI metres (`> 0`).
    pub offset_m: f64,
}

impl Default for LaserPlaneCalibration {
    fn default() -> Self {
        // ~35 deg triangulation angle between camera optical axis and laser light sheet,
        // intersecting X_cam = +18 mm ahead of TCP at nominal Z_cam = 0.35 m.
        let nx = -35.0_f64.to_radians().cos();
        let nz = -35.0_f64.to_radians().sin();
        let offset_m = -(nx * 0.018 + nz * 0.35);
        Self {
            normal_cam: [nx, 0.0, nz],
            offset_m,
        }
    }
}

fn default_stereo_baseline_sigma_mm() -> f64 {
    0.05
}

fn default_stereo_vergence_sigma_deg() -> f64 {
    0.02
}

/// Calibrated two-camera stereo rig bundle (left/right intrinsics, mount poses, and `left_se3_right`).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StereoRigCalibration {
    /// Left camera calibration (`parent_se3_camera` in rig's parent frame: the robot's tool link or `world`).
    pub left: CameraCalibration,
    /// Right camera calibration (`parent_se3_camera` in rig's parent frame).
    pub right: CameraCalibration,
    /// Calibrated relative extrinsics `left_se3_right` (maps points from right camera into left camera, SI metres).
    pub left_se3_right: Isometry3<f64>,
    /// Assumed 1-sigma stereo baseline calibration uncertainty (mm).
    #[serde(default = "default_stereo_baseline_sigma_mm")]
    pub baseline_sigma_mm: f64,
    /// Assumed 1-sigma stereo vergence/extrinsic angular uncertainty (deg).
    #[serde(default = "default_stereo_vergence_sigma_deg")]
    pub vergence_sigma_deg: f64,
}

impl StereoRigCalibration {
    /// Nominal physical stereo baseline between optical centres (SI metres).
    #[must_use]
    pub fn baseline_m(&self) -> f64 {
        self.left_se3_right.translation.vector.norm()
    }
}

/// Calibration parameters for one camera and its parent mount.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CameraCalibration {
    /// Intrinsic + distortion + sensor model (`vision-calibration-core`).
    pub params: CameraParams,
    /// Image resolution `[width, height]`.
    pub resolution: [u32; 2],
    /// Pose of camera in its parent frame (the robot's tool link for eye-in-hand, `world` for external).
    pub parent_se3_camera: Isometry3<f64>,
}

/// Complete calibration bundle for the monocular and calibrated stereo workcell.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CalibrationSet {
    /// Robot-mounted eye-in-hand camera calibration.
    pub eye_in_hand: CameraCalibration,
    /// Overhead external camera calibration.
    pub external: CameraCalibration,
    /// Optional robot-mounted wrist stereo rig calibration (`rig_eih`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stereo_eih: Option<StereoRigCalibration>,
    /// Optional overhead ceiling stereo rig calibration (`rig_ext`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stereo_ext: Option<StereoRigCalibration>,
    /// Worktable plane pose in world (`world_se3_table`, metres).
    pub world_se3_table: Isometry3<f64>,
    /// Calibration uncertainty priors (noise floor, hand-eye SE(3) sigma).
    #[serde(default)]
    pub uncertainty: CalibrationUncertainty,
    /// Covariance of the constant calibration errors with all correlations; `None` when not
    /// known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub calibration_covariance: Option<CalibrationCovariance>,
    /// Errors of the robot itself; `None` when not known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub robot_uncertainty: Option<RobotUncertainty>,
    /// Calibrated eye-in-hand laser light sheet (`n · X_cam + offset_m = 0`); `None` for a cell
    /// without a calibrated laser.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub laser_plane: Option<LaserPlaneCalibration>,
    /// Semantic provenance label (e.g., `"true-sim-v1"` or `"assumed-nominal-v1"`).
    pub version: String,
}

/// Ground-truth calibration used **strictly** by the simulator and independent evaluator.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TrueCalibration(CalibrationSet);

impl TrueCalibration {
    /// Wrap a ground-truth calibration bundle.
    #[must_use]
    pub const fn new(inner: CalibrationSet) -> Self {
        Self(inner)
    }

    /// Borrow the underlying calibration bundle (only for simulator / evaluator).
    #[must_use]
    pub const fn inner(&self) -> &CalibrationSet {
        &self.0
    }
}

/// Assumed calibration provided to perception and control (may contain deliberate mismatch).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AssumedCalibration(CalibrationSet);

impl AssumedCalibration {
    /// Wrap an assumed calibration bundle.
    #[must_use]
    pub const fn new(inner: CalibrationSet) -> Self {
        Self(inner)
    }

    /// Borrow the assumed calibration bundle.
    #[must_use]
    pub const fn inner(&self) -> &CalibrationSet {
        &self.0
    }
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{DistortionParams, FxFyCxCy, ProjectionParams, SensorParams};

    use super::*;
    use crate::types::PointSetObservation;

    #[test]
    fn stereo_rig_contracts_roundtrip_and_preserve_legacy_json() {
        assert!(!StereoRigMode::Mono.has_wrist_stereo());
        assert!(!StereoRigMode::Mono.has_ceiling_stereo());
        assert!(StereoRigMode::WristStereo.has_wrist_stereo());
        assert!(!StereoRigMode::WristStereo.has_ceiling_stereo());
        assert!(!StereoRigMode::CeilingStereo.has_wrist_stereo());
        assert!(StereoRigMode::CeilingStereo.has_ceiling_stereo());
        assert!(StereoRigMode::DualStereo.has_wrist_stereo());
        assert!(StereoRigMode::DualStereo.has_ceiling_stereo());

        let cam = CameraCalibration {
            params: CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 520.0,
                    fy: 520.0,
                    cx: 160.0,
                    cy: 120.0,
                },
            ),
            resolution: [320, 240],
            parent_se3_camera: Isometry3::identity(),
        };
        let rig = StereoRigCalibration {
            left: cam.clone(),
            right: CameraCalibration {
                parent_se3_camera: Isometry3::translation(0.08, 0.0, 0.0),
                ..cam
            },
            left_se3_right: Isometry3::translation(0.08, 0.0, 0.0),
            baseline_sigma_mm: 0.05,
            vergence_sigma_deg: 0.02,
        };
        assert!((rig.baseline_m() - 0.08).abs() < 1e-12);
        let json = serde_json::to_string(&rig).unwrap();
        let back: StereoRigCalibration = serde_json::from_str(&json).unwrap();
        assert!((back.baseline_m() - 0.08).abs() < 1e-12);

        // Legacy PointSetObservation JSON without stereo depth/normal still parses.
        let legacy_pts = serde_json::json!({
            "object_points_m": [[0.0, 0.0, 0.0]],
            "observed_pixels": [[160.0, 120.0]],
            "goal_pixels": [[160.0, 120.0]]
        });
        let pts: PointSetObservation = serde_json::from_value(legacy_pts).unwrap();
        assert!(pts.feature_depths_m.is_none());
        assert!(pts.surface_normal_cam.is_none());
    }

    #[test]
    fn a_calibration_file_without_a_laser_plane_has_none() {
        let camera = r#"{"params":{"projection":{"type":"pinhole"},"distortion":{"type":"none"},
            "sensor":{"type":"identity"},
            "intrinsics":{"fx":1000.0,"fy":1000.0,"cx":320.0,"cy":240.0}},
            "resolution":[640,480],
            "parent_se3_camera":{"rotation":[0.0,0.0,0.0,1.0],"translation":[0.0,0.0,0.0]}}"#;
        let file = format!(
            r#"{{"eye_in_hand":{camera},"external":{camera},
            "world_se3_table":{{"rotation":[0.0,0.0,0.0,1.0],"translation":[0.0,0.0,0.0]}},
            "version":"no-laser"}}"#
        );
        let set: CalibrationSet = serde_json::from_str(&file).unwrap();
        let again = serde_json::to_value(&set).unwrap();
        assert!(again.get("laser_plane").is_none(), "{again}");

        // A file that has one keeps it.
        let plane = r#""laser_plane":{"normal_cam":[1.0,0.0,0.0],"offset_m":0.05},"version""#;
        let file = file.replace(r#""version""#, plane);
        let set: CalibrationSet = serde_json::from_str(&file).unwrap();
        let again = serde_json::to_value(&set).unwrap();
        assert_eq!(again["laser_plane"]["offset_m"], 0.05);
    }
}
