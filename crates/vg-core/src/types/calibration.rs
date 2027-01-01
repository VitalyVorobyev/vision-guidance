//! What is known about the cell: cameras, stereo pairs, laser plane, table and their
//! uncertainties, with the true and the assumed values as separate types.

use etendue_core::calibration::CameraParams;
use nalgebra::Isometry3;
use serde::{Deserialize, Serialize};
use thiserror::Error;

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

/// Role of a calibrated item, named like the `roles` of a cell file.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CalibrationRole {
    /// The camera on the robot's tool link.
    WristCamera,
    /// The fixed camera.
    ExternalCamera,
    /// The stereo pair on the robot's tool link.
    WristStereo,
    /// The fixed stereo pair.
    ExternalStereo,
    /// The plane of the laser light, in the frame of the wrist camera.
    LaserPlane,
    /// The plane on which the part lies.
    Table,
}

impl CalibrationRole {
    /// The role in words, for a message.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::WristCamera => "wrist camera",
            Self::ExternalCamera => "external camera",
            Self::WristStereo => "wrist stereo pair",
            Self::ExternalStereo => "external stereo pair",
            Self::LaserPlane => "laser plane",
            Self::Table => "table",
        }
    }
}

/// A function needs an item that the calibration does not have. Nothing takes its place.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Error)]
#[error("the calibration has no {}", .role.name())]
pub struct MissingRole {
    /// The role that nothing fills.
    pub role: CalibrationRole,
}

/// What is known about the sensors of a cell and its table. Every role is optional: a program
/// states what it has, and a function that needs more returns [`MissingRole`].
///
/// A file with a field of another name is refused, because a camera under a wrong name would
/// otherwise count as missing.
///
/// A cell with one camera on the wrist and a table:
///
/// ```
/// use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
/// use vg_core::{
///     AssumedCalibration, CalibrationRole, CalibrationSet, CalibrationUncertainty,
///     CameraCalibration,
/// };
/// # use etendue_core::calibration::{
/// #     CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
/// # };
///
/// let camera = CameraCalibration {
///     params: CameraParams::new(
///         ProjectionParams::Pinhole,
///         DistortionParams::None,
///         SensorParams::Identity,
///         FxFyCxCy { fx: 1200.0, fy: 1200.0, cx: 640.0, cy: 480.0 }, // px
///     ),
///     resolution: [1280, 960],
///     // The camera sits 60 mm in front of the flange and looks along its +Z.
///     parent_se3_camera: Isometry3::translation(0.0, 0.0, 0.06),
/// };
/// let uncertainty = CalibrationUncertainty {
///     eih_pos_sigma_mm: 0.4,
///     eih_rot_sigma_deg: 0.08,
///     ..CalibrationUncertainty::default()
/// };
/// let calibration = AssumedCalibration::new(
///     CalibrationSet::new("bench 3", uncertainty)
///         .with_wrist_camera(camera)
///         .with_table(Isometry3::translation(0.45, 0.0, 0.02)),
/// );
///
/// assert!(calibration.wrist_camera().is_ok());
/// let missing = calibration.external_camera().unwrap_err();
/// assert_eq!(missing.role, CalibrationRole::ExternalCamera);
/// assert_eq!(missing.to_string(), "the calibration has no external camera");
/// ```
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CalibrationSet {
    /// Camera on the robot's tool link.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wrist_camera: Option<CameraCalibration>,
    /// Fixed camera.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub external_camera: Option<CameraCalibration>,
    /// Stereo pair on the robot's tool link.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wrist_stereo: Option<StereoRigCalibration>,
    /// Fixed stereo pair.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub external_stereo: Option<StereoRigCalibration>,
    /// Pose of the table in the world (`world_se3_table`, metres); its plane is `z = 0`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub world_se3_table: Option<Isometry3<f64>>,
    /// Calibration uncertainty priors (noise floor, hand-eye SE(3) sigma). It holds a value also
    /// for a role that is missing; only functions that need the role read it.
    #[serde(default)]
    pub uncertainty: CalibrationUncertainty,
    /// Covariance of the constant calibration errors with all correlations; `None` when not
    /// known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub calibration_covariance: Option<CalibrationCovariance>,
    /// Errors of the robot itself; `None` when not known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub robot_uncertainty: Option<RobotUncertainty>,
    /// Plane of the laser light in the frame of the wrist camera (`n · X_cam + offset_m = 0`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub laser_plane: Option<LaserPlaneCalibration>,
    /// Semantic provenance label (e.g., `"true-sim-v1"` or `"assumed-nominal-v1"`).
    pub version: String,
}

impl CalibrationSet {
    /// A calibration without any role. Add what the cell has with the `with_` methods.
    #[must_use]
    pub fn new(version: impl Into<String>, uncertainty: CalibrationUncertainty) -> Self {
        Self {
            wrist_camera: None,
            external_camera: None,
            wrist_stereo: None,
            external_stereo: None,
            world_se3_table: None,
            uncertainty,
            calibration_covariance: None,
            robot_uncertainty: None,
            laser_plane: None,
            version: version.into(),
        }
    }

    /// Adds the camera on the robot's tool link.
    #[must_use]
    pub fn with_wrist_camera(mut self, camera: CameraCalibration) -> Self {
        self.wrist_camera = Some(camera);
        self
    }

    /// Adds the fixed camera.
    #[must_use]
    pub fn with_external_camera(mut self, camera: CameraCalibration) -> Self {
        self.external_camera = Some(camera);
        self
    }

    /// Adds the stereo pair on the robot's tool link.
    #[must_use]
    pub fn with_wrist_stereo(mut self, rig: StereoRigCalibration) -> Self {
        self.wrist_stereo = Some(rig);
        self
    }

    /// Adds the fixed stereo pair.
    #[must_use]
    pub fn with_external_stereo(mut self, rig: StereoRigCalibration) -> Self {
        self.external_stereo = Some(rig);
        self
    }

    /// Adds the plane of the laser light, in the frame of the wrist camera.
    #[must_use]
    pub fn with_laser_plane(mut self, plane: LaserPlaneCalibration) -> Self {
        self.laser_plane = Some(plane);
        self
    }

    /// Adds the table, by its pose in the world (metres).
    #[must_use]
    pub fn with_table(mut self, world_se3_table: Isometry3<f64>) -> Self {
        self.world_se3_table = Some(world_se3_table);
        self
    }

    /// The camera on the robot's tool link.
    ///
    /// # Errors
    /// [`MissingRole`] without one.
    pub fn wrist_camera(&self) -> Result<&CameraCalibration, MissingRole> {
        filled(self.wrist_camera.as_ref(), CalibrationRole::WristCamera)
    }

    /// The fixed camera.
    ///
    /// # Errors
    /// [`MissingRole`] without one.
    pub fn external_camera(&self) -> Result<&CameraCalibration, MissingRole> {
        filled(
            self.external_camera.as_ref(),
            CalibrationRole::ExternalCamera,
        )
    }

    /// The stereo pair on the robot's tool link.
    ///
    /// # Errors
    /// [`MissingRole`] without one.
    pub fn wrist_stereo(&self) -> Result<&StereoRigCalibration, MissingRole> {
        filled(self.wrist_stereo.as_ref(), CalibrationRole::WristStereo)
    }

    /// The fixed stereo pair.
    ///
    /// # Errors
    /// [`MissingRole`] without one.
    pub fn external_stereo(&self) -> Result<&StereoRigCalibration, MissingRole> {
        filled(
            self.external_stereo.as_ref(),
            CalibrationRole::ExternalStereo,
        )
    }

    /// The plane of the laser light, in the frame of the wrist camera.
    ///
    /// # Errors
    /// [`MissingRole`] without one.
    pub fn laser_plane(&self) -> Result<&LaserPlaneCalibration, MissingRole> {
        filled(self.laser_plane.as_ref(), CalibrationRole::LaserPlane)
    }

    /// The pose of the table in the world (metres).
    ///
    /// # Errors
    /// [`MissingRole`] without a table.
    pub fn world_se3_table(&self) -> Result<&Isometry3<f64>, MissingRole> {
        filled(self.world_se3_table.as_ref(), CalibrationRole::Table)
    }
}

fn filled<T>(item: Option<&T>, role: CalibrationRole) -> Result<&T, MissingRole> {
    item.ok_or(MissingRole { role })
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

    /// [`CalibrationSet::wrist_camera`].
    ///
    /// # Errors
    /// [`MissingRole`] if the calibration does not have it.
    pub fn wrist_camera(&self) -> Result<&CameraCalibration, MissingRole> {
        self.0.wrist_camera()
    }

    /// [`CalibrationSet::external_camera`].
    ///
    /// # Errors
    /// [`MissingRole`] if the calibration does not have it.
    pub fn external_camera(&self) -> Result<&CameraCalibration, MissingRole> {
        self.0.external_camera()
    }

    /// [`CalibrationSet::wrist_stereo`].
    ///
    /// # Errors
    /// [`MissingRole`] if the calibration does not have it.
    pub fn wrist_stereo(&self) -> Result<&StereoRigCalibration, MissingRole> {
        self.0.wrist_stereo()
    }

    /// [`CalibrationSet::external_stereo`].
    ///
    /// # Errors
    /// [`MissingRole`] if the calibration does not have it.
    pub fn external_stereo(&self) -> Result<&StereoRigCalibration, MissingRole> {
        self.0.external_stereo()
    }

    /// [`CalibrationSet::laser_plane`].
    ///
    /// # Errors
    /// [`MissingRole`] if the calibration does not have it.
    pub fn laser_plane(&self) -> Result<&LaserPlaneCalibration, MissingRole> {
        self.0.laser_plane()
    }

    /// [`CalibrationSet::world_se3_table`].
    ///
    /// # Errors
    /// [`MissingRole`] if the calibration does not have it.
    pub fn world_se3_table(&self) -> Result<&Isometry3<f64>, MissingRole> {
        self.0.world_se3_table()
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
            r#"{{"wrist_camera":{camera},"external_camera":{camera},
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

    fn camera() -> CameraCalibration {
        CameraCalibration {
            params: etendue_core::calibration::CameraParams::new(
                etendue_core::calibration::ProjectionParams::Pinhole,
                etendue_core::calibration::DistortionParams::None,
                etendue_core::calibration::SensorParams::Identity,
                etendue_core::calibration::FxFyCxCy {
                    fx: 1000.0,
                    fy: 1000.0,
                    cx: 320.0,
                    cy: 240.0,
                },
            ),
            resolution: [640, 480],
            parent_se3_camera: Isometry3::identity(),
        }
    }

    fn pair() -> StereoRigCalibration {
        let left_se3_right = Isometry3::translation(0.08, 0.0, 0.0);
        StereoRigCalibration {
            left: camera(),
            right: camera(),
            left_se3_right,
            baseline_sigma_mm: default_stereo_baseline_sigma_mm(),
            vergence_sigma_deg: default_stereo_vergence_sigma_deg(),
        }
    }

    fn nothing() -> CalibrationSet {
        CalibrationSet::new("test", CalibrationUncertainty::default())
    }

    /// A calibration with only `role`.
    fn only(role: CalibrationRole) -> CalibrationSet {
        match role {
            CalibrationRole::WristCamera => nothing().with_wrist_camera(camera()),
            CalibrationRole::ExternalCamera => nothing().with_external_camera(camera()),
            CalibrationRole::WristStereo => nothing().with_wrist_stereo(pair()),
            CalibrationRole::ExternalStereo => nothing().with_external_stereo(pair()),
            CalibrationRole::LaserPlane => {
                nothing().with_laser_plane(LaserPlaneCalibration::default())
            }
            CalibrationRole::Table => nothing().with_table(Isometry3::identity()),
        }
    }

    /// Every role with its field in a file, and with what its accessor returns for `set`.
    fn roles(set: &CalibrationSet) -> [(CalibrationRole, &'static str, Option<MissingRole>); 6] {
        [
            (
                CalibrationRole::WristCamera,
                "wrist_camera",
                set.wrist_camera().err(),
            ),
            (
                CalibrationRole::ExternalCamera,
                "external_camera",
                set.external_camera().err(),
            ),
            (
                CalibrationRole::WristStereo,
                "wrist_stereo",
                set.wrist_stereo().err(),
            ),
            (
                CalibrationRole::ExternalStereo,
                "external_stereo",
                set.external_stereo().err(),
            ),
            (
                CalibrationRole::LaserPlane,
                "laser_plane",
                set.laser_plane().err(),
            ),
            (
                CalibrationRole::Table,
                "world_se3_table",
                set.world_se3_table().err(),
            ),
        ]
    }

    #[test]
    fn a_missing_role_is_named_and_a_role_that_is_there_is_returned() {
        let texts = roles(&nothing()).map(|(role, _, missing)| {
            let missing = missing.unwrap();
            assert_eq!(missing.role, role);
            missing.to_string()
        });
        assert_eq!(
            texts,
            [
                "the calibration has no wrist camera",
                "the calibration has no external camera",
                "the calibration has no wrist stereo pair",
                "the calibration has no external stereo pair",
                "the calibration has no laser plane",
                "the calibration has no table",
            ]
        );
        for (there, ..) in roles(&nothing()) {
            for (role, _, missing) in roles(&only(there)) {
                assert_eq!(missing.is_none(), role == there, "{role:?} of {there:?}");
            }
        }
    }

    #[test]
    fn a_file_holds_the_roles_that_are_there_and_no_others() {
        for (there, field, _) in roles(&nothing()) {
            let file = serde_json::to_value(only(there)).unwrap();
            for (role, other, _) in roles(&nothing()) {
                assert_eq!(file.get(other).is_some(), role == there, "{other}: {file}");
            }
            let back: CalibrationSet = serde_json::from_value(file.clone()).unwrap();
            assert_eq!(serde_json::to_value(&back).unwrap(), file, "{field}");
            for (role, _, missing) in roles(&back) {
                assert_eq!(missing.is_none(), role == there, "{role:?} of {there:?}");
            }
        }
    }

    /// The camera of a file with the names of an earlier version must not count as missing.
    #[test]
    fn a_field_of_another_name_is_refused() {
        let mut file = serde_json::to_value(only(CalibrationRole::WristCamera)).unwrap();
        let fields = file.as_object_mut().unwrap();
        let camera = fields.remove("wrist_camera").unwrap();
        fields.insert("eye_in_hand".to_owned(), camera);
        let refused = serde_json::from_value::<CalibrationSet>(file).unwrap_err();
        assert!(refused.to_string().contains("`eye_in_hand`"), "{refused}");
    }

    /// A covariance asks for the camera that the measurement comes from.
    #[test]
    fn the_covariance_of_a_measurement_names_the_camera_that_is_missing() {
        use crate::{CoreError, Jacobian, Observer};
        for (observer, role) in [
            (Observer::WristCamera, CalibrationRole::WristCamera),
            (Observer::WristLaser, CalibrationRole::WristCamera),
            (Observer::ExternalCamera, CalibrationRole::ExternalCamera),
            (Observer::WristStereoLeft, CalibrationRole::WristStereo),
            (Observer::WristStereoRight, CalibrationRole::WristStereo),
        ] {
            let seen = nothing().covariance_seen_by::<1>(observer, |_| Jacobian::<1>::zeros(6));
            match seen {
                Err(CoreError::MissingRole(missing)) => assert_eq!(missing.role, role),
                other => panic!("{observer:?}: {other:?}"),
            }
        }
    }
}
