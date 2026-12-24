//! Shared domain contracts: fidelity tiers, calibration isolation newtypes,
//! observation envelopes, controller commands, task errors, and experiment logs.

use crate::calibration_covariance::{CalibrationCovariance, RobotUncertainty};
use etendue_core::calibration::CameraParams;
use nalgebra::{Isometry3, Matrix6, Point2, Vector3};
use serde::{Deserialize, Serialize};

use crate::cell_id::{CellId, FileContent};

/// Evidence fidelity tier attached to every run and metric table entry.
///
/// The five tiers are defined in `docs/dev/adr/0008-fidelity-vocabulary.md`. Closed-loop
/// runs in this workspace are [`Self::Analytical`] or [`Self::SyntheticImage`]; tier C exists
/// as offline datasets.
/// The tier describes where the *observations* came from; it says nothing about whether a
/// learned model was involved. A replay manifest (`vg_eval::ReplayDatasetManifest`) is an
/// ingestion format that can carry tier B, C or R data; it is not a tier.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum FidelityTier {
    /// Tier A — analytical: exact projected features with controlled synthetic perturbations;
    /// no image is formed.
    Analytical,
    /// Tier B — synthetic image: fast rasterised grayscale images (SDF blur, seeded sensor
    /// noise, procedural texture/glare) processed by the real perception operators.
    SyntheticImage,
    /// Tier C — physically rendered: images from an offline physically based renderer.
    /// Offline Blender Cycles datasets, replayed open loop; never closed loop so far.
    PhysicallyRendered,
    /// Tier R — replayed real: recorded real camera/robot streams replayed offline.
    ///
    /// The ingestion path exists; see `docs/dev/status.md` for what has been processed.
    ReplayedReal,
    /// Tier L — live hardware: a physical cell in the loop. Not implemented; kept out of CI.
    LivePhysical,
}

impl FidelityTier {
    /// Single-letter tier code used in documentation and reports (`A`, `B`, `C`, `R`, `L`).
    #[must_use]
    pub const fn code(self) -> char {
        match self {
            Self::Analytical => 'A',
            Self::SyntheticImage => 'B',
            Self::PhysicallyRendered => 'C',
            Self::ReplayedReal => 'R',
            Self::LivePhysical => 'L',
        }
    }
}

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

/// Instantaneous binocular vs asymmetric single-eye operating state for stereo tracking.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StereoEyeMode {
    /// Both left and right eyes contribute matched 3D observations.
    #[default]
    Binocular,
    /// Glare/occlusion fallback: only the left eye tracks cleanly on the last verified plane.
    LeftOnly,
    /// Glare/occlusion fallback: only the right eye tracks cleanly on the last verified plane.
    RightOnly,
}

/// What the pitch check of a stereo pair says about one image pair: is one camera turned about
/// the baseline? It says nothing about vergence, baseline and roll (ADR 0013).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StereoPitchVerdict {
    /// The pair could not show a pitch error: no judgement, and no evidence of a good rig.
    #[default]
    NotChecked,
    /// The pair would have shown a pitch error that matters, and did not.
    InOrder,
    /// The two edges differ as after a pitch error.
    Fault,
}

/// Explicit validity status of an observation envelope.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ObservationStatus {
    /// Delivered on time with valid feature support.
    Valid,
    /// Valid measurement that arrived after a simulated transport/compute delay.
    Delayed,
    /// Measurement age exceeded the controller freshness threshold.
    Stale,
    /// Frame dropped or feature tracking failed.
    Lost,
    /// Multiple competing geometric hypotheses / ambiguous corner or branch.
    Ambiguous,
    /// Target features fell outside the camera frustum or border margin.
    OutOfView,
}

impl ObservationStatus {
    /// Whether this status carries usable feedback (`Valid` or `Delayed`).
    #[must_use]
    pub const fn is_usable(self) -> bool {
        matches!(self, Self::Valid | Self::Delayed)
    }
}

/// Staged observation latency breakdown from exposure through transport.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ObservationTimings {
    /// Camera integration / exposure duration (s).
    #[serde(default)]
    pub exposure_s: f64,
    /// Sensor readout and frame transfer duration (s).
    #[serde(default)]
    pub readout_s: f64,
    /// Perception / tracking inference duration (s).
    #[serde(default)]
    pub inference_s: f64,
    /// Transport / IPC delivery duration to controller (s).
    #[serde(default)]
    pub transport_s: f64,
}

impl ObservationTimings {
    /// Sum of post-capture pipeline stages (half exposure + readout + inference + transport).
    #[must_use]
    pub fn total_delay_s(&self) -> f64 {
        0.5 * self.exposure_s + self.readout_s + self.inference_s + self.transport_s
    }
}

/// Timestamped observation wrapper carrying exposure-time camera pose and quality.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ObservationEnvelope<T> {
    /// Monotonic frame sequence number.
    pub seq: u64,
    /// Originating sensor.
    pub camera_id: CameraId,
    /// Simulated exposure capture timestamp (seconds).
    pub capture_time_s: f64,
    /// Simulated delivery timestamp when perception output reached the controller (seconds).
    pub arrival_time_s: f64,
    /// Coordinate frame identifier (`"world"`, `"cam_eih"`, etc.).
    pub frame_id: String,
    /// Assumed camera pose in world at `capture_time_s` (never true ground truth!).
    pub assumed_world_se3_camera_at_capture: Isometry3<f64>,
    /// Scalar quality score in `[0.0, 1.0]`.
    pub quality: f64,
    /// Explicit observation status.
    pub status: ObservationStatus,
    /// Breakdown of exposure, readout, inference, and transport latency.
    #[serde(default)]
    pub timings: ObservationTimings,
    /// Typed observation payload; `None` when lost or out of view.
    pub payload: Option<T>,
}

/// Lifecycle of a model-based 3D object track (G7).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ObjectTrackState {
    /// Cold-start detection result (global search), not yet refined by tracking.
    #[default]
    Detecting,
    /// Healthy edge-based tracking.
    Tracked,
    /// Tracking with few inliers or a high residual: usable with inflated covariance.
    Degraded,
    /// Track lost; the next frame goes back to detection.
    Lost,
}

impl ObjectTrackState {
    /// Whether the pose may drive control.
    #[must_use]
    pub const fn is_usable(self) -> bool {
        matches!(self, Self::Detecting | Self::Tracked | Self::Degraded)
    }
}

/// 6-DoF pose of a known 3D workpiece model measured in one camera frame (G7).
///
/// Covariance convention: a left perturbation in the camera frame,
/// `p_true = p̂ + δp`, `R_true = Exp(δθ)·R̂`, with tangent order `[δp (m); δθ (rad)]`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ObjectPoseObservation {
    /// Which model was fitted.
    pub object_id: crate::workpiece::WorkpieceRef,
    /// Estimated `camera_se3_object`.
    pub camera_se3_object: Isometry3<f64>,
    /// 6×6 covariance of `[δp; δθ]` in the camera frame (m², rad²). Serialized as six rows.
    #[serde(with = "matrix6_rows")]
    pub covariance: Matrix6<f64>,
    /// Share of sampled model edge points with an accepted image match.
    pub inlier_ratio: f64,
    /// Robust RMS of inlier residuals along the edge normals (px).
    pub residual_px: f64,
    /// Number of visible model edge samples searched.
    pub n_samples: usize,
    /// Index of the symmetry transform the estimate was resolved to (`0` without symmetry).
    pub symmetry_index: u32,
    /// Track state of the producing tracker.
    pub track_state: ObjectTrackState,
}

/// Serde form of a [`Matrix6`] as six rows of six values (`[[f64; 6]; 6]`, row-major), the
/// JSON shape of [`ObjectPoseObservation::covariance`].
mod matrix6_rows {
    use nalgebra::Matrix6;
    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    pub(super) fn serialize<S: Serializer>(m: &Matrix6<f64>, s: S) -> Result<S::Ok, S::Error> {
        let rows: [[f64; 6]; 6] = std::array::from_fn(|r| std::array::from_fn(|c| m[(r, c)]));
        rows.serialize(s)
    }

    pub(super) fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<Matrix6<f64>, D::Error> {
        let rows = <[[f64; 6]; 6]>::deserialize(d)?;
        Ok(Matrix6::from_fn(|r, c| rows[r][c]))
    }
}

/// Coplanar or 3D point-feature observation used by PBVS/IBVS/Hybrid 2.5D guidance.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PointSetObservation {
    /// Feature coordinates in the target/object frame (metres, `z = 0`).
    pub object_points_m: Vec<[f64; 3]>,
    /// Observed pixel coordinates `[u, v]` (integer pixel-centre convention).
    pub observed_pixels: Vec<[f64; 2]>,
    /// Desired goal pixel coordinates `[u*, v*]` for IBVS.
    pub goal_pixels: Vec<[f64; 2]>,
    /// Optional per-feature measured depths in the active camera frame (metres), matching `observed_pixels`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feature_depths_m: Option<Vec<f64>>,
    /// Optional outward unit surface normal expressed in the active camera frame.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub surface_normal_cam: Option<[f64; 3]>,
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

/// How a [`SeamPoint`] was found.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SeamPointBasis {
    /// Seen directly in the profile: the corner of a fillet, the root of a lap step.
    Measured,
    /// Placed on the seam line with a direction of the seam: a groove.
    WithDirection,
}

/// A point of the seam at the height of the surface.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SeamPoint {
    /// The point in world metres.
    pub point_world_m: [f64; 3],
    /// 1-sigma uncertainty `[sx, sy, sz]` (mm): image noise, hand-eye calibration and, for
    /// [`SeamPointBasis::WithDirection`], the direction.
    pub pos_sigma_mm: [f64; 3],
    /// How the point was found.
    pub basis: SeamPointBasis,
}

/// Where the follower's direction of travel comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SeamDirectionSource {
    /// Declared by the task, not measured: the camera's x axis when tracking started.
    StatedDirection,
    /// Fitted to the lit points.
    Measured,
}

/// A measured direction of the seam.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SeamDirection {
    /// Unit direction of travel in the world frame.
    pub direction_world: [f64; 3],
    /// 1-sigma angle error (deg), to the side or in height, whichever is larger: the scatter of the
    /// points that it was fitted to and the unknown curvature of the seam. An error of the calibration
    /// (camera mount, laser plane) and a moving part are not in it: they shift neighbouring points
    /// alike, so the scatter does not show them.
    pub sigma_deg: f64,
    /// Profiles that it was fitted to.
    pub samples: usize,
    /// Profiles left out as outliers.
    pub dropped: usize,
}

/// Right-handed frame of the seam on the surface, unit vectors in the world frame.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SeamFrame {
    /// Direction of travel along the seam.
    pub tangent_world: [f64; 3],
    /// Outward surface normal.
    pub normal_world: [f64; 3],
    /// `tangent × normal`.
    pub binormal_world: [f64; 3],
}

/// Smallest sine of the angle between the lit line and the seam at which the line still shows a
/// place across the seam: a tool that is turned by less than 60 degrees.
const MIN_ACROSS_SINE: f64 = 0.5;

impl SeamFrame {
    /// The frame from the direction of the seam and the lit line across it, both on the surface.
    /// The normal is on the side of `outward`. `None` when the two directions are less than 30
    /// degrees apart or not finite.
    #[must_use]
    pub fn from_directions(
        direction_world: &Vector3<f64>,
        across_world: &Vector3<f64>,
        outward: &Vector3<f64>,
    ) -> Option<Self> {
        let tangent = direction_world.try_normalize(1e-9)?;
        let cross = tangent.cross(&across_world.try_normalize(1e-9)?);
        let sine = cross.norm();
        if sine.is_nan() || sine < MIN_ACROSS_SINE {
            return None;
        }
        let normal = cross.normalize() * if cross.dot(outward) < 0.0 { -1.0 } else { 1.0 };
        Some(Self {
            tangent_world: tangent.into(),
            normal_world: normal.into(),
            binormal_world: tangent.cross(&normal).into(),
        })
    }
}

/// Industrial weld/joint seam profile geometry measured by laser triangulation.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LaserJointKind {
    /// Machined V-groove notch along a planar or curved panel.
    #[default]
    VGroove,
    /// Overlapping sheet lap joint with a discrete vertical step edge.
    LapStep,
    /// Intersecting two-plate T-joint / fillet corner crease.
    FilletCorner,
}

/// One laser profile, triangulated: what it shows of the seam and the surface (E5).
///
/// A profile shows the surface across the seam. The direction of the seam and the slope along it
/// need points from several places, so [`Self::frame`] exists only when a direction was given to
/// the tracker (ADR 0023).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LocalSurfaceSeamObservation {
    /// The lit place on the joint itself, in world metres: the bottom of a groove, the corner of a
    /// fillet, the root of a lap step. It never depends on a direction that was passed in, so a
    /// direction may be fitted to these points and given back to the tracker.
    pub lit_point_world_m: [f64; 3],
    /// The place on the surface beside the lit point, on the lit line, in world metres. In a
    /// groove it is off the seam to the side when the tool is turned against the seam.
    pub surface_point_world_m: [f64; 3],
    /// 1-sigma uncertainty `[sx, sy, sz]` (mm) of the lit point and the surface point as places
    /// on the lit line: image noise and hand-eye calibration.
    pub surface_sigma_mm: [f64; 3],
    /// Unit direction of the lit line on the surface, across the seam, in the world frame. The part
    /// of the surface's orientation that one profile measures.
    pub across_world: [f64; 3],
    /// The point of the seam. `None` for a groove while no direction is known.
    pub seam: Option<SeamPoint>,
    /// The frame of the seam. `None` while no direction is known.
    pub frame: Option<SeamFrame>,
    /// Mean analytic `|dP/dc|` conditioning factor along the valid profile (mm/px).
    pub mean_mm_per_px: f64,
    /// Count of valid triangulated 3D profile points.
    pub valid_points: usize,
    /// Count of samples rejected for grazing ray-sheet incidence (`LaserProfileReject::GrazingRay`).
    pub grazing_rejected: usize,
    /// Downsampled 3D stripe points in world metres for telemetry & Studio 3D rendering.
    pub profile_points_world_m: Vec<[f64; 3]>,
    /// Joint profile classification observed on the laser stripe.
    #[serde(default)]
    pub joint_kind: LaserJointKind,
    /// Estimated groove/joint cross-sectional area (mm^2) for adaptive welding speed.
    #[serde(default)]
    pub groove_area_mm2: f64,
    /// Estimated groove top width or lap step height (mm).
    #[serde(default)]
    pub groove_width_mm: f64,
    /// Count of 3D outlier samples rejected as spatter/ghost glare.
    #[serde(default)]
    pub spatter_rejected: usize,
}

/// Propagated 2D task-space variance for [`LocalEdgeObservation`].
///
/// `var_lat_mm2` and `var_yaw_deg2` represent the combined uncertainty envelope
/// (per-frame random measurement variance plus squared systematic calibration prior bound).
/// `measurement_sigma_*` holds the per-frame random measurement 1-sigma (used by filters
/// and frame-to-frame step-change gates where static calibration bias cancels), while
/// `calibration_sigma_*` holds the systematic calibration prior bound.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TaskCovariance2D {
    /// Combined lateral localization uncertainty envelope variance (mm^2, measurement + calibration).
    pub var_lat_mm2: f64,
    /// Combined planar yaw localization uncertainty envelope variance (deg^2, measurement + calibration).
    pub var_yaw_deg2: f64,
    /// Cross-covariance between lateral error (mm) and yaw error (deg).
    pub cov_lat_yaw: f64,
    /// Measurement-only random 1-sigma lateral uncertainty (mm).
    pub measurement_sigma_lat_mm: f64,
    /// Systematic calibration prior 1-sigma lateral uncertainty (mm).
    pub calibration_sigma_lat_mm: f64,
    /// Measurement-only random 1-sigma planar yaw uncertainty (deg).
    #[serde(default)]
    pub measurement_sigma_yaw_deg: f64,
    /// Systematic calibration prior 1-sigma planar yaw uncertainty (deg).
    #[serde(default)]
    pub calibration_sigma_yaw_deg: f64,
    /// Fraction of tracked edge stations rejected due to specular glare saturation in `[0, 1]`.
    pub saturated_station_frac: f64,
}

/// Triangulated 3D stereo point in the left camera frame with propagated covariance.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StereoPoint3D {
    /// 3D point coordinates in the left camera frame (SI metres).
    pub point_cam_m: [f64; 3],
    /// Joint distorted reprojection / epipolar residual (pixels).
    pub epipolar_err_px: f64,
    /// Angle between the left and right viewing rays at triangulation (deg).
    pub triangulation_angle_deg: f64,
    /// Measurement-only 3x3 3D position covariance from pixel noise (`m^2`).
    pub cov_meas_m2: [[f64; 3]; 3],
    /// Total 3x3 3D position covariance combining measurement noise and stereo baseline/vergence priors (`m^2`).
    pub cov_total_m2: [[f64; 3]; 3],
}

/// Fitted 3D local workpiece plane in the left camera frame from stereo inliers.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StereoPlaneEstimate {
    /// Plane origin (inlier centroid) in the left camera frame (SI metres).
    pub origin_cam_m: [f64; 3],
    /// Outward unit surface normal in the left camera frame (oriented toward camera, `z < 0`).
    pub normal_cam: [f64; 3],
    /// Number of triangulated 3D contour/edge inliers supporting the plane.
    pub inlier_count: usize,
    /// Orthogonal inlier residual RMS from the fitted plane (mm).
    pub rms_mm: f64,
    /// Estimated 1-sigma centroid depth uncertainty along the optical axis (mm).
    pub depth_sigma_mm: f64,
    /// Estimated 1-sigma surface normal angular uncertainty (deg).
    pub normal_sigma_deg: f64,
}

/// Per-frame stereo metrology diagnostics and glare-fallback telemetry.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct StereoDiagnostics {
    /// Active fusion / fallback state (`Binocular`, `LeftOnly`, or `RightOnly`).
    pub eye_mode: StereoEyeMode,
    /// Count of matched 3D stereo correspondences used this frame.
    pub valid_matches: usize,
    /// Local 3D plane orthogonal RMS when plane fitting ran (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plane_rms_mm: Option<f64>,
    /// Propagated 1-sigma 3D position uncertainty `[sx, sy, sz]` (mm); `None` when nothing was
    /// triangulated and it is therefore unknown.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pos_sigma_mm: Option<[f64; 3]>,
    /// Pitch check of this image pair.
    #[serde(default)]
    pub pitch_check: StereoPitchVerdict,
    /// Difference between the two eyes' edges that a pitch error explains, rms (px); `None`
    /// without a reading.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pitch_residual_px: Option<f64>,
    /// The pitch check has latched a fault.
    #[serde(default)]
    pub pitch_fault: bool,
}

/// Local planar or 3D-plane edge observation (in **metres**, world frame).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct LocalEdgeObservation {
    /// Observed closest point on the edge in world coordinates (metres).
    pub edge_point_world_m: [f64; 3],
    /// Unit travel tangent in world XY (metres/metres).
    pub tangent_world: [f64; 2],
    /// Left-hand unit normal `(-t_y, t_x)` in world XY.
    pub normal_world: [f64; 2],
    /// Observed signed lateral offset of the current TCP projection from the edge (mm).
    pub lateral_error_mm: f64,
    /// Observed local signed curvature (1/mm).
    pub curvature_inv_mm: f64,
    /// Fraction of edge tracker stations that succeeded in `[0.0, 1.0]`.
    pub support: f64,
    /// Residual RMS of subpixel caliper fits (pixels).
    pub residual_rms_px: f64,
    /// Propagated task-space covariance combining measurement and calibration uncertainty.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub covariance: Option<TaskCovariance2D>,
    /// Optional 2D pixel overlay snapshot for replay/UI inspection.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub overlay: Option<OverlaySnapshot2D>,
    /// Optional calibrated stereo metrology & glare-fallback diagnostics.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stereo: Option<StereoDiagnostics>,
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

/// Controller operational state.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ControllerStatus {
    /// Actively tracking visual feedback.
    Tracking,
    /// Performing wrist-only blind search sweep for seam lock-on.
    Searching,
    /// Overhead-guided coarse approach toward workspace seam start.
    Approaching,
    /// Target error within convergence tolerance.
    Converged,
    /// Conservative zero-velocity hold due to stale/lost observation.
    Hold,
    /// Latched safe stop after prolonged observation loss or kinematic failure.
    Stopped,
    /// Commanded velocity was scaled down to respect a joint or Cartesian speed limit.
    LimitSaturated,
    /// Adaptive Jacobian damping active near kinematic singularity.
    SingularityGuard,
}

impl ControllerStatus {
    /// Whether the robot follows its target: the command is the one the control law asked for,
    /// at most slowed down to respect a speed limit. `SingularityGuard` is not: damping changes
    /// the direction of the motion.
    #[must_use]
    pub const fn is_following(self) -> bool {
        matches!(self, Self::Tracking | Self::LimitSaturated)
    }
}

/// Why a controller latched [`ControllerStatus::Stopped`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum StopCause {
    /// No usable observation for too long: lost, too old, too uncertain or of another camera.
    ObservationLost,
    /// Two sensors disagree, so a calibration must be wrong.
    CalibrationFault,
    /// The target was not found in time.
    AcquisitionTimeout,
    /// The control clock or the time stamps of the observations cannot be trusted.
    ClockFault,
    /// There is no path to follow.
    NoPath,
    /// The direction of the path is not known, or it is not the one that the task states.
    DirectionUnknown,
}

impl StopCause {
    /// Name for a sentence such as "stopped because of …".
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::ObservationLost => "lost observations",
            Self::CalibrationFault => "a calibration fault",
            Self::AcquisitionTimeout => "a target that was not found",
            Self::ClockFault => "a clock fault",
            Self::NoPath => "a missing path",
            Self::DirectionUnknown => "an unknown direction of the path",
        }
    }
}

/// Command emitted by a visual controller at one simulation step.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RobotCommand {
    /// Commanded joint velocities (rad/s, length = robot DOF).
    pub joint_vel_rad_s: Vec<f64>,
    /// Requested TCP twist `[vx, vy, vz, wx, wy, wz]` in robot base frame (m/s, rad/s).
    pub tcp_twist_base: [f64; 6],
    /// Resulting controller status.
    pub status: ControllerStatus,
    /// Human-readable reason when holding, stopped, or saturated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    /// Kind of the reason in every step with status `Stopped`, otherwise absent.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stop_cause: Option<StopCause>,
}

/// Scale of a normalized estimation error squared (NEES): how many degrees of freedom the error
/// has and whether the value is divided by them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum NeesScale {
    /// `0.5 eᵀP⁻¹e` of a 2-DoF error (lateral and yaw, or lateral and normal): mean 1 when the
    /// covariance is right.
    #[default]
    HalfChi2Dof2,
    /// `eᵀP⁻¹e` of a 6-DoF pose error: mean 6 when the covariance is right.
    Chi2Dof6,
}

impl NeesScale {
    /// Mean of the value under a correct covariance.
    #[must_use]
    pub const fn expected_mean(self) -> f64 {
        match self {
            Self::HalfChi2Dof2 => 1.0,
            Self::Chi2Dof6 => 6.0,
        }
    }

    /// Whether `nees` lies inside the 95 % region of a correct covariance: `eᵀP⁻¹e` under the
    /// 95 % quantile of the chi-square distribution with 2 (5.991) or 6 (12.592) degrees of
    /// freedom.
    #[must_use]
    pub fn is_inside_95(self, nees: f64) -> bool {
        match self {
            Self::HalfChi2Dof2 => 2.0 * nees <= 5.991,
            Self::Chi2Dof6 => nees <= 12.591_587,
        }
    }

    fn is_default(&self) -> bool {
        *self == Self::default()
    }
}

/// Task-level ground-truth errors computed independently by `vg-eval`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TaskError {
    /// Signed lateral cross-track error in object/path frame (mm). Absent on a frame of a
    /// replayed dataset without object truth in which nothing was tracked.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cross_track_mm: Option<f64>,
    /// Signed longitudinal along-track progress error (mm).
    pub along_track_mm: f64,
    /// Signed stand-off error (mm). In a planar contour run this is the height of the tool above
    /// the part against its height at the goal pose, in a seam run the height of the process point
    /// above the seam. Absent in the replay of a dataset, which does not measure it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub standoff_mm: Option<f64>,
    /// Signed yaw error about the path normal (deg). Absent where the task has no path tangent:
    /// a full orientation error is in [`Self::pose_rot_deg`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub yaw_deg: Option<f64>,
    /// Signed lean of the tool along the path (deg), positive when its upper end leans forwards:
    /// that of the tip if the run brings a tool to the edge, and otherwise that of the tool link.
    /// Only for a planar contour run, as [`Self::tilt_across_deg`]. The rotation about the normal of
    /// the part is [`Self::yaw_deg`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tilt_along_deg: Option<f64>,
    /// Signed lean of the tool across the path (deg), positive when its upper end leans to the left
    /// of the path.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tilt_across_deg: Option<f64>,
    /// Euclidean 3D position error to desired pose (mm). Absent in the replay of a dataset, which
    /// measures only the cross-track part.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pose_pos_mm: Option<f64>,
    /// Geodesic SO(3) orientation error (deg). In a planar contour run only the magnitude of the yaw;
    /// the tilt has fields of its own. Absent in the replay of a dataset, which does not
    /// measure it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pose_rot_deg: Option<f64>,
    /// Share of the task completed in `[0.0, 1.0]`. Absent for tasks without an end, such as
    /// following an object.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub progress_frac: Option<f64>,
}

impl TaskError {
    /// Angle between the axis of the tool and the normal of the part (deg): its lean along and
    /// across the path together.
    #[must_use]
    pub fn tilt_deg(&self) -> Option<f64> {
        let [along, across] = [self.tilt_along_deg?, self.tilt_across_deg?].map(f64::to_radians);
        let from_the_axis = along.tan().hypot(across.tan()).atan().to_degrees();
        let points_at_the_part = along.abs() < std::f64::consts::FRAC_PI_2;
        Some(if points_at_the_part {
            from_the_axis
        } else {
            180.0 - from_the_axis
        })
    }
}

/// Explicit lifecycle / recovery event emitted by hierarchical perception or safety logic.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RecoveryEventKind {
    /// Recovered via Tier-2 local image registration / widened local search.
    Tier2LocalRecovered,
    /// Slow Tier-3 global relocalization passed the geometric consistency gate.
    Tier3GlobalProposalAccepted,
    /// Slow Tier-3 global proposal failed verification (logged without corrupting state).
    Tier3GlobalProposalRejected,
    /// Safety monitor latched conservative zero-velocity stop.
    SafeStopLatched,
    /// Laser tracker acquired and locked onto the 3D seam after search/approach.
    SeamLocked,
    /// Overhead external camera localized a shifted workpiece to guide coarse approach.
    OverheadCoarseLocalized,
    /// Cross-sensor watchdog detected inconsistent wrist-laser vs overhead-stripe geometry. Logs
    /// from before [`Self::StereoPitchFault`] also use it for the wrist stereo pair.
    CrossSensorCalibrationFault,
    /// The pitch check of the wrist stereo pair found one camera turned about the baseline.
    StereoPitchFault,
}

/// Recovery or verification event recorded at a simulation step.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct RecoveryEvent {
    /// Event category.
    pub kind: RecoveryEventKind,
    /// Human-readable diagnostic note.
    pub detail: String,
}

/// Compact summary of the latest observation delivered at a simulation step.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ObservationSummary {
    /// Sequence number of the observation used (`None` if none arrived yet).
    pub seq: Option<u64>,
    /// Observation validity status.
    pub status: ObservationStatus,
    /// End-to-end age `t_sim - capture_time_s` in milliseconds; negative when the camera clock
    /// is ahead.
    pub age_ms: f64,
    /// Scalar observation quality in `[0.0, 1.0]`.
    pub quality: f64,
    /// Observed lateral error reported by perception (mm), if available.
    pub observed_lateral_mm: Option<f64>,
    /// Propagated 1-sigma lateral uncertainty (mm), if available.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sigma_lat_mm: Option<f64>,
    /// Propagated 1-sigma planar yaw uncertainty (deg), if available.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sigma_yaw_deg: Option<f64>,
    /// 1-sigma uncertainty of the tip of the tool against the edge, across it (mm): that of the
    /// observation with that of the tool. Absent without a tool, or if one of the two is not known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_sigma_lat_mm: Option<f64>,
    /// The same for the angle in the plane (deg).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_sigma_yaw_deg: Option<f64>,
    /// Independent ground-truth perception lateral error at capture time (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub perception_lat_err_mm: Option<f64>,
    /// Independent ground-truth perception yaw error at capture time (deg).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub perception_yaw_err_deg: Option<f64>,
    /// Whether the controller is currently forward-predicting state across a short frame gap.
    #[serde(default)]
    pub is_predicted: bool,
}

/// 2D pixel-space point in millimetres on the workplane (for contour payloads).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Point2Mm {
    /// X coordinate (mm).
    pub x: f32,
    /// Y coordinate (mm).
    pub y: f32,
}

impl From<Point2<f64>> for Point2Mm {
    fn from(p: Point2<f64>) -> Self {
        Self {
            x: p.x as f32,
            y: p.y as f32,
        }
    }
}

/// 2D overlay point in image pixel coordinates for UI inspection.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct OverlayPoint2D {
    /// Pixel column `u`.
    pub u: f32,
    /// Pixel row `v`.
    pub v: f32,
    /// Whether this station/point was accepted (`true`) or rejected (`false`).
    pub valid: bool,
}

/// 2D overlay polyline in image pixel coordinates.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OverlayPolyline2D {
    /// Semantic layer label (`"prior"`, `"tracked"`, `"target"`, `"desired"`).
    pub label: String,
    /// Ordered pixel vertices `[u, v]`.
    pub points: Vec<[f32; 2]>,
    /// Whether the polyline is closed.
    pub closed: bool,
}

/// Pixel-space 2D inspection overlays for a single camera frame.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct OverlaySnapshot2D {
    /// Camera image width in pixels.
    pub width: u32,
    /// Camera image height in pixels.
    pub height: u32,
    /// Polylines in pixel coordinates.
    pub polylines: Vec<OverlayPolyline2D>,
    /// Individual tracked/rejected stations or feature points.
    pub points: Vec<OverlayPoint2D>,
}

const fn default_true() -> bool {
    true
}

/// Kind of SE(3) filter update a G7 object-follow step performed (the serialized form of
/// `vg_control::Se3UpdateOutcome` without its NIS, which [`ObjectPoseStep::nis`] carries).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ObjectPoseUpdate {
    /// First measurement: state initialised from it.
    Initialized,
    /// Measurement fused.
    Accepted,
    /// Measurement rejected by the NIS gate.
    Rejected,
    /// Too many consecutive rejections: state re-initialised from this measurement.
    Reinitialized,
    /// Capture time earlier than the last fused one: dropped.
    OutOfOrder,
}

/// One ranked hypothesis of a G7 cold-start detection. A perception output (an estimate in
/// the assumed world), never truth.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ObjectDetectCandidate {
    /// Refined hypothesis `world_se3_object` (assumed world).
    pub est_world_se3_object: Isometry3<f64>,
    /// Tracker score: inliers discounted by the edge residual.
    pub score: f64,
    /// Inlier ratio of the refined hypothesis.
    pub inlier_ratio: f64,
    /// Dense verification samples without an image edge nearby (the ranking key; lower wins).
    pub misses: usize,
}

/// Why a cold-start detection names no winner. Each reason asks for something else.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ObjectDetectRefusal {
    /// The best hypothesis does not track cleanly, or too much of it is outside the image
    /// ([`ObjectDetectEvidence::in_view_ratio`]): look from another place.
    FitUnclear,
    /// Another pose of the same part fits the image about as well: show the features that tell the
    /// two apart.
    PosesTie,
    /// A second part of the same shape lies beside the best one: take one away, or tell them apart
    /// by their look.
    SecondPart,
}

impl ObjectDetectRefusal {
    /// The reason in words, for the reason of a hold.
    #[must_use]
    pub const fn describe(self) -> &'static str {
        match self {
            Self::FitUnclear => "the best pose does not fit clearly",
            Self::PosesTie => "another pose fits about as well",
            Self::SecondPart => "a second part of the same shape lies beside this one",
        }
    }
}

/// Evidence of one cold-start detection: what the detector weighed and how it decided.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ObjectDetectEvidence {
    /// Up to four mutually distinct hypotheses (modulo the model symmetry), best first.
    pub candidates: Vec<ObjectDetectCandidate>,
    /// log10 of the odds of the best hypothesis against its closest rival, from the edges that
    /// tell the two apart. `None` without a rival, and in logs that hold a margin instead.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub choice_log10_odds: Option<f64>,
    /// What [`Self::choice_log10_odds`] must reach to call a winner.
    #[serde(default)]
    pub min_choice_log10_odds: f64,
    /// Highest share (0 to 1) of its own edges in the image that a pose beside the best one has,
    /// far enough away for a second part. A high share means that a second part is there. `None`
    /// without such a pose, and in logs that do not say it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub other_place_support: Option<f64>,
    /// No winner; [`Self::refusal`] says why.
    pub ambiguous: bool,
    /// Why there is no winner. `None` with a winner, and in logs that do not say it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub refusal: Option<ObjectDetectRefusal>,
    /// The refusal comes from what lies outside the image: too much of the part for a clear fit, or
    /// the edges that could tell the poses apart. `false` in logs that do not say it.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub needs_more_in_view: bool,
    /// Share (0 to 1) of the best hypothesis' visible edges that lie inside the image. `None`
    /// without a hypothesis, and in logs that do not say it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub in_view_ratio: Option<f64>,
    /// Chamfer hypotheses searched.
    pub hypotheses: usize,
}

impl ObjectDetectEvidence {
    /// Why there is no winner, in words, and whether that is because of what lies outside the image.
    /// `None` without a [`Self::refusal`].
    #[must_use]
    pub fn describe_refusal(&self) -> Option<String> {
        let refusal = self.refusal?;
        let outside = match refusal {
            ObjectDetectRefusal::FitUnclear => "; too much of the part is outside the image",
            ObjectDetectRefusal::PosesTie => {
                "; the edges that could tell the poses apart are outside the image"
            }
            ObjectDetectRefusal::SecondPart => "",
        };
        let outside = if self.needs_more_in_view { outside } else { "" };
        Some(format!("{}{outside}", refusal.describe()))
    }
}

/// Per-step record of a G7 object-follow run (estimate side plus truth scoring).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ObjectPoseStep {
    /// Perception state of the latest delivered measurement (`None` before the first).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub track_state: Option<ObjectTrackState>,
    /// A cold-start detection ran on this step's capture.
    #[serde(default)]
    pub detection: bool,
    /// What that detection weighed (only on steps with `detection`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detect: Option<ObjectDetectEvidence>,
    /// Filter estimate `world_se3_object` (assumed world) at the control time.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub est_world_se3_object: Option<Isometry3<f64>>,
    /// 1σ of the estimate: position (mm) and rotation (deg) per world axis.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub est_sigma_mm_deg: Option<[f64; 6]>,
    /// Commanded goal camera pose (assumed world).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub goal_world_se3_cam: Option<Isometry3<f64>>,
    /// Filter update of this step.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub update: Option<ObjectPoseUpdate>,
    /// Normalised innovation squared of this step's update.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nis: Option<f64>,
    /// Time since the last fused measurement (s).
    #[serde(default)]
    pub coast_s: f64,
    /// Inlier ratio of the latest measurement.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inlier_ratio: Option<f64>,
    /// Edge residual of the latest measurement (px).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub residual_px: Option<f64>,
    /// Truth: estimate position error, modulo the model symmetry (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub est_pos_err_mm: Option<f64>,
    /// Truth: estimate rotation error, modulo the model symmetry (deg).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub est_rot_err_deg: Option<f64>,
    /// Truth: the camera can see the object's tracking edges.
    #[serde(default = "default_true")]
    pub object_in_view: bool,
    /// Survey → Understand pass whose result was computed on this step's capture (scene
    /// understanding runs only; ADR 0017).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scene: Option<Box<crate::proposal::SceneUnderstandingRecord>>,
    /// Static-camera view of a G8 run: how much of the object the predicted robot hid and
    /// where the controlled tool frame is (static-camera runs only; ADR 0018).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub static_view: Option<StaticViewStep>,
}

/// Per-step record of a static-camera (eye-to-hand) G8 run (ADR 0018).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct StaticViewStep {
    /// A frame was captured and processed on this step.
    #[serde(default)]
    pub captured: bool,
    /// Share of the visible model-edge samples that the predicted robot occluders did not mask
    /// (estimate side, captured steps only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub visible_fraction: Option<f64>,
    /// Model-edge samples masked by the predicted robot occluders (captured steps only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub n_masked: Option<usize>,
    /// The robot hid too much of the object to measure it on this capture: no usable
    /// measurement, the filter coasts.
    #[serde(default)]
    pub blind: bool,
    /// Why the capture gave no usable measurement (`occluded by robot`, ...).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub blind_reason: Option<String>,
    /// Truth (scoring only, never seen by perception or control): share of the true object's
    /// visible model-edge samples that the robot at its true joints hides from the true
    /// camera, with no margin (captured steps only). Compare with `1 − visible_fraction`, the
    /// share the predicted mask removed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub true_hidden_fraction: Option<f64>,
    /// Commanded goal of the controlled tool frame (assumed world).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub goal_world_se3_tool: Option<Isometry3<f64>>,
    /// Truth: position error of the controlled tool frame to the true goal (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_err_mm: Option<f64>,
    /// Truth: rotation error of the controlled tool frame to the true goal (deg).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_err_deg: Option<f64>,
    /// Truth: `tool_err_mm` without the effect of the joint error that the scenario declares. Only
    /// in a run with such an error.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_err_without_joint_error_mm: Option<f64>,
    /// The same for `tool_err_deg`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_err_without_joint_error_deg: Option<f64>,
}

/// The joint limits that a simulated robot was at in one control step.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct JointLimitsStep {
    /// Joints held at their position limit. The first joint has the number 1.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub at_position: Vec<usize>,
    /// Whether a joint moved as fast as it may, or was commanded to move faster.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub speed: bool,
    /// Whether a joint was commanded to accelerate faster than it may.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub acceleration: bool,
}

/// The joint limits over a run, see [`JointLimitsStep`].
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct JointLimitsSummary {
    /// Joints that were held at their position limit, in their order. Such a run fails.
    pub at_position: Vec<JointAtLimit>,
    /// Fraction of the steps in which a joint was at its speed limit.
    pub steps_at_speed_limit_frac: f64,
    /// Fraction of the steps in which a joint was at its acceleration limit. This is normal
    /// and fails no run.
    pub steps_at_acceleration_limit_frac: f64,
}

/// Time that a joint was held at its position limit.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct JointAtLimit {
    /// Number of the joint; the first one is 1.
    pub joint: usize,
    /// Total time (s).
    pub time_s: f64,
}

/// Complete record of a single simulation step.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StepRecord {
    /// Step index (`0..`).
    pub step: usize,
    /// Simulated timestamp (seconds).
    pub sim_time_s: f64,
    /// Host wall-clock execution duration for this step (milliseconds).
    pub wall_step_ms: f64,
    /// Encoder-side joint positions `q` (rad) as seen by the controller. The true joint
    /// state (hidden bias and repeatability jitter) is not logged.
    pub q: Vec<f64>,
    /// True joint velocities `q_dot` (rad/s).
    pub q_dot: Vec<f64>,
    /// True TCP pose in world (`world_se3_tcp`, metres). Check `has_ground_truth_poses` before trusting.
    pub true_world_se3_tcp: Isometry3<f64>,
    /// True eye-in-hand camera pose in world (`world_se3_cam_eih`, metres). Check `has_ground_truth_poses` before trusting.
    pub true_world_se3_cam: Isometry3<f64>,
    /// True workpiece pose in world (`world_se3_object`, metres).
    pub true_world_se3_object: Isometry3<f64>,
    /// Assumed TCP pose in world computed from encoder `q` and assumed calibration (metres).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub assumed_world_se3_tcp: Option<Isometry3<f64>>,
    /// Assumed eye-in-hand camera pose in world (metres).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub assumed_world_se3_cam: Option<Isometry3<f64>>,
    /// Whether `true_world_se3_*` holds real ground-truth poses (`false` for unlabelled replay datasets).
    #[serde(default = "default_true")]
    pub has_ground_truth_poses: bool,
    /// Latest observation metadata seen by the controller.
    pub observation: ObservationSummary,
    /// Assumed calibration version tag used by perception/control.
    pub assumed_calibration_version: String,
    /// Command issued by controller.
    pub command: RobotCommand,
    /// Whether the kinematic actuator saturated velocity/acceleration/position.
    pub actuator_saturated: bool,
    /// Yoshikawa manipulability index at `q`.
    pub manipulability: f64,
    /// Minimum distance to any active joint position limit (radians). Absent in a replay.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_joint_margin_rad: Option<f64>,
    /// Which joint limits the simulated robot was at in this step. Absent when it was at none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub joint_limits: Option<JointLimitsStep>,
    /// Ground-truth task errors for this step.
    pub error: TaskError,
    /// Normalized estimation error squared against truth (when covariance is reported), on the
    /// scale [`Self::nees_scale`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nees: Option<f64>,
    /// Scale of [`Self::nees`]; omitted when it is the default.
    #[serde(default, skip_serializing_if = "NeesScale::is_default")]
    pub nees_scale: NeesScale,
    /// Optional multirate recovery / verification event emitted during this step.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recovery_event: Option<RecoveryEvent>,
    /// Optional 2D pixel overlay snapshot (present on camera capture steps).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub overlay: Option<OverlaySnapshot2D>,
    /// E5 laser-stripe fields, flattened into the step object (all omitted on other runs).
    ///
    /// Family-specific optional step fields live in `#[serde(flatten)]` extension structs
    /// like this one, declared after the common fields; a new family appends its own
    /// field or extension after this one so existing logs keep their key order.
    #[serde(flatten)]
    pub laser: LaserStepExt,
    /// Wrist and ceiling stereo pair, flattened (omitted without one).
    #[serde(flatten)]
    pub stereo: StereoStepExt,
    /// G7 object-follow record (estimate side plus truth scoring); omitted on other runs.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub object_pose: Option<ObjectPoseStep>,
    /// Per-stage host wall time of this step; omitted when not measured (wasm, old logs).
    #[serde(flatten)]
    pub timing: TimingStepExt,
}

/// Host wall time per pipeline stage (milliseconds). A stage that did not run is `None`,
/// never `0`. Measured on the host that computed the run; never feeds simulated time or any
/// control decision.
///
/// G7 object follow fills `render`, `understand` (survey pass), `detect` (cold-start
/// detection), `track` (frame-to-frame tracking and the refinement after a detection) and
/// `control` (filter update plus controller). Other runners do not split their capture
/// hook: its whole wall time (render plus perception) is `capture`; their `control` is
/// still separate.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct StageWallMs {
    /// Simulated camera render (simulator cost, not part of a deployed pipeline).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub render: Option<f64>,
    /// Survey-frame scene understanding (ADR 0017).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub understand: Option<f64>,
    /// Cold-start object detection.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detect: Option<f64>,
    /// Pose tracking (also the refinement run after a detection).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub track: Option<f64>,
    /// Whole capture hook (render plus perception) of runners that do not split it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub capture: Option<f64>,
    /// Controller step.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub control: Option<f64>,
}

impl StageWallMs {
    /// Sum of the stages that ran (ms).
    #[must_use]
    pub fn sum_ms(&self) -> f64 {
        [
            self.render,
            self.understand,
            self.detect,
            self.track,
            self.capture,
            self.control,
        ]
        .into_iter()
        .flatten()
        .sum()
    }

    /// `true` when no stage was measured.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        *self == Self::default()
    }
}

/// Per-stage wall time of a [`StepRecord`], serialized flat into the step object.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TimingStepExt {
    /// Per-stage wall time of this step (`None` on wasm and in logs that predate it).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stage_wall_ms: Option<StageWallMs>,
}

/// Per-stage wall-time percentiles of a [`RunSummary`], serialized flat into the summary.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TimingSummaryExt {
    /// Median of each stage over the steps that ran it (ms).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stage_wall_p50_ms: Option<StageWallMs>,
    /// 95th percentile of each stage over the steps that ran it (ms).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stage_wall_p95_ms: Option<StageWallMs>,
}

/// E5 laser-stripe fields of a [`StepRecord`], serialized flat into the step object.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LaserStepExt {
    /// Optional downsampled 3D laser-profile points in world metres (E5).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub profile_3d_world_m: Vec<[f64; 3]>,
    /// Estimated outward surface unit normal at the seam (E5). Absent while the direction of the
    /// seam is not known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub estimated_normal_world: Option<[f64; 3]>,
    /// Where the direction of travel comes from. Absent before the follower tracks the seam, and in
    /// logs from before this field.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub seam_direction_source: Option<SeamDirectionSource>,
    /// Measured direction of the seam at the stripe.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub seam_direction: Option<SeamDirection>,
    /// How the seam point of the frame taken at this step was found. Absent without one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub seam_point_basis: Option<SeamPointBasis>,
    /// Observed cross-sectional groove/fillet area at this step (mm^2, E5).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub groove_area_mm2: Option<f64>,
    /// Commanded tangential feed speed at this step (mm/s, E5).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub commanded_feed_mm_s: Option<f64>,
    /// Cross-sensor overhead vs triangulated stripe pixel residual (px, E5 watchdog).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cross_sensor_residual_px: Option<f64>,
    /// The watchdog looked at this frame and could not judge it (E5): it saw too little of the
    /// stripe. That is no evidence of a good calibration.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub cross_sensor_unevaluated: bool,
    /// Angle between the tool axis and the true surface normal (deg, unsigned). The rotation
    /// about the normal is [`TaskError::yaw_deg`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub normal_err_deg: Option<f64>,
}

/// Stereo fields of a [`StepRecord`], serialized flat into the step object.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct StereoStepExt {
    /// Pitch check of the image pair taken at this step. Absent without a pair.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stereo_pitch_check: Option<StereoPitchVerdict>,
    /// Difference between the two eyes' edges that a pitch error explains, rms (px). Absent
    /// without a reading.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stereo_pitch_residual_px: Option<f64>,
}

/// Aggregated metrics across a complete experiment run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RunSummary {
    /// Number of simulation steps executed.
    pub total_steps: usize,
    /// Total simulated duration (seconds).
    pub total_sim_time_s: f64,
    /// Total host wall-clock runtime (milliseconds).
    pub total_wall_time_ms: f64,
    /// Cross-track RMS error (mm). Absent when no step measured it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cross_track_rms_mm: Option<f64>,
    /// 95th-percentile absolute cross-track error (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cross_track_p95_mm: Option<f64>,
    /// Maximum absolute cross-track error (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cross_track_max_mm: Option<f64>,
    /// Planar yaw RMS error (deg).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub yaw_rms_deg: Option<f64>,
    /// 95th-percentile absolute yaw error (deg).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub yaw_p95_deg: Option<f64>,
    /// Maximum absolute yaw error (deg).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub yaw_max_deg: Option<f64>,
    /// RMS of [`TaskError::tilt_deg`] over the scored steps, which start with the run. Only for a
    /// planar contour run, as the fields that follow with `tilt` in their name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tilt_rms_deg: Option<f64>,
    /// Largest [`TaskError::tilt_deg`] of these steps.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tilt_max_deg: Option<f64>,
    /// RMS of [`TaskError::tilt_along_deg`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tilt_along_rms_deg: Option<f64>,
    /// RMS of [`TaskError::tilt_across_deg`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tilt_across_rms_deg: Option<f64>,
    /// Lean along the path in the last step (deg).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub final_tilt_along_deg: Option<f64>,
    /// Lean across the path in the last step (deg).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub final_tilt_across_deg: Option<f64>,
    /// Stand-off RMS error (mm). Absent when no step measured it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub standoff_rms_mm: Option<f64>,
    /// Signed stand-off error of the last step (mm). Absent when that step did not measure it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub final_standoff_mm: Option<f64>,
    /// Path length until the tool was first at height (mm). Only for a run whose gate limits it;
    /// the stand-off RMS then counts from there. Absent when the tool was never at height.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub height_approach_mm: Option<f64>,
    /// Time until the tool was first at height (s).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub height_approach_s: Option<f64>,
    /// Cross-track RMS (mm) over the last 0.3 s before the scenario takes the observation away. Only
    /// for runs that have to stop because of that, as the next two fields.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cross_track_before_event_mm: Option<f64>,
    /// Yaw RMS (deg) over the same time.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub yaw_before_event_deg: Option<f64>,
    /// Length of the way that the tool moved after the observation was taken away (mm). Absent when the controller did not stop.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stop_travel_mm: Option<f64>,
    /// What was not judged of a run that has to stop because of lost observations, and why: the
    /// time of the stop, or also the path before it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stop_not_judged: Option<String>,
    /// Not scored: how far the tool would miss a goal given in coordinates of the part (mm),
    /// at the process point: on the declared optical axis, as far from the camera as the part's
    /// origin is at the goal. Only for runs whose goal is a camera pose; they score the camera, and
    /// an error of the hand-eye calibration is not in that score.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_miss_if_goal_from_part_mm: Option<f64>,
    /// Not scored: the angle that belongs to `tool_miss_if_goal_from_part_mm` (deg).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_miss_if_goal_from_part_deg: Option<f64>,
    /// First time errors entered and stayed within convergence band (`None` if never settled).
    pub settling_time_s: Option<f64>,
    /// Peak overshoot after crossing the target (mm). Absent in a run without a cross-track error.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub overshoot_mm: Option<f64>,
    /// Fraction of steps in which any limit of the motion acted: position, speed or acceleration of
    /// a joint, or the speed limit of the controller. [`Self::joint_limits`] has them apart.
    pub saturation_fraction: f64,
    /// Minimum Yoshikawa manipulability observed.
    pub min_manipulability: f64,
    /// Smallest distance of a joint to its position limit (rad). Absent in a replay, which moves no
    /// joint.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_joint_margin_rad: Option<f64>,
    /// Which limits the joints reached, and for how long. Absent in a replay and in an old log that
    /// does not tell the limits apart.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub joint_limits: Option<JointLimitsSummary>,
    /// Percentage of steps with usable (`Valid`/`Delayed`) observations. Absent, like
    /// [`Self::lost_steps`] and the latencies, in a run whose controller uses no observation.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tracking_coverage_pct: Option<f64>,
    /// Count of steps with `Lost`, `Stale`, or `OutOfView` observations.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lost_steps: Option<usize>,
    /// Mean observation age (ms) on usable steps. Absent without a usable step.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mean_latency_ms: Option<f64>,
    /// 95th-percentile observation age (ms) on usable steps. Absent without a usable step.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub p95_latency_ms: Option<f64>,
    /// Final progress. On a path it is the share that the tool followed: a stretch counts once, one
    /// that a jump of the part skipped does not count, and neither does what lies past the end.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub final_progress_frac: Option<f64>,
    /// Joint command jerk RMS across the run (rad/s^3). Absent in a run of fewer than three steps.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub control_jerk_rms_rad_s3: Option<f64>,
    /// RMS difference between the planar TCP speed and the commanded one (mm/s), over the steps in
    /// which the robot follows its target. The commanded speed comes from the logged twist. On a
    /// joint-limited step that is the twist before the joint velocities were scaled down, so the
    /// scaling itself counts as an error. Absent when the robot never follows.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub along_track_speed_err_rms_mm_s: Option<f64>,
    /// Count of successful tracking recoveries after Hold/lost intervals.
    #[serde(default)]
    pub recovery_count: usize,
    /// Mean time from observation loss/Hold onset to verified tracking recovery (s).
    #[serde(default)]
    pub mean_time_to_recovery_s: Option<f64>,
    /// Count of false/erroneous relocalization locks accepted.
    #[serde(default)]
    pub false_recovery_count: usize,
    /// Mean normalized estimation error squared (NEES) over distinct camera frames, on the
    /// scale [`Self::nees_scale`].
    #[serde(default)]
    pub nees_mean: Option<f64>,
    /// Scale of [`Self::nees_mean`]; omitted when it is the default.
    #[serde(default, skip_serializing_if = "NeesScale::is_default")]
    pub nees_scale: NeesScale,
    /// Number of distinct camera frames (`seq`) evaluated for NEES / coverage.
    #[serde(default)]
    pub uncertainty_frame_count: usize,
    /// Empirical 95% lateral uncertainty credible-interval coverage percentage (per distinct frame).
    #[serde(default)]
    pub uncertainty_coverage_95_pct: Option<f64>,
    /// 95% Wilson confidence interval `[low, high]` (%) for lateral coverage.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub uncertainty_coverage_95_ci_pct: Option<[f64; 2]>,
    /// Empirical 95% planar yaw uncertainty credible-interval coverage percentage (per distinct frame).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub yaw_coverage_95_pct: Option<f64>,
    /// 95% Wilson confidence interval `[low, high]` (%) for planar yaw coverage.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub yaw_coverage_95_ci_pct: Option<[f64; 2]>,
    /// Share of distinct camera frames whose error lies in the joint 95 % region of its
    /// covariance (%), see [`NeesScale::is_inside_95`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub joint_coverage_95_pct: Option<f64>,
    /// Fraction of steps in which the controller commanded `ControllerStatus::Hold`.
    #[serde(default)]
    pub hold_fraction: f64,
    /// Optional region-prior provenance string (`"provider · model_version · license"`).
    /// `truth_perturbed_sim` marks a simulated prior derived from ground truth, not a model.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub prior_provenance: Option<String>,
    /// E5 laser-stripe summary fields, flattened into the summary object (omitted on other
    /// runs).
    #[serde(flatten)]
    pub laser: LaserSummaryExt,
    /// Stereo summary fields, flattened (omitted without a stereo pair).
    #[serde(flatten)]
    pub stereo: StereoSummaryExt,
    /// Per-stage wall-time percentiles, flattened (omitted when not measured).
    #[serde(flatten)]
    pub timing: TimingSummaryExt,
    /// Overall pass/fail verdict against the scenario's declared gate.
    pub success: bool,
    /// Explicit reasons when `success` is `false` or warnings occurred.
    pub failure_reasons: Vec<String>,
}

/// E5 laser-stripe fields of a [`RunSummary`], serialized flat into the summary object.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LaserSummaryExt {
    /// Time from run start to first verified 3D seam lock-on in acquisition runs (s).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lock_time_s: Option<f64>,
    /// Mean overhead-vs-wrist laser stripe cross-sensor consistency residual (px).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cross_sensor_residual_px: Option<f64>,
    /// Fraction of the watchdog's readings that it could judge. Absent without a watchdog.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cross_sensor_evaluated_frac: Option<f64>,
    /// RMS angle between the tool axis and the true surface normal, over the steps of the other
    /// error metrics (deg).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub normal_rms_deg: Option<f64>,
    /// Frames with a profile but without a seam point: the direction of a groove was not known.
    /// They have no NEES. Absent if there are none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub frames_without_seam_point: Option<usize>,
    /// Way of the tool along the seam (mm) up to the last of
    /// [`Self::frames_without_seam_point`]. Absent if there are none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub travel_without_seam_point_mm: Option<f64>,
    /// Place along the seam (mm from its start) from which the tool follows it by a measured
    /// direction. Before it the tool already advanced along the direction that the task states, and
    /// may have been beside the seam. Negative when that was before the start of the seam. Absent when
    /// the direction never became known, and in logs from before this field.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub seam_followed_from_mm: Option<f64>,
}

/// Stereo fields of a [`RunSummary`], serialized flat into the summary object. In a contour run
/// they are about the wrist pair; the ceiling pair that finds the contour has no pitch check.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct StereoSummaryExt {
    /// Pitch check of the whole run. `in_order` only if no image pair was above the limit and no
    /// time without a judgement was longer than [`Self::MAX_UNCHECKED_S`]; `fault` only if enough
    /// pairs in a row were above it to stop the robot. Absent without a stereo pair.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stereo_pitch_check: Option<StereoPitchVerdict>,
    /// Share of the image pairs that the pitch check could judge.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stereo_pitch_checked_frac: Option<f64>,
    /// Longest time without a judgement (s).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stereo_pitch_unchecked_s: Option<f64>,
    /// Image pairs above the limit. Absent if there are none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stereo_pitch_pairs_above: Option<usize>,
}

impl StereoSummaryExt {
    /// Longest time without a judgement at which a run still counts as checked (s): the time
    /// after which the controller also stops for a missing observation.
    pub const MAX_UNCHECKED_S: f64 = 0.5;
}

/// Complete, replayable experiment log emitted by `vg-eval`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ExperimentLog {
    /// Log schema version, [`Self::SCHEMA_VERSION`].
    #[serde(deserialize_with = "crate::log_version::current_version")]
    pub schema_version: u32,
    /// Scenario identifier.
    pub scenario_id: String,
    /// Fidelity tier of the run.
    pub fidelity: FidelityTier,
    /// Explicit deterministic seed.
    pub seed: u64,
    /// Pinned upstream revision metadata.
    pub upstream_pins: String,
    /// The program that wrote the log: its version and the commit it was built from. Absent in
    /// logs of older versions and of a program that does not name itself.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub program: Option<String>,
    /// Where the run was computed, `<arch>-<os>`. The same program can give other last digits on
    /// another platform, whose mathematical functions round differently. Absent in logs of older
    /// versions.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub host_platform: Option<String>,
    /// The cell of the run. Absent in logs of older versions.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cell: Option<CellId>,
    /// Id of the tool of the cell. Absent for a cell without a tool.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool: Option<String>,
    /// Serialized scenario configuration JSON.
    pub config: serde_json::Value,
    /// Content of the files that the configuration of a scenario names: local workpieces, a frozen
    /// prior, frozen proposals. Empty without such a file and in logs of older versions. Empty also
    /// in the log of a replayed dataset, although that run reads images.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub files: Vec<FileContent>,
    /// Ordered per-step records.
    pub steps: Vec<StepRecord>,
    /// Aggregated run metrics.
    pub summary: RunSummary,
    /// The path perception handed the controller, on the work plane (world metres, assumed
    /// calibration): the external line's waypoints (E1) or the acquired contour or offset
    /// path (image contour runs). Not truth. Empty for runs without an acquired path.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub planned_path_world_m: Vec<[f64; 3]>,
}

impl ExperimentLog {
    /// Schema version of the logs written today, and the only one that can be read.
    pub const SCHEMA_VERSION: u32 = 2;
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{DistortionParams, FxFyCxCy, ProjectionParams, SensorParams};

    use super::*;

    #[test]
    fn experiment_log_float_roundtrip_is_exact() {
        let cam_cal = CameraCalibration {
            params: CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 1200.123456789,
                    fy: 1200.987654321,
                    cx: 320.0,
                    cy: 240.0,
                },
            ),
            resolution: [640, 480],
            parent_se3_camera: Isometry3::identity(),
        };
        let cal_set = CalibrationSet {
            eye_in_hand: cam_cal.clone(),
            external: cam_cal,
            stereo_eih: None,
            stereo_ext: None,
            world_se3_table: Isometry3::identity(),
            uncertainty: CalibrationUncertainty::default(),
            calibration_covariance: None,
            robot_uncertainty: None,
            laser_plane: Some(LaserPlaneCalibration::default()),
            version: "test-v1".to_owned(),
        };
        let _true_cal = TrueCalibration::new(cal_set.clone());
        let assumed = AssumedCalibration::new(cal_set);

        let log = ExperimentLog {
            schema_version: ExperimentLog::SCHEMA_VERSION,
            scenario_id: "unit-roundtrip".to_owned(),
            fidelity: FidelityTier::Analytical,
            seed: 7,
            upstream_pins: "etendue@d95ad19,vision-metrology@0.4.2,calib-light@cd2021c".to_owned(),
            cell: Some(CellId {
                name: "test-cell".to_owned(),
                content_hash: "0123456789abcdef".to_owned(),
            }),
            program: Some("0.1.0 (0123456789ab)".to_owned()),
            host_platform: Some("aarch64-macos".to_owned()),
            tool: None,
            config: serde_json::json!({"dt_s": 0.01}),
            files: vec![FileContent {
                name: "mypart".to_owned(),
                content_hash: "0123456789abcdef".to_owned(),
            }],
            steps: vec![StepRecord {
                step: 0,
                sim_time_s: 0.01,
                wall_step_ms: 0.125,
                q: vec![0.0, -std::f64::consts::FRAC_PI_2],
                q_dot: vec![0.1, -0.2],
                true_world_se3_tcp: Isometry3::identity(),
                true_world_se3_cam: Isometry3::identity(),
                true_world_se3_object: Isometry3::identity(),
                assumed_world_se3_tcp: Some(Isometry3::identity()),
                assumed_world_se3_cam: Some(Isometry3::identity()),
                has_ground_truth_poses: true,
                observation: ObservationSummary {
                    seq: Some(1),
                    status: ObservationStatus::Valid,
                    age_ms: 10.0,
                    quality: 0.99,
                    observed_lateral_mm: Some(0.1234567),
                    sigma_lat_mm: Some(0.30),
                    sigma_yaw_deg: Some(0.25),
                    tip_sigma_lat_mm: None,
                    tip_sigma_yaw_deg: None,
                    perception_lat_err_mm: Some(0.05),
                    perception_yaw_err_deg: Some(0.1),
                    is_predicted: false,
                },
                assumed_calibration_version: assumed.inner().version.clone(),
                command: RobotCommand {
                    joint_vel_rad_s: vec![0.1, -0.2],
                    tcp_twist_base: [0.0; 6],
                    status: ControllerStatus::Tracking,
                    reason: None,
                    stop_cause: None,
                },
                actuator_saturated: false,
                manipulability: 0.042,
                min_joint_margin_rad: Some(1.5),
                joint_limits: None,
                error: TaskError::default(),
                nees: None,
                nees_scale: NeesScale::default(),
                recovery_event: None,
                overlay: None,
                laser: LaserStepExt {
                    profile_3d_world_m: vec![[0.1, 0.2, 0.3]],
                    estimated_normal_world: Some([0.0, 0.0, 1.0]),
                    seam_direction_source: None,
                    seam_direction: None,
                    seam_point_basis: None,
                    groove_area_mm2: Some(12.5),
                    commanded_feed_mm_s: Some(20.0),
                    cross_sensor_residual_px: Some(0.5),
                    cross_sensor_unevaluated: true,
                    normal_err_deg: Some(0.25),
                },
                stereo: StereoStepExt::default(),
                object_pose: None,
                timing: TimingStepExt::default(),
            }],
            summary: RunSummary {
                total_steps: 1,
                total_sim_time_s: 0.01,
                total_wall_time_ms: 0.2,
                cross_track_rms_mm: Some(0.0),
                cross_track_p95_mm: Some(0.0),
                cross_track_max_mm: Some(0.0),
                yaw_rms_deg: Some(0.0),
                yaw_p95_deg: Some(0.0),
                yaw_max_deg: Some(0.0),
                tilt_rms_deg: None,
                tilt_max_deg: None,
                tilt_along_rms_deg: None,
                tilt_across_rms_deg: None,
                final_tilt_along_deg: None,
                final_tilt_across_deg: None,
                standoff_rms_mm: Some(0.0),
                final_standoff_mm: None,
                height_approach_mm: None,
                height_approach_s: None,
                cross_track_before_event_mm: None,
                yaw_before_event_deg: None,
                stop_travel_mm: None,
                stop_not_judged: None,
                tool_miss_if_goal_from_part_mm: None,
                tool_miss_if_goal_from_part_deg: None,
                settling_time_s: Some(0.01),
                overshoot_mm: Some(0.0),
                saturation_fraction: 0.0,
                min_manipulability: 0.042,
                min_joint_margin_rad: Some(1.5),
                joint_limits: None,
                tracking_coverage_pct: Some(100.0),
                lost_steps: Some(0),
                mean_latency_ms: Some(10.0),
                p95_latency_ms: Some(10.0),
                final_progress_frac: Some(1.0),
                control_jerk_rms_rad_s3: Some(0.0),
                along_track_speed_err_rms_mm_s: Some(0.0),
                recovery_count: 0,
                mean_time_to_recovery_s: None,
                false_recovery_count: 0,
                nees_mean: None,
                nees_scale: NeesScale::default(),
                uncertainty_frame_count: 0,
                uncertainty_coverage_95_pct: None,
                uncertainty_coverage_95_ci_pct: None,
                yaw_coverage_95_pct: None,
                yaw_coverage_95_ci_pct: None,
                joint_coverage_95_pct: None,
                hold_fraction: 0.0,
                prior_provenance: None,
                laser: LaserSummaryExt {
                    lock_time_s: Some(2.5),
                    cross_sensor_residual_px: Some(0.75),
                    cross_sensor_evaluated_frac: Some(0.5),
                    normal_rms_deg: Some(0.35),
                    frames_without_seam_point: None,
                    travel_without_seam_point_mm: None,
                    seam_followed_from_mm: None,
                },
                stereo: StereoSummaryExt::default(),
                timing: TimingSummaryExt::default(),
                success: true,
                failure_reasons: vec![],
            },
            planned_path_world_m: vec![[0.1, 0.2, 0.3]],
        };

        let json = serde_json::to_string(&log).unwrap();
        let back: ExperimentLog = serde_json::from_str(&json).unwrap();
        assert_eq!(back.steps[0].q[1].to_bits(), log.steps[0].q[1].to_bits());
        assert_eq!(back.summary, log.summary);
        assert_eq!(back.steps[0].laser, log.steps[0].laser);

        // The flattened laser extensions serialize as flat keys, in the order the fields
        // had before they were grouped (B10), at the end of the step and summary objects.
        assert!(json.contains(concat!(
            r#""profile_3d_world_m":[[0.1,0.2,0.3]],"estimated_normal_world":[0.0,0.0,1.0],"#,
            r#""groove_area_mm2":12.5,"commanded_feed_mm_s":20.0,"cross_sensor_residual_px":0.5,"#,
            r#""cross_sensor_unevaluated":true,"normal_err_deg":0.25}],"#,
            r#""summary""#
        )));
        assert!(json.contains(concat!(
            r#""hold_fraction":0.0,"lock_time_s":2.5,"cross_sensor_residual_px":0.75,"#,
            r#""cross_sensor_evaluated_frac":0.5,"normal_rms_deg":0.35,"#,
            r#""success":true"#
        )));

        // A step without laser data omits every laser key and reads back as the default.
        let mut plain = log.steps[0].clone();
        plain.laser = LaserStepExt::default();
        let plain_json = serde_json::to_string(&plain).unwrap();
        for key in [
            "laser",
            "profile_3d_world_m",
            "groove_area_mm2",
            "cross_sensor_residual_px",
            "cross_sensor_unevaluated",
        ] {
            assert!(!plain_json.contains(key), "{key} in {plain_json}");
        }
        let plain_back: StepRecord = serde_json::from_str(&plain_json).unwrap();
        assert_eq!(plain_back.laser, LaserStepExt::default());
    }

    #[test]
    fn a_lit_line_along_the_seam_gives_no_frame() {
        let frame = |angle_deg: f64| {
            let (sin, cos) = angle_deg.to_radians().sin_cos();
            let across = Vector3::new(cos, sin, 0.0);
            SeamFrame::from_directions(&Vector3::x(), &across, &Vector3::z())
        };
        assert!(frame(29.0).is_none());
        assert_eq!(frame(31.0).unwrap().normal_world, [0.0, 0.0, 1.0]);
        assert_eq!(frame(-31.0).unwrap().normal_world, [0.0, 0.0, 1.0]);
        assert!(frame(f64::NAN).is_none());
    }

    #[test]
    fn stage_timing_is_optional_and_flat() {
        // A step or summary without timing carries no timing key (old logs parse unchanged).
        assert_eq!(
            serde_json::to_string(&TimingStepExt::default()).unwrap(),
            "{}"
        );
        assert_eq!(
            serde_json::to_string(&TimingSummaryExt::default()).unwrap(),
            "{}"
        );
        let t = TimingStepExt {
            stage_wall_ms: Some(StageWallMs {
                render: Some(1.5),
                control: Some(0.25),
                ..StageWallMs::default()
            }),
        };
        let json = serde_json::to_string(&t).unwrap();
        assert_eq!(json, r#"{"stage_wall_ms":{"render":1.5,"control":0.25}}"#);
        let back: TimingStepExt = serde_json::from_str(&json).unwrap();
        assert_eq!(back, t);
        let sum = back.stage_wall_ms.unwrap().sum_ms();
        assert!((sum - 1.75).abs() < 1e-12);
    }

    /// A log from before the pitch check: another name of the event, and the residual fields of
    /// the check it replaced.
    #[test]
    fn a_stereo_log_from_before_the_pitch_check_still_opens() {
        let event: RecoveryEvent = serde_json::from_value(serde_json::json!({
            "kind": "cross_sensor_calibration_fault",
            "detail": "Stereo epipolar watchdog tripped (median_err=5.60 px)"
        }))
        .unwrap();
        assert_eq!(event.kind, RecoveryEventKind::CrossSensorCalibrationFault);
        let old: StereoDiagnostics = serde_json::from_value(serde_json::json!({
            "eye_mode": "binocular",
            "valid_matches": 12,
            "median_epipolar_err_px": 0.0,
            "max_epipolar_err_px": 0.0,
            "watchdog_fault": true
        }))
        .unwrap();
        // The old check could not see a pitch error, so its verdict is not carried over.
        assert_eq!(old.valid_matches, 12);
        assert_eq!(old.pitch_check, StereoPitchVerdict::NotChecked);
        assert!(!old.pitch_fault);
        assert_eq!(
            serde_json::to_value(RecoveryEventKind::StereoPitchFault).unwrap(),
            "stereo_pitch_fault"
        );
    }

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
    fn object_pose_covariance_serializes_as_six_rows() {
        let cov = Matrix6::from_fn(|r, c| (10 * r + c) as f64);
        let obs = ObjectPoseObservation {
            object_id: crate::object_model::WorkpieceAssetId::DomeFixture.into(),
            camera_se3_object: Isometry3::identity(),
            covariance: cov,
            inlier_ratio: 0.5,
            residual_px: 0.25,
            n_samples: 10,
            symmetry_index: 0,
            track_state: ObjectTrackState::Tracked,
        };
        let json = serde_json::to_value(&obs).unwrap();
        let rows: [[f64; 6]; 6] = std::array::from_fn(|r| std::array::from_fn(|c| cov[(r, c)]));
        assert_eq!(json["covariance"], serde_json::to_value(rows).unwrap());
        assert_eq!(json["covariance"][1][2], 12.0);
        let back: ObjectPoseObservation = serde_json::from_value(json).unwrap();
        assert_eq!(back.covariance, cov);
    }

    #[test]
    fn object_pose_update_serializes_to_the_logged_strings() {
        for (u, name) in [
            (ObjectPoseUpdate::Initialized, "initialized"),
            (ObjectPoseUpdate::Accepted, "accepted"),
            (ObjectPoseUpdate::Rejected, "rejected"),
            (ObjectPoseUpdate::Reinitialized, "reinitialized"),
            (ObjectPoseUpdate::OutOfOrder, "out_of_order"),
        ] {
            assert_eq!(serde_json::to_value(u).unwrap(), name);
            let back: ObjectPoseUpdate = serde_json::from_value(name.into()).unwrap();
            assert_eq!(back, u);
        }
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
