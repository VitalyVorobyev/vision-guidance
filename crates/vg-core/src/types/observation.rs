//! What perception measured: the envelope with times, pose and status, and the payloads.

use nalgebra::{Isometry3, Matrix6, Point2};
use serde::{Deserialize, Serialize};

use super::calibration::CameraId;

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
    /// 6×6 covariance of `[δp; δθ]` in the camera frame (m², rad²), or `None` if it is unknown: the
    /// image does not fix the pose, and no filter may use it. Serialized as six rows, or `null`.
    #[serde(with = "matrix6_rows")]
    pub covariance: Option<Matrix6<f64>>,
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

/// Serde form of a [`Matrix6`] as six rows of six values (`[[f64; 6]; 6]`, row-major) or `null`, the
/// JSON shape of [`ObjectPoseObservation::covariance`].
mod matrix6_rows {
    use nalgebra::Matrix6;
    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    type Rows = [[f64; 6]; 6];

    pub(super) fn serialize<S: Serializer>(
        m: &Option<Matrix6<f64>>,
        s: S,
    ) -> Result<S::Ok, S::Error> {
        let rows: Option<Rows> =
            m.map(|m| std::array::from_fn(|r| std::array::from_fn(|c| m[(r, c)])));
        rows.serialize(s)
    }

    pub(super) fn deserialize<'de, D: Deserializer<'de>>(
        d: D,
    ) -> Result<Option<Matrix6<f64>>, D::Error> {
        let rows = Option::<Rows>::deserialize(d)?;
        Ok(rows.map(|rows| Matrix6::from_fn(|r, c| rows[r][c])))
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

/// 3D calibrated laser-profile seam & local Darboux surface frame observation (E5).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LocalSurfaceSeamObservation {
    /// Detected 3D seam point in world metres.
    pub seam_point_world_m: [f64; 3],
    /// Unit seam travel tangent in world frame.
    pub tangent_world: [f64; 3],
    /// Outward surface unit normal in world frame.
    pub normal_world: [f64; 3],
    /// Surface binormal (`tangent × normal`) in world frame.
    pub binormal_world: [f64; 3],
    /// Mean analytic `|dP/dc|` conditioning factor along the valid profile (mm/px). 0 for the points of
    /// a profile sensor, which have no pixels.
    pub mean_mm_per_px: f64,
    /// Count of valid triangulated 3D profile points.
    pub valid_points: usize,
    /// Count of samples rejected for grazing ray-sheet incidence (`LaserProfileReject::GrazingRay`).
    pub grazing_rejected: usize,
    /// Propagated 1-sigma 3D position uncertainty `[sx, sy, sz]` (mm).
    pub pos_sigma_mm: [f64; 3],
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn object_pose_covariance_serializes_as_six_rows() {
        let cov = Matrix6::from_fn(|r, c| (10 * r + c) as f64);
        let mut obs = ObjectPoseObservation {
            object_id: crate::object_model::WorkpieceAssetId::DomeFixture.into(),
            camera_se3_object: Isometry3::identity(),
            covariance: Some(cov),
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
        assert_eq!(back.covariance, Some(cov));
        obs.covariance = None;
        let json = serde_json::to_value(&obs).unwrap();
        assert!(json["covariance"].is_null());
        let back: ObjectPoseObservation = serde_json::from_value(json).unwrap();
        assert_eq!(back.covariance, None);
    }
}
