//! G8: a static (eye-to-hand) camera measures a 3D part on the table and guides the robot's
//! tool to a pose relative to it, while the robot hides the part ([ADR 0018]).
//!
//! [`StaticCameraSpec`] turns an object-follow run (`ObjectFollowSpec::static_camera`) into a
//! static-camera run: the image comes from the external camera of the cell instead of the wrist,
//! the robot arm and a held plate are drawn into it from the **true** joints, and perception
//! predicts where they are from the **measured** joints, the nominal robot model and the
//! **assumed** camera calibration ([`predicted_occluders`]). The pose measured in the camera
//! frame goes to the world through the assumed extrinsics, through the SE(3) filter, and the
//! follower drives a tool frame (`tool0_se3_tool`) to `T̂_object · object_se3_tool`.
//!
//! [ADR 0018]: ../../../docs/dev/adr/0018-static-camera-guidance-and-predicted-occlusion.md

use anyhow::{Result, ensure};
use nalgebra::{Isometry3, Matrix3, Matrix6, Point3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::{
    AssumedCalibration, CalibrationSet, CameraProjection, LINE_OF_SIGHT_END_CLEARANCE_M,
    ObjectModel, Observer, OccluderBox, OccluderCapsule, Occluders, camera_parameters,
    visible_model_edge_samples,
};
use vg_perception::ObjectTrackerConfig;
use vg_sim::{ActuatorLimits, HeldPlateSpec, OccluderSurface, Workcell, robot_occluders};

use crate::metrics::exceeds;
use crate::scenarios::ConfigError;
use crate::sim_loop::check_start_pose;

/// A pose given as a translation (mm) and roll, pitch, yaw (deg; `Rz(yaw)·Ry(pitch)·Rx(roll)`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct PoseMmDeg {
    /// Translation (mm).
    pub xyz_mm: [f64; 3],
    /// Turns about the fixed X axis, then Y, then Z (deg).
    pub rpy_deg: [f64; 3],
}

impl PoseMmDeg {
    /// The pose as an isometry (metres).
    #[must_use]
    pub fn isometry(&self) -> Isometry3<f64> {
        let [x, y, z] = self.xyz_mm.map(|v| v * 1e-3);
        let [r, p, w] = self.rpy_deg.map(f64::to_radians);
        Isometry3::from_parts(
            Translation3::new(x, y, z),
            UnitQuaternion::from_euler_angles(r, p, w),
        )
    }

    fn is_finite(&self) -> bool {
        self.xyz_mm
            .iter()
            .chain(&self.rpy_deg)
            .all(|v| v.is_finite())
    }
}

/// A flat plate (a calibration target, say) held at a fixed pose on the flange.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct HeldToolSpec {
    /// Half extents along the plate's X, Y, Z (mm).
    pub half_extents_mm: [f64; 3],
    /// Pose of the plate centre in the robot's tool link.
    pub tool0_se3_plate: PoseMmDeg,
}

impl Default for HeldToolSpec {
    fn default() -> Self {
        Self {
            half_extents_mm: [100.0, 80.0, 3.0],
            tool0_se3_plate: PoseMmDeg {
                xyz_mm: [0.0, 0.0, 3.0],
                rpy_deg: [0.0; 3],
            },
        }
    }
}

/// How perception predicts and masks the robot in the static view.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct OcclusionMaskSpec {
    /// Predict the robot occluders and mask the tracker's samples behind them (`false`: the
    /// tracker sees the arm and the plate as unexplained edges, an ablation).
    pub predict: bool,
    /// Metric growth of every predicted occluder (mm): camera-position, plate-mount and
    /// kinematic error.
    pub margin_mm: f64,
    /// Image-space growth (px): at least the tracker's first normal-search radius (a sample
    /// near the occluder outline would otherwise lock onto the occluder's edge) plus a
    /// camera-orientation error.
    pub margin_px: f64,
    /// Below this unmasked share of the visible samples the capture is blind.
    pub min_visible_fraction: f64,
}

impl Default for OcclusionMaskSpec {
    fn default() -> Self {
        Self {
            predict: true,
            margin_mm: 5.0,
            margin_px: 24.0,
            min_visible_fraction: 0.4,
        }
    }
}

/// Pre-registered gates of a static-camera run (all optional).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct StaticGates {
    /// Largest position error of the measured object in the last frame that shows it (mm).
    pub max_object_pos_mm: Option<f64>,
    /// Largest rotation error of the measured object in the last frame that shows it (deg).
    pub max_object_rot_deg: Option<f64>,
    /// Largest distance of the tool from its true goal at the end (mm).
    pub max_final_tool_mm: Option<f64>,
    /// Largest rotation error of the tool at the end (deg).
    pub max_final_tool_deg: Option<f64>,
    /// Largest distance of the tool from its true goal at the end (mm), without the effect of the
    /// joint error that the scenario declares: a camera that does not see the tool cannot correct
    /// that error.
    ///
    /// See [`ToolWithoutJointError`].
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_tool_without_joint_error_mm: Option<f64>,
    /// The same for the rotation of the tool (deg).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_tool_without_joint_error_deg: Option<f64>,
    /// The robot has to hide the object at the end: in the last frame less than
    /// `min_visible_fraction` of the object may be visible.
    ///
    /// Scored on the true robot and the true object, not on the tracker's own verdict.
    pub require_hidden_at_end: bool,
}

/// What a run with a static (eye-to-hand) camera measures and where it brings the tool (ADR 0018).
///
/// The camera itself, with its pose, lens, resolution and uncertainty, is the external camera of the
/// cell (`roles.external_camera`). `calibration_mismatch.ext_d_mm` and `ext_drot_deg` of the scenario
/// say how far the true camera is from there.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct StaticCameraSpec {
    /// Middle of the area in which the part is searched for at the start, in the frame of the table
    /// (mm; `z` above the work plane, about the middle of the part). The external camera of the cell
    /// must see it.
    pub search_center_mm: [f64; 3],
    /// Half extent of the search at the start, on the support plane around `search_center_mm` (mm):
    /// the camera's working area, task knowledge.
    pub search_half_extent_mm: f64,
    /// Adapt the search distances of the tracker to the image scale of the camera at
    /// `search_center_mm`.
    ///
    /// By `ObjectTrackerConfig::for_image_scale`.
    pub scale_thresholds: bool,
    /// Drive the tool to the goal (`false`: the robot stays parked; measurement only).
    pub guide: bool,
    /// The controlled tool frame in the robot's tool link (assumed).
    pub tool0_se3_tool: PoseMmDeg,
    /// Goal of the controlled tool frame in the object frame.
    pub object_se3_tool: PoseMmDeg,
    /// A plate held on the flange, drawn and predicted as an occluder.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub held_tool: Option<HeldToolSpec>,
    /// Joint angles at the start (rad). Empty: the home pose with the first joint turned aside by
    /// 1.1 rad.
    ///
    /// The angle is [`PARKED_TURN_RAD`].
    pub start_q: Vec<f64>,
    /// How the parts of the image that the robot hides are predicted and left out.
    pub mask: OcclusionMaskSpec,
    /// Limits that the run has to meet.
    pub gates: StaticGates,
}

/// How far the first joint is turned from the home pose while the robot is parked (rad). In the
/// built-in cell the tool is then 0.39 m above the table and does not hide the part from the
/// static camera.
pub const PARKED_TURN_RAD: f64 = 1.1;

impl Default for StaticCameraSpec {
    fn default() -> Self {
        Self {
            search_center_mm: [0.0, 0.0, 40.0],
            search_half_extent_mm: 70.0,
            scale_thresholds: true,
            guide: true,
            tool0_se3_tool: PoseMmDeg::default(),
            object_se3_tool: PoseMmDeg {
                xyz_mm: [0.0, 0.0, 120.0],
                rpy_deg: [180.0, 0.0, 0.0],
            },
            held_tool: None,
            start_q: Vec::new(),
            mask: OcclusionMaskSpec::default(),
            gates: StaticGates::default(),
        }
    }
}

impl StaticCameraSpec {
    /// How the external camera of the cell sees `search_center_mm`, by the calibration that
    /// perception has.
    ///
    /// # Errors
    /// The camera does not see that point.
    pub fn view(&self, assumed: &AssumedCalibration) -> Result<StaticView, ConfigError> {
        let camera = assumed.external_camera()?;
        let table_se3_camera = assumed.world_se3_table()?.inverse() * camera.parent_se3_camera;
        let center = Point3::from(self.search_center_mm.map(|v| v * 1e-3));
        let in_camera = table_se3_camera.inverse() * center;
        let seen = CameraProjection::new(camera).ok().filter(|camera| {
            let pixel = camera.project(&in_camera.coords);
            pixel.is_some_and(|pixel| camera.inside(pixel, 0.0))
        });
        let Some(seen) = seen else {
            return Err(ConfigError::at(
                "task.static_camera.search_center_mm",
                "must be in the image of the external camera of the cell (roles.external_camera)",
            ));
        };
        let focal_px = seen.focal_px();
        let from_center = table_se3_camera.translation.vector - center.coords;
        let range_m = from_center.norm();
        Ok(StaticView {
            resolution: camera.resolution,
            focal_px,
            px_per_mm: focal_px / (range_m * 1e3),
            range_m,
            elevation_deg: (from_center.z / range_m).asin().to_degrees(),
            azimuth_deg: from_center.y.atan2(from_center.x).to_degrees(),
        })
    }

    /// The held plate for the renderer and the occluder prediction.
    #[must_use]
    pub fn plate(&self) -> Option<HeldPlateSpec> {
        self.held_tool.map(|h| HeldPlateSpec {
            half_extents_m: h.half_extents_mm.map(|v| v * 1e-3),
            tool0_se3_plate: h.tool0_se3_plate.isometry(),
            surface: OccluderSurface::TARGET_PLATE,
        })
    }

    /// Parked start joints.
    ///
    /// # Errors
    /// `start_q` has another number of joints than the robot of `cell`, or the first joint
    /// cannot turn by [`PARKED_TURN_RAD`] to either side.
    pub fn start_joints(&self, cell: &Workcell, limits: &ActuatorLimits) -> Result<Vec<f64>> {
        if self.start_q.is_empty() {
            let parked = |turn: f64| {
                let mut q = cell.home_q().to_vec();
                q[0] += turn;
                q
            };
            let away = parked(PARKED_TURN_RAD);
            if check_start_pose(cell, limits, &away).is_ok() {
                return Ok(away);
            }
            let other_way = parked(-PARKED_TURN_RAD);
            check_start_pose(cell, limits, &other_way)?;
            return Ok(other_way);
        }
        let (given, dof) = (self.start_q.len(), cell.robot().dof());
        ensure!(
            given == dof,
            "task.static_camera.start_q has {given} joints, but the robot has {dof}"
        );
        Ok(self.start_q.clone())
    }

    /// Bounds check (messages for `ScenarioConfig::validate`).
    #[must_use]
    pub fn validation_errors(&self) -> Vec<ConfigError> {
        let mut e = Vec::new();
        let mut check = |ok: bool, at: &str, msg: &str| {
            if !ok {
                let path = format!("task.static_camera{at}");
                e.push(ConfigError::new(path, format!("task.static_camera: {msg}")));
            }
        };
        check(
            self.search_center_mm
                .iter()
                .all(|v| v.is_finite() && v.abs() <= 400.0),
            ".search_center_mm",
            "search_center_mm within ±400 mm",
        );
        check(
            (5.0..=200.0).contains(&self.search_half_extent_mm),
            ".search_half_extent_mm",
            "search_half_extent_mm within [5, 200]",
        );
        check(
            self.tool0_se3_tool.is_finite() && self.object_se3_tool.is_finite(),
            "",
            "tool poses must be finite",
        );
        check(
            self.held_tool.is_none_or(|h| {
                h.half_extents_mm.iter().all(|v| (0.5..=300.0).contains(v))
                    && h.tool0_se3_plate.is_finite()
            }),
            ".held_tool",
            "held_tool half extents within [0.5, 300] mm",
        );
        check(
            self.start_q
                .iter()
                .all(|q| q.is_finite() && q.abs() <= 2.0 * std::f64::consts::TAU),
            ".start_q",
            "start_q within ±4π",
        );
        check(
            self.mask.margin_mm.is_finite()
                && (0.0..=100.0).contains(&self.mask.margin_mm)
                && (0.0..=200.0).contains(&self.mask.margin_px)
                && (0.0..=1.0).contains(&self.mask.min_visible_fraction),
            ".mask",
            "mask margins within [0, 100] mm, [0, 200] px; min_visible_fraction within [0, 1]",
        );
        e
    }
}

/// How the external camera of the cell sees the middle of the search of a static-camera run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StaticView {
    /// Image size (px).
    pub resolution: [u32; 2],
    /// Focal length (px).
    pub focal_px: f64,
    /// Image scale at that point (px/mm).
    pub px_per_mm: f64,
    /// Distance from the camera to that point (m).
    pub range_m: f64,
    /// Elevation of the camera above the plane of the table, seen from that point (deg).
    pub elevation_deg: f64,
    /// Direction to the camera, seen from above, from the +X axis of the table (deg).
    pub azimuth_deg: f64,
}

impl StaticView {
    /// `tracker` for the image scale of this view, if `spec` asks for that.
    pub(crate) fn scaled(
        &self,
        spec: &StaticCameraSpec,
        tracker: &ObjectTrackerConfig,
    ) -> ObjectTrackerConfig {
        if spec.scale_thresholds {
            tracker.for_image_scale(self.px_per_mm)
        } else {
            *tracker
        }
    }
}

/// Uncertainty of the pose of the static camera, as the cell states it: independent axes with one
/// sigma for the position and one for the rotation.
///
/// Repeated frames of a static scene cannot average such an error out, so it is never fused: it is
/// propagated through the lever arm from the camera to the part and added to the covariance of the
/// filter at the end.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StaticCameraError {
    /// Variance of the position per axis (m²).
    position_m2: f64,
    /// Variance of the rotation per axis (rad²).
    rotation_rad2: f64,
}

impl StaticCameraError {
    /// What `assumed` states about its external camera.
    ///
    /// # Errors
    /// The parameters of the camera whose error [`Self::covariance`] would leave out: those
    /// without a stated error that are not taken as exact either, and those of the lens with a
    /// stated error other than zero.
    pub fn stated(assumed: &CalibrationSet) -> Result<Self, Vec<String>> {
        let camera = Observer::ExternalCamera;
        let external = assumed
            .external_camera()
            .map_err(|missing| vec![missing.to_string()])?;
        let parameters = camera_parameters(camera, &external.params)
            .map_err(|e| vec![format!("external_camera: {e}")])?;
        let stated = assumed.calibration_covariance.as_ref();
        let variance = |name: &String| {
            let stated = stated?;
            if stated.assumed_exact().contains(name) {
                return Some(0.0);
            }
            let i = stated.labels().iter().position(|label| label == name)?;
            Some(stated.matrix()[i][i])
        };
        // In the order of `Source::CameraPose`: the rotation, then the position.
        let (pose, lens) = parameters.split_at(6);
        let unknown = pose.iter().filter(|p| variance(p).is_none());
        let unknown = unknown.chain(lens.iter().filter(|p| variance(p) != Some(0.0)));
        let unknown: Vec<String> = unknown.cloned().collect();
        match (variance(&pose[3]), variance(&pose[0])) {
            (Some(position_m2), Some(rotation_rad2)) if unknown.is_empty() => Ok(Self {
                position_m2,
                rotation_rad2,
            }),
            _ => Err(unknown),
        }
    }

    /// Covariance that it adds to an object pose measured at `world_p_object` through the camera at
    /// `world_se3_camera` (world frame, `[δp; δθ]`).
    ///
    /// With the true camera at `assumed · Δ`, `Δ = (t_c, δθ_c)` in the camera frame, the
    /// measured object is moved by `δp = −R·t_c + [r]×·δθ_w` and turned by `−δθ_w`, where
    /// `δθ_w = R·δθ_c` and `r` is the object position relative to the camera. Isotropic
    /// `t_c ~ N(0, σ_t²I)`, `δθ_c ~ N(0, σ_r²I)` give `Σ_pp = σ_t²I + σ_r²[r]×[r]×ᵀ`,
    /// `Σ_pθ = −σ_r²[r]×`, `Σ_θθ = σ_r²I`.
    #[must_use]
    pub fn covariance(
        &self,
        world_se3_camera: &Isometry3<f64>,
        world_p_object: &nalgebra::Vector3<f64>,
    ) -> Matrix6<f64> {
        let (st, sr) = (self.position_m2, self.rotation_rad2);
        let rx = (world_p_object - world_se3_camera.translation.vector).cross_matrix();
        let mut c = Matrix6::zeros();
        c.fixed_view_mut::<3, 3>(0, 0)
            .copy_from(&(Matrix3::identity() * st + rx * rx.transpose() * sr));
        c.fixed_view_mut::<3, 3>(0, 3).copy_from(&(-rx * sr));
        c.fixed_view_mut::<3, 3>(3, 0)
            .copy_from(&(-rx * sr).transpose());
        c.fixed_view_mut::<3, 3>(3, 3)
            .copy_from(&(Matrix3::identity() * sr));
        c
    }
}

/// The robot as perception predicts it in the camera frame: the cell's arm capsules and the
/// held plate at the **measured** joints `q_measured` through the nominal robot model, mapped
/// into the camera frame through the **assumed** `world_se3_camera`. No true pose enters.
#[must_use]
pub fn predicted_occluders(
    cell: &Workcell,
    q_measured: &[f64],
    plate: Option<&HeldPlateSpec>,
    assumed_world_se3_camera: &Isometry3<f64>,
) -> Occluders {
    occluders_in_camera(cell, q_measured, plate, assumed_world_se3_camera)
}

/// The robot as the renderer draws it, in the **true** camera frame: the same capsules and
/// plate at the **true** joints (encoder angles plus the hidden bias and repeatability) through
/// the true camera pose. Evaluation only (truth-scored occlusion); never reaches perception.
#[must_use]
pub fn true_occluders(
    cell: &Workcell,
    q_true: &[f64],
    plate: Option<&HeldPlateSpec>,
    true_world_se3_camera: &Isometry3<f64>,
) -> Occluders {
    occluders_in_camera(cell, q_true, plate, true_world_se3_camera)
}

fn occluders_in_camera(
    cell: &Workcell,
    q: &[f64],
    plate: Option<&HeldPlateSpec>,
    world_se3_camera: &Isometry3<f64>,
) -> Occluders {
    let robot = robot_occluders(cell, q, plate);
    let world = Occluders {
        capsules: robot
            .capsules
            .iter()
            .map(|c| OccluderCapsule {
                a: c.a_world,
                b: c.b_world,
                radius_m: c.radius_m,
            })
            .collect(),
        boxes: robot
            .held_box
            .iter()
            .map(|b| OccluderBox {
                frame_se3_box: b.world_se3_box,
                half_extents_m: b.half_extents_m,
            })
            .collect(),
    };
    world.transformed(&world_se3_camera.inverse())
}

/// The truth-side occlusion of one capture, and how the predicted mask compares (evaluation
/// only, ADR 0018 amendment). Every count is over the **true** object's model-edge samples:
/// those visible (not hidden by the object itself) and inside the image at the true pose in
/// the true camera.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct OcclusionScore {
    /// Samples of the true object.
    pub n_samples: usize,
    /// Of those, hidden by the robot at its true joints from the true camera (no margin).
    pub n_true_hidden: usize,
    /// Of those, removed by the predicted mask as configured (encoder joints, assumed camera,
    /// its margins) when placed at the tracker's pose estimate.
    pub n_masked: usize,
    /// Samples both masked and truly hidden.
    pub n_masked_true_hidden: usize,
}

impl OcclusionScore {
    /// Truly hidden share of the samples.
    #[must_use]
    pub fn true_hidden_fraction(&self) -> Option<f64> {
        #[allow(clippy::cast_precision_loss)]
        (self.n_samples > 0).then_some(self.n_true_hidden as f64 / self.n_samples as f64)
    }

    /// Share of the truly hidden samples that the mask removed (recall).
    #[must_use]
    pub fn recall(&self) -> Option<f64> {
        #[allow(clippy::cast_precision_loss)]
        (self.n_true_hidden > 0)
            .then_some(self.n_masked_true_hidden as f64 / self.n_true_hidden as f64)
    }

    /// Share of the masked samples that were truly visible (over-masking, `1 − precision`).
    #[must_use]
    pub fn false_mask_fraction(&self) -> Option<f64> {
        #[allow(clippy::cast_precision_loss)]
        (self.n_masked > 0)
            .then(|| (self.n_masked - self.n_masked_true_hidden) as f64 / self.n_masked as f64)
    }

    /// Truly hidden samples the mask left in (where the tracker may match the robot's edges).
    #[must_use]
    pub fn n_unmasked_true_hidden(&self) -> usize {
        self.n_true_hidden - self.n_masked_true_hidden
    }
}

impl std::ops::Add for OcclusionScore {
    type Output = Self;

    /// Element-wise sum.
    fn add(self, o: Self) -> Self {
        Self {
            n_samples: self.n_samples + o.n_samples,
            n_true_hidden: self.n_true_hidden + o.n_true_hidden,
            n_masked: self.n_masked + o.n_masked,
            n_masked_true_hidden: self.n_masked_true_hidden + o.n_masked_true_hidden,
        }
    }
}

/// The predicted mask as perception applies it, for [`score_occlusion`]: the predicted
/// occluders in the assumed camera frame, its margins, and where the tracker put the object.
#[derive(Clone, Copy, Debug)]
pub struct MaskAtEstimate<'a> {
    /// Predicted occluders (encoder joints, nominal model, assumed camera), camera frame.
    pub occluders: &'a Occluders,
    /// Metric margin (m).
    pub margin_m: f64,
    /// Angular margin (rad): `margin_px / f`.
    pub margin_rad: f64,
    /// The tracker's pose of the object in the (assumed) camera frame.
    pub est_cam_se3_obj: Isometry3<f64>,
}

/// The true object's model-edge samples for truth-side scoring (evaluation only): those the
/// model does not hide from the **true** camera at the **true** pose and that fall inside the
/// image, as object-frame points. Same geometry, spacing and budget as the tracker's samples
/// (`vg_core::model_edges`), so the shares compare with the tracker's visible fraction; nothing
/// here passes through `vg-perception`.
#[must_use]
pub fn true_edge_samples(
    true_cam: &CameraProjection,
    model: &ObjectModel,
    true_cam_se3_obj: &Isometry3<f64>,
    tracker: &ObjectTrackerConfig,
) -> Vec<Point3<f64>> {
    visible_model_edge_samples(
        model,
        true_cam,
        true_cam_se3_obj,
        tracker.sample_spacing_px,
        tracker.max_samples,
    )
    .into_iter()
    .map(|s| Point3::from(s.x_obj))
    .filter(|p| {
        true_cam
            .project(&(true_cam_se3_obj * p).coords)
            .is_some_and(|u| true_cam.inside(u, 2.0))
    })
    .collect()
}

/// Score one capture's occlusion against truth (evaluation only).
///
/// `samples_obj` are the true object's model-edge samples ([`true_edge_samples`]);
/// `true_occluders` the robot at its true joints in the **true** camera frame. A sample is
/// truly hidden when its line of sight from the true camera passes through a true occluder
/// with no margin. With `mask`, each sample is also tested as the tracker would test it: at
/// the tracker's pose, against the predicted occluders grown by the mask's margins.
#[must_use]
pub fn score_occlusion(
    samples_obj: &[Point3<f64>],
    true_cam_se3_obj: &Isometry3<f64>,
    true_occluders: &Occluders,
    mask: Option<&MaskAtEstimate<'_>>,
) -> OcclusionScore {
    let eye = Point3::origin();
    let mut s = OcclusionScore {
        n_samples: samples_obj.len(),
        ..OcclusionScore::default()
    };
    for p in samples_obj {
        let hidden = true_occluders.blocks_line_of_sight(
            &eye,
            &(true_cam_se3_obj * p),
            0.0,
            0.0,
            LINE_OF_SIGHT_END_CLEARANCE_M,
        );
        let masked = mask.is_some_and(|m| {
            m.occluders.blocks_line_of_sight(
                &eye,
                &(m.est_cam_se3_obj * p),
                m.margin_m,
                m.margin_rad,
                LINE_OF_SIGHT_END_CLEARANCE_M,
            )
        });
        s.n_true_hidden += usize::from(hidden);
        s.n_masked += usize::from(masked);
        s.n_masked_true_hidden += usize::from(hidden && masked);
    }
    s
}

/// Error of an estimated object pose against the truth, in the object frame, modulo the
/// model symmetry (the copy with the smallest rotation error).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ObjectFrameError {
    /// Time of the estimate (s).
    pub t_s: f64,
    /// Position error of the object origin (mm).
    pub pos_mm: f64,
    /// Total rotation error (deg).
    pub rot_deg: f64,
    /// Angle between the true and estimated object `+Z` axes (deg).
    pub tilt_deg: f64,
    /// Rotation about the object `+Z` axis after the tilt is removed (deg, signed).
    pub yaw_deg: f64,
    /// Reported 1σ of the position, filter plus declared systematic, per world axis (mm). `None`,
    /// with both NEES of this covariance, if the cell does not say how large the error of its
    /// camera is.
    pub sigma_pos_mm: Option<[f64; 3]>,
    /// Position-block NEES (3 DoF) with the reported covariance, filter plus declared calibration.
    #[serde(alias = "nees_pos")]
    pub nees_pos_with_calibration: Option<f64>,
    /// Position-block NEES with the filter's covariance alone (no declared systematic term):
    /// the filter's own consistency, meaningful when the camera is exactly calibrated.
    #[serde(
        default,
        alias = "nees_pos_filter",
        skip_serializing_if = "Option::is_none"
    )]
    pub nees_pos_filter_alone: Option<f64>,
    /// Full 6-DoF NEES with the reported covariance, filter plus declared calibration.
    #[serde(alias = "nees_6")]
    pub nees_6_with_calibration: Option<f64>,
}

/// [`ObjectFrameError`] of `est` (with its reported world covariance `cov`, if that is known)
/// against `truth`;
/// with `filter_cov` (the filter's covariance alone) also the position NEES on it.
#[must_use]
pub fn object_frame_error(
    t_s: f64,
    est: &Isometry3<f64>,
    cov: Option<&Matrix6<f64>>,
    filter_cov: Option<&Matrix6<f64>>,
    truth: &Isometry3<f64>,
    symmetry: &[Isometry3<f64>],
) -> ObjectFrameError {
    let identity = [Isometry3::identity()];
    let syms = if symmetry.is_empty() {
        &identity[..]
    } else {
        symmetry
    };
    let mut best: Option<(f64, Isometry3<f64>)> = None;
    for s in syms {
        let t = truth * s;
        let d = (t.rotation * est.rotation.inverse()).angle();
        if best.is_none_or(|(bd, _)| d < bd) {
            best = Some((d, t));
        }
    }
    let (_, t) = best.expect("at least one symmetry copy");
    let dp = t.translation.vector - est.translation.vector;
    let dth = (t.rotation * est.rotation.inverse()).scaled_axis();
    // Object-frame relative rotation est⁻¹·true, split into a swing (tilt) and a twist about Z.
    let rel = est.rotation.inverse() * t.rotation;
    let z_true = rel * Vector3::z();
    let tilt = z_true.z.clamp(-1.0, 1.0).acos();
    let q = rel.quaternion();
    let yaw = 2.0 * q.k.atan2(q.w);
    let yaw = (yaw + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
    let sigma = |c: &Matrix6<f64>| [0, 1, 2].map(|i| c[(i, i)].max(0.0).sqrt() * 1e3);
    let nees_pos_of = |c: &Matrix6<f64>| {
        let p3: Matrix3<f64> = c.fixed_view::<3, 3>(0, 0).into_owned();
        p3.try_inverse()
            .map(|inv| (dp.transpose() * inv * dp)[(0, 0)])
    };
    let e6 = nalgebra::Vector6::new(dp.x, dp.y, dp.z, dth.x, dth.y, dth.z);
    let nees_6 = cov
        .and_then(|c| c.try_inverse())
        .map(|inv| (e6.transpose() * inv * e6)[(0, 0)]);
    ObjectFrameError {
        t_s,
        pos_mm: dp.norm() * 1e3,
        rot_deg: dth.norm().to_degrees(),
        tilt_deg: tilt.to_degrees(),
        yaw_deg: yaw.to_degrees(),
        sigma_pos_mm: cov.map(sigma),
        nees_pos_with_calibration: cov.and_then(nees_pos_of),
        nees_pos_filter_alone: filter_cov.and_then(nees_pos_of),
        nees_6_with_calibration: nees_6,
    }
}

/// The first cold-start detection of a static-camera run, scored against the truth.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct StaticColdStart {
    /// The detector called it ambiguous (or found nothing).
    pub ambiguous: bool,
    /// Error of its best hypothesis (mm), if any.
    pub pos_mm: Option<f64>,
    /// Error of its best hypothesis (deg), if any.
    pub rot_deg: Option<f64>,
}

/// The error of the tool without the effect of the joint error that the scenario declares.
///
/// A static camera does not see the tool, so nothing can correct a joint error at the tool. It is
/// no error of the guidance, and a robot with it is still off by the full error of the tool.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ToolWithoutJointError {
    /// Position error that is left (mm).
    pub pos_mm: f64,
    /// Rotation error that is left (deg).
    pub rot_deg: f64,
    /// Distance by which the declared joint error moves the tool (mm).
    pub effect_mm: f64,
    /// Angle by which it turns the tool (deg).
    pub effect_deg: f64,
}

/// `true_tool` without the effect of a joint error, which moves the tool from `reported` to
/// `with_error`. The effect is taken out as a pose in the frame of the tool.
pub(crate) fn without_joint_error(
    true_tool: &Isometry3<f64>,
    reported: &Isometry3<f64>,
    with_error: &Isometry3<f64>,
) -> Isometry3<f64> {
    true_tool * with_error.inverse() * reported
}

/// Truth-side report of a static-camera run (evaluation only).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct StaticGuideReport {
    /// Image size (px).
    pub resolution: [u32; 2],
    /// Focal length (px).
    pub focal_px: f64,
    /// Image scale at the middle of the search (px/mm).
    pub px_per_mm: f64,
    /// Distance from the camera to the middle of the search (m).
    pub range_m: f64,
    /// Elevation of the camera, seen from there (deg).
    pub elevation_deg: f64,
    /// Direction to the camera, from the +X axis of the table (deg).
    pub azimuth_deg: f64,
    /// Assumed camera pose (world) — what perception and control use.
    pub assumed_world_se3_camera: Isometry3<f64>,
    /// True camera pose (world) — what rendered the image.
    pub true_world_se3_camera: Isometry3<f64>,
    /// The controlled tool frame in the robot's tool link.
    pub tool0_se3_tool: Isometry3<f64>,
    /// Goal of the tool frame in the object frame.
    pub object_se3_tool: Isometry3<f64>,
    /// Held plate half extents (mm), if a plate is held.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plate_half_extents_mm: Option<[f64; 3]>,
    /// Held plate pose in the robot's tool link.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool0_se3_plate: Option<Isometry3<f64>>,
    /// The tool was guided (`false`: measurement only).
    pub guide: bool,
    /// First cold start.
    pub cold_start: Option<StaticColdStart>,
    /// Measured object pose error at the last fused (visible) frame.
    pub measured: Option<ObjectFrameError>,
    /// Time of the last fused frame (s).
    pub last_visible_s: Option<f64>,
    /// Captures after lock-on.
    pub captures_after_lock: usize,
    /// Of those, captures the robot made blind.
    pub blind_after_lock: usize,
    /// `blind_after_lock / captures_after_lock` (predicted: the tracker's own verdict). Absent
    /// without a capture after lock-on.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub blind_fraction: Option<f64>,
    /// The last capture was blind by the tracker's verdict (predicted mask).
    pub hidden_at_end: bool,
    /// Truth: captures after lock-on on which the true robot hid more than
    /// `1 − mask.min_visible_fraction` of the true object's samples (zero margin).
    #[serde(default)]
    pub true_blind_after_lock: usize,
    /// `true_blind_after_lock / captures_after_lock`. Absent without a capture after lock-on.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub true_blind_fraction: Option<f64>,
    /// Truth: the true robot hid the part at the last capture (same criterion). The
    /// `require_hidden_at_end` gate and the study's hidden-at-end statistic use this.
    #[serde(default)]
    pub true_hidden_at_end: bool,
    /// Share of the visible samples the predicted mask removed at the last capture
    /// (`1 − visible_fraction`, estimate side).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub predicted_hidden_fraction_end: Option<f64>,
    /// Truth: share of the true object's samples the true robot hid at the last capture.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub true_hidden_fraction_end: Option<f64>,
    /// Mask against truth, summed over the tracked captures after lock-on.
    #[serde(default)]
    pub mask_score: OcclusionScore,
    /// [`OcclusionScore::recall`] of `mask_score`: share of the truly hidden samples the
    /// predicted mask removed (`None`: nothing was truly hidden on a tracked capture).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mask_recall: Option<f64>,
    /// [`OcclusionScore::false_mask_fraction`] of `mask_score`: share of the masked samples
    /// that were truly visible (`None`: nothing was masked).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mask_false_fraction: Option<f64>,
    /// Final position error of the controlled tool frame to the true goal (mm).
    pub final_tool_mm: f64,
    /// Final rotation error (deg).
    pub final_tool_deg: f64,
    /// The final error of the tool without the effect of the declared joint error. Only in a run
    /// with such an error.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_without_joint_error: Option<ToolWithoutJointError>,
    /// Static gate failures (empty = pass).
    pub failure_reasons: Vec<String>,
}

impl StaticGuideReport {
    /// Static-camera gate failures.
    #[must_use]
    pub fn gate_failures(&self, g: &StaticGates) -> Vec<String> {
        let mut out = Vec::new();
        if let Some(e) = &self.measured {
            if let Some(m) = g.max_object_pos_mm
                && exceeds(e.pos_mm, m)
            {
                out.push(format!(
                    "measured object position error {:.2} mm > {m} mm",
                    e.pos_mm
                ));
            }
            if let Some(m) = g.max_object_rot_deg
                && exceeds(e.rot_deg, m)
            {
                out.push(format!(
                    "measured object rotation error {:.2}° > {m}°",
                    e.rot_deg
                ));
            }
        } else if g.max_object_pos_mm.is_some() || g.max_object_rot_deg.is_some() {
            out.push("object never measured".to_owned());
        }
        if let Some(m) = g.max_final_tool_mm
            && exceeds(self.final_tool_mm, m)
        {
            out.push(format!(
                "final tool error {:.2} mm > {m} mm",
                self.final_tool_mm
            ));
        }
        if let Some(m) = g.max_final_tool_deg
            && exceeds(self.final_tool_deg, m)
        {
            out.push(format!(
                "final tool error {:.2}° > {m}°",
                self.final_tool_deg
            ));
        }
        let judged = [
            (g.max_tool_without_joint_error_mm, "mm"),
            (g.max_tool_without_joint_error_deg, "°"),
        ];
        // Without a joint error there is nothing to take out.
        let [mm, deg] = self
            .tool_without_joint_error
            .map_or([self.final_tool_mm, self.final_tool_deg], |t| {
                [t.pos_mm, t.rot_deg]
            });
        for ((limit, unit), value) in judged.into_iter().zip([mm, deg]) {
            if let Some(m) = limit
                && exceeds(value, m)
            {
                out.push(format!(
                    "final tool error without the joint error {value:.2} {unit} > {m} {unit}"
                ));
            }
        }
        if g.require_hidden_at_end && !self.true_hidden_at_end {
            out.push("the part was still visible at the end (truth)".to_owned());
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use vg_sim::{CalibrationMismatch, Cell, CellDeviations, FIXED_CAMERA_CELL};

    use super::*;

    fn fixed_camera() -> &'static Cell {
        Cell::built_in_with_name(FIXED_CAMERA_CELL).unwrap()
    }

    #[test]
    fn a_limit_fails_on_a_missing_or_undefined_value() {
        let gates = StaticGates {
            max_object_pos_mm: Some(1.0),
            max_object_rot_deg: Some(1.0),
            max_final_tool_mm: Some(1.0),
            max_final_tool_deg: Some(1.0),
            ..StaticGates::default()
        };
        let good = StaticGuideReport {
            measured: Some(ObjectFrameError::default()),
            ..StaticGuideReport::default()
        };
        assert_eq!(good.gate_failures(&gates), Vec::<String>::new());

        let only_rotation = StaticGates {
            max_object_rot_deg: Some(1.0),
            ..StaticGates::default()
        };
        let unmeasured = StaticGuideReport::default();
        assert_eq!(
            unmeasured.gate_failures(&only_rotation),
            ["object never measured"]
        );
        assert_eq!(unmeasured.gate_failures(&gates), ["object never measured"]);

        let undefined = StaticGuideReport {
            measured: Some(ObjectFrameError {
                pos_mm: f64::NAN,
                rot_deg: f64::NAN,
                ..ObjectFrameError::default()
            }),
            final_tool_mm: f64::NAN,
            final_tool_deg: f64::NAN,
            ..StaticGuideReport::default()
        };
        assert_eq!(undefined.gate_failures(&gates).len(), 4);
    }

    /// The full error has no say in the limit for the rest, and the rest none in the other one.
    #[test]
    fn the_error_without_the_joint_error_has_its_own_limit() {
        let gates = StaticGates {
            max_tool_without_joint_error_mm: Some(1.5),
            max_tool_without_joint_error_deg: Some(0.5),
            ..StaticGates::default()
        };
        let report = |pos_mm: f64, rot_deg: f64| StaticGuideReport {
            final_tool_mm: 4.0,
            final_tool_deg: 0.7,
            tool_without_joint_error: Some(ToolWithoutJointError {
                pos_mm,
                rot_deg,
                ..ToolWithoutJointError::default()
            }),
            ..StaticGuideReport::default()
        };
        assert_eq!(report(1.4, 0.4).gate_failures(&gates), Vec::<String>::new());
        assert_eq!(
            report(1.6, 0.6).gate_failures(&gates),
            [
                "final tool error without the joint error 1.60 mm > 1.5 mm",
                "final tool error without the joint error 0.60 ° > 0.5 °"
            ]
        );
        assert_eq!(report(f64::NAN, f64::NAN).gate_failures(&gates).len(), 2);
        // Without a declared joint error the full error is judged.
        let none = StaticGuideReport {
            tool_without_joint_error: None,
            ..report(0.0, 0.0)
        };
        assert_eq!(none.gate_failures(&gates).len(), 2);
    }

    /// A guidance that brings the reported tool to its goal has no error left, whatever the joint
    /// error does. One that is 3 mm off has 3 mm left, in any direction.
    #[test]
    fn only_the_joint_error_is_taken_out() {
        let pose = |x: f64, y: f64, z: f64, angle: f64| {
            Isometry3::from_parts(
                Translation3::new(x, y, z),
                UnitQuaternion::from_euler_angles(angle, 0.5 * angle, -angle),
            )
        };
        let goal = pose(0.5, -0.1, 0.2, 3.0);
        let effect = pose(0.003, -0.002, 0.001, 0.007);
        let left = |guidance: Isometry3<f64>| {
            let reported = goal * guidance;
            let with_error = reported * effect;
            let rest = without_joint_error(&with_error, &reported, &with_error);
            (goal.inverse() * rest).translation.vector.norm() * 1e3
        };
        assert!(left(Isometry3::identity()) < 1e-9);
        for off in [[3e-3, 0.0, 0.0], [0.0, -3e-3, 0.0], [0.0, 0.0, 3e-3]] {
            let mm = left(pose(off[0], off[1], off[2], 0.0));
            assert!((mm - 3.0).abs() < 1e-9, "{mm}");
        }
        // A simulated error that is twice the declared one is not taken out in full.
        let twice = goal * effect * effect;
        let rest = without_joint_error(&twice, &goal, &(goal * effect));
        let mm = (goal.inverse() * rest).translation.vector.norm() * 1e3;
        assert!(mm > 3.5, "{mm}");
    }

    #[test]
    fn object_frame_error_splits_tilt_and_yaw() {
        let truth = Isometry3::from_parts(
            Translation3::new(0.1, 0.2, 0.3),
            UnitQuaternion::from_euler_angles(0.0, 0.0, 0.4),
        );
        let yawed = truth * UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 0.01);
        let e = object_frame_error(0.0, &yawed, None, None, &truth, &[]);
        assert!(e.tilt_deg < 1e-9 && (e.yaw_deg.abs() - 0.01f64.to_degrees()).abs() < 1e-9);
        let tilted = truth * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 0.02);
        let e = object_frame_error(0.0, &tilted, None, None, &truth, &[]);
        assert!((e.tilt_deg - 0.02f64.to_degrees()).abs() < 1e-9 && e.yaw_deg.abs() < 1e-9);
        assert!(e.pos_mm < 1e-9);
    }

    /// The declared covariance matches a Monte Carlo through the workcell's true-vs-assumed
    /// external camera chain (the error the G8 study draws).
    #[test]
    fn systematic_covariance_matches_the_calibration_chain() {
        let cell = fixed_camera();
        let stated = cell.spec().uncertainty.external_camera.flatten().unwrap();
        let set = cell.assumed_calibration().unwrap();
        let assumed_cam = set.external_camera().unwrap().parent_se3_camera;
        let aim = set.world_se3_table().unwrap() * Point3::new(0.0, 0.0, 0.04);
        let obj = Isometry3::from_parts(Translation3::from(aim.coords), UnitQuaternion::identity());
        let mut rng = vg_core::DeterministicRng::new(7);
        let n = 600;
        let mut acc = Matrix6::<f64>::zeros();
        for _ in 0..n {
            let cameras = CalibrationMismatch {
                ext_d_mm: [0; 3].map(|_| rng.normal(0.0, stated.position_sigma_mm)),
                ext_drot_deg: [0; 3].map(|_| rng.normal(0.0, stated.rotation_sigma_deg)),
                ..CalibrationMismatch::default()
            };
            let deviations = CellDeviations {
                cameras,
                ..CellDeviations::default()
            };
            let cell = Workcell::from_cell(cell, &deviations).unwrap();
            let t = cell
                .true_calibration()
                .inner()
                .external_camera()
                .unwrap()
                .parent_se3_camera;
            // The camera measures the true object exactly; perception maps it with the assumed pose.
            let est = assumed_cam * (t.inverse() * obj);
            let dp = obj.translation.vector - est.translation.vector;
            let dth = (obj.rotation * est.rotation.inverse()).scaled_axis();
            let v = nalgebra::Vector6::new(dp.x, dp.y, dp.z, dth.x, dth.y, dth.z);
            acc += v * v.transpose();
        }
        let mc = acc / f64::from(n);
        let error = StaticCameraError::stated(&set).unwrap();
        let want = error.covariance(&assumed_cam, &obj.translation.vector);
        for i in 0..6 {
            for j in 0..6 {
                let scale = (want[(i, i)] * want[(j, j)]).sqrt();
                assert!(
                    (mc[(i, j)] - want[(i, j)]).abs() < 0.2 * scale,
                    "({i},{j}) mc {} want {}",
                    mc[(i, j)],
                    want[(i, j)]
                );
            }
        }
    }

    /// The formula for the static camera gives the matrix of the general call that every observer
    /// uses.
    #[test]
    fn the_covariance_of_the_static_camera_is_that_of_the_general_call() {
        use nalgebra::{Const, Dyn};
        use vg_core::{Jacobian, Source, pose_effect};
        let set = fixed_camera().assumed_calibration().unwrap();
        let camera = set.external_camera().unwrap().parent_se3_camera;
        let object = set.world_se3_table().unwrap() * Point3::new(0.0, 0.0, 0.04);

        let seen = set
            .covariance_seen_by(Observer::ExternalCamera, |source| match source {
                Source::CameraPose => pose_effect(&camera, &object),
                Source::Lens => Jacobian::zeros_generic(Const, Dyn(9)),
                _ => unreachable!("a static camera has no {source:?}"),
            })
            .unwrap();
        let error = StaticCameraError::stated(&set).unwrap();
        let want = error.covariance(&camera, &object.coords);
        for i in 0..6 {
            for j in 0..6 {
                let scale = (want[(i, i)] * want[(j, j)]).sqrt();
                let got = seen.covariance[(i, j)];
                assert!((got - want[(i, j)]).abs() < 1e-9 * scale, "({i},{j})");
            }
        }
        assert_eq!(seen.taken_as_exact.len(), 9);
    }

    /// Truth-scored occlusion: a box half-way to a grid of samples hides those behind it; a
    /// mask placed exactly on it masks exactly those, a shifted mask misses some and masks
    /// visible ones, and no mask masks nothing.
    #[test]
    fn occlusion_score_compares_the_mask_with_the_true_occluders() {
        let samples: Vec<Point3<f64>> = (-30..30)
            .flat_map(|i| {
                (-10..10).map(move |j| Point3::new(f64::from(i) * 0.01, f64::from(j) * 0.01, 0.0))
            })
            .collect();
        let cam_se3_obj = Isometry3::translation(0.0, 0.0, 1.0);
        // A box over x in [0, 0.1] at half the depth of the samples.
        let hide = |dx: f64| Occluders {
            capsules: Vec::new(),
            boxes: vec![OccluderBox {
                frame_se3_box: Isometry3::translation(0.05 + dx, 0.0, 0.5),
                half_extents_m: [0.05, 0.2, 0.005],
            }],
        };
        let truth = hide(0.0);
        let none = score_occlusion(&samples, &cam_se3_obj, &truth, None);
        assert_eq!(none.n_samples, 1200);
        // Hidden: x_sample / 2 in [0, 0.1], the 21 columns x = 0 .. 0.2 of 20 samples each.
        assert_eq!(none.n_true_hidden, 420);
        assert_eq!(none.n_masked, 0);
        assert_eq!(none.recall(), Some(0.0));
        assert_eq!(none.false_mask_fraction(), None);
        fn at(occ: &Occluders, est_cam_se3_obj: Isometry3<f64>) -> MaskAtEstimate<'_> {
            MaskAtEstimate {
                occluders: occ,
                margin_m: 0.0,
                margin_rad: 0.0,
                est_cam_se3_obj,
            }
        }
        let exact = score_occlusion(
            &samples,
            &cam_se3_obj,
            &truth,
            Some(&at(&truth, cam_se3_obj)),
        );
        assert_eq!(exact.recall(), Some(1.0));
        assert_eq!(exact.false_mask_fraction(), Some(0.0));
        let shifted = hide(0.01);
        let off = score_occlusion(
            &samples,
            &cam_se3_obj,
            &truth,
            Some(&at(&shifted, cam_se3_obj)),
        );
        assert!(
            off.recall().unwrap() < 1.0 && off.recall().unwrap() > 0.5,
            "{off:?}"
        );
        assert!(off.false_mask_fraction().unwrap() > 0.0, "{off:?}");
        assert_eq!(
            off.n_unmasked_true_hidden(),
            off.n_true_hidden - off.n_masked_true_hidden
        );
        // A margin covers the shift.
        let grown = MaskAtEstimate {
            margin_m: 0.011,
            ..at(&shifted, cam_se3_obj)
        };
        let covered = score_occlusion(&samples, &cam_se3_obj, &truth, Some(&grown));
        assert_eq!(covered.recall(), Some(1.0), "{covered:?}");
    }

    /// The camera of the cell was placed by these numbers, which the file has as a pose.
    #[test]
    fn the_view_of_the_built_in_camera_has_the_numbers_that_it_was_placed_by() {
        let cell = Workcell::nominal(fixed_camera()).unwrap();
        let assumed = cell.assumed_calibration();
        let spec = StaticCameraSpec::default();
        let by_design = StaticView {
            resolution: [1920, 1200],
            focal_px: 2730.0,
            px_per_mm: 2730.0 / 850.0,
            range_m: 0.85,
            elevation_deg: 70.0,
            azimuth_deg: 180.0,
        };
        assert_eq!(spec.view(assumed), Ok(by_design));
        // The search is where it looks, and its scale is that of the place.
        let beside = StaticCameraSpec {
            search_center_mm: [100.0, 0.0, 40.0],
            ..spec.clone()
        };
        let beside = beside.view(assumed).unwrap();
        assert!(
            beside.range_m > 0.88 && beside.px_per_mm < 3.11,
            "{beside:?}"
        );
        // It does not see that far, and nothing is behind it.
        for outside in [[400.0, 0.0, 40.0], [-350.0, 0.0, 400.0]] {
            let search_center_mm = outside;
            let spec = StaticCameraSpec {
                search_center_mm,
                ..spec.clone()
            };
            let error = spec.view(assumed).unwrap_err();
            assert_eq!(error.path, "task.static_camera.search_center_mm");
        }
    }
}
