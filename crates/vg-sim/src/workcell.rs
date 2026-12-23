//! The simulated cell: the true scene and the true and assumed calibration, derived from a cell
//! file ([`crate::cell`]) and a scenario's deviations.

use std::f64::consts::FRAC_PI_2;
use std::sync::{Arc, OnceLock};

use etendue_core::calibration::{
    BrownConrady5, CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
};
use etendue_kinematics::RobotModel;
use etendue_scene::{FrameGraph, FrameRef, SceneSpec};
use nalgebra::Isometry3;
use serde::{Deserialize, Serialize};
use vg_core::{AssumedCalibration, CalibrationSet, Observer, TrueCalibration, m_to_mm};

use crate::appearance::CellAppearance;
use crate::cell::{Cell, StereoRole, true_scene};
use crate::disturbance::{
    CalibrationMismatch, LaserCalibrationMismatch, StereoCalibrationMismatch,
};
use crate::error::{Result, SimError};
use crate::lighting::CellRenderContext;
use crate::raster::{MAX_CELL_PIXELS, pixels};

/// The bundled UR5e robot manifest (`assets/robots/ur5e/robot.json`) the kinematic model is
/// built from. Its `visuals` name the per-link meshes (`meshes/<link>.glb`, link frame) that
/// a viewer may attach to the poses of [`Workcell::link_poses_world`].
pub const UR5E_MANIFEST_JSON: &str = include_str!("../../../assets/robots/ur5e/robot.json");
/// Scene id of the robot: its link frames are named `"<id>/<link>"`.
pub const UR5E_ROBOT_ID: &str = "ur5e";

/// Size of the worktable top (metres, along table X and Y), centred on the table frame.
/// Large enough that the external camera sees only tabletop (checked by a test).
pub const TABLE_TOP_SIZE_M: [f64; 2] = [0.60, 0.50];
/// World height of the floor (metres). The robot base (world `z = 0`) stands on a pedestal
/// and the table is a workbench; both rise from this floor.
pub const FLOOR_Z_WORLD_M: f64 = -0.75;
/// Footprint of the robot pedestal (metres), centred under the robot base.
pub const PEDESTAL_SIZE_M: [f64; 2] = [0.25, 0.25];

/// Default UR5e joint posture: shoulder lifted, elbow bent, wrist pointing straight down.
pub const DEFAULT_INITIAL_Q: [f64; 6] = [0.0, -FRAC_PI_2, FRAC_PI_2, -FRAC_PI_2, -FRAC_PI_2, 0.0];

/// Named link pose in world coordinates (metres), used for 3D visualization.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct LinkPose {
    /// URDF link name.
    pub name: String,
    /// `world_se3_link` in SI metres.
    pub world_se3_link: Isometry3<f64>,
}

/// A static (eye-to-hand) camera that replaces the cell's default external camera (G8,
/// ADR 0018). It is the *assumed* camera: intrinsics, resolution and its pose on the table; the
/// true camera is this one moved by `CalibrationMismatch::ext_*`.
#[derive(Clone, Debug)]
pub struct ExternalCameraOverride {
    /// Intrinsics and distortion.
    pub params: CameraParams,
    /// Image size (px).
    pub resolution: [u32; 2],
    /// Assumed camera pose in the (assumed) table frame: the camera is mounted on the cell.
    pub table_se3_camera: Isometry3<f64>,
}

/// A cell in simulation: its file, the true scene, and the true and the assumed calibration.
#[derive(Clone)]
pub struct Workcell {
    cell: Cell,
    scene: SceneSpec,
    frame_graph: FrameGraph,
    frames: CellFrames,
    true_cal: TrueCalibration,
    assumed_cal: AssumedCalibration,
    appearance: CellAppearance,
    render_ctx: OnceLock<Arc<CellRenderContext>>,
}

/// Indices in the frame graph of the scene items with a role.
#[derive(Clone, Copy, Debug)]
struct CellFrames {
    base: usize,
    tcp: usize,
    table: usize,
    cam_eih: usize,
    cam_ext: usize,
    stereo_eih: Option<[usize; 2]>,
    stereo_ext: Option<[usize; 2]>,
}

/// Build standard pinhole + mild Brown-Conrady camera intrinsics for a given resolution.
#[must_use]
pub fn default_camera_params(fx: f64, resolution: [u32; 2]) -> CameraParams {
    CameraParams::new(
        ProjectionParams::Pinhole,
        DistortionParams::BrownConrady5 {
            params: BrownConrady5 {
                k1: -0.06,
                k2: 0.015,
                k3: 0.0,
                p1: 0.0,
                p2: 0.0,
                iters: 8,
            },
        },
        SensorParams::Identity,
        FxFyCxCy {
            fx,
            fy: fx,
            cx: f64::from(resolution[0]) * 0.5,
            cy: f64::from(resolution[1]) * 0.5,
        },
    )
}

/// How the true cell differs from its cell file. The errors of the joint encoders act in the
/// loop ([`crate::ActuatorLimits::joint_bias_rad`]) and do not change the cell.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CellDeviations {
    /// Errors of the wrist camera's and the external camera's mounting.
    pub cameras: CalibrationMismatch,
    /// Error of the laser's light sheet.
    pub laser: LaserCalibrationMismatch,
    /// Errors within the stereo pairs.
    pub stereo: StereoCalibrationMismatch,
}

impl CellDeviations {
    fn check_finite(&self) -> Result<()> {
        for (name, group) in [
            ("calibration_mismatch", serde_json::to_value(self.cameras)?),
            ("laser_mismatch", serde_json::to_value(self.laser)?),
            ("stereo_mismatch", serde_json::to_value(self.stereo)?),
        ] {
            // JSON writes a number that is not finite as `null`.
            for (field, value) in group.as_object().into_iter().flatten() {
                let list = value.as_array().into_iter().flatten().enumerate();
                let bad = list
                    .filter(|(_, v)| v.is_null())
                    .map(|(i, _)| format!("[{i}]"));
                let bad = value
                    .is_null()
                    .then(String::new)
                    .into_iter()
                    .chain(bad)
                    .next();
                if let Some(index) = bad {
                    return Err(SimError::InvalidConfig(format!(
                        "{name}.{field}{index} must be a finite number"
                    )));
                }
            }
        }
        Ok(())
    }

    /// A deviation of a stereo pair needs the pair, and leaves the right eye on its side.
    /// `truth` is the calibration with this deviation.
    fn check_stereo(&self, truth: &CalibrationSet) -> Result<()> {
        let StereoCalibrationMismatch {
            eih_baseline_mm,
            eih_vergence_deg,
            eih_pitch_deg,
            eih_roll_deg,
            ext_baseline_mm,
            ext_vergence_deg,
            ext_pitch_deg,
            ext_roll_deg,
        } = self.stereo;
        let wrist = [
            ("eih_baseline_mm", eih_baseline_mm),
            ("eih_vergence_deg", eih_vergence_deg),
            ("eih_pitch_deg", eih_pitch_deg),
            ("eih_roll_deg", eih_roll_deg),
        ];
        let external = [
            ("ext_baseline_mm", ext_baseline_mm),
            ("ext_vergence_deg", ext_vergence_deg),
            ("ext_pitch_deg", ext_pitch_deg),
            ("ext_roll_deg", ext_roll_deg),
        ];
        for (role, rig, fields) in [
            ("wrist_stereo", &truth.stereo_eih, wrist),
            ("external_stereo", &truth.stereo_ext, external),
        ] {
            let problem = if let Some(rig) = rig {
                let x_mm = m_to_mm(rig.left_se3_right.translation.x);
                // Rounding leaves less than this when the two eyes are in one place.
                (x_mm < 1e-6).then(|| {
                    let (field, value) = fields[0];
                    format!(
                        "stereo_mismatch.{field} = {value} puts the right camera of \
                         roles.{role} at x = {x_mm:.3} mm of the left one; it must stay on the \
                         +X side"
                    )
                })
            } else {
                let set = fields.iter().find(|(_, value)| *value != 0.0);
                set.map(|(field, _)| {
                    format!("stereo_mismatch.{field} is set, but the cell has no roles.{role}")
                })
            };
            if let Some(problem) = problem {
                return Err(SimError::InvalidConfig(problem));
            }
        }
        Ok(())
    }
}

impl Workcell {
    /// The simulated cell of `cell`: perception and control get its calibration as the assumed
    /// one, and `deviations` move the true sensors away from it.
    ///
    /// # Errors
    /// - [`SimError::UnsupportedCell`] for a cell that the simulator cannot run yet
    ///   ([`Cell::assumed_calibration`]);
    /// - [`SimError::InvalidConfig`] for a deviation that is not finite, that puts the laser plane
    ///   behind the camera or the right eye of a stereo pair on the other side of the left one,
    ///   or that belongs to a laser plane or stereo pair which the cell does not have; and for
    ///   `force_grazing_incidence`, which changes the assumed calibration and is therefore
    ///   another cell, not a deviation.
    pub fn from_cell(cell: &Cell, deviations: &CellDeviations) -> Result<Self> {
        if deviations.laser.force_grazing_incidence {
            return Err(SimError::InvalidConfig(
                "force_grazing_incidence is not a deviation: it changes the assumed laser plane"
                    .to_owned(),
            ));
        }
        deviations.check_finite()?;
        let assumed = cell.assumed_calibration()?;
        let truth = deviations.cameras.apply_to_true(&assumed);
        let truth = deviations.laser.apply_to_set(&truth);
        let truth = deviations.stereo.apply_to_true(&truth);
        deviations.check_stereo(&truth)?;
        if assumed.laser_plane.is_none() && deviations.laser != LaserCalibrationMismatch::default()
        {
            return Err(SimError::InvalidConfig(
                "laser_mismatch is set, but the cell has no laser plane".to_owned(),
            ));
        }
        if let (Some(told), Some(real)) = (assumed.laser_plane, truth.laser_plane)
            && real.offset_m <= 0.0
        {
            return Err(SimError::InvalidConfig(format!(
                "laser_mismatch.offset_mm = {} puts the true laser plane behind the camera: the \
                 cell's plane is {} mm in front of it",
                deviations.laser.offset_mm,
                m_to_mm(told.offset_m)
            )));
        }
        Self::assemble(cell.clone(), assumed, truth)
    }

    fn assemble(cell: Cell, assumed: CalibrationSet, truth: CalibrationSet) -> Result<Self> {
        assumed.check_exact_against(&truth)?;
        let scene = true_scene(cell.spec(), &assumed, &truth);
        scene.validate()?;
        let robot = cell.robot();
        let graph = FrameGraph::build(&scene, &[robot.links().to_vec()])?;
        let frame = |id: &str| {
            graph
                .index_of(id)
                .ok_or_else(|| SimError::InvalidConfig(format!("no frame `{id}` in the cell")))
        };
        let roles = &cell.spec().roles;
        // `Cell::assumed_calibration` refuses a cell without these cameras.
        let camera = |role: &Option<String>| frame(role.as_deref().unwrap_or_default());
        let pair = |role: &Option<StereoRole>| {
            role.as_ref()
                .map(|s| Ok::<_, SimError>([frame(&s.left)?, frame(&s.right)?]))
                .transpose()
        };
        let link = |name: &str| frame(FrameRef::robot_link(&roles.robot, name).as_str());
        let frames = CellFrames {
            base: link(&robot.links()[robot.base_link()])?,
            tcp: frame(cell.tool_frame().as_str())?,
            table: frame(&roles.table)?,
            cam_eih: camera(&roles.wrist_camera)?,
            cam_ext: camera(&roles.external_camera)?,
            stereo_eih: pair(&roles.wrist_stereo)?,
            stereo_ext: pair(&roles.external_stereo)?,
        };
        Ok(Self {
            appearance: cell.spec().appearance.for_renderer(),
            cell,
            scene,
            frame_graph: graph,
            frames,
            true_cal: TrueCalibration::new(truth),
            assumed_cal: AssumedCalibration::new(assumed),
            render_ctx: OnceLock::new(),
        })
    }

    /// The built-in cell ([`Cell::ur5e_bench`]) with errors of the camera mounting.
    ///
    /// # Errors
    /// As [`Self::from_cell`].
    pub fn new(mismatch: &CalibrationMismatch) -> Result<Self> {
        Self::new_with_laser(mismatch, &LaserCalibrationMismatch::default())
    }

    /// [`Self::new`] with an error of the laser plane.
    ///
    /// # Errors
    /// As [`Self::from_cell`].
    pub fn new_with_laser(
        mismatch: &CalibrationMismatch,
        laser_mismatch: &LaserCalibrationMismatch,
    ) -> Result<Self> {
        Self::new_with_calibration(
            mismatch,
            laser_mismatch,
            &StereoCalibrationMismatch::default(),
        )
    }

    /// [`Self::new_with_laser`] with errors within the stereo pairs.
    ///
    /// # Errors
    /// As [`Self::from_cell`].
    pub fn new_with_calibration(
        mismatch: &CalibrationMismatch,
        laser_mismatch: &LaserCalibrationMismatch,
        stereo_mismatch: &StereoCalibrationMismatch,
    ) -> Result<Self> {
        Self::new_with_external(mismatch, laser_mismatch, stereo_mismatch, None)
    }

    /// [`Self::new_with_calibration`] with the external camera of the built-in cell replaced by
    /// `external` ([`Cell::with_external_camera`]). Everything else stays: no other item of a
    /// cell may hang on a camera.
    ///
    /// # Errors
    /// As [`Self::from_cell`], and when `external` is not a valid camera.
    pub fn new_with_external(
        mismatch: &CalibrationMismatch,
        laser_mismatch: &LaserCalibrationMismatch,
        stereo_mismatch: &StereoCalibrationMismatch,
        external: Option<&ExternalCameraOverride>,
    ) -> Result<Self> {
        let mut cell = Cell::ur5e_bench().clone();
        if let Some(external) = external {
            cell = cell.with_external_camera(external)?;
        }
        let deviations = CellDeviations {
            cameras: *mismatch,
            laser: *laser_mismatch,
            stereo: *stereo_mismatch,
        };
        if laser_mismatch.force_grazing_incidence {
            deviations.check_finite()?;
            // Another laser mounting, known to the controller as well.
            let assumed = laser_mismatch.apply_to_set(&cell.assumed_calibration()?);
            let truth = stereo_mismatch.apply_to_true(&mismatch.apply_to_true(&assumed));
            deviations.check_stereo(&truth)?;
            return Self::assemble(cell, assumed, truth);
        }
        Self::from_cell(&cell, &deviations)
    }

    /// The cell file and robot this simulation was built from: assumed values only.
    #[must_use]
    pub const fn cell(&self) -> &Cell {
        &self.cell
    }

    /// The appearance: light, tabletop and floor of the cell, and the renderer's part material
    /// and exposure (ADR 0012).
    #[must_use]
    pub const fn appearance(&self) -> &CellAppearance {
        &self.appearance
    }

    /// Scale the eye-in-hand camera's resolution and intrinsics, and what is stated about their
    /// errors, by `factor` in both the true and the assumed calibration. The field of view, the
    /// distortion and the mount stay. Used by
    /// scenarios that need a finer wrist camera (G7 object tracking runs at 640×480).
    ///
    /// # Errors
    /// Returns an error unless `factor` is positive, the scaled resolution is whole and all
    /// cameras together stay within [`MAX_CELL_PIXELS`].
    pub fn with_eye_in_hand_scale(mut self, factor: f64) -> Result<Self> {
        if (factor - 1.0).abs() < 1e-12 {
            return Ok(self);
        }
        // The scene keeps the wrist camera's unscaled resolution, so that camera is left out.
        let wrist = self.cell.spec().roles.wrist_camera.as_ref();
        let others = self.scene.cameras.iter().filter(|c| Some(&c.id) != wrist);
        let others = others.map(|c| pixels(c.resolution)).sum::<u64>();
        let scale = |set: &mut CalibrationSet| -> Result<()> {
            let cal = &mut set.eye_in_hand;
            let res = cal.resolution.map(|r| f64::from(r) * factor);
            if factor.is_nan()
                || factor <= 0.0
                || res.iter().any(|r| (r - r.round()).abs() > 1e-9 || *r < 1.0)
            {
                return Err(SimError::InvalidConfig(format!(
                    "eye-in-hand scale {factor} gives resolution {res:?}"
                )));
            }
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let resolution = res.map(|r| r.round() as u32);
            if others.saturating_add(pixels(resolution)) > MAX_CELL_PIXELS {
                let [w, h] = resolution;
                return Err(SimError::InvalidConfig(format!(
                    "eye-in-hand scale {factor} gives {w} x {h} pixels; all cameras together \
                     must have at most {MAX_CELL_PIXELS} pixels"
                )));
            }
            cal.resolution = resolution;
            let k = &mut cal.params.intrinsics;
            k.fx *= factor;
            k.fy *= factor;
            k.cx *= factor;
            k.cy *= factor;
            set.uncertainty.focal_sigma_px *= factor;
            set.uncertainty.principal_sigma_px *= factor;
            if let Some(c) = &mut set.calibration_covariance {
                c.scale_image(Observer::WristCamera, factor);
            }
            Ok(())
        };
        let mut true_set = self.true_cal.inner().clone();
        let mut assumed_set = self.assumed_cal.inner().clone();
        scale(&mut true_set)?;
        scale(&mut assumed_set)?;
        self.true_cal = TrueCalibration::new(true_set);
        self.assumed_cal = AssumedCalibration::new(assumed_set);
        Ok(self)
    }

    /// Light geometry and surface textures for the lit renderer, built on first use from
    /// the **true** table pose (simulator and evaluation only; never perception).
    #[must_use]
    pub fn render_context(&self) -> &CellRenderContext {
        self.render_ctx.get_or_init(|| {
            Arc::new(CellRenderContext::new(
                self.true_cal.inner().world_se3_table,
                self.cell.spec().table_size_m,
                self.cell.spec().floor_z_m,
                self.appearance().clone(),
            ))
        })
    }

    /// Borrow the underlying `etendue_kinematics::RobotModel`.
    #[must_use]
    pub const fn robot(&self) -> &RobotModel {
        self.cell.robot()
    }

    /// The true scene: the cell file's scene with every deviation applied (simulator only).
    #[must_use]
    pub const fn scene(&self) -> &SceneSpec {
        &self.scene
    }

    /// Borrow ground-truth calibration (for simulator and independent evaluator only).
    #[must_use]
    pub const fn true_calibration(&self) -> &TrueCalibration {
        &self.true_cal
    }

    /// Borrow assumed calibration (passed to perception and control).
    #[must_use]
    pub const fn assumed_calibration(&self) -> &AssumedCalibration {
        &self.assumed_cal
    }

    /// Nominal worktable centre in world coordinates (metres).
    #[must_use]
    pub fn table_centre_world_m(&self) -> [f64; 3] {
        self.assumed_cal
            .inner()
            .world_se3_table
            .translation
            .vector
            .into()
    }

    /// Resolve true world poses at joint state `q`.
    #[must_use]
    pub fn resolve_true_poses(&self, q: &[f64]) -> ResolvedCellPoses {
        let link_poses = self.robot().link_poses(q);
        let world_frames = self.frame_graph.resolve(|_, link_idx| link_poses[link_idx]);
        let f = &self.frames;
        let pair = |p: Option<[usize; 2]>| p.map(|[l, r]| (world_frames[l], world_frames[r]));
        ResolvedCellPoses {
            world_se3_base: world_frames[f.base],
            world_se3_tcp: world_frames[f.tcp],
            world_se3_cam_eih: world_frames[f.cam_eih],
            world_se3_cam_eih_stereo: pair(f.stereo_eih),
            world_se3_cam_ext: world_frames[f.cam_ext],
            world_se3_cam_ext_stereo: pair(f.stereo_ext),
            world_se3_table: world_frames[f.table],
        }
    }

    /// Compute assumed eye-in-hand camera pose in world using `AssumedCalibration`
    /// and current joint positions `q` (no ground truth leaked!).
    #[must_use]
    pub fn assumed_world_se3_cam_eih(&self, q: &[f64]) -> Isometry3<f64> {
        let base_se3_tcp = self.robot().tcp_pose(q);
        base_se3_tcp * self.assumed_cal.inner().eye_in_hand.parent_se3_camera
    }

    /// Assumed wrist stereo `(left, right)` camera poses in the world at joint state `q`; `None`
    /// for a cell without the pair.
    #[must_use]
    pub fn assumed_world_se3_cam_eih_stereo(
        &self,
        q: &[f64],
    ) -> Option<(Isometry3<f64>, Isometry3<f64>)> {
        let rig = self.assumed_cal.inner().stereo_eih.as_ref()?;
        let base_se3_tcp = self.robot().tcp_pose(q);
        Some((
            base_se3_tcp * rig.left.parent_se3_camera,
            base_se3_tcp * rig.right.parent_se3_camera,
        ))
    }

    /// Assumed external stereo `(left, right)` camera poses in the world; `None` for a cell
    /// without the pair.
    #[must_use]
    pub fn assumed_world_se3_cam_ext_stereo(&self) -> Option<(Isometry3<f64>, Isometry3<f64>)> {
        let rig = self.assumed_cal.inner().stereo_ext.as_ref()?;
        Some((rig.left.parent_se3_camera, rig.right.parent_se3_camera))
    }

    /// All robot link poses in the world frame, for 3D visualization.
    #[must_use]
    pub fn link_poses_world(&self, q: &[f64]) -> Vec<LinkPose> {
        self.robot()
            .link_poses(q)
            .into_iter()
            .zip(self.robot().links().iter())
            .map(|(iso, name)| LinkPose {
                name: name.clone(),
                world_se3_link: iso,
            })
            .collect()
    }
}

/// Snapshot of true world poses for one simulation state.
#[derive(Clone, Debug)]
pub struct ResolvedCellPoses {
    /// Robot base in world (`world_se3_base`).
    pub world_se3_base: Isometry3<f64>,
    /// Robot tool link in world (`world_se3_tcp`).
    pub world_se3_tcp: Isometry3<f64>,
    /// True monocular eye-in-hand camera pose in world (`world_se3_cam_eih`).
    pub world_se3_cam_eih: Isometry3<f64>,
    /// True wrist stereo `(left, right)` camera poses in world, if the cell has the pair.
    pub world_se3_cam_eih_stereo: Option<(Isometry3<f64>, Isometry3<f64>)>,
    /// True monocular external overhead camera pose in world (`world_se3_cam_ext`).
    pub world_se3_cam_ext: Isometry3<f64>,
    /// True external stereo `(left, right)` camera poses in world, if the cell has the pair.
    pub world_se3_cam_ext_stereo: Option<(Isometry3<f64>, Isometry3<f64>)>,
    /// True worktable pose in world (`world_se3_table`).
    pub world_se3_table: Isometry3<f64>,
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use nalgebra::{Point3, Vector3};
    use vg_core::CalibrationCovariance;

    use super::*;

    /// Twice the image: a pixel sigma doubles, a covariance of a pixel and a radian doubles, of
    /// two pixels quadruples, and nothing else changes.
    #[test]
    fn scaling_the_wrist_camera_scales_the_errors_stated_in_pixels() {
        let labels = [
            "wrist_camera.pose.rx",
            "external_camera.fx",
            "wrist_camera.fx",
            "wrist_camera.k1",
            "wrist_camera.cy",
        ];
        let matrix = |factor: [f64; 5]| -> Vec<Vec<f64>> {
            (0..5)
                .map(|i| {
                    (0..5)
                        .map(|j| factor[i] * factor[j] * if i == j { 1.0 } else { 0.25 })
                        .collect()
                })
                .collect()
        };
        let covariance = CalibrationCovariance::new(
            labels.map(str::to_owned).to_vec(),
            matrix([1.0; 5]),
            Vec::new(),
            None,
        );
        let mut cell = Workcell::new(&CalibrationMismatch::default()).unwrap();
        let mut set = cell.assumed_cal.inner().clone();
        set.calibration_covariance = Some(covariance.unwrap());
        set.uncertainty.focal_sigma_px = 0.3;
        set.uncertainty.principal_sigma_px = 0.4;
        cell.assumed_cal = AssumedCalibration::new(set);
        let scaled = cell.with_eye_in_hand_scale(2.0).unwrap();
        let set = scaled.assumed_calibration().inner();
        let got = set.calibration_covariance.as_ref().unwrap();
        assert_eq!(got.labels(), labels);
        assert_eq!(got.matrix(), matrix([1.0, 1.0, 2.0, 1.0, 2.0]));
        assert_relative_eq!(set.uncertainty.focal_sigma_px, 0.6);
        assert_relative_eq!(set.uncertainty.principal_sigma_px, 0.8);
    }

    #[test]
    fn ur5e_workcell_resolves_downward_eih_over_table() {
        let cell = Workcell::new(&CalibrationMismatch::default()).unwrap();
        let poses = cell.resolve_true_poses(&DEFAULT_INITIAL_Q);

        // Eye-in-hand camera +Z optical axis should point downward (-Z_world).
        let optical_axis_world = poses.world_se3_cam_eih.rotation * Vector3::z();
        assert_relative_eq!(optical_axis_world.z, -1.0, epsilon = 1e-6);

        // Table centre should project near the image centre of both cameras.
        let p_table = Point3::from(cell.table_centre_world_m());
        let p_in_eih = poses.world_se3_cam_eih.inverse() * p_table;
        let p_in_ext = poses.world_se3_cam_ext.inverse() * p_table;
        assert_relative_eq!(p_in_eih.x, 0.0, epsilon = 1e-6);
        assert_relative_eq!(p_in_eih.y, 0.0, epsilon = 1e-6);
        assert_relative_eq!(p_in_eih.z, 0.35, epsilon = 1e-6);
        assert_relative_eq!(p_in_ext.x, 0.0, epsilon = 1e-6);
        assert_relative_eq!(p_in_ext.y, 0.0, epsilon = 1e-6);
        assert!(p_in_ext.z > 0.5);
    }

    /// The external camera sees only tabletop: every border pixel's ray meets the top at
    /// least 20 mm inside its edges, so no table edge can compete with a part edge.
    #[test]
    fn external_camera_sees_only_tabletop() {
        use nalgebra::Point2;
        let cell = Workcell::new(&CalibrationMismatch::default()).unwrap();
        let ext = &cell.true_calibration().inner().external;
        let model = vg_core::CalibrationBridge::to_calib_camera(&ext.params).unwrap();
        let ctx = cell.render_context();
        let table_se3_cam = ctx.world_se3_table().inverse() * ext.parent_se3_camera;
        let [w, h] = [f64::from(ext.resolution[0]), f64::from(ext.resolution[1])];
        let mut border = Vec::new();
        for i in 0..=20 {
            let f = f64::from(i) / 20.0;
            border.extend([[f * (w - 1.0), 0.0], [f * (w - 1.0), h - 1.0]]);
            border.extend([[0.0, f * (h - 1.0)], [w - 1.0, f * (h - 1.0)]]);
        }
        for [u, v] in border {
            let ray = model.backproject_pixel(&Point2::new(u, v));
            let d = table_se3_cam.rotation * ray.direction;
            let o = table_se3_cam.translation.vector;
            let z = -ctx.thickness_m();
            let p = o + d * ((z - o.z) / d.z);
            let margin_x = 0.5 * TABLE_TOP_SIZE_M[0] - p.x.abs();
            let margin_y = 0.5 * TABLE_TOP_SIZE_M[1] - p.y.abs();
            assert!(
                margin_x > 0.02 && margin_y > 0.02,
                "pixel ({u}, {v}) meets the table at {p:?}"
            );
        }
    }

    /// The table and the robot pedestal do not overlap, and the table stands clear of the
    /// robot base.
    #[test]
    fn table_clears_the_pedestal() {
        let cell = Workcell::new(&CalibrationMismatch::default()).unwrap();
        let c = cell.table_centre_world_m();
        let table_x = [
            c[0] - 0.5 * TABLE_TOP_SIZE_M[0],
            c[0] + 0.5 * TABLE_TOP_SIZE_M[0],
        ];
        let table_y = [
            c[1] - 0.5 * TABLE_TOP_SIZE_M[1],
            c[1] + 0.5 * TABLE_TOP_SIZE_M[1],
        ];
        let ped_x = 0.5 * PEDESTAL_SIZE_M[0];
        let ped_y = 0.5 * PEDESTAL_SIZE_M[1];
        let overlap_x = table_x[0] < ped_x && table_x[1] > -ped_x;
        let overlap_y = table_y[0] < ped_y && table_y[1] > -ped_y;
        assert!(!(overlap_x && overlap_y), "table {table_x:?} x {table_y:?}");
        assert!(
            c[2] > 0.0 && c[2] - FLOOR_Z_WORLD_M > 0.5,
            "table centre {c:?}"
        );
    }

    #[test]
    fn stereo_rigs_converge_at_working_points_with_common_image_y() {
        let cell = Workcell::new(&CalibrationMismatch::default()).unwrap();
        let poses = cell.resolve_true_poses(&DEFAULT_INITIAL_Q);
        let p_table = Point3::from(cell.table_centre_world_m());

        let eih_baseline = (poses.world_se3_cam_eih_stereo.unwrap().1.translation.vector
            - poses.world_se3_cam_eih_stereo.unwrap().0.translation.vector)
            .norm();
        let ext_baseline = (poses.world_se3_cam_ext_stereo.unwrap().1.translation.vector
            - poses.world_se3_cam_ext_stereo.unwrap().0.translation.vector)
            .norm();
        assert_relative_eq!(eih_baseline, 0.080, epsilon = 1e-9);
        assert_relative_eq!(ext_baseline, 0.240, epsilon = 1e-9);

        // Both eyes converge tightly on the table centre (x ≈ 0, y ≈ 0 in camera frames).
        for cam in [
            &poses.world_se3_cam_eih_stereo.unwrap().0,
            &poses.world_se3_cam_eih_stereo.unwrap().1,
            &poses.world_se3_cam_ext_stereo.unwrap().0,
            &poses.world_se3_cam_ext_stereo.unwrap().1,
        ] {
            let p_cam = cam.inverse() * p_table;
            assert_relative_eq!(p_cam.x, 0.0, epsilon = 1e-5);
            assert_relative_eq!(p_cam.y, 0.0, epsilon = 1e-5);
            assert!(p_cam.z > 0.30);
        }

        // Classical stereo ImageX::Common aligns image +Y rows across left and right eyes.
        let y_eih_l = poses.world_se3_cam_eih_stereo.unwrap().0.rotation * Vector3::y();
        let y_eih_r = poses.world_se3_cam_eih_stereo.unwrap().1.rotation * Vector3::y();
        assert_relative_eq!(y_eih_l.dot(&y_eih_r), 1.0, epsilon = 1e-9);
        let y_ext_l = poses.world_se3_cam_ext_stereo.unwrap().0.rotation * Vector3::y();
        let y_ext_r = poses.world_se3_cam_ext_stereo.unwrap().1.rotation * Vector3::y();
        assert_relative_eq!(y_ext_l.dot(&y_ext_r), 1.0, epsilon = 1e-9);
    }

    #[test]
    fn ceiling_stereo_cameras_see_only_tabletop() {
        use nalgebra::Point2;
        let cell = Workcell::new(&CalibrationMismatch::default()).unwrap();
        let stereo_ext = cell
            .true_calibration()
            .inner()
            .stereo_ext
            .as_ref()
            .expect("ceiling stereo rig");
        let ctx = cell.render_context();
        for cam in [&stereo_ext.left, &stereo_ext.right] {
            let model = vg_core::CalibrationBridge::to_calib_camera(&cam.params).unwrap();
            let table_se3_cam = ctx.world_se3_table().inverse() * cam.parent_se3_camera;
            let [w, h] = [f64::from(cam.resolution[0]), f64::from(cam.resolution[1])];
            for i in 0..=10 {
                let f = f64::from(i) / 10.0;
                for [u, v] in [
                    [f * (w - 1.0), 0.0],
                    [f * (w - 1.0), h - 1.0],
                    [0.0, f * (h - 1.0)],
                    [w - 1.0, f * (h - 1.0)],
                ] {
                    let ray = model.backproject_pixel(&Point2::new(u, v));
                    let d = table_se3_cam.rotation * ray.direction;
                    let o = table_se3_cam.translation.vector;
                    let p = o + d * ((-ctx.thickness_m() - o.z) / d.z);
                    assert!(
                        0.5 * TABLE_TOP_SIZE_M[0] - p.x.abs() > 0.01
                            && 0.5 * TABLE_TOP_SIZE_M[1] - p.y.abs() > 0.01,
                        "ceiling stereo pixel ({u}, {v}) falls near table edge {p:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn stereo_calibration_mismatch_never_mutates_assumed_calibration() {
        let eih_err = CalibrationMismatch {
            eih_dx_mm: 2.0,
            eih_dyaw_deg: 1.5,
            ..Default::default()
        };
        let stereo_err = StereoCalibrationMismatch {
            eih_baseline_mm: 1.2,
            eih_pitch_deg: 0.4,
            ext_vergence_deg: -0.5,
            ..Default::default()
        };
        let cell = Workcell::new_with_calibration(&eih_err, &Default::default(), &stereo_err)
            .expect("workcell with stereo mismatch");
        let assumed = cell.assumed_calibration().inner();
        let truth = cell.true_calibration().inner();
        let a_eih = assumed.stereo_eih.as_ref().unwrap();
        let t_eih = truth.stereo_eih.as_ref().unwrap();
        assert_relative_eq!(a_eih.baseline_m(), 0.080, epsilon = 1e-9);
        assert!(t_eih.baseline_m() > 0.080 + 0.0005);
        // True FrameGraph left/right poses match TruthCalibration::stereo_eih.
        let poses = cell.resolve_true_poses(&DEFAULT_INITIAL_Q);
        let rel_poses = poses.world_se3_cam_eih_stereo.unwrap().0.inverse()
            * poses.world_se3_cam_eih_stereo.unwrap().1;
        assert_relative_eq!(
            rel_poses.translation.vector,
            t_eih.left_se3_right.translation.vector,
            epsilon = 1e-9
        );
    }
}
