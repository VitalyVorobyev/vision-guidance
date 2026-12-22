//! UR5e workcell backed by `etendue-scene` and `etendue-kinematics`.

use std::f64::consts::FRAC_PI_2;
use std::sync::{Arc, OnceLock};

use etendue_core::calibration::{
    BrownConrady5, CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
};
use etendue_kinematics::RobotModel;
use etendue_scene::{
    CameraSpec, CameraTemplate, FrameGraph, FrameRef, FrameSpec, ImageX, RigLayout, RigSpec,
    RobotManifest, RobotSpec, SCENE_VERSION, SceneSpec,
};
use nalgebra::{Isometry3, Translation3, UnitQuaternion};
use serde::{Deserialize, Serialize};
use vg_core::frames::downward_camera_pose;
use vg_core::{
    AssumedCalibration, CalibrationSet, CalibrationUncertainty, CameraCalibration,
    StereoRigCalibration, TrueCalibration,
};

use crate::appearance::CellAppearance;
use crate::disturbance::{
    CalibrationMismatch, LaserCalibrationMismatch, StereoCalibrationMismatch,
};
use crate::error::{Result, SimError};
use crate::lighting::CellRenderContext;

const UR5E_URDF: &str = include_str!("../../../assets/robots/ur5e/robot.urdf");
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

/// Resolved UR5e workcell with eye-in-hand camera, external overhead camera,
/// and worktable frame.
#[derive(Clone)]
pub struct Workcell {
    model: RobotModel,
    scene: SceneSpec,
    frame_graph: FrameGraph,
    true_cal: TrueCalibration,
    assumed_cal: AssumedCalibration,
    table_centre_world_m: [f64; 3],
    cam_eih_frame_idx: usize,
    cam_eih_left_frame_idx: usize,
    cam_eih_right_frame_idx: usize,
    cam_ext_frame_idx: usize,
    cam_ext_left_frame_idx: usize,
    cam_ext_right_frame_idx: usize,
    tcp_frame_idx: usize,
    table_frame_idx: usize,
    base_frame_idx: usize,
    appearance: CellAppearance,
    render_ctx: OnceLock<Arc<CellRenderContext>>,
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

/// Nominal wrist stereo baseline in SI metres (`80 mm`).
pub const WRIST_STEREO_BASELINE_M: f64 = 0.080;
/// Nominal overhead ceiling stereo baseline in SI metres (`240 mm`).
pub const CEILING_STEREO_BASELINE_M: f64 = 0.240;

/// Build an `etendue_scene::RigLayout` for a calibrated two-camera stereo rig.
///
/// Uses `phase_rad = π` and `ImageX::Common` so `cam0` sits at `-baseline_m / 2` along
/// rig `+X` (left) and `cam1` sits at `+baseline_m / 2` (right), both verged toward
/// `(0, 0, working_distance_m)` with aligned horizontal image rows (`+Y`).
#[must_use]
pub fn default_stereo_rig_layout(
    baseline_m: f64,
    working_distance_m: f64,
    params: CameraParams,
    resolution: [u32; 2],
) -> RigLayout {
    RigLayout {
        count: 2,
        radius_m: 0.5 * baseline_m,
        phase_rad: std::f64::consts::PI,
        working_distance_m,
        tilt_rad: None,
        image_x: ImageX::Common,
        camera: CameraTemplate {
            params,
            resolution,
            optics: None,
        },
        lasers: None,
    }
}

fn stereo_rig_from_layout(
    parent_se3_rig: &Isometry3<f64>,
    layout: &RigLayout,
    rig_name: &str,
) -> StereoRigCalibration {
    let (mut cams, _) = layout.expand(rig_name);
    assert_eq!(cams.len(), 2, "stereo RigLayout must expand to 2 cameras");
    let cam0 = cams.remove(0);
    let cam1 = cams.remove(0);
    let left_pose = parent_se3_rig * cam0.parent_se3_self;
    let right_pose = parent_se3_rig * cam1.parent_se3_self;
    let left_se3_right = left_pose.inverse() * right_pose;
    StereoRigCalibration {
        left: CameraCalibration {
            params: cam0.params,
            resolution: cam0.resolution,
            parent_se3_camera: left_pose,
        },
        right: CameraCalibration {
            params: cam1.params,
            resolution: cam1.resolution,
            parent_se3_camera: right_pose,
        },
        left_se3_right,
        baseline_sigma_mm: 0.05,
        vergence_sigma_deg: 0.02,
    }
}

/// Construct the nominal (unperturbed) calibration bundle for the UR5e cell,
/// including calibrated wrist (`80 mm`) and ceiling (`240 mm`) stereo rigs.
#[must_use]
pub fn default_assumed_calibration(table_centre_world_m: [f64; 3]) -> CalibrationSet {
    let eih_res = [320, 240];
    let ext_res = [640, 480];
    let eih_params = default_camera_params(520.0, eih_res);
    let ext_params = default_camera_params(950.0, ext_res);
    let eih_mount = Isometry3::from_parts(
        Translation3::new(0.0, 0.0, 0.04),
        UnitQuaternion::identity(),
    );
    let ext_mount = downward_camera_pose(
        table_centre_world_m[0],
        table_centre_world_m[1],
        table_centre_world_m[2] + 0.72,
    );
    let eih_layout =
        default_stereo_rig_layout(WRIST_STEREO_BASELINE_M, 0.35, eih_params.clone(), eih_res);
    let ext_layout =
        default_stereo_rig_layout(CEILING_STEREO_BASELINE_M, 0.72, ext_params.clone(), ext_res);
    CalibrationSet {
        eye_in_hand: CameraCalibration {
            params: eih_params,
            resolution: eih_res,
            parent_se3_camera: eih_mount,
        },
        external: CameraCalibration {
            params: ext_params,
            resolution: ext_res,
            parent_se3_camera: ext_mount,
        },
        stereo_eih: Some(stereo_rig_from_layout(&eih_mount, &eih_layout, "rig_eih")),
        stereo_ext: Some(stereo_rig_from_layout(&ext_mount, &ext_layout, "rig_ext")),
        world_se3_table: Isometry3::from_parts(
            Translation3::new(
                table_centre_world_m[0],
                table_centre_world_m[1],
                table_centre_world_m[2],
            ),
            UnitQuaternion::identity(),
        ),
        uncertainty: CalibrationUncertainty::default(),
        laser_plane: Some(vg_core::LaserPlaneCalibration::default()),
        version: "nominal-v1".to_owned(),
    }
}

impl Workcell {
    /// Load the bundled UR5e model and construct a two-camera planar workcell.
    ///
    /// The worktable centre in world coordinates is aligned directly under the
    /// eye-in-hand camera at `DEFAULT_INITIAL_Q` with ~0.35 m nominal stand-off.
    pub fn new(mismatch: &CalibrationMismatch) -> Result<Self> {
        Self::new_with_laser(mismatch, &LaserCalibrationMismatch::default())
    }

    /// Load the bundled UR5e model and construct a two-camera planar workcell with
    /// independent hand-eye AND laser-plane calibration mismatches.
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

    /// Load the bundled UR5e model and construct the monocular + calibrated stereo workcell
    /// with independent hand-eye, laser-plane, and stereo extrinsic calibration mismatches.
    pub fn new_with_calibration(
        mismatch: &CalibrationMismatch,
        laser_mismatch: &LaserCalibrationMismatch,
        stereo_mismatch: &StereoCalibrationMismatch,
    ) -> Result<Self> {
        Self::new_with_external(mismatch, laser_mismatch, stereo_mismatch, None)
    }

    /// [`Self::new_with_calibration`] with the monocular external camera replaced by
    /// `external` (a static eye-to-hand camera, G8) before the true and assumed calibration
    /// sets and the frame graph are derived. The ceiling stereo rig keeps its default pose.
    /// `None` is exactly [`Self::new_with_calibration`].
    pub fn new_with_external(
        mismatch: &CalibrationMismatch,
        laser_mismatch: &LaserCalibrationMismatch,
        stereo_mismatch: &StereoCalibrationMismatch,
        external: Option<&ExternalCameraOverride>,
    ) -> Result<Self> {
        let manifest: RobotManifest = serde_json::from_str(UR5E_MANIFEST_JSON)?;
        let model = RobotModel::from_urdf_str(UR5E_URDF, &manifest)?;

        let tcp_at_init = model.tcp_pose(&DEFAULT_INITIAL_Q);
        // Place table directly below initial TCP at ~0.39 m below tool0 (~0.35 m below cam_eih).
        let table_centre = [
            tcp_at_init.translation.vector.x,
            tcp_at_init.translation.vector.y,
            tcp_at_init.translation.vector.z - 0.39,
        ];

        let mut assumed_set = default_assumed_calibration(table_centre);
        if let Some(ext) = external {
            assumed_set.external = CameraCalibration {
                params: ext.params.clone(),
                resolution: ext.resolution,
                parent_se3_camera: assumed_set.world_se3_table * ext.table_se3_camera,
            };
        }
        if laser_mismatch.force_grazing_incidence {
            assumed_set = laser_mismatch.apply_to_set(&assumed_set);
        }
        let true_set_eih = mismatch.apply_to_true(&assumed_set);
        let true_set_laser = if laser_mismatch.force_grazing_incidence {
            true_set_eih
        } else {
            laser_mismatch.apply_to_set(&true_set_eih)
        };
        let true_set = stereo_mismatch.apply_to_true(&true_set_laser);

        let eih_rig = true_set
            .stereo_eih
            .as_ref()
            .expect("default calibration provides wrist stereo rig");
        let ext_rig = true_set
            .stereo_ext
            .as_ref()
            .expect("default calibration provides ceiling stereo rig");
        let eih_layout = default_stereo_rig_layout(
            WRIST_STEREO_BASELINE_M,
            0.35,
            eih_rig.left.params.clone(),
            eih_rig.left.resolution,
        );
        let ext_layout = default_stereo_rig_layout(
            CEILING_STEREO_BASELINE_M,
            0.72,
            ext_rig.left.params.clone(),
            ext_rig.left.resolution,
        );

        let mut scene = SceneSpec::new();
        scene.version = SCENE_VERSION;
        scene.description = Some("vision-guidance UR5e workcell (mono + stereo)".to_owned());
        scene.robots.push(RobotSpec {
            id: UR5E_ROBOT_ID.to_owned(),
            parent: FrameRef::world(),
            parent_se3_self: Isometry3::identity(),
            manifest: "assets/robots/ur5e/robot.json".to_owned(),
            initial_q: Some(DEFAULT_INITIAL_Q.to_vec()),
            reflectance: None,
        });
        scene.frames.push(FrameSpec {
            id: "table".to_owned(),
            parent: FrameRef::world(),
            parent_se3_self: true_set.world_se3_table,
        });
        scene.rigs.push(RigSpec {
            id: "rig_eih".to_owned(),
            parent: FrameRef::robot_link("ur5e", "tool0"),
            parent_se3_self: true_set.eye_in_hand.parent_se3_camera,
            layout: Some(eih_layout),
        });
        scene.rigs.push(RigSpec {
            id: "rig_ext".to_owned(),
            parent: FrameRef::world(),
            parent_se3_self: true_set.external.parent_se3_camera,
            layout: Some(ext_layout),
        });
        scene.cameras.push(CameraSpec {
            id: "cam_eih".to_owned(),
            parent: FrameRef::robot_link("ur5e", "tool0"),
            parent_se3_self: true_set.eye_in_hand.parent_se3_camera,
            params: true_set.eye_in_hand.params.clone(),
            resolution: true_set.eye_in_hand.resolution,
            optics: None,
        });
        scene.cameras.push(CameraSpec {
            id: "cam_ext".to_owned(),
            parent: FrameRef::world(),
            parent_se3_self: true_set.external.parent_se3_camera,
            params: true_set.external.params.clone(),
            resolution: true_set.external.resolution,
            optics: None,
        });
        scene.cameras.push(CameraSpec {
            id: "rig_eih_cam0".to_owned(),
            parent: FrameRef::from("rig_eih"),
            parent_se3_self: true_set.eye_in_hand.parent_se3_camera.inverse()
                * eih_rig.left.parent_se3_camera,
            params: eih_rig.left.params.clone(),
            resolution: eih_rig.left.resolution,
            optics: None,
        });
        scene.cameras.push(CameraSpec {
            id: "rig_eih_cam1".to_owned(),
            parent: FrameRef::from("rig_eih"),
            parent_se3_self: true_set.eye_in_hand.parent_se3_camera.inverse()
                * eih_rig.right.parent_se3_camera,
            params: eih_rig.right.params.clone(),
            resolution: eih_rig.right.resolution,
            optics: None,
        });
        scene.cameras.push(CameraSpec {
            id: "rig_ext_cam0".to_owned(),
            parent: FrameRef::from("rig_ext"),
            parent_se3_self: true_set.external.parent_se3_camera.inverse()
                * ext_rig.left.parent_se3_camera,
            params: ext_rig.left.params.clone(),
            resolution: ext_rig.left.resolution,
            optics: None,
        });
        scene.cameras.push(CameraSpec {
            id: "rig_ext_cam1".to_owned(),
            parent: FrameRef::from("rig_ext"),
            parent_se3_self: true_set.external.parent_se3_camera.inverse()
                * ext_rig.right.parent_se3_camera,
            params: ext_rig.right.params.clone(),
            resolution: ext_rig.right.resolution,
            optics: None,
        });
        scene.validate()?;

        let robot_links = vec![model.links().to_vec()];
        let frame_graph = FrameGraph::build(&scene, &robot_links)?;

        let cam_eih_frame_idx = frame_graph.index_of("cam_eih").expect("cam_eih in graph");
        let cam_eih_left_frame_idx = frame_graph
            .index_of("rig_eih_cam0")
            .expect("rig_eih_cam0 in graph");
        let cam_eih_right_frame_idx = frame_graph
            .index_of("rig_eih_cam1")
            .expect("rig_eih_cam1 in graph");
        let cam_ext_frame_idx = frame_graph.index_of("cam_ext").expect("cam_ext in graph");
        let cam_ext_left_frame_idx = frame_graph
            .index_of("rig_ext_cam0")
            .expect("rig_ext_cam0 in graph");
        let cam_ext_right_frame_idx = frame_graph
            .index_of("rig_ext_cam1")
            .expect("rig_ext_cam1 in graph");
        let tcp_frame_idx = frame_graph
            .index_of("ur5e/tool0")
            .expect("ur5e/tool0 in graph");
        let table_frame_idx = frame_graph.index_of("table").expect("table in graph");
        let base_frame_idx = frame_graph
            .index_of("ur5e/base")
            .expect("ur5e/base in graph");

        Ok(Self {
            model,
            scene,
            frame_graph,
            true_cal: TrueCalibration::new(true_set),
            assumed_cal: AssumedCalibration::new(assumed_set),
            table_centre_world_m: table_centre,
            cam_eih_frame_idx,
            cam_eih_left_frame_idx,
            cam_eih_right_frame_idx,
            cam_ext_frame_idx,
            cam_ext_left_frame_idx,
            cam_ext_right_frame_idx,
            tcp_frame_idx,
            table_frame_idx,
            base_frame_idx,
            appearance: CellAppearance::default(),
            render_ctx: OnceLock::new(),
        })
    }

    /// The cell's appearance: overhead light, tabletop and part material (ADR 0012).
    #[must_use]
    pub const fn appearance(&self) -> &CellAppearance {
        &self.appearance
    }

    /// Scale the eye-in-hand camera's resolution and intrinsics by `factor` in both the true
    /// and the assumed calibration, keeping its field of view, distortion and mount. Used by
    /// scenarios that need a finer wrist camera (G7 object tracking runs at 640×480).
    ///
    /// # Errors
    /// Returns an error unless `factor` is positive and the scaled resolution is whole.
    pub fn with_eye_in_hand_scale(mut self, factor: f64) -> Result<Self> {
        if (factor - 1.0).abs() < 1e-12 {
            return Ok(self);
        }
        let scale = |cal: &mut CameraCalibration| -> Result<()> {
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
            {
                cal.resolution = res.map(|r| r.round() as u32);
            }
            let k = &mut cal.params.intrinsics;
            k.fx *= factor;
            k.fy *= factor;
            k.cx *= factor;
            k.cy *= factor;
            Ok(())
        };
        let mut true_set = self.true_cal.inner().clone();
        let mut assumed_set = self.assumed_cal.inner().clone();
        scale(&mut true_set.eye_in_hand)?;
        scale(&mut assumed_set.eye_in_hand)?;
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
                TABLE_TOP_SIZE_M,
                FLOOR_Z_WORLD_M,
                self.appearance.clone(),
            ))
        })
    }

    /// Borrow the underlying `etendue_kinematics::RobotModel`.
    #[must_use]
    pub const fn robot(&self) -> &RobotModel {
        &self.model
    }

    /// Borrow the validated `etendue_scene::SceneSpec`.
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
    pub const fn table_centre_world_m(&self) -> [f64; 3] {
        self.table_centre_world_m
    }

    /// Resolve true world poses at joint state `q`.
    #[must_use]
    pub fn resolve_true_poses(&self, q: &[f64]) -> ResolvedCellPoses {
        let link_poses = self.model.link_poses(q);
        let world_frames = self.frame_graph.resolve(|_, link_idx| link_poses[link_idx]);
        ResolvedCellPoses {
            world_se3_base: world_frames[self.base_frame_idx],
            world_se3_tcp: world_frames[self.tcp_frame_idx],
            world_se3_cam_eih: world_frames[self.cam_eih_frame_idx],
            world_se3_cam_eih_left: world_frames[self.cam_eih_left_frame_idx],
            world_se3_cam_eih_right: world_frames[self.cam_eih_right_frame_idx],
            world_se3_cam_ext: world_frames[self.cam_ext_frame_idx],
            world_se3_cam_ext_left: world_frames[self.cam_ext_left_frame_idx],
            world_se3_cam_ext_right: world_frames[self.cam_ext_right_frame_idx],
            world_se3_table: world_frames[self.table_frame_idx],
        }
    }

    /// Compute assumed eye-in-hand camera pose in world using `AssumedCalibration`
    /// and current joint positions `q` (no ground truth leaked!).
    #[must_use]
    pub fn assumed_world_se3_cam_eih(&self, q: &[f64]) -> Isometry3<f64> {
        let base_se3_tcp = self.model.tcp_pose(q);
        base_se3_tcp * self.assumed_cal.inner().eye_in_hand.parent_se3_camera
    }

    /// Compute assumed wrist stereo `(left, right)` camera poses in world using
    /// `AssumedCalibration` and joint state `q`.
    #[must_use]
    pub fn assumed_world_se3_cam_eih_stereo(&self, q: &[f64]) -> (Isometry3<f64>, Isometry3<f64>) {
        let base_se3_tcp = self.model.tcp_pose(q);
        if let Some(rig) = &self.assumed_cal.inner().stereo_eih {
            (
                base_se3_tcp * rig.left.parent_se3_camera,
                base_se3_tcp * rig.right.parent_se3_camera,
            )
        } else {
            let p = self.assumed_world_se3_cam_eih(q);
            (p, p)
        }
    }

    /// Compute assumed overhead ceiling stereo `(left, right)` camera poses in world.
    #[must_use]
    pub fn assumed_world_se3_cam_ext_stereo(&self) -> (Isometry3<f64>, Isometry3<f64>) {
        if let Some(rig) = &self.assumed_cal.inner().stereo_ext {
            (rig.left.parent_se3_camera, rig.right.parent_se3_camera)
        } else {
            let p = self.assumed_cal.inner().external.parent_se3_camera;
            (p, p)
        }
    }

    /// Return all UR5e link poses in world frame for 3D visualization.
    #[must_use]
    pub fn link_poses_world(&self, q: &[f64]) -> Vec<LinkPose> {
        self.model
            .link_poses(q)
            .into_iter()
            .zip(self.model.links().iter())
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
    /// Robot TCP (`ur5e/tool0`) in world (`world_se3_tcp`).
    pub world_se3_tcp: Isometry3<f64>,
    /// True monocular eye-in-hand camera pose in world (`world_se3_cam_eih`).
    pub world_se3_cam_eih: Isometry3<f64>,
    /// True left wrist stereo camera pose in world (`world_se3_rig_eih_cam0`).
    pub world_se3_cam_eih_left: Isometry3<f64>,
    /// True right wrist stereo camera pose in world (`world_se3_rig_eih_cam1`).
    pub world_se3_cam_eih_right: Isometry3<f64>,
    /// True monocular external overhead camera pose in world (`world_se3_cam_ext`).
    pub world_se3_cam_ext: Isometry3<f64>,
    /// True left ceiling stereo camera pose in world (`world_se3_rig_ext_cam0`).
    pub world_se3_cam_ext_left: Isometry3<f64>,
    /// True right ceiling stereo camera pose in world (`world_se3_rig_ext_cam1`).
    pub world_se3_cam_ext_right: Isometry3<f64>,
    /// True worktable pose in world (`world_se3_table`).
    pub world_se3_table: Isometry3<f64>,
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use nalgebra::{Point3, Vector3};

    use super::*;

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

        let eih_baseline = (poses.world_se3_cam_eih_right.translation.vector
            - poses.world_se3_cam_eih_left.translation.vector)
            .norm();
        let ext_baseline = (poses.world_se3_cam_ext_right.translation.vector
            - poses.world_se3_cam_ext_left.translation.vector)
            .norm();
        assert_relative_eq!(eih_baseline, WRIST_STEREO_BASELINE_M, epsilon = 1e-9);
        assert_relative_eq!(ext_baseline, CEILING_STEREO_BASELINE_M, epsilon = 1e-9);

        // Both eyes converge tightly on the table centre (x ≈ 0, y ≈ 0 in camera frames).
        for cam in [
            &poses.world_se3_cam_eih_left,
            &poses.world_se3_cam_eih_right,
            &poses.world_se3_cam_ext_left,
            &poses.world_se3_cam_ext_right,
        ] {
            let p_cam = cam.inverse() * p_table;
            assert_relative_eq!(p_cam.x, 0.0, epsilon = 1e-5);
            assert_relative_eq!(p_cam.y, 0.0, epsilon = 1e-5);
            assert!(p_cam.z > 0.30);
        }

        // Classical stereo ImageX::Common aligns image +Y rows across left and right eyes.
        let y_eih_l = poses.world_se3_cam_eih_left.rotation * Vector3::y();
        let y_eih_r = poses.world_se3_cam_eih_right.rotation * Vector3::y();
        assert_relative_eq!(y_eih_l.dot(&y_eih_r), 1.0, epsilon = 1e-9);
        let y_ext_l = poses.world_se3_cam_ext_left.rotation * Vector3::y();
        let y_ext_r = poses.world_se3_cam_ext_right.rotation * Vector3::y();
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
        assert_relative_eq!(a_eih.baseline_m(), WRIST_STEREO_BASELINE_M, epsilon = 1e-9);
        assert!(t_eih.baseline_m() > WRIST_STEREO_BASELINE_M + 0.0005);
        // True FrameGraph left/right poses match TruthCalibration::stereo_eih.
        let poses = cell.resolve_true_poses(&DEFAULT_INITIAL_Q);
        let rel_poses = poses.world_se3_cam_eih_left.inverse() * poses.world_se3_cam_eih_right;
        assert_relative_eq!(
            rel_poses.translation.vector,
            t_eih.left_se3_right.translation.vector,
            epsilon = 1e-9
        );
    }
}
