//! UR5e workcell backed by `etendue-scene` and `etendue-kinematics`.

use std::f64::consts::FRAC_PI_2;
use std::sync::{Arc, OnceLock};

use etendue_core::calibration::{
    BrownConrady5, CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
};
use etendue_kinematics::RobotModel;
use etendue_scene::{
    CameraSpec, FrameGraph, FrameRef, FrameSpec, RobotManifest, RobotSpec, SCENE_VERSION, SceneSpec,
};
use nalgebra::{Isometry3, Translation3, UnitQuaternion};
use serde::{Deserialize, Serialize};
use vg_core::frames::downward_camera_pose;
use vg_core::{
    AssumedCalibration, CalibrationSet, CalibrationUncertainty, CameraCalibration, TrueCalibration,
};

use crate::appearance::CellAppearance;
use crate::disturbance::{CalibrationMismatch, LaserCalibrationMismatch};
use crate::error::Result;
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
    cam_ext_frame_idx: usize,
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

/// Construct the nominal (unperturbed) calibration bundle for the UR5e cell.
#[must_use]
pub fn default_assumed_calibration(table_centre_world_m: [f64; 3]) -> CalibrationSet {
    let eih_res = [320, 240];
    let ext_res = [640, 480];
    CalibrationSet {
        eye_in_hand: CameraCalibration {
            params: default_camera_params(520.0, eih_res),
            resolution: eih_res,
            parent_se3_camera: Isometry3::from_parts(
                Translation3::new(0.0, 0.0, 0.04),
                UnitQuaternion::identity(),
            ),
        },
        external: CameraCalibration {
            params: default_camera_params(950.0, ext_res),
            resolution: ext_res,
            parent_se3_camera: downward_camera_pose(
                table_centre_world_m[0],
                table_centre_world_m[1],
                table_centre_world_m[2] + 0.72,
            ),
        },
        world_se3_table: Isometry3::from_parts(
            Translation3::new(
                table_centre_world_m[0],
                table_centre_world_m[1],
                table_centre_world_m[2],
            ),
            UnitQuaternion::identity(),
        ),
        uncertainty: CalibrationUncertainty::default(),
        laser_plane: vg_core::LaserPlaneCalibration::default(),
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

    /// Load the bundled UR5e model and construct a two-camera workcell with
    /// independent hand-eye AND laser-plane calibration mismatches.
    pub fn new_with_laser(
        mismatch: &CalibrationMismatch,
        laser_mismatch: &LaserCalibrationMismatch,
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
        if laser_mismatch.force_grazing_incidence {
            assumed_set = laser_mismatch.apply_to_set(&assumed_set);
        }
        let true_set_eih = mismatch.apply_to_true(&assumed_set);
        let true_set = if laser_mismatch.force_grazing_incidence {
            true_set_eih
        } else {
            laser_mismatch.apply_to_set(&true_set_eih)
        };

        let mut scene = SceneSpec::new();
        scene.version = SCENE_VERSION;
        scene.description = Some("vision-guidance UR5e planar workcell".to_owned());
        scene.robots.push(RobotSpec {
            id: UR5E_ROBOT_ID.to_owned(),
            parent: FrameRef::world(),
            parent_se3_self: Isometry3::identity(),
            manifest: "assets/robots/ur5e/robot.json".to_owned(),
            initial_q: Some(DEFAULT_INITIAL_Q.to_vec()),
        });
        scene.frames.push(FrameSpec {
            id: "table".to_owned(),
            parent: FrameRef::world(),
            parent_se3_self: true_set.world_se3_table,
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
        scene.validate()?;

        let robot_links = vec![model.links().to_vec()];
        let frame_graph = FrameGraph::build(&scene, &robot_links)?;

        let cam_eih_frame_idx = frame_graph.index_of("cam_eih").expect("cam_eih in graph");
        let cam_ext_frame_idx = frame_graph.index_of("cam_ext").expect("cam_ext in graph");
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
            cam_ext_frame_idx,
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
            world_se3_cam_ext: world_frames[self.cam_ext_frame_idx],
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
    /// True eye-in-hand camera pose in world (`world_se3_cam_eih`).
    pub world_se3_cam_eih: Isometry3<f64>,
    /// True external overhead camera pose in world (`world_se3_cam_ext`).
    pub world_se3_cam_ext: Isometry3<f64>,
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
}
