//! The constructor that built the cell from constants, copied unchanged, to compare the cell
//! file with.

use etendue_kinematics::RobotModel;
use etendue_scene::{
    CameraSpec, FrameGraph, FrameRef, FrameSpec, RigLayout, RigSpec, RobotManifest, RobotSpec,
    SCENE_VERSION, SceneSpec,
};
use nalgebra::{Isometry3, Translation3, UnitQuaternion};
use vg_core::frames::downward_camera_pose;
use vg_core::{CalibrationSet, CalibrationUncertainty, CameraCalibration, StereoRigCalibration};

use crate::disturbance::*;
use crate::error::Result;
use crate::workcell::*;

const UR5E_URDF: &str = include_str!("../../../../assets/robots/ur5e/robot.urdf");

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

pub struct Legacy {
    pub assumed: CalibrationSet,
    pub truth: CalibrationSet,
    model: RobotModel,
    graph: FrameGraph,
}

impl Legacy {
    /// `world_se3_frame` of the frame `name` at joint angles `q`.
    pub fn frame(&self, name: &str, q: &[f64]) -> Isometry3<f64> {
        let links = self.model.link_poses(q);
        self.graph.resolve(|_, l| links[l])[self.graph.index_of(name).unwrap()]
    }

    pub fn new(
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

        Ok(Self {
            assumed: assumed_set,
            truth: true_set,
            model,
            graph: frame_graph,
        })
    }
}
