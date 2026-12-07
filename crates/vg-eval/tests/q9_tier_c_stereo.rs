use std::path::PathBuf;

use nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion};
use serde::Deserialize;
use vg_core::frames::m_to_mm;
use vg_core::{
    AssumedCalibration, CalibrationSet, CalibrationUncertainty, CameraCalibration,
    LaserPlaneCalibration, StereoRigCalibration,
};
use vg_eval::PartSpec;
use vg_perception::{
    PartPoseConfig, StereoPartPoseConfig, measure_part_pose, measure_stereo_part_pose,
};
use vg_sim::workcell::default_camera_params;
use vision_metrology::Image;

#[derive(Deserialize)]
struct Q9IsoWire {
    rotation: [f64; 4],
    translation: [f64; 3],
}

impl Q9IsoWire {
    fn to_iso(&self) -> Isometry3<f64> {
        let q = UnitQuaternion::from_quaternion(Quaternion::new(
            self.rotation[3],
            self.rotation[0],
            self.rotation[1],
            self.rotation[2],
        ));
        let t = Translation3::new(
            self.translation[0],
            self.translation[1],
            self.translation[2],
        );
        Isometry3::from_parts(t, q)
    }
}

#[derive(Deserialize)]
#[allow(dead_code)]
struct Q9CamWire {
    width: u32,
    height: u32,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
}

#[derive(Deserialize)]
struct Q9StereoManifest {
    schema: String,
    camera: Q9CamWire,
    world_se3_table: Q9IsoWire,
    world_se3_cam_left: Q9IsoWire,
    world_se3_cam_right: Q9IsoWire,
    expected_world_se3_part: Q9IsoWire,
    left_image: String,
    right_image: String,
}

fn load_gray_png(path: &std::path::Path) -> Image<u8> {
    let file = std::fs::File::open(path).expect("open PNG");
    let decoder = png::Decoder::new(std::io::BufReader::new(file));
    let mut reader = decoder.read_info().expect("read PNG header");
    let mut buf = vec![0u8; reader.output_buffer_size().expect("png output buffer")];
    let info = reader.next_frame(&mut buf).expect("decode PNG frame");
    let data = buf[..info.buffer_size()].to_vec();
    Image::from_vec(info.width as usize, info.height as usize, data).expect("valid Image<u8>")
}

#[test]
fn q9_tier_c_calibrated_stereo_recovers_elevated_tilted_part_where_mono_fails() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .expect("workspace root")
        .to_path_buf();
    let ds = root.join("assets/datasets/q9_stereo_tier_c");
    let raw = std::fs::read_to_string(ds.join("manifest.json")).expect("read Q9 manifest");
    let m: Q9StereoManifest = serde_json::from_str(&raw).expect("parse Q9 manifest");
    assert_eq!(m.schema, "vg-q9-stereo-tier-c/1");

    let res = [m.camera.width, m.camera.height];
    let params = default_camera_params(m.camera.fx, res);
    let left_pose = m.world_se3_cam_left.to_iso();
    let right_pose = m.world_se3_cam_right.to_iso();
    let left_cam = CameraCalibration {
        params: params.clone(),
        resolution: res,
        parent_se3_camera: left_pose,
    };
    let right_cam = CameraCalibration {
        params,
        resolution: res,
        parent_se3_camera: right_pose,
    };
    let rig = StereoRigCalibration {
        left: left_cam.clone(),
        right: right_cam,
        left_se3_right: left_pose.inverse() * right_pose,
        baseline_sigma_mm: 0.05,
        vergence_sigma_deg: 0.05,
    };
    let world_se3_table = m.world_se3_table.to_iso();
    let assumed = AssumedCalibration::new(CalibrationSet {
        eye_in_hand: left_cam.clone(),
        external: left_cam,
        stereo_eih: Some(rig.clone()),
        stereo_ext: None,
        world_se3_table,
        uncertainty: CalibrationUncertainty::default(),
        laser_plane: LaserPlaneCalibration::default(),
        version: "q9-tier-c".to_owned(),
    });

    let img_l = load_gray_png(&ds.join(&m.left_image));
    let img_r = load_gray_png(&ds.join(&m.right_image));
    let model = PartSpec::default().model();
    let expected = m.expected_world_se3_part.to_iso();

    // 1. Monocular z_table=0 lift suffers massive scale/foreshortening error on +60mm / [6,-4]deg part.
    let mono_cfg = PartPoseConfig {
        max_scale_deviation: 0.40,
        ..PartPoseConfig::default()
    };
    let mono_err_mm = measure_part_pose(&img_l, &model, &assumed, &left_pose, &mono_cfg)
        .map(|pm| {
            m_to_mm((pm.world_se3_part.translation.vector - expected.translation.vector).norm())
        })
        .unwrap_or(999.0);

    // 2. Calibrated Tier C stereo recovers full 6-DOF elevation + tilt accurately on brushed steel.
    let stereo_cfg = StereoPartPoseConfig {
        part_pose: PartPoseConfig {
            max_scale_deviation: 0.30,
            ..PartPoseConfig::default()
        },
        ..StereoPartPoseConfig::default()
    };
    let st = measure_stereo_part_pose(&img_l, &img_r, &model, &rig, &left_pose, &stereo_cfg)
        .expect("calibrated stereo succeeds on Tier C brushed steel");
    let pos_err_mm =
        m_to_mm((st.world_se3_part.translation.vector - expected.translation.vector).norm());
    let rot_err_deg = (st.world_se3_part.rotation.inverse() * expected.rotation)
        .angle()
        .to_degrees();
    let z_est_mm = m_to_mm(st.world_se3_part.translation.vector.z);

    eprintln!(
        "Q9 Tier C Cycles Stereo: z_est={z_est_mm:.2}mm (true 60.0mm), pos_err={pos_err_mm:.3}mm, rot_err={rot_err_deg:.3}deg | mono_err={mono_err_mm:.2}mm"
    );
    assert!(
        mono_err_mm > 15.0,
        "expected monocular table lift to bias >=15 mm on +60mm elevated part, got {mono_err_mm:.2}mm"
    );
    assert!(
        pos_err_mm < 3.0,
        "expected Tier C calibrated stereo pos_err < 3.0mm, got {pos_err_mm:.3}mm"
    );
    assert!(
        rot_err_deg < 2.5,
        "expected Tier C calibrated stereo rot_err < 2.5deg, got {rot_err_deg:.3}deg"
    );
}
