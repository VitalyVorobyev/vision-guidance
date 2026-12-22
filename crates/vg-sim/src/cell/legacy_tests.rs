//! The built-in cell file against the constants it was written from, bit for bit.

use etendue_core::calibration::CameraParams;

use super::legacy::Legacy;
use super::*;
use crate::disturbance::{
    CalibrationMismatch, LaserCalibrationMismatch, StereoCalibrationMismatch,
};
use crate::workcell::{DEFAULT_INITIAL_Q, Workcell, default_camera_params};

/// Largest differences found: numbers that differ in any bit, and by how much.
#[derive(Default, Debug)]
struct Diff {
    differ: Vec<String>,
    max: f64,
}

impl Diff {
    fn number(&mut self, name: &str, a: f64, b: f64) {
        if a.to_bits() != b.to_bits() {
            self.differ.push(format!("{name}: {a:e} != {b:e}"));
            self.max = self.max.max((a - b).abs());
        }
    }
    fn pose(&mut self, name: &str, a: &Isometry3<f64>, b: &Isometry3<f64>) {
        for i in 0..3 {
            let (a, b) = (a.translation.vector[i], b.translation.vector[i]);
            self.number(&format!("{name}.t{i}"), a, b);
        }
        for i in 0..4 {
            self.number(
                &format!("{name}.q{i}"),
                a.rotation.coords[i],
                b.rotation.coords[i],
            );
        }
    }
    /// Every number of two serialised calibration sets.
    fn json(&mut self, name: &str, a: &serde_json::Value, b: &serde_json::Value) {
        use serde_json::Value::{Array, Number, Object};
        match (a, b) {
            (Object(x), Object(y)) => {
                assert!(x.keys().eq(y.keys()), "{name}");
                for (k, v) in x {
                    self.json(&format!("{name}.{k}"), v, &y[k]);
                }
            }
            (Array(x), Array(y)) => {
                assert_eq!(x.len(), y.len(), "{name}");
                for (i, (v, w)) in x.iter().zip(y).enumerate() {
                    self.json(&format!("{name}[{i}]"), v, w);
                }
            }
            (Number(x), Number(y)) if x.is_f64() => {
                self.number(name, x.as_f64().unwrap(), y.as_f64().unwrap());
            }
            _ => assert_eq!(a, b, "{name}"),
        }
    }
}

fn compare(
    m: &CalibrationMismatch,
    l: &LaserCalibrationMismatch,
    s: &StereoCalibrationMismatch,
    e: Option<&ExternalCameraOverride>,
) -> Diff {
    let old = Legacy::new(m, l, s, e).unwrap();
    let new = Workcell::new_with_external(m, l, s, e).unwrap();
    let mut diff = Diff::default();
    let value = |c: &CalibrationSet| serde_json::to_value(c).unwrap();
    let assumed = new.assumed_calibration().inner();
    let truth = new.true_calibration().inner();
    diff.json("assumed", &value(&old.assumed), &value(assumed));
    diff.json("truth", &value(&old.truth), &value(truth));
    for q in [DEFAULT_INITIAL_Q, [0.31, -1.42, 1.23, -1.71, -1.48, 0.27]] {
        let p = new.resolve_true_poses(&q);
        let (eih, ext) = (
            p.world_se3_cam_eih_stereo.unwrap(),
            p.world_se3_cam_ext_stereo.unwrap(),
        );
        for (name, pose) in [
            ("ur5e/base", p.world_se3_base),
            ("ur5e/tool0", p.world_se3_tcp),
            ("table", p.world_se3_table),
            ("cam_eih", p.world_se3_cam_eih),
            ("cam_ext", p.world_se3_cam_ext),
            ("rig_eih_cam0", eih.0),
            ("rig_eih_cam1", eih.1),
            ("rig_ext_cam0", ext.0),
            ("rig_ext_cam1", ext.1),
        ] {
            diff.pose(name, &old.frame(name, &q), &pose);
        }
    }
    diff
}

fn params() -> CameraParams {
    default_camera_params(700.0, [640, 480])
}

#[test]
fn the_cell_file_gives_the_bits_of_the_constants() {
    let (m0, l0, s0) = Default::default();
    let hand_eye = CalibrationMismatch {
        eih_dx_mm: 1.1,
        eih_dy_mm: -2.3,
        eih_dz_mm: 0.7,
        eih_dyaw_deg: 0.9,
        eih_dtilt_deg: [0.4, -0.3],
        ..m0
    };
    let laser = LaserCalibrationMismatch {
        normal_tilt_deg: 1.3,
        offset_mm: 2.1,
        ..l0
    };
    let grazing = LaserCalibrationMismatch {
        force_grazing_incidence: true,
        ..l0
    };
    let stereo = StereoCalibrationMismatch {
        eih_baseline_mm: 0.8,
        eih_vergence_deg: 0.3,
        eih_pitch_deg: -0.2,
        eih_roll_deg: 0.1,
        ext_baseline_mm: -1.1,
        ext_vergence_deg: 0.2,
        ext_pitch_deg: 0.3,
        ext_roll_deg: -0.4,
    };
    for (name, m, l, s) in [
        ("none", m0, l0, s0),
        ("hand-eye", hand_eye, l0, s0),
        ("laser", m0, laser, s0),
        ("grazing", m0, grazing, s0),
        ("grazing, hand-eye, stereo", hand_eye, grazing, stereo),
        ("stereo", m0, l0, stereo),
        ("hand-eye, laser, stereo", hand_eye, laser, stereo),
    ] {
        let diff = compare(&m, &l, &s, None);
        assert!(diff.differ.is_empty(), "{name}: {diff:#?}");
    }

    // An error or another pose of the external camera used to move the frame in which the
    // ceiling pair is stored. Its poses are the same but rounded differently.
    let external = CalibrationMismatch {
        ext_d_mm: [3.1, -1.7, 2.2],
        ext_drot_deg: [0.2, 0.5, -0.6],
        ..hand_eye
    };
    let camera = ExternalCameraOverride {
        params: params(),
        resolution: [640, 480],
        table_se3_camera: vg_core::frames::downward_camera_pose(0.1, -0.2, 0.9),
    };
    for (name, m, e) in [
        ("external error", external, None),
        ("other camera", external, Some(&camera)),
    ] {
        let diff = compare(&m, &laser, &stereo, e);
        println!("{name}: {diff:#?}");
        assert!(
            diff.differ.iter().all(|d| d.starts_with("rig_ext_cam")),
            "{diff:#?}"
        );
        assert!(diff.max < 1e-15, "{diff:#?}");
    }
}
