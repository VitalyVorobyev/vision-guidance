//! Real robot calibrations: reads the hand-eye export of `calibration-rs` (ADR 0019).
//!
//! The export holds, besides the calibrated poses and cameras, the **joint** covariance of all
//! of them. [`CalibrationUncertainty`] cannot hold it: it has one sigma per quantity and no
//! correlation. In a hand-eye calibration that loses the main point, because hand-eye and board
//! pose trade off against each other: each can be uncertain by centimetres while everything
//! measured through both is certain to a fraction of a millimetre.
//! [`HandEyeCalibration::propagate`] uses the joint covariance, and
//! [`HandEyeCalibration::cell_covariance`] restates it for the cameras of a cell.

use etendue_core::calibration::{CameraParams, DistortionParams, ParameterCovariance, Uncertainty};
use nalgebra::{DMatrix, Isometry3, Matrix6, Translation3, UnitQuaternion, Vector3, Vector6};
use serde::Deserialize;

use crate::calibration_covariance::{
    CalibrationCovariance, MIN_ROBOT_VIEWS, Observer, POSE_AXES, RobotUncertainty,
    camera_parameters, flange_from_corrections, flange_from_sigmas, lens_parameters,
};
use crate::error::{CoreError, Result};
use crate::frames::m_to_mm;
use crate::types::{CalibrationUncertainty, CameraCalibration, StereoRigCalibration};

/// Step of the central differences in [`HandEyeCalibration::propagate`], in sigmas of the
/// parameter.
const STEP_SIGMAS: f64 = 0.01;

/// A calibrated camera rig on a robot gripper, as `calibration-rs` exports it. Lengths in
/// metres, angles in radians; a pose `a_se3_b` maps points of `b` into `a`.
#[derive(Clone, Debug)]
pub struct HandEyeCalibration {
    /// Camera models, in export order.
    pub cameras: Vec<CameraParams>,
    /// Rig frame to camera frame, per camera.
    pub cam_se3_rig: Vec<Isometry3<f64>>,
    /// Hand-eye pose of the rig on the gripper.
    pub gripper_se3_rig: Isometry3<f64>,
    /// Calibration board in the robot base frame.
    pub base_se3_target: Isometry3<f64>,
    /// Robot pose of every view after the calibration corrected it. Empty when the calibration
    /// trusted the robot.
    pub corrected_base_se3_gripper: Vec<Isometry3<f64>>,
    /// Error of the pose the robot reports, one sigma per axis in the gripper frame:
    /// rotation (rad) and translation (m).
    pub robot_sigma: Option<(f64, f64)>,
    /// Correction of every reported robot pose, `corrected = reported · Exp(δ)`, axes as in
    /// [`perturb_right`]. Empty when the calibration trusted the robot.
    pub robot_corrections: Vec<Vector6<f64>>,
    /// Joint covariance of cameras, rig, hand-eye and board pose.
    pub covariance: Option<ParameterCovariance>,
}

#[derive(Deserialize)]
struct Wrapped {
    export: Export,
}

#[derive(Deserialize)]
struct Export {
    #[serde(default)]
    cameras: Vec<CameraParams>,
    camera: Option<CameraParams>,
    #[serde(default)]
    cam_se3_rig: Vec<Isometry3<f64>>,
    handeye: HandEye,
    robot_refinement: Option<RobotRefinement>,
    #[serde(default)]
    uncertainty: Uncertainty,
}

#[derive(Deserialize)]
struct HandEye {
    mode: String,
    #[serde(alias = "gripper_se3_cam")]
    gripper_se3_rig: Option<Isometry3<f64>>,
    base_se3_target: Option<Isometry3<f64>>,
}

#[derive(Deserialize)]
struct RobotRefinement {
    corrected_base_se3_gripper: Vec<Isometry3<f64>>,
    #[serde(default)]
    deltas: Vec<Vector6<f64>>,
    sigma: Option<RobotSigma>,
}

#[derive(Deserialize)]
struct RobotSigma {
    rot_sigma: f64,
    trans_sigma: f64,
}

/// `T · Exp(δ)` with `δ = [rx, ry, rz, tx, ty, tz]`: the perturbation `calibration-rs` states
/// pose covariances and robot corrections in.
#[must_use]
pub fn perturb_right(pose: &Isometry3<f64>, delta: &Vector6<f64>) -> Isometry3<f64> {
    let rot = Vector3::new(delta[0], delta[1], delta[2]);
    let trans = Vector3::new(delta[3], delta[4], delta[5]);
    // First order in the coupling of rotation and translation, exact in each alone.
    pose * Isometry3::from_parts(
        Translation3::from(trans + 0.5 * rot.cross(&trans)),
        UnitQuaternion::from_scaled_axis(rot),
    )
}

/// `T · Exp(δ) · T⁻¹ = Exp(Ad(T) · δ)` for `δ` as in [`perturb_right`].
fn adjoint(pose: &Isometry3<f64>) -> Matrix6<f64> {
    let r = pose.rotation.to_rotation_matrix();
    let mut ad = Matrix6::zeros();
    ad.fixed_view_mut::<3, 3>(0, 0).copy_from(r.matrix());
    ad.fixed_view_mut::<3, 3>(3, 3).copy_from(r.matrix());
    ad.fixed_view_mut::<3, 3>(3, 0)
        .copy_from(&(pose.translation.vector.cross_matrix() * r.matrix()));
    ad
}

impl HandEyeCalibration {
    /// Read an eye-in-hand export, bare or inside a benchmark result (`{"export": …}`).
    ///
    /// # Errors
    /// Not such an export, not eye-in-hand, or inconsistent camera counts.
    pub fn from_json(text: &str) -> Result<Self> {
        let bad = |why: String| CoreError::Calibration(why);
        let e: Export = serde_json::from_str::<Wrapped>(text)
            .map(|w| w.export)
            .or_else(|_| serde_json::from_str::<Export>(text))
            .map_err(|e| bad(format!("not a hand-eye export: {e}")))?;
        if e.handeye.mode != "eye_in_hand" {
            return Err(bad(format!("hand-eye mode `{}`", e.handeye.mode)));
        }
        let (Some(gripper_se3_rig), Some(base_se3_target)) =
            (e.handeye.gripper_se3_rig, e.handeye.base_se3_target)
        else {
            return Err(bad("hand-eye or board pose missing".to_owned()));
        };
        let cameras: Vec<CameraParams> = e.cameras.into_iter().chain(e.camera).collect();
        let cam_se3_rig = if e.cam_se3_rig.is_empty() && cameras.len() == 1 {
            vec![Isometry3::identity()]
        } else {
            e.cam_se3_rig
        };
        if cameras.is_empty() || cam_se3_rig.len() != cameras.len() {
            return Err(bad(format!(
                "{} cameras but {} rig poses",
                cameras.len(),
                cam_se3_rig.len()
            )));
        }
        let covariance = e.uncertainty.covariance().cloned();
        if let Some(c) = &covariance {
            let n = c.labels.len();
            if c.covariance.len() != n || c.covariance.iter().any(|r| r.len() != n) {
                return Err(bad("covariance does not match its labels".to_owned()));
            }
        }
        let (corrected_base_se3_gripper, robot_corrections, robot_sigma) = e
            .robot_refinement
            .map_or((Vec::new(), Vec::new(), None), |r| {
                (
                    r.corrected_base_se3_gripper,
                    r.deltas,
                    r.sigma.map(|s| (s.rot_sigma, s.trans_sigma)),
                )
            });
        Ok(Self {
            cameras,
            cam_se3_rig,
            gripper_se3_rig,
            base_se3_target,
            corrected_base_se3_gripper,
            robot_sigma,
            robot_corrections,
            covariance,
        })
    }

    /// Pose of camera `cam` on the gripper.
    #[must_use]
    pub fn gripper_se3_cam(&self, cam: usize) -> Isometry3<f64> {
        self.gripper_se3_rig * self.cam_se3_rig[cam].inverse()
    }

    /// Camera `cam` as an eye-in-hand calibration.
    #[must_use]
    pub fn camera(&self, cam: usize, resolution: [u32; 2]) -> CameraCalibration {
        CameraCalibration {
            params: self.cameras[cam].clone(),
            resolution,
            parent_se3_camera: self.gripper_se3_cam(cam),
        }
    }

    /// Cameras `left` and `right` as a wrist stereo rig, with the marginal sigmas of the right
    /// camera's rig pose.
    ///
    /// # Errors
    /// The export has no covariance for that pose.
    pub fn stereo(
        &self,
        left: usize,
        right: usize,
        resolution: [u32; 2],
    ) -> Result<StereoRigCalibration> {
        let pose = format!("cam{right}.cam_se3_rig");
        Ok(StereoRigCalibration {
            left: self.camera(left, resolution),
            right: self.camera(right, resolution),
            left_se3_right: self.cam_se3_rig[left] * self.cam_se3_rig[right].inverse(),
            baseline_sigma_mm: m_to_mm(self.axis_sigma(&pose, "t")?),
            vergence_sigma_deg: self.axis_sigma(&pose, "r")?.to_degrees(),
        })
    }

    /// Marginal sigma of the parameter `label`, in its own unit.
    fn sigma(&self, label: &str) -> Result<f64> {
        self.covariance
            .as_ref()
            .and_then(|c| c.std_dev(label))
            .ok_or_else(|| CoreError::Calibration(format!("no covariance for `{label}`")))
    }

    /// Root mean square of the sigmas of `labels`.
    fn rms_sigma<const N: usize>(&self, labels: [String; N]) -> Result<f64> {
        let mut var = 0.0;
        for label in &labels {
            var += self.sigma(label)?.powi(2);
        }
        Ok((var / N as f64).sqrt())
    }

    /// Root mean square of the three marginal sigmas `<pose>.<kind>{x,y,z}`.
    fn axis_sigma(&self, pose: &str, kind: &str) -> Result<f64> {
        self.rms_sigma(["x", "y", "z"].map(|a| format!("{pose}.{kind}{a}")))
    }

    /// Everything [`CalibrationUncertainty`] can hold of the covariance: marginal sigmas, as if
    /// hand-eye, board and camera errors were independent.
    ///
    /// # Errors
    /// The export has no covariance for one of the parameters.
    pub fn marginal_uncertainty(&self, cam: usize) -> Result<CalibrationUncertainty> {
        let hand_eye = if self.cameras.len() == 1 {
            "gripper_se3_cam"
        } else {
            "gripper_se3_rig"
        };
        let prefix = if self.cameras.len() == 1 {
            String::new()
        } else {
            format!("cam{cam}.")
        };
        let pair = |a: &str, b: &str| self.rms_sigma([a, b].map(|l| format!("{prefix}{l}")));
        Ok(CalibrationUncertainty {
            eih_pos_sigma_mm: m_to_mm(self.axis_sigma(hand_eye, "t")?),
            eih_rot_sigma_deg: self.axis_sigma(hand_eye, "r")?.to_degrees(),
            table_z_sigma_mm: m_to_mm(self.sigma("base_se3_target.tz")?),
            focal_sigma_px: pair("fx", "fy")?,
            principal_sigma_px: pair("cx", "cy")?,
            ..CalibrationUncertainty::default()
        })
    }

    /// Error of the reported robot pose: the second moment of the corrections with at least
    /// 20 views, else the stated sigmas. `None` when the export has neither.
    ///
    /// The corrections are estimates that the calibration pulls towards zero, so their second
    /// moment tends to be smaller than the robot's error.
    ///
    /// # Errors
    /// A correction or sigma that is not a valid number.
    pub fn robot_uncertainty(&self) -> Result<Option<RobotUncertainty>> {
        let systematic = if self.robot_corrections.len() >= MIN_ROBOT_VIEWS {
            flange_from_corrections(&self.robot_corrections)
        } else if let Some((rot, trans)) = self.robot_sigma {
            flange_from_sigmas(rot, trans)?
        } else {
            return Ok(None);
        };
        RobotUncertainty::new(Some(systematic), None).map(Some)
    }

    /// The covariance of the cameras in the roles they have in a cell, and of the board, with
    /// all correlations.
    ///
    /// The export states the hand-eye pose and each camera's rig pose. A cell has one pose per
    /// camera, [`Self::gripper_se3_cam`], so the two are combined here. Parameters that the
    /// calibration held fixed are listed in [`CalibrationCovariance::held_fixed`]. Camera 0
    /// defines the rig frame, so its rig pose has no error.
    ///
    /// # Errors
    /// No covariance, an unknown camera, a role twice, or a role off the robot.
    /// [`CoreError::MissingUncertainty`] names the camera parameters that the export neither
    /// gives an uncertainty nor lists as held fixed.
    pub fn cell_covariance(&self, roles: &[(usize, Observer)]) -> Result<CalibrationCovariance> {
        let cov = self
            .covariance
            .as_ref()
            .ok_or_else(|| CoreError::Calibration("the export has no covariance".to_owned()))?;
        let single = self.cameras.len() == 1;
        let hand_eye = if single {
            "gripper_se3_cam"
        } else {
            "gripper_se3_rig"
        };
        let column = |label: &str| cov.labels.iter().position(|l| l == label);
        let pose = |name: &str| -> Option<Vec<usize>> {
            POSE_AXES
                .iter()
                .map(|a| column(&format!("{name}.{a}")))
                .collect()
        };
        // Every parameter of the cell is a linear combination of exported ones.
        let mut labels: Vec<String> = Vec::new();
        let mut rows: Vec<Vec<(usize, f64)>> = Vec::new();
        let mut held: Vec<String> = Vec::new();
        let mut expected: Vec<String> = Vec::new();

        for &(cam, observer) in roles {
            let (Some(params), Some(cam_se3_rig)) =
                (self.cameras.get(cam), self.cam_se3_rig.get(cam))
            else {
                return Err(CoreError::Calibration(format!("no camera {cam}")));
            };
            if observer == Observer::ExternalCamera {
                return Err(CoreError::Calibration(
                    "a hand-eye calibration has no external camera".to_owned(),
                ));
            }
            expected.extend(camera_parameters(observer, params)?);
            let role = observer.camera_label();
            let rig = format!("cam{cam}.cam_se3_rig");
            let defines_rig = cam == 0 && *cam_se3_rig == Isometry3::identity();
            let rig_columns = pose(&rig);
            let pose_labels = POSE_AXES.map(|a| format!("{role}.pose.{a}"));
            match pose(hand_eye) {
                Some(hand) if rig_columns.is_some() || defines_rig => {
                    // Exp(ξ) of the hand-eye and Exp(η) of the rig pose move the camera on the
                    // gripper by Ad(cam_se3_rig) · (ξ − η).
                    let ad = adjoint(cam_se3_rig);
                    for (i, label) in pose_labels.into_iter().enumerate() {
                        let signed = [(1.0, Some(&hand)), (-1.0, rig_columns.as_ref())];
                        rows.push(
                            signed
                                .into_iter()
                                .filter_map(|(sign, c)| Some((sign, c?)))
                                .flat_map(|(sign, c)| {
                                    c.iter().enumerate().map(move |(k, &j)| (j, sign, k))
                                })
                                .map(|(j, sign, k)| (j, sign * ad[(i, k)]))
                                .collect(),
                        );
                        labels.push(label);
                    }
                }
                _ if cov.fixed.contains(&rig) || cov.fixed.iter().any(|f| f == hand_eye) => {
                    held.extend(pose_labels);
                }
                _ => {}
            }
            for name in lens_parameters(params)? {
                let exported = if single {
                    (*name).to_owned()
                } else {
                    format!("cam{cam}.{name}")
                };
                let label = format!("{role}.{name}");
                if let Some(j) = column(&exported) {
                    labels.push(label);
                    rows.push(vec![(j, 1.0)]);
                } else if cov.fixed.contains(&exported) {
                    held.push(label);
                }
            }
        }
        expected.retain(|p| !labels.contains(p) && !held.contains(p));
        if !expected.is_empty() {
            return Err(CoreError::MissingUncertainty(expected));
        }
        let board = POSE_AXES.map(|a| format!("board.pose.{a}"));
        if let Some(columns) = pose("base_se3_target") {
            labels.extend(board);
            rows.extend(columns.into_iter().map(|j| vec![(j, 1.0)]));
        } else if cov.fixed.iter().any(|f| f == "base_se3_target") {
            held.extend(board);
        }

        let (n, m) = (rows.len(), cov.labels.len());
        let mut map = DMatrix::<f64>::zeros(n, m);
        for (i, row) in rows.iter().enumerate() {
            for &(j, v) in row {
                map[(i, j)] += v;
            }
        }
        let exported = DMatrix::from_fn(m, m, |i, j| {
            0.5 * (cov.covariance[i][j] + cov.covariance[j][i])
        });
        let full = &map * exported * map.transpose();
        let matrix = (0..n)
            .map(|i| {
                (0..n)
                    .map(|j| 0.5 * (full[(i, j)] + full[(j, i)]))
                    .collect()
            })
            .collect();
        CalibrationCovariance::new(labels, matrix, held, cov.view_scatter)
    }

    /// The calibration with the parameter `label` of the covariance changed by `delta`.
    fn with_parameter(&self, label: &str, delta: f64) -> Result<Self> {
        let unknown = || CoreError::Calibration(format!("unknown parameter `{label}`"));
        let mut out = self.clone();
        let (cam, name) = match label.split_once('.') {
            Some((head, rest)) => match head.strip_prefix("cam").and_then(|n| n.parse().ok()) {
                Some(i) => (i, rest),
                None => (0, label),
            },
            None => (0, label),
        };
        if cam >= self.cameras.len() {
            return Err(unknown());
        }
        if let Some((pose, axis)) = name.split_once('.') {
            let i = ["rx", "ry", "rz", "tx", "ty", "tz"]
                .iter()
                .position(|a| *a == axis)
                .ok_or_else(unknown)?;
            let mut d = Vector6::zeros();
            d[i] = delta;
            let target = match pose {
                "cam_se3_rig" => &mut out.cam_se3_rig[cam],
                "gripper_se3_rig" | "gripper_se3_cam" => &mut out.gripper_se3_rig,
                "base_se3_target" => &mut out.base_se3_target,
                _ => return Err(unknown()),
            };
            *target = perturb_right(target, &d);
            return Ok(out);
        }
        let c = &mut out.cameras[cam];
        let field = match name {
            "fx" => &mut c.intrinsics.fx,
            "fy" => &mut c.intrinsics.fy,
            "cx" => &mut c.intrinsics.cx,
            "cy" => &mut c.intrinsics.cy,
            _ => {
                let DistortionParams::BrownConrady5 { params } = &mut c.distortion else {
                    return Err(unknown());
                };
                match name {
                    "k1" => &mut params.k1,
                    "k2" => &mut params.k2,
                    "k3" => &mut params.k3,
                    "p1" => &mut params.p1,
                    "p2" => &mut params.p2,
                    _ => return Err(unknown()),
                }
            }
        };
        *field += delta;
        Ok(out)
    }

    /// First-order variance of the scalar `f(calibration)` under the joint covariance, by
    /// central differences.
    ///
    /// # Errors
    /// No covariance, a parameter this type does not know, or `f` fails.
    pub fn propagate(&self, f: impl Fn(&Self) -> Result<f64>) -> Result<f64> {
        let cov = self
            .covariance
            .as_ref()
            .ok_or_else(|| CoreError::Calibration("the export has no covariance".to_owned()))?;
        let mut grad = Vec::with_capacity(cov.labels.len());
        for (i, label) in cov.labels.iter().enumerate() {
            let step = STEP_SIGMAS * cov.covariance[i][i].max(0.0).sqrt();
            if step == 0.0 {
                grad.push(0.0);
                continue;
            }
            let hi = f(&self.with_parameter(label, step)?)?;
            let lo = f(&self.with_parameter(label, -step)?)?;
            grad.push((hi - lo) / (2.0 * step));
        }
        let var = cov
            .covariance
            .iter()
            .zip(&grad)
            .map(|(row, gi)| gi * row.iter().zip(&grad).map(|(c, gj)| c * gj).sum::<f64>())
            .sum::<f64>();
        Ok(var.max(0.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calibration_covariance::{FlangeBasis, RobotError};

    fn export(cov: &str) -> String {
        format!(
            r#"{{"camera":{{"projection":{{"type":"pinhole"}},
                "distortion":{{"type":"brown_conrady5","k1":-0.2,"k2":0.1,"k3":0.0,"p1":0.0,"p2":0.0,"iters":8}},
                "sensor":{{"type":"identity"}},
                "intrinsics":{{"fx":1000.0,"fy":1000.0,"cx":500.0,"cy":400.0}}}},
            "handeye":{{"mode":"eye_in_hand",
                "gripper_se3_cam":{{"rotation":[0.0,0.0,0.0,1.0],"translation":[0.0,0.0,0.1]}},
                "base_se3_target":{{"rotation":[0.0,0.0,0.0,1.0],"translation":[1.0,0.0,0.0]}}}},
            "robot_refinement":{{"corrected_base_se3_gripper":[],"sigma":{{"rot_sigma":0.001,"trans_sigma":0.002}}}},
            "uncertainty":{cov}}}"#
        )
    }

    /// Hand-eye and board x-position, each uncertain by 30 mm, with correlation `rho`.
    fn correlated(rho: f64) -> HandEyeCalibration {
        let v = 0.03_f64 * 0.03;
        // The other parameters `marginal_uncertainty` reads are known exactly.
        let labels = [
            "gripper_se3_cam.tx",
            "base_se3_target.tx",
            "gripper_se3_cam.ty",
            "gripper_se3_cam.tz",
            "gripper_se3_cam.rx",
            "gripper_se3_cam.ry",
            "gripper_se3_cam.rz",
            "base_se3_target.tz",
            "fx",
            "fy",
            "cx",
            "cy",
        ];
        let mut cov = vec![vec![0.0; labels.len()]; labels.len()];
        (cov[0][0], cov[1][1], cov[0][1], cov[1][0]) = (v, v, rho * v, rho * v);
        let uncertainty = serde_json::json!({"status": "available", "labels": labels,
            "covariance": cov, "noise": [], "num_residuals": 10, "dof": 8});
        HandEyeCalibration::from_json(&export(&uncertainty.to_string())).unwrap()
    }

    #[test]
    fn reads_a_single_camera_export() {
        let h = correlated(0.0);
        assert_eq!(h.cameras.len(), 1);
        assert_eq!(h.robot_sigma, Some((0.001, 0.002)));
        assert!((h.gripper_se3_cam(0).translation.z - 0.1).abs() < 1e-15);
        assert!(HandEyeCalibration::from_json("{}").is_err());
        let hand = export("null").replace("eye_in_hand", "eye_to_hand");
        assert!(HandEyeCalibration::from_json(&hand).is_err());
    }

    #[test]
    fn a_correlated_trade_off_cancels_in_the_joint_covariance_only() {
        // The board as the camera sees it, robot at the base: board x minus hand-eye x.
        let seen = |h: &HandEyeCalibration| {
            Ok((h.gripper_se3_cam(0).inverse() * h.base_se3_target)
                .translation
                .x)
        };
        let sigma = |rho| correlated(rho).propagate(seen).unwrap().sqrt();
        assert!((sigma(0.0) - 0.03 * 2.0_f64.sqrt()).abs() < 1e-9);
        assert!((sigma(0.9999) - 0.03 * (2.0 * 0.0001_f64).sqrt()).abs() < 1e-9);
        // The marginals, which is all `CalibrationUncertainty` holds, do not tell them apart.
        let marginal = |rho| {
            correlated(rho)
                .marginal_uncertainty(0)
                .unwrap()
                .eih_pos_sigma_mm
        };
        assert!((marginal(0.0) - marginal(0.9999)).abs() < 1e-12);
    }

    #[test]
    fn an_unknown_parameter_is_an_error() {
        let h = HandEyeCalibration::from_json(&export(
            r#"{"status":"available","labels":["tilt_x"],"covariance":[[1.0]],"noise":[],"num_residuals":10,"dof":8}"#,
        ))
        .unwrap();
        assert!(h.propagate(|_| Ok(0.0)).is_err());
    }

    #[test]
    fn a_right_perturbation_acts_in_the_source_frame() {
        let pose = Isometry3::from_parts(
            Translation3::new(1.0, 0.0, 0.0),
            UnitQuaternion::from_scaled_axis(Vector3::z() * std::f64::consts::FRAC_PI_2),
        );
        let moved = perturb_right(&pose, &Vector6::new(0.0, 0.0, 0.0, 0.1, 0.0, 0.0));
        assert!((moved.translation.vector - Vector3::new(1.0, 0.1, 0.0)).norm() < 1e-12);
    }

    #[test]
    fn an_unknown_sigma_is_an_error_and_not_zero() {
        // No covariance at all, and one that does not cover the parameters asked for.
        for cov in [
            r#"{"status":"unavailable","reason":{"kind":"not_computed"}}"#,
            r#"{"status":"available","labels":["base_se3_target.tz"],"covariance":[[1e-6]],
                "noise":[],"num_residuals":10,"dof":8}"#,
        ] {
            let h = HandEyeCalibration::from_json(&export(cov)).unwrap();
            assert!(h.marginal_uncertainty(0).is_err(), "{cov}");
            assert!(h.stereo(0, 0, [1000, 800]).is_err(), "{cov}");
        }
    }

    fn ds8() -> HandEyeCalibration {
        HandEyeCalibration::from_json(include_str!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../assets/real/ds8/calibration.json"
        )))
        .unwrap()
    }

    /// The covariance for the cell is the export's, restated: the variance of any sum of cell
    /// parameters equals the one propagated numerically through the export.
    #[test]
    fn the_cell_covariance_equals_numeric_propagation_through_the_export() {
        let h = ds8();
        for cam in 0..h.cameras.len() {
            let c = h.cell_covariance(&[(cam, Observer::WristCamera)]).unwrap();
            let nominal = h.gripper_se3_cam(cam);
            let value = |calibration: &HandEyeCalibration, label: &str| {
                let name = label.rsplit('.').next().unwrap();
                if label.contains(".pose.") {
                    let (t, zero) = if label.starts_with("board") {
                        (calibration.base_se3_target, h.base_se3_target)
                    } else {
                        (calibration.gripper_se3_cam(cam), nominal)
                    };
                    let moved = zero.inverse() * t;
                    let (r, t) = (moved.rotation.scaled_axis(), moved.translation.vector);
                    let i = POSE_AXES.iter().position(|a| *a == name).unwrap();
                    if i < 3 { r[i] } else { t[i - 3] }
                } else {
                    let i = &calibration.cameras[cam].intrinsics;
                    let DistortionParams::BrownConrady5 { params: d } =
                        &calibration.cameras[cam].distortion
                    else {
                        panic!("distortion model");
                    };
                    match name {
                        "fx" => i.fx,
                        "fy" => i.fy,
                        "cx" => i.cx,
                        "cy" => i.cy,
                        "k1" => d.k1,
                        "k2" => d.k2,
                        "p1" => d.p1,
                        "p2" => d.p2,
                        _ => panic!("{name}"),
                    }
                }
            };
            let labels = c.labels();
            assert_eq!(labels.len(), 6 + 8 + 6, "{labels:?}");
            // Every variance, and every covariance through the variance of a scaled sum.
            for (i, a) in labels.iter().enumerate() {
                for (j, b) in labels.iter().enumerate().take(i + 1) {
                    let (sa, sb) = (c.matrix()[i][i].sqrt(), c.matrix()[j][j].sqrt());
                    let want = h
                        .propagate(|x| Ok(value(x, a) / sa + value(x, b) / sb))
                        .unwrap();
                    let got = 2.0 + 2.0 * c.matrix()[i][j] / (sa * sb);
                    assert!(
                        (got - want).abs() < 1e-4,
                        "cam {cam} {a}, {b}: {got} {want}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_import_names_what_the_export_held_fixed_and_keeps_its_scale() {
        let h = ds8();
        let c = h
            .cell_covariance(&[
                (1, Observer::WristStereoLeft),
                (2, Observer::WristStereoRight),
            ])
            .unwrap();
        assert_eq!(
            c.held_fixed(),
            ["wrist_stereo.left.k3", "wrist_stereo.right.k3"]
        );
        assert!(c.assumed_exact().is_empty());
        assert!((c.view_scatter().unwrap() - 52.976).abs() < 1e-3);
        // The hand-eye error is common to both cameras.
        let tx = |side: &str| {
            let label = format!("wrist_stereo.{side}.pose.tx");
            c.labels().iter().position(|l| *l == label).unwrap()
        };
        let (l, r) = (tx("left"), tx("right"));
        let rho = c.matrix()[l][r] / (c.matrix()[l][l] * c.matrix()[r][r]).sqrt();
        assert!(rho > 0.9, "{rho}");

        assert!(h.cell_covariance(&[(3, Observer::WristCamera)]).is_err());
        assert!(h.cell_covariance(&[(0, Observer::ExternalCamera)]).is_err());
        let twice = [(0, Observer::WristCamera), (1, Observer::WristCamera)];
        assert!(h.cell_covariance(&twice).is_err());

        // A rig pose that was held fixed is unknown; only camera 0 defines the rig.
        let mut fixed = h.clone();
        let cov = fixed.covariance.as_mut().unwrap();
        let keep: Vec<usize> = (0..cov.labels.len())
            .filter(|&i| !cov.labels[i].starts_with("cam1.cam_se3_rig"))
            .collect();
        cov.labels = keep.iter().map(|&i| cov.labels[i].clone()).collect();
        cov.covariance = keep
            .iter()
            .map(|&i| keep.iter().map(|&j| cov.covariance[i][j]).collect())
            .collect();
        cov.fixed.push("cam1.cam_se3_rig".to_owned());
        let of = |cam| {
            let c = fixed
                .cell_covariance(&[(cam, Observer::WristCamera)])
                .unwrap();
            c.held_fixed()
                .iter()
                .filter(|l| l.contains(".pose."))
                .count()
        };
        assert_eq!((of(0), of(1)), (0, 6));
    }

    /// The export of DS8 lists `k3` as held fixed. Without that line, or without the row of a
    /// parameter, nobody knows what the parameter's uncertainty is.
    #[test]
    fn a_parameter_that_the_export_does_not_mention_is_an_error() {
        let missing = |edit: &dyn Fn(&mut ParameterCovariance)| {
            let mut h = ds8();
            edit(h.covariance.as_mut().unwrap());
            match h.cell_covariance(&[(1, Observer::WristCamera)]) {
                Err(CoreError::MissingUncertainty(names)) => names,
                other => panic!("{other:?}"),
            }
        };
        let k3 = missing(&|c| c.fixed.retain(|f| f != "cam1.k3"));
        assert_eq!(k3, ["wrist_camera.k3"]);
        let unnamed = |name: &'static str| {
            missing(&move |c| {
                for l in c.labels.iter_mut().filter(|l| *l == name) {
                    l.push('?');
                }
            })
        };
        assert_eq!(unnamed("cam1.p2"), ["wrist_camera.p2"]);
        // One axis of the rig pose is part of all six axes of the camera on the robot.
        assert_eq!(unnamed("cam1.cam_se3_rig.ry").len(), 6);
    }

    #[test]
    fn the_robot_error_is_the_second_moment_of_the_corrections() {
        let mut h = ds8();
        let of = |h: &HandEyeCalibration| match h.robot_uncertainty().unwrap().unwrap().systematic()
        {
            Some(RobotError::Flange { matrix, basis }) => (matrix.clone(), *basis),
            other => panic!("{other:?}"),
        };
        let (m, basis) = of(&h);
        assert_eq!(basis, FlangeBasis::Corrections { views: 33 });
        let want = h.robot_corrections.iter().map(|d| d[4] * d[0]).sum::<f64>() / 33.0;
        assert!((m[4][0] - want).abs() < 1e-18 && want != 0.0);
        // The corrections are the poses the export corrected.
        assert_eq!(h.corrected_base_se3_gripper.len(), 33);

        // Too few views for a matrix: the stated sigmas.
        h.robot_corrections.truncate(MIN_ROBOT_VIEWS - 1);
        let (m, basis) = of(&h);
        assert_eq!(basis, FlangeBasis::StatedSigmas);
        let (rot, trans) = h.robot_sigma.unwrap();
        assert_eq!((m[0][0], m[5][5], m[0][5]), (rot * rot, trans * trans, 0.0));
        h.robot_sigma = None;
        assert_eq!(h.robot_uncertainty().unwrap(), None);
    }
}
