//! Tier R: the edge tracker, the stereo rig and the uncertainty model on photographs taken by
//! cameras on real robot arms (ADR 0019).
//!
//! What is measured, on which data and against which gates was fixed before the first run in
//! `docs/research/tier-r-preregistration.md`; this module follows it. The world frame of the
//! study is the calibration board's, because the tracker measures in the XY plane of its world.

use std::path::{Path, PathBuf};

use anyhow::{Context, Result, bail, ensure};
use nalgebra::{Isometry3, Matrix3, Matrix6, Point2, Point3, Vector3, Vector6};
use serde::{Deserialize, Serialize};
use vg_core::bridge::CalibCameraModel;
use vg_core::{
    AssumedCalibration, CalibrationBridge, CalibrationSet, CoreError, FlangeBasis,
    HandEyeCalibration, ObservationStatus, Observer, RobotError, RobotUncertainty, m_to_mm,
    mm_to_m, perturb_right,
};
use vg_eval::load_gray_png;
use vg_perception::{LocalTrackerConfig, track_local_edge, triangulate_pixel_pair};
use vision_metrology::{Image, Point2f, curve::Curve};

use crate::studies::exact_sign_test_p_value;

/// Schema of a dataset's `views.json` (`scripts/prepare_real_dataset.py`).
pub const REAL_VIEWS_SCHEMA: &str = "vg-real-views/1";

/// Tracking half window as a share of the board's square: it must fit on one side.
/// 18 mm of 52 mm and 7 mm of 20 mm, the values the pre-registration states.
const WINDOW_SHARE: f64 = 0.35;

/// A tracked point this far from the reference line is not on the side (px).
pub const GROSS_ERROR_PX: f64 = 2.0;

/// Parameters this evaluation takes as exact when the calibration held them fixed, although
/// their uncertainty is not known. The report repeats those it used.
const ACCEPTED_EXACT: [&str; 1] = ["wrist_camera.k3"];

/// Pixel noise given to the triangulation. It only scales that function's covariance, which
/// this study does not use.
const STEREO_PIXEL_SIGMA_PX: f64 = 0.35;

#[derive(Deserialize)]
struct Manifest {
    schema: String,
    name: String,
    source: String,
    board: Board,
    cameras: Vec<Camera>,
    calibration: String,
    views: Vec<View>,
}

#[derive(Deserialize)]
struct Board {
    cols: usize,
    rows: usize,
    square_mm: f64,
}

#[derive(Deserialize)]
struct Camera {
    calibration_camera: usize,
    resolution: [u32; 2],
}

#[derive(Deserialize)]
struct View {
    calibration_view: usize,
    base_se3_gripper: Isometry3<f64>,
    frames: Vec<Option<Frame>>,
}

#[derive(Deserialize)]
struct Frame {
    file: String,
    corners_px: Vec<[f64; 2]>,
}

/// Result of one image: root mean squares over its sides.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RealImageResult {
    /// Image file.
    pub file: String,
    /// Sides of white squares looked for.
    pub sides: usize,
    /// Sides the tracker found.
    pub valid: usize,
    /// A: tracked point against the reference line (px).
    pub perception_rms_px: f64,
    /// A on the board (mm).
    pub perception_rms_mm: f64,
    /// B: design line placed by the robot chain against the reference line (px).
    pub robot_chain_rms_px: f64,
    /// B on the board (mm).
    pub robot_chain_rms_mm: f64,
    /// D: tracked point in the world frame against the board design (mm).
    pub world_rms_mm: f64,
    /// D1: normalised squared error with uncorrelated sigmas, mean over the sides.
    pub nees_marginal: f64,
    /// D2: the same with all correlations of the calibration.
    pub nees_joint: f64,
    /// Mean predicted sigma, uncorrelated (mm).
    pub sigma_marginal_mm: f64,
    /// Mean predicted sigma with all correlations (mm).
    pub sigma_joint_mm: f64,
    /// Diagnostic, added after the first run: sides whose tracked point is more than
    /// [`GROSS_ERROR_PX`] off, i.e. on something other than the side.
    pub gross_errors: usize,
}

/// Stereo reconstruction of the board corners.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RealStereoResult {
    /// Views both cameras saw.
    pub pairs: usize,
    /// Median epipolar residual over all corners (px).
    pub epipolar_median_px: f64,
    /// RMS distance of the reconstructed corners to the grid after a rigid fit per view (mm).
    pub grid_rms_mm: f64,
    /// The same for the worst view (mm).
    pub grid_rms_worst_mm: f64,
    /// Diagnostic, added after the first run: depth error of one pixel of disparity at the
    /// board, `z² / (f · baseline)`, median over the views (mm).
    pub depth_mm_per_px: f64,
}

/// One pre-registered gate.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RealGate {
    /// Hypothesis (`R1` … `R5`).
    pub id: String,
    /// Whether the gate holds.
    pub pass: bool,
    /// The measured values the decision rests on.
    pub measured: String,
}

/// Result of one dataset.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RealRobotReport {
    /// Dataset name.
    pub dataset: String,
    /// Where the images come from.
    pub source: String,
    /// Tracking half window used (mm).
    pub window_half_len_mm: f64,
    /// Per image.
    pub images: Vec<RealImageResult>,
    /// Stereo, when the dataset has a second camera.
    pub stereo: Option<RealStereoResult>,
    /// Mean over all sides: normalised squared error, uncorrelated sigmas.
    pub nees_marginal: f64,
    /// Mean over all sides: normalised squared error with all correlations of the calibration.
    pub nees_joint: f64,
    /// Diagnostic, added after the first run: the same with only the measurement and the
    /// robot-pose terms of that prediction, i.e. as if the calibration were exact.
    pub nees_robot_only: f64,
    /// Diagnostic, added after the first run: `nees_joint` with the robot's error as the second
    /// moment of the corrections the calibration made, instead of its stated sigmas. `None`
    /// with too few views for a matrix.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nees_robot_corrections: Option<f64>,
    /// Diagnostic, added after the first run: as [`Self::nees_robot_corrections`] with only the
    /// size of the corrections, one sigma for all rotations and one for all shifts. What is left
    /// to `nees_robot_corrections` is the effect of their direction.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nees_robot_corrections_size: Option<f64>,
    /// Parameters the covariances take as exact although the calibration only held them fixed.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub taken_as_exact: Vec<String>,
    /// The gates, in order.
    pub gates: Vec<RealGate>,
}

/// Median (mean of the middle two for an even count); NaN when empty.
fn median(values: impl IntoIterator<Item = f64>) -> f64 {
    let mut v: Vec<f64> = values.into_iter().collect();
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    let n = v.len();
    0.5 * (v[(n - 1) / 2] + v[n / 2])
}

fn rms(values: &[f64]) -> f64 {
    (values.iter().map(|v| v * v).sum::<f64>() / values.len() as f64).sqrt()
}

fn mean(values: &[f64]) -> f64 {
    values.iter().sum::<f64>() / values.len() as f64
}

/// Signed distance of `p` from the line through `a` and `b`.
fn line_distance(p: Point2<f64>, a: Point2<f64>, b: Point2<f64>) -> f64 {
    let d = (b - a).normalize();
    d.x * (p.y - a.y) - d.y * (p.x - a.x)
}

/// A camera at a pose in the board frame.
struct PosedCamera {
    model: CalibCameraModel,
    /// Focal lengths and principal point.
    k: [f64; 4],
    board_se3_cam: Isometry3<f64>,
}

impl PosedCamera {
    fn new(
        cal: &HandEyeCalibration,
        cam: usize,
        base_se3_gripper: &Isometry3<f64>,
    ) -> Result<Self, CoreError> {
        let params = &cal.cameras[cam];
        let i = &params.intrinsics;
        Ok(Self {
            model: CalibrationBridge::to_calib_camera(params)?,
            k: [i.fx, i.fy, i.cx, i.cy],
            board_se3_cam: cal.base_se3_target.inverse()
                * base_se3_gripper
                * cal.gripper_se3_cam(cam),
        })
    }

    /// Image point of a board point (mm).
    fn project(&self, p_mm: Point2<f64>) -> Option<Point2<f64>> {
        let p = Point3::new(mm_to_m(p_mm.x), mm_to_m(p_mm.y), 0.0);
        self.model
            .project_point(&(self.board_se3_cam.inverse() * p))
    }

    /// The pixel a distortion-free camera would have seen.
    fn undistort(&self, px: Point2<f64>) -> Point2<f64> {
        let d = self.model.backproject_pixel(&px).direction;
        Point2::new(
            self.k[0] * d.x / d.z + self.k[2],
            self.k[1] * d.y / d.z + self.k[3],
        )
    }

    /// Board point (mm) seen at an image point.
    fn lift(&self, px: Point2<f64>) -> Point2<f64> {
        let d = self.board_se3_cam.rotation * self.model.backproject_pixel(&px).direction;
        let o = self.board_se3_cam.translation.vector;
        let p = o - d * (o.z / d.z);
        Point2::new(m_to_mm(p.x), m_to_mm(p.y))
    }
}

/// One side of a white square: design line, its reference corners and the square's outline.
struct Side<'a> {
    a_mm: Point2<f64>,
    b_mm: Point2<f64>,
    a_px: Point2<f64>,
    b_px: Point2<f64>,
    outline: &'a Curve,
    hint_s_mm: f64,
}

/// Errors of one tracked side.
struct Tracked {
    a_px: f64,
    a_mm: f64,
    world_mm: f64,
    var_marginal: f64,
    var_joint: f64,
    var_robot_only: f64,
    /// `var_joint` with the robot's covariance from the size of its corrections, and from the
    /// corrections in full; NaN without them.
    var_corrections: [f64; 2],
}

/// Mean grey level at the centres of the squares with an even and an odd index sum.
fn square_levels(image: &Image<u8>, corners: &[[f64; 2]], board: &Board) -> [f64; 2] {
    let mut sum = [0.0; 2];
    let mut n = [0.0; 2];
    for (col, row) in squares(board) {
        let c = |c: usize, r: usize| corners[r * board.cols + c];
        let q = [
            c(col, row),
            c(col + 1, row),
            c(col + 1, row + 1),
            c(col, row + 1),
        ];
        let u = q.iter().map(|p| p[0]).sum::<f64>() / 4.0;
        let v = q.iter().map(|p| p[1]).sum::<f64>() / 4.0;
        let (x, y) = (u.round() as usize, v.round() as usize);
        if x < image.width() && y < image.height() {
            sum[(col + row) % 2] += f64::from(image.data()[y * image.width() + x]);
            n[(col + row) % 2] += 1.0;
        }
    }
    [sum[0] / n[0], sum[1] / n[1]]
}

fn squares(board: &Board) -> impl Iterator<Item = (usize, usize)> + '_ {
    (0..board.rows - 1).flat_map(|r| (0..board.cols - 1).map(move |c| (c, r)))
}

struct ImageRun<'a> {
    cal: &'a HandEyeCalibration,
    /// Covariance of the robot pose from the size of its corrections, and in full.
    robot_corrections: Option<[Matrix6<f64>; 2]>,
    assumed: AssumedCalibration,
    cam: usize,
    reported: Isometry3<f64>,
    raw: PosedCamera,
    reference: PosedCamera,
    config: LocalTrackerConfig,
}

impl ImageRun<'_> {
    /// B: distance of the side's design midpoint, placed by the robot chain, from the reference.
    fn robot_chain_error(&self, side: &Side) -> Result<(f64, f64)> {
        let mid = nalgebra::center(&side.a_mm, &side.b_mm);
        let px = self
            .raw
            .project(mid)
            .context("board point behind the camera")?;
        Ok(self.against_reference(px, side))
    }

    /// Distance of an image point from the reference line, in px and on the board in mm.
    fn against_reference(&self, px: Point2<f64>, side: &Side) -> (f64, f64) {
        let u = |p| self.reference.undistort(p);
        let l = |p| self.reference.lift(p);
        (
            line_distance(u(px), u(side.a_px), u(side.b_px)),
            line_distance(l(px), l(side.a_px), l(side.b_px)),
        )
    }

    fn track(&self, image: &Image<u8>, side: &Side) -> Result<Option<Tracked>> {
        let out = track_local_edge(
            image,
            &self.assumed,
            &self.raw.board_se3_cam,
            side.outline,
            side.hint_s_mm,
            None,
            &self.config,
        )?;
        let (ObservationStatus::Valid, Some(obs)) = (out.status, out.observation) else {
            return Ok(None);
        };
        let p = obs.edge_point_world_m;
        let world = Point2::new(m_to_mm(p[0]), m_to_mm(p[1]));
        let px = self.raw.project(world).context("edge behind the camera")?;
        let (a_px, a_mm) = self.against_reference(px, side);
        let cov = obs.covariance.context("tracker gave no covariance")?;

        // The same measurement as a function of the calibration and of the robot pose.
        let lateral = |cal: &HandEyeCalibration, robot: &Isometry3<f64>| {
            Ok(line_distance(
                PosedCamera::new(cal, self.cam, robot)?.lift(px),
                side.a_mm,
                side.b_mm,
            ))
        };
        let var_measurement = cov.measurement_sigma_lat_mm.powi(2);
        let mut var_robot_only = var_measurement;
        let mut by_robot = Vector6::zeros();
        if let Some((rot, trans)) = self.cal.robot_sigma {
            for axis in 0..6 {
                let sigma = if axis < 3 { rot } else { trans };
                let mut d = Vector6::zeros();
                d[axis] = 0.01 * sigma;
                let hi = lateral(self.cal, &perturb_right(&self.reported, &d))?;
                let lo = lateral(self.cal, &perturb_right(&self.reported, &-d))?;
                var_robot_only += ((hi - lo) / 0.02).powi(2);
                by_robot[axis] = (hi - lo) / (0.02 * sigma);
            }
        }
        let var_calibration = self.cal.propagate(|c| lateral(c, &self.reported))?;
        Ok(Some(Tracked {
            a_px,
            a_mm,
            world_mm: line_distance(world, side.a_mm, side.b_mm),
            var_marginal: cov.var_lat_mm2,
            var_joint: var_robot_only + var_calibration,
            var_robot_only,
            var_corrections: self.robot_corrections.map_or([f64::NAN; 2], |both| {
                both.map(|r| {
                    var_measurement + var_calibration + (by_robot.transpose() * r * by_robot)[0]
                })
            }),
        }))
    }
}

/// The per-side sums a dataset mean needs, next to the image's own result.
struct ImageOutcome {
    result: RealImageResult,
    nees_marginal_sum: f64,
    nees_joint_sum: f64,
    nees_robot_only_sum: f64,
    nees_corrections_sum: [f64; 2],
}

/// A pose covariance with the same mean variance of the rotations and of the shifts, and no
/// direction.
fn size_only(full: &Matrix6<f64>) -> Matrix6<f64> {
    let mean = |from: usize| (from..from + 3).map(|i| full[(i, i)]).sum::<f64>() / 3.0;
    let (r, t) = (mean(0), mean(3));
    Matrix6::from_diagonal(&Vector6::new(r, r, r, t, t, t))
}

fn run_image(
    dir: &Path,
    manifest: &Manifest,
    cal: &HandEyeCalibration,
    view: &View,
    camera: &Camera,
    frame: &Frame,
) -> Result<ImageOutcome> {
    let board = &manifest.board;
    let image = load_gray_png(&dir.join(&frame.file))?;
    ensure!(
        [image.width() as u32, image.height() as u32] == camera.resolution,
        "{}: image size differs from the calibration's",
        frame.file
    );
    ensure!(
        frame.corners_px.len() == board.cols * board.rows,
        "{}: incomplete board",
        frame.file
    );
    let cam = camera.calibration_camera;
    let corrected = cal
        .corrected_base_se3_gripper
        .get(view.calibration_view)
        .context("no corrected robot pose for the view")?;
    let eih = cal.camera(cam, camera.resolution);
    let robot = cal.robot_uncertainty()?;
    let robot_corrections = match robot.as_ref().and_then(RobotUncertainty::systematic) {
        Some(RobotError::Flange {
            matrix,
            basis: FlangeBasis::Corrections { .. },
        }) => {
            let full = Matrix6::from_fn(|i, j| matrix[i][j]);
            Some([size_only(&full), full])
        }
        _ => None,
    };
    let run = ImageRun {
        cal,
        robot_corrections,
        assumed: AssumedCalibration::new(CalibrationSet {
            external: eih.clone(),
            eye_in_hand: eih,
            stereo_eih: None,
            stereo_ext: None,
            world_se3_table: Isometry3::identity(),
            uncertainty: cal.marginal_uncertainty(cam)?,
            calibration_covariance: None,
            robot_uncertainty: None,
            laser_plane: None,
            version: "calibration-rs".to_owned(),
        }),
        cam,
        reported: view.base_se3_gripper,
        raw: PosedCamera::new(cal, cam, &view.base_se3_gripper)?,
        reference: PosedCamera::new(cal, cam, corrected)?,
        config: LocalTrackerConfig {
            window_half_len_mm: (WINDOW_SHARE * board.square_mm).round(),
            ..LocalTrackerConfig::default()
        },
    };

    let [even, odd] = square_levels(&image, &frame.corners_px, board);
    let white = usize::from(odd > even);
    let s = board.square_mm;
    let mut chain = Vec::new();
    let mut tracked = Vec::new();
    for (col, row) in squares(board).filter(|(c, r)| (c + r) % 2 == white) {
        let ij = [
            (col, row),
            (col + 1, row),
            (col + 1, row + 1),
            (col, row + 1),
        ];
        let mm = ij.map(|(c, r)| Point2::new(c as f64 * s, r as f64 * s));
        let px = ij.map(|(c, r)| Point2::from(frame.corners_px[r * board.cols + c]));
        let outline = Curve::closed(
            mm.iter()
                .map(|p| Point2f::new(p.x as f32, p.y as f32))
                .collect(),
        )?;
        for k in 0..4 {
            let side = Side {
                a_mm: mm[k],
                b_mm: mm[(k + 1) % 4],
                a_px: px[k],
                b_px: px[(k + 1) % 4],
                outline: &outline,
                hint_s_mm: (k as f64 + 0.5) * s,
            };
            chain.push(run.robot_chain_error(&side)?);
            tracked.extend(run.track(&image, &side)?);
        }
    }

    let col = |f: fn(&Tracked) -> f64| tracked.iter().map(f).collect::<Vec<f64>>();
    let nees_marginal = col(|t| t.world_mm.powi(2) / t.var_marginal);
    let nees_joint = col(|t| t.world_mm.powi(2) / t.var_joint);
    let (chain_px, chain_mm): (Vec<f64>, Vec<f64>) = chain.into_iter().unzip();
    Ok(ImageOutcome {
        nees_marginal_sum: nees_marginal.iter().sum(),
        nees_joint_sum: nees_joint.iter().sum(),
        nees_robot_only_sum: col(|t| t.world_mm.powi(2) / t.var_robot_only).iter().sum(),
        nees_corrections_sum: [
            col(|t| t.world_mm.powi(2) / t.var_corrections[0])
                .iter()
                .sum(),
            col(|t| t.world_mm.powi(2) / t.var_corrections[1])
                .iter()
                .sum(),
        ],
        result: RealImageResult {
            file: frame.file.clone(),
            sides: chain_px.len(),
            valid: tracked.len(),
            perception_rms_px: rms(&col(|t| t.a_px)),
            perception_rms_mm: rms(&col(|t| t.a_mm)),
            robot_chain_rms_px: rms(&chain_px),
            robot_chain_rms_mm: rms(&chain_mm),
            world_rms_mm: rms(&col(|t| t.world_mm)),
            nees_marginal: mean(&nees_marginal),
            nees_joint: mean(&nees_joint),
            sigma_marginal_mm: mean(&col(|t| t.var_marginal.sqrt())),
            sigma_joint_mm: mean(&col(|t| t.var_joint.sqrt())),
            gross_errors: tracked
                .iter()
                .filter(|t| t.a_px.abs() > GROSS_ERROR_PX)
                .count(),
        },
    })
}

/// Distances of `measured` from `design` after the best rigid fit (Kabsch).
fn rigid_residuals(design: &[Point3<f64>], measured: &[Point3<f64>]) -> Vec<f64> {
    let centroid =
        |p: &[Point3<f64>]| p.iter().map(|q| q.coords).sum::<Vector3<f64>>() / p.len() as f64;
    let (cd, cm) = (centroid(design), centroid(measured));
    let mut h = Matrix3::zeros();
    for (d, m) in design.iter().zip(measured) {
        h += (d.coords - cd) * (m.coords - cm).transpose();
    }
    let svd = h.svd(true, true);
    let (u, vt) = (svd.u.unwrap_or_default(), svd.v_t.unwrap_or_default());
    let det = (vt.transpose() * u.transpose()).determinant();
    let fix = Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, det.signum()));
    let r = vt.transpose() * fix * u.transpose();
    design
        .iter()
        .zip(measured)
        .map(|(d, m)| (r * (d.coords - cd) + cm - m.coords).norm())
        .collect()
}

fn run_stereo(manifest: &Manifest, cal: &HandEyeCalibration) -> Result<Option<RealStereoResult>> {
    let [left, right] = manifest.cameras.as_slice() else {
        return Ok(None);
    };
    ensure!(
        left.resolution == right.resolution,
        "stereo cameras differ in size"
    );
    let rig = cal.stereo(
        left.calibration_camera,
        right.calibration_camera,
        left.resolution,
    )?;
    let board = &manifest.board;
    let design: Vec<Point3<f64>> = (0..board.rows * board.cols)
        .map(|i| {
            let (c, r) = ((i % board.cols) as f64, (i / board.cols) as f64);
            Point3::new(c * board.square_mm, r * board.square_mm, 0.0)
        })
        .collect();
    let mut epipolar = Vec::new();
    let mut per_view = Vec::new();
    let mut all = Vec::new();
    let mut depth_scale = Vec::new();
    let baseline_mm = m_to_mm(rig.left_se3_right.translation.vector.norm());
    let focal_px = rig.left.params.intrinsics.fx;
    for view in &manifest.views {
        let [Some(l), Some(r)] = view.frames.as_slice() else {
            continue;
        };
        let mut points = Vec::with_capacity(design.len());
        for (pl, pr) in l.corners_px.iter().zip(&r.corners_px) {
            let t = triangulate_pixel_pair(&rig, *pl, *pr, STEREO_PIXEL_SIGMA_PX)?;
            epipolar.push(t.epipolar_err_px);
            points.push(Point3::from(t.point_cam_m.map(m_to_mm)));
        }
        let depth = mean(&points.iter().map(|p| p.z).collect::<Vec<f64>>());
        depth_scale.push(depth * depth / (focal_px * baseline_mm));
        let res = rigid_residuals(&design, &points);
        per_view.push(rms(&res));
        all.extend(res);
    }
    if per_view.is_empty() {
        return Ok(None);
    }
    Ok(Some(RealStereoResult {
        pairs: per_view.len(),
        epipolar_median_px: median(epipolar),
        grid_rms_mm: rms(&all),
        grid_rms_worst_mm: per_view.into_iter().fold(0.0, f64::max),
        depth_mm_per_px: median(depth_scale),
    }))
}

fn gates(
    images: &[RealImageResult],
    stereo: Option<&RealStereoResult>,
    nees_marginal: f64,
    nees_joint: f64,
) -> Vec<RealGate> {
    let gate = |id: &str, pass: bool, measured: String| RealGate {
        id: id.to_owned(),
        pass,
        measured,
    };
    let sides: usize = images.iter().map(|i| i.sides).sum();
    let valid: usize = images.iter().map(|i| i.valid).sum();
    let share = valid as f64 / sides as f64;
    let a = median(images.iter().map(|i| i.perception_rms_px));
    let below = images.iter().filter(|i| i.perception_rms_px < 0.5).count();
    let wins = images
        .iter()
        .filter(|i| i.perception_rms_px < i.robot_chain_rms_px)
        .count();
    let ties = images
        .iter()
        .filter(|i| i.perception_rms_px == i.robot_chain_rms_px)
        .count();
    let n = images.len() - ties;
    let p = exact_sign_test_p_value(wins, n);
    let ratio = median(
        images
            .iter()
            .map(|i| i.robot_chain_rms_px / i.perception_rms_px),
    );
    let calibrated = |nees: f64| (0.3..=3.0).contains(&nees);
    let mut out = vec![
        gate(
            "R1",
            share >= 0.95,
            format!("{valid} of {sides} sides ({:.1} %)", 100.0 * share),
        ),
        gate(
            "R2",
            a <= 0.30 && below as f64 >= 0.9 * images.len() as f64,
            format!(
                "median {a:.3} px; {below} of {} images below 0.50 px",
                images.len()
            ),
        ),
        gate(
            "R3",
            2 * wins > n && p < 0.01 && ratio >= 5.0,
            format!("{wins} of {n} images, p = {p:.1e}; median ratio {ratio:.1}"),
        ),
    ];
    if let Some(s) = stereo {
        out.push(gate(
            "R4",
            s.epipolar_median_px <= 0.5 && s.grid_rms_mm <= 1.0,
            format!(
                "epipolar {:.3} px, grid {:.3} mm, {} pairs",
                s.epipolar_median_px, s.grid_rms_mm, s.pairs
            ),
        ));
    }
    out.push(gate(
        "R5",
        nees_marginal.is_finite() && !calibrated(nees_marginal) && calibrated(nees_joint),
        format!("NEES uncorrelated {nees_marginal:.4}, with correlations {nees_joint:.3}"),
    ));
    out
}

/// Evaluate the dataset in `dir` (`views.json`, its calibration export and its images).
///
/// # Errors
/// Unreadable or inconsistent dataset, or a failure inside the perception operators.
pub fn run_real_robot_eval(dir: &Path) -> Result<RealRobotReport> {
    let read = |name: &str| {
        let path: PathBuf = dir.join(name);
        std::fs::read_to_string(&path).with_context(|| format!("reading {}", path.display()))
    };
    let manifest: Manifest =
        serde_json::from_str(&read("views.json")?).context("parsing views.json")?;
    if manifest.schema != REAL_VIEWS_SCHEMA {
        bail!("unsupported schema `{}`", manifest.schema);
    }
    let cal = HandEyeCalibration::from_json(&read(&manifest.calibration)?)?;
    ensure!(
        manifest
            .cameras
            .iter()
            .all(|c| c.calibration_camera < cal.cameras.len()),
        "views.json names a camera the calibration does not have"
    );

    let mut taken_as_exact = Vec::new();
    for camera in &manifest.cameras {
        let c = cal.cell_covariance(&[(camera.calibration_camera, Observer::WristCamera)])?;
        for name in c.held_fixed() {
            ensure!(
                ACCEPTED_EXACT.contains(&name.as_str()),
                "the calibration held {name} fixed, so its uncertainty is not known"
            );
            if !taken_as_exact.contains(name) {
                taken_as_exact.push(name.clone());
            }
        }
    }

    let jobs: Vec<(&View, &Camera, &Frame)> = manifest
        .views
        .iter()
        .flat_map(|v| {
            v.frames
                .iter()
                .zip(&manifest.cameras)
                .filter_map(move |(f, c)| Some((v, c, f.as_ref()?)))
        })
        .collect();
    ensure!(!jobs.is_empty(), "the dataset has no images");
    let workers = std::thread::available_parallelism().map_or(1, std::num::NonZero::get);
    let chunk = jobs.len().div_ceil(workers);
    let outcomes: Vec<ImageOutcome> = std::thread::scope(|scope| {
        let handles: Vec<_> = jobs
            .chunks(chunk)
            .map(|part| {
                let (manifest, cal) = (&manifest, &cal);
                scope.spawn(move || {
                    part.iter()
                        .map(|(v, c, f)| run_image(dir, manifest, cal, v, c, f))
                        .collect::<Result<Vec<_>>>()
                })
            })
            .collect();
        handles
            .into_iter()
            .map(|h| h.join().expect("worker thread"))
            .collect::<Result<Vec<_>>>()
    })?
    .into_iter()
    .flatten()
    .collect();

    let valid = outcomes.iter().map(|o| o.result.valid).sum::<usize>() as f64;
    let nees_marginal = outcomes.iter().map(|o| o.nees_marginal_sum).sum::<f64>() / valid;
    let nees_joint = outcomes.iter().map(|o| o.nees_joint_sum).sum::<f64>() / valid;
    let nees_robot_only = outcomes.iter().map(|o| o.nees_robot_only_sum).sum::<f64>() / valid;
    let [nees_size, nees_full] = [0, 1].map(|i| {
        let nees = outcomes
            .iter()
            .map(|o| o.nees_corrections_sum[i])
            .sum::<f64>()
            / valid;
        nees.is_finite().then_some(nees)
    });
    let images: Vec<RealImageResult> = outcomes.into_iter().map(|o| o.result).collect();
    let stereo = run_stereo(&manifest, &cal)?;
    Ok(RealRobotReport {
        window_half_len_mm: (WINDOW_SHARE * manifest.board.square_mm).round(),
        gates: gates(&images, stereo.as_ref(), nees_marginal, nees_joint),
        dataset: manifest.name,
        source: manifest.source,
        images,
        stereo,
        nees_marginal,
        nees_joint,
        nees_robot_only,
        nees_robot_corrections: nees_full,
        nees_robot_corrections_size: nees_size,
        taken_as_exact,
    })
}

/// The report as Markdown.
#[must_use]
pub fn format_real_robot_markdown(r: &RealRobotReport) -> String {
    use std::fmt::Write as _;
    let mut s = format!(
        "### {}: {} images, tracking window ±{} mm\n\n",
        r.dataset,
        r.images.len(),
        r.window_half_len_mm
    );
    s.push_str("| Per image (RMS over its sides) | Median | Largest |\n|---|---:|---:|\n");
    let mut row = |name: &str, unit: &str, f: fn(&RealImageResult) -> f64| {
        let m = median(r.images.iter().map(f));
        let top = r.images.iter().map(f).fold(f64::NEG_INFINITY, f64::max);
        let _ = writeln!(s, "| {name} | {m:.3} {unit} | {top:.3} {unit} |");
    };
    row("A: tracker against reference", "px", |i| {
        i.perception_rms_px
    });
    row("A: tracker against reference", "mm", |i| {
        i.perception_rms_mm
    });
    row("B: robot chain against reference", "px", |i| {
        i.robot_chain_rms_px
    });
    row("B: robot chain against reference", "mm", |i| {
        i.robot_chain_rms_mm
    });
    row("D: tracked point in the world frame", "mm", |i| {
        i.world_rms_mm
    });
    row("D1: predicted sigma, uncorrelated", "mm", |i| {
        i.sigma_marginal_mm
    });
    row("D2: predicted sigma, with correlations", "mm", |i| {
        i.sigma_joint_mm
    });
    s.push_str("\n| Gate | Result | Measured |\n|---|---|---|\n");
    for g in &r.gates {
        let verdict = if g.pass { "pass" } else { "**fail**" };
        let _ = writeln!(s, "| {} | {verdict} | {} |", g.id, g.measured);
    }
    let gross: usize = r.images.iter().map(|i| i.gross_errors).sum();
    let hit = r.images.iter().filter(|i| i.gross_errors > 0).count();
    let _ = write!(
        s,
        "\nDiagnostics (not pre-registered): {gross} sides in {hit} images are more than \
         {GROSS_ERROR_PX} px off; NEES with an exact calibration and only the robot's error {:.3}",
        r.nees_robot_only
    );
    if let Some((size, full)) = r.nees_robot_corrections_size.zip(r.nees_robot_corrections) {
        let _ = write!(
            s,
            "; NEES with correlations and the robot's error from its corrections instead of its \
             stated sigmas: {size:.3} with their size only, {full:.3} with their direction too"
        );
    }
    if let Some(st) = &r.stereo {
        let _ = write!(
            s,
            "; one pixel of disparity is {:.1} mm of depth, worst view {:.2} mm",
            st.depth_mm_per_px, st.grid_rms_worst_mm
        );
    }
    s.push_str(".\n");
    if !r.taken_as_exact.is_empty() {
        let _ = writeln!(
            s,
            "\nEvery sigma and NEES is conditional on {}: the calibration held it fixed and \
             states no uncertainty.",
            r.taken_as_exact.join(", ")
        );
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn median_and_line_distance() {
        assert!((median([3.0, 1.0, 2.0, 4.0]) - 2.5).abs() < 1e-12);
        assert!(median([]).is_nan());
        let (a, b) = (Point2::new(0.0, 0.0), Point2::new(2.0, 0.0));
        assert!((line_distance(Point2::new(5.0, 0.3), a, b) - 0.3).abs() < 1e-12);
    }

    /// A rendered board seen by a perfectly known camera on a robot that reports its pose wrong
    /// by a known amount: the evaluator must return that amount as B, and almost nothing as A.
    #[test]
    fn a_known_robot_error_is_measured_and_the_tracker_removes_it() {
        const S: f64 = 40.0;
        let labels = [
            "gripper_se3_cam.tx",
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
            "k1",
            "k2",
            "k3",
            "p1",
            "p2",
        ];
        // The camera is known: 1 um of hand-eye translation and nothing else.
        let mut covariance = vec![vec![0.0; labels.len()]; labels.len()];
        covariance[0][0] = 1e-12;
        let (cols, rows) = (6_usize, 5_usize);
        let (w, h) = (640_usize, 480_usize);
        let shift = [0.0015, -0.001, 0.0]; // m, in the gripper frame
        let export = serde_json::json!({"export": {
            "camera": {
                "projection": {"type": "pinhole"},
                "distortion": {"type": "brown_conrady5", "k1": -0.1, "k2": 0.05, "k3": 0.0,
                               "p1": 0.0, "p2": 0.0, "iters": 10},
                "sensor": {"type": "identity"},
                "intrinsics": {"fx": 900.0, "fy": 900.0, "cx": 320.0, "cy": 240.0}},
            "handeye": {"mode": "eye_in_hand",
                "gripper_se3_cam": {"rotation": [0.0, 0.0, 0.0, 1.0], "translation": [0.0, 0.0, 0.0]},
                "base_se3_target": {"rotation": [0.0, 0.0, 0.0, 1.0], "translation": [-0.1, -0.08, 0.7]}},
            "robot_refinement": {
                "corrected_base_se3_gripper":
                    [{"rotation": [0.0, 0.0, 0.0, 1.0], "translation": [0.0, 0.0, 0.0]}],
                "sigma": {"rot_sigma": 1e-9, "trans_sigma": 0.0015}},
            "uncertainty": {"status": "available", "labels": labels,
                "covariance": covariance, "noise": [], "num_residuals": 10, "dof": 9}
        }});
        let cal = HandEyeCalibration::from_json(&export.to_string()).unwrap();
        let truth = PosedCamera::new(&cal, 0, &Isometry3::identity()).unwrap();

        // Squares with an even index sum are white; 5 x 5 samples per pixel. Pixel centres are
        // at integer coordinates, as in the calibration and the tracker.
        let mut img = vec![0_u8; w * h];
        for y in 0..h {
            for x in 0..w {
                let mut sum = 0.0;
                for k in 0..25_u32 {
                    let off = |i: u32| (f64::from(i) - 2.0) / 5.0;
                    let p = truth.lift(Point2::new(x as f64 + off(k % 5), y as f64 + off(k / 5)));
                    let (c, r) = ((p.x / S).floor(), (p.y / S).floor());
                    let on = (-1.0..cols as f64).contains(&c) && (-1.0..rows as f64).contains(&r);
                    let white = !on || (c + r).rem_euclid(2.0) < 0.5;
                    sum += if white { 200.0 } else { 40.0 };
                }
                img[y * w + x] = (sum / 25.0) as u8;
            }
        }
        let corners: Vec<[f64; 2]> = (0..rows * cols)
            .map(|i| {
                let p = Point2::new((i % cols) as f64 * S, (i / cols) as f64 * S);
                truth.project(p).unwrap().into()
            })
            .collect();
        let views = serde_json::json!({
            "schema": REAL_VIEWS_SCHEMA, "name": "synthetic", "source": "test",
            "board": {"cols": cols, "rows": rows, "square_mm": S},
            "cameras": [{"calibration_camera": 0, "resolution": [w, h]}],
            "calibration": "calibration.json",
            "views": [{"calibration_view": 0,
                "base_se3_gripper": {"rotation": [0.0, 0.0, 0.0, 1.0], "translation": shift},
                "frames": [{"file": "a.png", "corners_px": corners}]}]
        });
        let dir = std::env::temp_dir().join(format!("vg-real-robot-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("views.json"), views.to_string()).unwrap();
        std::fs::write(dir.join("calibration.json"), export.to_string()).unwrap();
        vg_eval::save_gray_png(&dir.join("a.png"), &Image::from_vec(w, h, img).unwrap()).unwrap();
        let report = run_real_robot_eval(&dir).unwrap();
        std::fs::remove_dir_all(&dir).unwrap();

        let r = &report.images[0];
        assert_eq!((r.sides, r.valid), (40, 40), "{r:?}");
        // Half of the sides see the x shift, half the y shift.
        let expected_mm = ((1.5_f64.powi(2) + 1.0) / 2.0).sqrt();
        assert!((r.robot_chain_rms_mm - expected_mm).abs() < 0.02, "{r:?}");
        assert!(r.perception_rms_px < 0.1, "{r:?}");
        // The tracker measures in the wrong world: its world error is the robot's error, and the
        // stated robot sigma of 1.5 mm describes it.
        assert!((r.world_rms_mm - expected_mm).abs() < 0.1, "{r:?}");
        assert!((r.sigma_joint_mm - 1.5).abs() < 0.05, "{r:?}");
        assert!((0.5..1.0).contains(&r.nees_joint), "{r:?}");
    }

    #[test]
    fn a_rigid_motion_leaves_no_residual_and_a_stretch_does() {
        let design: Vec<Point3<f64>> = (0..12)
            .map(|i| Point3::new(f64::from(i % 4) * 10.0, f64::from(i / 4) * 10.0, 0.0))
            .collect();
        let t = Isometry3::new(Vector3::new(5.0, -3.0, 700.0), Vector3::new(0.4, 2.9, -0.2));
        let moved: Vec<_> = design.iter().map(|p| t * p).collect();
        assert!(rms(&rigid_residuals(&design, &moved)) < 1e-9);
        let stretched: Vec<_> = design.iter().map(|p| t * (p * 1.01)).collect();
        assert!(rms(&rigid_residuals(&design, &stretched)) > 0.05);
    }
}
