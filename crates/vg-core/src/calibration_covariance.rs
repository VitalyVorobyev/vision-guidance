//! Uncertainty of a cell's calibration with all correlations, and what an observer makes of it
//! (ADR 0021).
//!
//! [`CalibrationCovariance`] is one matrix over labelled parameters: metres, radians and
//! pixels. A label names the parameter by its role in the cell:
//!
//! | Label | Parameter |
//! |---|---|
//! | `<camera>.pose.{rx,ry,rz,tx,ty,tz}` | pose of the camera in its parent (flange or world) |
//! | `<camera>.{fx,fy,cx,cy,k1,k2,k3,p1,p2}` | lens and sensor |
//! | `board.pose.{rx,…,tz}` | calibration board in the robot base |
//!
//! `<camera>` is `wrist_camera`, `external_camera`, `wrist_stereo.left` or
//! `wrist_stereo.right`. A pose error acts on the right: `true = assumed · Exp(r, t)`
//! ([`crate::perturb_right`]). The label defines a parameter's meaning, never its position.
//!
//! What is not known stays an error and never counts as zero.

use nalgebra::{
    Const, DMatrix, Dyn, Isometry3, Matrix6, OMatrix, Point3, SMatrix, SVector, Vector6,
};
use serde::{Deserialize, Serialize};

use crate::error::{CoreError, Result};
use crate::frames::mm_to_m;
use crate::types::{CalibrationSet, CameraCalibration};
use etendue_core::calibration::{CameraParams, DistortionParams, SensorParams};

/// Axes of a pose error, in the order of [`crate::perturb_right`].
pub(crate) const POSE_AXES: [&str; 6] = ["rx", "ry", "rz", "tx", "ty", "tz"];
const LENS: [&str; 9] = ["fx", "fy", "cx", "cy", "k1", "k2", "k3", "p1", "p2"];
const CAMERAS: [&str; 4] = [
    "wrist_camera",
    "external_camera",
    "wrist_stereo.left",
    "wrist_stereo.right",
];

/// One observer per camera label.
const CAMERA_OBSERVERS: [Observer; 4] = [
    Observer::WristCamera,
    Observer::ExternalCamera,
    Observer::WristStereoLeft,
    Observer::WristStereoRight,
];

/// Smallest number of calibration views a robot covariance is estimated from. Below it the
/// stated sigmas are used.
pub(crate) const MIN_ROBOT_VIEWS: usize = 20;

/// Asymmetry and negative eigenvalues up to this size are rounding, on a matrix scaled to unit
/// variances.
const ROUNDING: f64 = 1e-9;

/// Effect of a source's parameters (columns) on a quantity with `N` components.
pub type Jacobian<const N: usize> = OMatrix<f64, Const<N>, Dyn>;

/// A sensor that measures in the cell.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Observer {
    /// Camera on the flange.
    WristCamera,
    /// Camera fixed in the world.
    ExternalCamera,
    /// Left camera of the stereo pair on the flange.
    WristStereoLeft,
    /// Right camera of the stereo pair on the flange.
    WristStereoRight,
    /// Laser line seen by the wrist camera.
    WristLaser,
}

/// A source of constant error, and the columns its [`Jacobian`] needs. A pose has the columns
/// `rx, ry, rz, tx, ty, tz` of [`crate::perturb_right`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Pose of the camera in its parent.
    CameraPose,
    /// Lens and sensor: `fx, fy, cx, cy` and, for a camera with distortion, `k1, k2, k3, p1,
    /// p2`.
    Lens,
    /// The laser plane in the camera frame.
    LaserPlane,
    /// The robot, as the pose of its flange.
    Flange,
    /// The robot, as the angles (rad) of so many joints, from the base up.
    Joints(usize),
}

impl Observer {
    /// Label prefix of the observer's camera.
    #[must_use]
    pub(crate) const fn camera_label(self) -> &'static str {
        match self {
            Self::WristCamera | Self::WristLaser => CAMERAS[0],
            Self::ExternalCamera => CAMERAS[1],
            Self::WristStereoLeft => CAMERAS[2],
            Self::WristStereoRight => CAMERAS[3],
        }
    }

    /// The robot carries the sensor, so its error is in the measurement.
    const fn is_on_robot(self) -> bool {
        !matches!(self, Self::ExternalCamera)
    }
}

/// Names of the lens parameters of a camera model, in the column order of [`Source::Lens`].
///
/// # Errors
/// A model whose parameters have no labels.
pub(crate) fn lens_parameters(params: &CameraParams) -> Result<&'static [&'static str]> {
    let unsupported = |what: &str| {
        Err(CoreError::Calibration(format!(
            "no uncertainty labels for {what}"
        )))
    };
    if !matches!(params.sensor, SensorParams::Identity) {
        return unsupported("a tilted sensor");
    }
    match params.distortion {
        DistortionParams::None => Ok(&LENS[..4]),
        DistortionParams::BrownConrady5 { .. } => Ok(&LENS),
        _ => unsupported("this distortion model"),
    }
}

/// Labels of all parameters of the observer's camera: its pose `rx, ry, rz, tx, ty, tz`, then its
/// lens in the order of [`Source::Lens`].
///
/// # Errors
/// A camera model whose parameters have no labels.
pub fn camera_parameters(observer: Observer, params: &CameraParams) -> Result<Vec<String>> {
    let camera = observer.camera_label();
    let pose = POSE_AXES.map(|a| format!("{camera}.pose.{a}"));
    let lens = lens_parameters(params)?.iter();
    Ok(pose
        .into_iter()
        .chain(lens.map(|p| format!("{camera}.{p}")))
        .collect())
}

/// Value of a lens parameter of [`lens_parameters`].
fn lens_value(params: &CameraParams, name: &str) -> Option<f64> {
    let i = &params.intrinsics;
    let DistortionParams::BrownConrady5 { params: d } = &params.distortion else {
        let k = LENS[..4].iter().position(|l| *l == name)?;
        return Some([i.fx, i.fy, i.cx, i.cy][k]);
    };
    let k = LENS.iter().position(|l| *l == name)?;
    Some([i.fx, i.fy, i.cx, i.cy, d.k1, d.k2, d.k3, d.p1, d.p2][k])
}

/// Covariance of the constant calibration errors of a cell.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "Fields", into = "Fields")]
pub struct CalibrationCovariance(Fields);

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Fields {
    labels: Vec<String>,
    /// One row per label.
    matrix: Vec<Vec<f64>>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    held_fixed: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    assumed_exact: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    view_scatter: Option<f64>,
}

impl From<CalibrationCovariance> for Fields {
    fn from(c: CalibrationCovariance) -> Self {
        c.0
    }
}

impl TryFrom<Fields> for CalibrationCovariance {
    type Error = CoreError;

    fn try_from(f: Fields) -> Result<Self> {
        if f.matrix.len() != f.labels.len() {
            return Err(bad("the matrix does not match its labels"));
        }
        covariance_matrix(&f.matrix, |i| f.labels[i].clone())?;
        if f.view_scatter.is_some_and(|k| !(k.is_finite() && k > 0.0)) {
            return Err(bad("the view scatter is not a positive number"));
        }
        Self::with_checked_names(f)
    }
}

impl CalibrationCovariance {
    /// `f`, whose matrix is a covariance, if its names are valid.
    fn with_checked_names(f: Fields) -> Result<Self> {
        let named = [&f.labels, &f.held_fixed, &f.assumed_exact];
        for label in named.into_iter().flatten() {
            if !is_label(label) {
                return Err(bad(format!("unknown parameter `{label}`")));
            }
        }
        for list in named {
            if let Some(l) = first_duplicate(list) {
                return Err(bad(format!("`{l}` is listed twice")));
            }
        }
        for held in f.held_fixed.iter().chain(&f.assumed_exact) {
            if f.labels.contains(held) {
                return Err(bad(format!(
                    "`{held}` has an uncertainty and is also named as fixed or exact"
                )));
            }
        }
        Ok(Self(f))
    }
}

fn bad(why: impl Into<String>) -> CoreError {
    CoreError::Calibration(why.into())
}

fn is_label(label: &str) -> bool {
    if let Some(axis) = label.strip_prefix("board.pose.") {
        return POSE_AXES.contains(&axis);
    }
    CAMERAS
        .iter()
        .filter_map(|c| label.strip_prefix(c)?.strip_prefix('.'))
        .any(|name| match name.strip_prefix("pose.") {
            Some(axis) => POSE_AXES.contains(&axis),
            None => LENS.contains(&name),
        })
}

fn first_duplicate(list: &[String]) -> Option<&String> {
    let repeated = |(i, l): (usize, &String)| list[..i].contains(l);
    list.iter().enumerate().find(|&e| repeated(e)).map(|e| e.1)
}

/// Whether `sigma` is a sigma whose square is a number. A diagonal matrix of such squares is a
/// covariance, so whoever builds one from checked sigmas need not test its eigenvalues.
fn has_variance(sigma: f64) -> bool {
    sigma >= 0.0 && sigma.powi(2).is_finite()
}

/// `rows` as a matrix, if it can be a covariance: square, finite, symmetric and without a
/// negative eigenvalue.
fn covariance_matrix(rows: &[Vec<f64>], name: impl Fn(usize) -> String) -> Result<DMatrix<f64>> {
    let n = rows.len();
    if rows.iter().any(|r| r.len() != n) {
        return Err(bad("the covariance is not square"));
    }
    let m = DMatrix::from_fn(n, n, |i, j| rows[i][j]);
    if n == 0 {
        return Ok(m);
    }
    if m.iter().any(|v| !v.is_finite()) {
        return Err(bad("the covariance holds a value that is not a number"));
    }
    if let Some(i) = (0..n).find(|&i| m[(i, i)] < 0.0) {
        return Err(bad(format!("`{}` has a negative variance", name(i))));
    }
    let scale = |i: usize, j: usize| (m[(i, i)] * m[(j, j)]).sqrt();
    for i in 0..n {
        for j in 0..i {
            let (a, b) = (m[(i, j)], m[(j, i)]);
            if (a - b).abs() > ROUNDING * scale(i, j) {
                return Err(bad(format!(
                    "the covariance is not symmetric at `{}`, `{}`",
                    name(i),
                    name(j)
                )));
            }
        }
    }
    // A zero variance has only zero covariances here: the symmetric part below would not
    // notice one.
    let correlation = DMatrix::from_fn(n, n, |i, j| {
        let s = scale(i, j);
        if s > 0.0 {
            0.5 * (m[(i, j)] + m[(j, i)]) / s
        } else {
            m[(i, j)]
        }
    });
    if (0..n).any(|i| (0..n).any(|j| scale(i, j) == 0.0 && m[(i, j)] != 0.0))
        || correlation
            .symmetric_eigenvalues()
            .iter()
            .any(|&e| e < -ROUNDING * n as f64)
    {
        return Err(bad("the covariance has a negative eigenvalue"));
    }
    Ok(m)
}

impl CalibrationCovariance {
    /// A covariance over `labels`, one row per label.
    ///
    /// `held_fixed` names the parameters the calibration held fixed: their uncertainty is
    /// **not known**. `view_scatter` is the factor the calibration already multiplied the
    /// matrix with because its views disagreed; it is recorded, not undone.
    ///
    /// # Errors
    /// An unknown or repeated label, or a matrix that is not a covariance.
    pub fn new(
        labels: Vec<String>,
        matrix: Vec<Vec<f64>>,
        held_fixed: Vec<String>,
        view_scatter: Option<f64>,
    ) -> Result<Self> {
        Fields {
            labels,
            matrix,
            held_fixed,
            view_scatter,
            ..Fields::default()
        }
        .try_into()
    }

    /// A covariance from stated sigmas of parameters that are independent of each other.
    ///
    /// # Errors
    /// An unknown or repeated label, or a negative sigma.
    pub fn independent(sigmas: impl IntoIterator<Item = (String, f64)>) -> Result<Self> {
        let (labels, sigmas): (Vec<String>, Vec<f64>) = sigmas.into_iter().unzip();
        if let Some(i) = sigmas.iter().position(|s| !has_variance(*s)) {
            return Err(bad(format!("the sigma of `{}` is invalid", labels[i])));
        }
        let n = sigmas.len();
        let mut matrix = vec![vec![0.0; n]; n];
        for (i, sigma) in sigmas.iter().enumerate() {
            matrix[i][i] = sigma.powi(2);
        }
        debug_assert!(covariance_matrix(&matrix, |i| labels[i].clone()).is_ok());
        Self::with_checked_names(Fields {
            labels,
            matrix,
            ..Fields::default()
        })
    }

    /// Labels of the parameters with an uncertainty, in the order of [`Self::matrix`].
    #[must_use]
    pub fn labels(&self) -> &[String] {
        &self.0.labels
    }

    /// The covariance, one row per label.
    #[must_use]
    pub fn matrix(&self) -> &[Vec<f64>] {
        &self.0.matrix
    }

    /// Parameters the calibration held fixed. Their uncertainty is not known.
    #[must_use]
    pub fn held_fixed(&self) -> &[String] {
        &self.0.held_fixed
    }

    /// Parameters taken as exact by [`CalibrationSet::assume_exact`].
    #[must_use]
    pub fn assumed_exact(&self) -> &[String] {
        &self.0.assumed_exact
    }

    /// Factor by which the calibration enlarged the matrix because its views disagreed.
    #[must_use]
    pub const fn view_scatter(&self) -> Option<f64> {
        self.0.view_scatter
    }

    /// Restate the covariance for images of `camera` that are `factor` times as large. Its focal
    /// lengths and principal point are in pixels, and so are their errors.
    pub fn scale_image(&mut self, camera: Observer, factor: f64) {
        let camera = camera.camera_label();
        let in_pixels = LENS[..4].iter().map(|p| format!("{camera}.{p}"));
        for i in in_pixels.filter_map(|l| self.row(&l)).collect::<Vec<_>>() {
            for v in &mut self.0.matrix[i] {
                *v *= factor;
            }
            for row in &mut self.0.matrix {
                row[i] *= factor;
            }
        }
    }

    /// Parameters that count as exact: accepted as such, or stated with a sigma of zero.
    fn exact(&self) -> impl Iterator<Item = &String> {
        let zero = |(i, label): (usize, _)| (self.0.matrix[i][i] == 0.0).then_some(label);
        let stated = self.0.labels.iter().enumerate().filter_map(zero);
        self.0.assumed_exact.iter().chain(stated)
    }

    /// Row of a stated parameter.
    fn row(&self, label: &str) -> Option<usize> {
        self.0.labels.iter().position(|l| l == label)
    }
}

/// Error of the robot that stays while the robot stays near one pose.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "form", rename_all = "snake_case")]
pub enum RobotError {
    /// Error of the reported flange pose, acting on its right, axes as [`Source::Flange`].
    Flange {
        /// Covariance, one row per axis.
        matrix: Vec<Vec<f64>>,
        /// Where the matrix comes from.
        basis: FlangeBasis,
    },
    /// Independent zero errors of the joints (rad), from the base up. The Jacobian maps joint
    /// angles.
    Joints {
        /// One sigma per joint.
        sigma_rad: Vec<f64>,
    },
}

/// Origin of a flange covariance.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FlangeBasis {
    /// One stated sigma for the position and one for the rotation; no correlation.
    StatedSigmas,
    /// Second moment about zero of the corrections a calibration made to the reported poses.
    Corrections {
        /// Number of corrected views.
        views: usize,
    },
}

/// What is known about the robot's own errors.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RobotFields", into = "RobotFields")]
pub struct RobotUncertainty(RobotFields);

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct RobotFields {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    systematic: Option<RobotError>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    joint_noise_sigma_rad: Option<f64>,
}

impl From<RobotUncertainty> for RobotFields {
    fn from(r: RobotUncertainty) -> Self {
        r.0
    }
}

impl TryFrom<RobotFields> for RobotUncertainty {
    type Error = CoreError;

    fn try_from(f: RobotFields) -> Result<Self> {
        let valid = |s: f64| s.is_finite() && s >= 0.0;
        match &f.systematic {
            Some(RobotError::Flange { matrix, .. }) => {
                if matrix.len() != 6 {
                    return Err(bad("the flange covariance is not 6 × 6"));
                }
                covariance_matrix(matrix, |i| format!("robot.flange.{}", POSE_AXES[i]))?;
            }
            Some(RobotError::Joints { sigma_rad }) if sigma_rad.is_empty() => {
                return Err(bad("the robot error names no joint"));
            }
            Some(RobotError::Joints { sigma_rad }) if !sigma_rad.iter().all(|s| valid(*s)) => {
                return Err(bad("a joint sigma is invalid"));
            }
            _ => {}
        }
        if f.joint_noise_sigma_rad.is_some_and(|s| !valid(s)) {
            return Err(bad("the joint noise is invalid"));
        }
        Ok(Self(f))
    }
}

impl RobotUncertainty {
    /// A systematic error and the sigma of the joint noise (rad), as far as they are known.
    ///
    /// # Errors
    /// A matrix that is not a covariance, or a negative sigma.
    pub fn new(systematic: Option<RobotError>, joint_noise_sigma_rad: Option<f64>) -> Result<Self> {
        RobotFields {
            systematic,
            joint_noise_sigma_rad,
        }
        .try_into()
    }

    /// From one sigma per axis of the flange position and rotation and of the joint
    /// noise, in the units a cell file states them in.
    ///
    /// # Errors
    /// A negative sigma.
    pub fn from_sigmas(
        position_sigma_mm: f64,
        rotation_sigma_deg: f64,
        joint_noise_sigma_deg: f64,
    ) -> Result<Self> {
        let flange =
            flange_from_sigmas(rotation_sigma_deg.to_radians(), mm_to_m(position_sigma_mm))?;
        let noise = joint_noise_sigma_deg.to_radians();
        if !(noise.is_finite() && noise >= 0.0) {
            return Err(bad("the joint noise is invalid"));
        }
        Ok(Self(RobotFields {
            systematic: Some(flange),
            joint_noise_sigma_rad: Some(noise),
        }))
    }

    /// Check in a simulation that a robot stated without error has none. `joint_error_rad`
    /// holds one simulated constant error per joint of the robot, `joint_noise_rad` the sigma of
    /// the simulated joint noise.
    ///
    /// # Errors
    /// A joint noise of zero and a simulated one.
    /// A joint with a sigma of zero and a simulated error, a flange with a sigma of zero on any
    /// axis and any simulated error, or sigmas for another number of joints.
    pub fn check_exact_against(&self, joint_error_rad: &[f64], joint_noise_rad: f64) -> Result<()> {
        let wrong = |what: String| {
            Err(bad(format!(
                "{what} counts as exact but the simulated robot has an error"
            )))
        };
        if self.joint_noise_sigma_rad() == Some(0.0) && joint_noise_rad != 0.0 {
            return wrong("the joint noise".to_owned());
        }
        match self.systematic() {
            Some(RobotError::Joints { sigma_rad }) => {
                if sigma_rad.len() != joint_error_rad.len() {
                    return Err(bad(format!(
                        "{} joint sigmas for a robot with {} joints",
                        sigma_rad.len(),
                        joint_error_rad.len()
                    )));
                }
                let pairs = sigma_rad.iter().zip(joint_error_rad);
                match pairs.into_iter().position(|(s, e)| *s == 0.0 && *e != 0.0) {
                    Some(i) => wrong(format!("robot joint {}", i + 1)),
                    None => Ok(()),
                }
            }
            Some(RobotError::Flange { matrix, .. })
                if (0..6).any(|i| matrix[i][i] == 0.0)
                    && joint_error_rad.iter().any(|e| *e != 0.0) =>
            {
                wrong("an axis of the flange".to_owned())
            }
            _ => Ok(()),
        }
    }

    /// The error that stays while the robot stays near one pose; `None` when not known.
    #[must_use]
    pub const fn systematic(&self) -> Option<&RobotError> {
        self.0.systematic.as_ref()
    }

    /// Joint noise: one standard deviation (rad), new in every image; `None` when not known.
    #[must_use]
    pub const fn joint_noise_sigma_rad(&self) -> Option<f64> {
        self.0.joint_noise_sigma_rad
    }
}

/// Independent flange errors with one sigma for the rotation (rad) and one for the position (m).
pub(crate) fn flange_from_sigmas(rotation_rad: f64, position_m: f64) -> Result<RobotError> {
    if ![rotation_rad, position_m].into_iter().all(has_variance) {
        return Err(bad("a robot sigma is invalid"));
    }
    let sigma = |i: usize| if i < 3 { rotation_rad } else { position_m };
    let matrix = rows(&Matrix6::from_fn(|i, j| {
        if i == j { sigma(i).powi(2) } else { 0.0 }
    }));
    debug_assert!(covariance_matrix(&matrix, |i| POSE_AXES[i].to_owned()).is_ok());
    Ok(RobotError::Flange {
        matrix,
        basis: FlangeBasis::StatedSigmas,
    })
}

/// Flange error from the corrections a calibration made to the reported poses. The mean is not
/// subtracted: an error common to all views is an error.
pub(crate) fn flange_from_corrections(deltas: &[Vector6<f64>]) -> RobotError {
    let sum: Matrix6<f64> = deltas.iter().map(|d| d * d.transpose()).sum();
    RobotError::Flange {
        matrix: rows(&(sum / deltas.len() as f64)),
        basis: FlangeBasis::Corrections {
            views: deltas.len(),
        },
    }
}

fn rows(m: &Matrix6<f64>) -> Vec<Vec<f64>> {
    m.row_iter().map(|r| r.iter().copied().collect()).collect()
}

impl RobotError {
    /// The source whose columns the covariance is over.
    const fn source(&self) -> Source {
        match self {
            Self::Flange { .. } => Source::Flange,
            Self::Joints { sigma_rad } => Source::Joints(sigma_rad.len()),
        }
    }

    /// The covariance and the names of its axes.
    fn covariance(&self) -> (DMatrix<f64>, Vec<String>) {
        match self {
            Self::Flange { matrix, .. } => (
                DMatrix::from_fn(6, 6, |i, j| matrix[i][j]),
                POSE_AXES.map(|a| format!("robot.flange.{a}")).to_vec(),
            ),
            Self::Joints { sigma_rad } => {
                let n = sigma_rad.len();
                let variance = nalgebra::DVector::from_fn(n, |i, _| sigma_rad[i].powi(2));
                (
                    DMatrix::from_diagonal(&variance),
                    (1..=n).map(|k| format!("robot.joint{k}")).collect(),
                )
            }
        }
    }
}

/// Covariance of a measured quantity due to the constant errors.
#[derive(Clone, Debug, PartialEq)]
pub struct ConstantError<const N: usize> {
    /// The covariance.
    pub covariance: SMatrix<f64, N, N>,
    /// Parameters the covariance takes as exact, sorted: those of
    /// [`CalibrationSet::assume_exact`] and those with a stated sigma of zero. Everything
    /// reported from the covariance has to repeat them.
    pub taken_as_exact: Vec<String>,
}

/// An observer and the effect of each of its error sources on the measured quantity.
type Part<'a, const N: usize> = (f64, Observer, &'a dyn Fn(Source) -> Jacobian<N>);

/// Effect on a point of an error of the frame it is measured in, `true = base_se3_frame ·
/// Exp(r, t)`: columns `rx, ry, rz, tx, ty, tz`, rows the point's `x, y, z` in the base (m).
///
/// The frame is the camera for [`Source::CameraPose`] and the flange for [`Source::Flange`].
#[must_use]
pub fn point_effect(base_se3_frame: &Isometry3<f64>, base_p_point: &Point3<f64>) -> Jacobian<3> {
    let all = pose_effect(base_se3_frame, base_p_point);
    Jacobian::from_fn_generic(Const, Dyn(6), |i, k| all[(i, k)])
}

/// [`point_effect`] on an object's pose, `[δp; δθ]` in the base: `δp` of its origin at
/// `base_p_origin`, then its rotation (rad) about the axes of the base.
#[must_use]
pub fn pose_effect(base_se3_frame: &Isometry3<f64>, base_p_origin: &Point3<f64>) -> Jacobian<6> {
    let r = base_se3_frame.rotation.to_rotation_matrix().into_inner();
    let lever = (base_se3_frame.inverse() * base_p_origin).coords;
    let mut j = Jacobian::zeros_generic(Const, Dyn(6));
    j.fixed_view_mut::<3, 3>(0, 0)
        .copy_from(&(-r * lever.cross_matrix()));
    j.fixed_view_mut::<3, 3>(0, 3).copy_from(&r);
    j.fixed_view_mut::<3, 3>(3, 0).copy_from(&r);
    j
}

impl CalibrationSet {
    fn camera_of(&self, observer: Observer) -> Result<&CameraCalibration> {
        Ok(match observer {
            Observer::WristCamera | Observer::WristLaser => self.wrist_camera()?,
            Observer::ExternalCamera => self.external_camera()?,
            Observer::WristStereoLeft => &self.wrist_stereo()?.left,
            Observer::WristStereoRight => &self.wrist_stereo()?.right,
        })
    }

    /// The calibration covariance, if every parameter it names is one of a camera of this cell
    /// or of the calibration board.
    fn stated_covariance(&self) -> Result<Option<&CalibrationCovariance>> {
        let Some(c) = &self.calibration_covariance else {
            return Ok(None);
        };
        for name in [c.labels(), c.held_fixed(), c.assumed_exact()].concat() {
            if !name.starts_with("board.") && !self.has_parameter(&name)? {
                return Err(bad(format!("`{name}` is not a parameter of this cell")));
            }
        }
        Ok(Some(c))
    }

    /// Whether `label` is a parameter of its camera.
    ///
    /// # Errors
    /// [`CoreError::MissingRole`] if this calibration does not have the camera.
    fn has_parameter(&self, label: &str) -> Result<bool> {
        let is_of = |observer: &Observer| {
            let parameter = label.strip_prefix(observer.camera_label());
            parameter.is_some_and(|p| p.starts_with('.'))
        };
        let Some(observer) = CAMERA_OBSERVERS.into_iter().find(is_of) else {
            return Ok(false);
        };
        let camera = self.camera_of(observer)?;
        Ok(camera_parameters(observer, &camera.params)?.contains(&label.to_owned()))
    }

    /// Take single parameters as exact although their uncertainty is not known, for example
    /// `wrist_camera.k3`. Every [`ConstantError`] that rests on one names it.
    ///
    /// # Errors
    /// No calibration covariance, a name that is not a parameter of a camera of this cell, one
    /// that has a stated uncertainty, or one named twice.
    pub fn assume_exact(&mut self, names: &[&str]) -> Result<()> {
        for name in names {
            if !self.has_parameter(name)? {
                return Err(bad(format!("`{name}` is not a parameter of this cell")));
            }
        }
        let mut fields = self
            .calibration_covariance
            .clone()
            .ok_or_else(|| bad("no calibration covariance"))?
            .0;
        fields
            .assumed_exact
            .extend(names.iter().map(|n| (*n).to_owned()));
        self.calibration_covariance = Some(CalibrationCovariance::with_checked_names(fields)?);
        Ok(())
    }

    /// Check in a simulation that every camera parameter that counts as exact in this assumed
    /// calibration, by [`Self::assume_exact`] or by a stated sigma of zero, has the same value
    /// in `truth`. [`RobotUncertainty::check_exact_against`] does the same for the robot.
    ///
    /// # Errors
    /// Names a parameter with a simulated error, or one that the cell does not have.
    pub fn check_exact_against(&self, truth: &Self) -> Result<()> {
        match self.exact_with_error(truth)?[..] {
            [] => Ok(()),
            [name, ..] => Err(bad(format!(
                "`{name}` counts as exact but the simulated truth differs"
            ))),
        }
    }

    /// The names of all parameters that [`Self::check_exact_against`] refuses.
    ///
    /// # Errors
    /// Names a parameter that the cell does not have.
    pub fn exact_with_error(&self, truth: &Self) -> Result<Vec<&str>> {
        let stated = self.stated_covariance()?;
        let exact = stated.into_iter().flat_map(CalibrationCovariance::exact);
        let mut found = Vec::new();
        for name in exact.filter(|n| !n.starts_with("board.")) {
            let same = CAMERA_OBSERVERS.into_iter().any(|o| {
                let parameter = name
                    .strip_prefix(o.camera_label())
                    .and_then(|l| l.strip_prefix('.'));
                let (Some(parameter), Ok(a), Ok(t)) =
                    (parameter, self.camera_of(o), truth.camera_of(o))
                else {
                    return false;
                };
                match parameter.strip_prefix("pose.") {
                    Some(axis) => {
                        let error = a.parent_se3_camera.inverse() * t.parent_se3_camera;
                        let (r, p) = (error.rotation.scaled_axis(), error.translation.vector);
                        let k = POSE_AXES.iter().position(|x| *x == axis);
                        k.is_some_and(|k| if k < 3 { r[k] } else { p[k - 3] }.abs() < 1e-12)
                    }
                    None => {
                        let value = lens_value(&a.params, parameter);
                        value.is_some() && value == lens_value(&t.params, parameter)
                    }
                }
            });
            if !same {
                found.push(name.as_str());
            }
        }
        Ok(found)
    }

    /// Covariance the constant errors give a quantity measured by `observer`. `effect` is the
    /// Jacobian of that quantity for a source. It is asked for every source the observer depends
    /// on, and for the robot in the form in which its error is stated.
    ///
    /// A Jacobian of zeros says that the source does not matter, and is not an error, even for
    /// a source with a large sigma.
    ///
    /// # Errors
    /// [`CoreError::MissingUncertainty`] names the parameters without an uncertainty. Another
    /// error: the cell has no such camera, or a Jacobian has the wrong number of columns or a
    /// value that is not a number.
    pub fn covariance_seen_by<const N: usize>(
        &self,
        observer: Observer,
        effect: impl Fn(Source) -> Jacobian<N>,
    ) -> Result<ConstantError<N>> {
        self.constant_error(&[(1.0, observer, &effect)])
    }

    /// The same for the difference `a − b` of what two observers measure. An error both share,
    /// such as the robot's, cancels as far as the two effects agree.
    ///
    /// # Errors
    /// As [`Self::covariance_seen_by`].
    pub fn covariance_of_difference<const N: usize>(
        &self,
        a: (Observer, impl Fn(Source) -> Jacobian<N>),
        b: (Observer, impl Fn(Source) -> Jacobian<N>),
    ) -> Result<ConstantError<N>> {
        self.constant_error(&[(1.0, a.0, &a.1), (-1.0, b.0, &b.1)])
    }

    fn constant_error<const N: usize>(&self, parts: &[Part<N>]) -> Result<ConstantError<N>> {
        let mut missing = Vec::new();
        let mut exact = Vec::new();
        let mut columns: Vec<(usize, SVector<f64, N>)> = Vec::new();
        let mut robot: Option<Jacobian<N>> = None;
        let robot_error = self
            .robot_uncertainty
            .as_ref()
            .and_then(RobotUncertainty::systematic);
        let calibration = self.stated_covariance()?;
        for &(sign, observer, effect) in parts {
            let params = &self.camera_of(observer)?.params;
            if observer == Observer::WristLaser {
                missing.push("laser_plane".to_owned());
            }
            if observer.is_on_robot() {
                if let Some(r) = robot_error {
                    let n = r.covariance().1.len();
                    let g = checked_effect(effect, r.source(), n)? * sign;
                    robot = Some(robot.map_or(g.clone(), |sum| sum + g));
                } else {
                    missing.push("robot".to_owned());
                }
            }
            let mut pose = camera_parameters(observer, params)?;
            let lens = pose.split_off(POSE_AXES.len());
            let Some(calibration) = calibration else {
                missing.extend(pose.into_iter().chain(lens));
                continue;
            };
            for (source, labels) in [(Source::CameraPose, pose), (Source::Lens, lens)] {
                let j = checked_effect(effect, source, labels.len())?;
                for (label, column) in labels.into_iter().zip(j.column_iter()) {
                    if calibration.exact().any(|l| *l == label) {
                        exact.push(label);
                    } else if let Some(row) = calibration.row(&label) {
                        columns.push((row, column * sign));
                    } else {
                        missing.push(label);
                    }
                }
            }
        }

        let mut covariance = SMatrix::zeros();
        if let Some(c) = calibration {
            for (i, a) in &columns {
                for (j, b) in &columns {
                    covariance += a * b.transpose() * c.matrix()[*i][*j];
                }
            }
        }
        if let Some((g, r)) = robot.zip(robot_error) {
            let (m, names) = r.covariance();
            covariance += &g * &m * g.transpose();
            let zero = names.into_iter().enumerate();
            exact.extend(zero.filter(|(i, _)| m[(*i, *i)] == 0.0).map(|(_, n)| n));
        }
        if !missing.is_empty() {
            missing.sort_unstable();
            missing.dedup();
            return Err(CoreError::MissingUncertainty(missing));
        }
        if covariance.iter().any(|v: &f64| !v.is_finite()) {
            return Err(bad("the covariance is not finite"));
        }
        exact.sort_unstable();
        exact.dedup();
        Ok(ConstantError {
            covariance,
            taken_as_exact: exact,
        })
    }
}

/// `effect(source)`, if it has `columns` columns of finite numbers.
fn checked_effect<const N: usize>(
    effect: &dyn Fn(Source) -> Jacobian<N>,
    source: Source,
    columns: usize,
) -> Result<Jacobian<N>> {
    let j = effect(source);
    if j.ncols() != columns {
        return Err(bad(format!(
            "{source:?}: the Jacobian has {} columns instead of {columns}",
            j.ncols()
        )));
    }
    if j.iter().any(|v| !v.is_finite()) {
        return Err(bad(format!(
            "{source:?}: the Jacobian holds a value that is not a number"
        )));
    }
    Ok(j)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{CalibrationUncertainty, StereoRigCalibration};
    use nalgebra::Vector3;

    fn camera(distortion: &str) -> CameraCalibration {
        let params = format!(
            r#"{{"projection":{{"type":"pinhole"}},"distortion":{distortion},
                "sensor":{{"type":"identity"}},
                "intrinsics":{{"fx":1000.0,"fy":1000.0,"cx":500.0,"cy":400.0}}}}"#
        );
        CameraCalibration {
            params: serde_json::from_str(&params).unwrap(),
            resolution: [1000, 800],
            parent_se3_camera: Isometry3::new(
                Vector3::new(0.05, -0.02, 0.08),
                Vector3::new(0.3, -0.5, 1.1),
            ),
        }
    }

    /// A cell whose cameras have only the four pinhole parameters.
    fn cell(covariance: Option<CalibrationCovariance>) -> CalibrationSet {
        let pinhole = camera(r#"{"type":"none"}"#);
        let mut set = CalibrationSet::new("test", CalibrationUncertainty::default())
            .with_wrist_camera(pinhole.clone())
            .with_external_camera(pinhole.clone())
            .with_wrist_stereo(StereoRigCalibration {
                left: pinhole.clone(),
                right: pinhole,
                left_se3_right: Isometry3::translation(0.1, 0.0, 0.0),
                baseline_sigma_mm: 0.05,
                vergence_sigma_deg: 0.02,
            })
            .with_table(Isometry3::identity());
        set.calibration_covariance = covariance;
        set
    }

    fn parameters(camera: &str, lens: &[&str]) -> Vec<String> {
        let pose = POSE_AXES.iter().map(|a| format!("{camera}.pose.{a}"));
        pose.chain(lens.iter().map(|p| format!("{camera}.{p}")))
            .collect()
    }

    /// Unequal sigmas for the pose and the pinhole parameters of `camera`.
    fn sigmas(camera: &str) -> Vec<(String, f64)> {
        let s = [1e-3, 2e-3, 3e-3, 4e-4, 5e-4, 6e-4, 0.7, 0.8, 0.9, 1.0];
        parameters(camera, &LENS[..4]).into_iter().zip(s).collect()
    }

    /// Position of a point at `p` in the camera, as a function of the camera's parameters.
    fn position_effect(
        world_se3_cam: Isometry3<f64>,
        p: Point3<f64>,
    ) -> impl Fn(Source) -> Jacobian<3> {
        move |source| match source {
            Source::CameraPose => point_effect(&world_se3_cam, &(world_se3_cam * p)),
            // Any effect of the right shape.
            Source::Lens => {
                Jacobian::from_fn_generic(Const, Dyn(4), |i, k| 1e-4 * (1 + i + 2 * k) as f64)
            }
            Source::Flange => {
                Jacobian::from_fn_generic(Const, Dyn(6), |i, k| f64::from(u8::from(i + 3 == k)))
            }
            Source::Joints(_) | Source::LaserPlane => panic!("not stated in these tests"),
        }
    }

    fn error<T: std::fmt::Debug>(r: Result<T>) -> String {
        r.unwrap_err().to_string()
    }

    /// Against finite differences of the moved frame, for a turned frame and an object that is
    /// off its axis.
    #[test]
    fn the_effect_of_a_frame_error_matches_finite_differences() {
        let frame = Isometry3::new(Vector3::new(0.4, -0.2, 0.9), Vector3::new(0.7, -1.9, 0.4));
        let frame_se3_object = Isometry3::new(
            Vector3::new(0.03, -0.08, 0.45),
            Vector3::new(2.0, 0.3, -0.5),
        );
        let object = frame * frame_se3_object;
        let origin = Point3::from(object.translation.vector);
        let (pose, point) = (pose_effect(&frame, &origin), point_effect(&frame, &origin));
        for k in 0..6 {
            let mut d = Vector6::zeros();
            d[k] = 1e-6;
            let at = |d| crate::perturb_right(&frame, &d) * frame_se3_object;
            let (hi, lo) = (at(d), at(-d));
            let dp = (hi.translation.vector - lo.translation.vector) / 2e-6;
            let dr = (hi.rotation * lo.rotation.inverse()).scaled_axis() / 2e-6;
            for i in 0..3 {
                assert!((pose[(i, k)] - dp[i]).abs() < 1e-8, "{pose}");
                assert!((pose[(i + 3, k)] - dr[i]).abs() < 1e-8, "{pose}");
                assert_eq!(point[(i, k)], pose[(i, k)]);
            }
        }
    }

    #[test]
    fn order_and_units_follow_the_labels() {
        // Rotation about the camera's y and shift along its x, correlated by -0.5.
        let build = |order: &[usize]| {
            let all = sigmas("external_camera");
            let labels: Vec<String> = order.iter().map(|&i| all[i].0.clone()).collect();
            let cov = |i: usize, j: usize| match (i, j) {
                _ if i == j => all[i].1 * all[i].1,
                (1, 3) | (3, 1) => -0.5 * all[1].1 * all[3].1,
                _ => 0.0,
            };
            let matrix = order
                .iter()
                .map(|&i| order.iter().map(|&j| cov(i, j)).collect())
                .collect();
            cell(Some(
                CalibrationCovariance::new(labels, matrix, Vec::new(), None).unwrap(),
            ))
        };
        // Only the pose counts; the part lies on the optical axis, 0.5 m away.
        let effect = |s: Source| {
            let mut j = position_effect(Isometry3::identity(), Point3::new(0.0, 0.0, 0.5))(s);
            if s == Source::Lens {
                j.fill(0.0);
            }
            j
        };
        let want_xx = 4e-4_f64.powi(2) + (0.5 * 2e-3_f64).powi(2) - 0.5 * 2e-3 * 4e-4;
        let want_yy = 5e-4_f64.powi(2) + (0.5 * 1e-3_f64).powi(2);
        for order in [
            [0, 1, 2, 3, 4, 5, 6, 7, 8, 9],
            [9, 3, 1, 0, 7, 5, 4, 8, 2, 6],
        ] {
            let seen = build(&order)
                .covariance_seen_by(Observer::ExternalCamera, effect)
                .unwrap();
            let c = seen.covariance;
            assert!((c[(0, 0)] - want_xx).abs() < 1e-6 * want_xx, "{c}");
            assert!((c[(1, 1)] - want_yy).abs() < 1e-6 * want_yy, "{c}");
            assert!((c[(2, 2)] - 6e-4_f64.powi(2)).abs() < 1e-12, "{c}");
            assert!(seen.taken_as_exact.is_empty());
        }
    }

    #[test]
    fn a_matrix_that_is_no_covariance_is_refused() {
        let two = || vec!["board.pose.tx".to_owned(), "board.pose.ty".to_owned()];
        let new = |l: Vec<String>, m: &[[f64; 2]]| {
            let m = m.iter().map(|r| r.to_vec()).collect();
            CalibrationCovariance::new(l, m, Vec::new(), None)
        };
        assert!(new(two(), &[[1.0, 0.5], [0.5, 1.0]]).is_ok());
        for (matrix, why) in [
            ([[1.0, 0.5], [0.4, 1.0]], "not symmetric"),
            ([[1.0, 1.1], [1.1, 1.0]], "negative eigenvalue"),
            ([[0.0, 0.1], [0.1, 1.0]], "negative eigenvalue"),
            ([[-1.0, 0.0], [0.0, 1.0]], "negative variance"),
            ([[f64::NAN, 0.0], [0.0, 1.0]], "not a number"),
        ] {
            let e = error(new(two(), &matrix));
            assert!(e.contains(why), "{e} instead of {why}");
        }
        assert!(error(new(two(), &[[1.0, 0.0]])).contains("does not match"));
        let twice = vec!["board.pose.tx".to_owned(); 2];
        assert!(error(new(twice, &[[1.0, 0.0], [0.0, 1.0]])).contains("twice"));
        for name in [
            "board.fx",
            "wrist_camera.pose.x",
            "laser_plane.offset",
            "wrist_camera",
        ] {
            let e = error(CalibrationCovariance::independent([(name.to_owned(), 1.0)]));
            assert!(e.contains("unknown parameter"), "{name}: {e}");
        }
        // Stated and held fixed at once.
        let both =
            CalibrationCovariance::new(two(), vec![vec![1.0, 0.0], vec![0.0, 1.0]], two(), None);
        assert!(error(both).contains("also named"));
        assert!(CalibrationCovariance::independent([("board.pose.tx".to_owned(), -1.0)]).is_err());
    }

    /// The last sigma is a number, its square is not.
    #[test]
    fn a_sigma_that_is_no_sigma_is_refused() {
        let (a, b) = ("board.pose.tx", "board.pose.ty");
        let independent = |names: [&str; 2], sigma| {
            CalibrationCovariance::independent(
                names.map(|n| n.to_owned()).into_iter().zip([1.0, sigma]),
            )
        };
        let robot = RobotUncertainty::from_sigmas;
        for good in [0.0, 0.1] {
            independent([a, b], good).unwrap();
            robot(good, good, good).unwrap();
        }
        for wrong in [-1e-3, f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e200] {
            assert!(independent([a, b], wrong).is_err(), "{wrong}");
            assert!(robot(wrong, 0.1, 0.1).is_err(), "{wrong}");
            assert!(robot(0.1, wrong, 0.1).is_err(), "{wrong}");
        }
        for wrong in [-1e-3, f64::NAN, f64::INFINITY] {
            assert!(robot(0.1, 0.1, wrong).is_err(), "{wrong}");
        }
        assert!(error(independent([a, a], 0.1)).contains("twice"));
    }

    #[test]
    fn what_is_not_known_is_an_error_and_not_zero() {
        let effect = || position_effect(Isometry3::identity(), Point3::new(0.0, 0.0, 0.5));
        let missing = |set: &CalibrationSet, observer| -> Vec<String> {
            match set.covariance_seen_by(observer, effect()).unwrap_err() {
                CoreError::MissingUncertainty(names) => names,
                e => panic!("{e}"),
            }
        };
        let has = |names: &[String], name: &str| names.iter().any(|n| n == name);
        // The default single sigmas are not read.
        let none = cell(None);
        let mut all = parameters("external_camera", &LENS[..4]);
        all.sort_unstable();
        assert_eq!(missing(&none, Observer::ExternalCamera), all);

        // Held fixed, not mentioned, and a source without a statement.
        let mut stated = sigmas("wrist_camera");
        stated.truncate(8);
        let c = CalibrationCovariance::independent(stated).unwrap();
        let held = vec!["wrist_camera.cx".to_owned()];
        let c = CalibrationCovariance::new(c.labels().to_vec(), c.matrix().to_vec(), held, None);
        let mut set = cell(Some(c.unwrap()));
        assert_eq!(
            missing(&set, Observer::WristCamera),
            ["robot", "wrist_camera.cx", "wrist_camera.cy"]
        );
        assert_eq!(missing(&set, Observer::ExternalCamera), all);
        // Only the noise of the joints is known.
        set.robot_uncertainty = Some(RobotUncertainty::new(None, Some(1e-4)).unwrap());
        assert!(has(&missing(&set, Observer::WristCamera), "robot"));
        assert!(has(&missing(&set, Observer::WristLaser), "laser_plane"));
    }

    #[test]
    fn an_exact_parameter_is_named_by_whoever_accepts_it_and_by_every_result() {
        let mut stated = sigmas("external_camera");
        assert_eq!(stated.pop().unwrap().0, "external_camera.cy");
        stated[8].1 = 0.0;
        let mut set = cell(Some(CalibrationCovariance::independent(stated).unwrap()));
        let seen = |set: &CalibrationSet| {
            set.covariance_seen_by(
                Observer::ExternalCamera,
                position_effect(Isometry3::identity(), Point3::new(0.0, 0.0, 0.5)),
            )
        };
        assert!(seen(&set).is_err());
        for (name, why) in [
            ("external_camera.k3", "not a parameter"),
            ("external_camera", "not a parameter"),
            ("external_camera.*", "not a parameter"),
            ("board.pose.tx", "not a parameter"),
            ("external_camera.fx", "also named"),
            ("external_camera.cx", "also named"),
        ] {
            let e = error(set.assume_exact(&[name]));
            assert!(e.contains(why), "{name}: {e}");
        }
        set.assume_exact(&["external_camera.cy"]).unwrap();
        assert!(error(set.assume_exact(&["external_camera.cy"])).contains("twice"));
        // The stated sigma of zero is repeated as well.
        let names = seen(&set).unwrap().taken_as_exact;
        assert_eq!(names, ["external_camera.cx", "external_camera.cy"]);

        // A list read from a file is checked against the cell.
        let mut json = serde_json::to_value(&set).unwrap();
        json["calibration_covariance"]["assumed_exact"] = serde_json::json!(["external_camera.k1"]);
        let from_file: CalibrationSet = serde_json::from_value(json).unwrap();
        assert!(error(seen(&from_file)).contains("not a parameter"));
        assert!(cell(None).assume_exact(&["external_camera.cy"]).is_err());

        // A camera that the calibration does not have is another mistake than a wrong name.
        for (camera, missing) in [
            ("wrist_camera", "wrist camera"),
            ("external_camera", "external camera"),
            ("wrist_stereo.left", "wrist stereo pair"),
            ("wrist_stereo.right", "wrist stereo pair"),
        ] {
            let mut set = CalibrationSet::new("test", CalibrationUncertainty::default());
            let why = error(set.assume_exact(&[&format!("{camera}.cy")]));
            assert_eq!(why, format!("the calibration has no {missing}"));
            let why = error(set.assume_exact(&[&format!("{camera}2.cy")]));
            assert!(why.contains("not a parameter"), "{why}");
        }
    }

    fn external(set: &mut CalibrationSet) -> &mut CameraCalibration {
        set.external_camera.as_mut().unwrap()
    }

    #[test]
    fn an_exact_parameter_may_not_have_a_simulated_error() {
        // The board is not part of the cell: nothing to compare.
        let zero = [
            "external_camera.pose.rz",
            "external_camera.fy",
            "board.pose.tx",
        ];
        let stated = zero.map(|n| (n.to_owned(), 0.0));
        let mut assumed = cell(Some(CalibrationCovariance::independent(stated).unwrap()));
        assumed.external_camera = Some(camera(
            r#"{"type":"brown_conrady5","k1":-0.2,"k2":0.1,"k3":0.0,"p1":0.0,"p2":0.0,"iters":8}"#,
        ));
        let mut truth = assumed.clone();
        let names = [
            "external_camera.k3",
            "external_camera.pose.ty",
            "wrist_camera.fx",
            "external_camera.pose.rx",
        ];
        assumed.assume_exact(&names).unwrap();
        assumed.check_exact_against(&truth).unwrap();
        // Errors in parameters that are not on the list are what the covariance is for.
        external(&mut truth).parent_se3_camera *= Isometry3::translation(1e-3, 0.0, 0.0);
        let DistortionParams::BrownConrady5 { params } =
            &mut external(&mut truth).params.distortion
        else {
            panic!("distortion model");
        };
        params.k1 = -0.21;
        assumed.check_exact_against(&truth).unwrap();
        type Fault = fn(&mut CalibrationSet);
        fn turn(axis: usize) -> Isometry3<f64> {
            let mut r = Vector3::zeros();
            r[axis] = 1e-4;
            Isometry3::rotation(r)
        }
        // A turn about y is not on the list.
        external(&mut truth).parent_se3_camera *= turn(1);
        assumed.check_exact_against(&truth).unwrap();
        external(&mut truth).parent_se3_camera *= turn(1).inverse();
        let planted: [(&str, Fault); 6] = [
            (names[0], |t| {
                if let DistortionParams::BrownConrady5 { params } =
                    &mut external(t).params.distortion
                {
                    params.k3 = 0.01;
                }
            }),
            (names[1], |t| {
                external(t).parent_se3_camera *= Isometry3::translation(0.0, 1e-4, 0.0);
            }),
            (names[2], |t| {
                t.wrist_camera.as_mut().unwrap().params.intrinsics.fx += 0.5
            }),
            (names[3], |t| external(t).parent_se3_camera *= turn(0)),
            (zero[0], |t| external(t).parent_se3_camera *= turn(2)),
            (zero[1], |t| external(t).params.intrinsics.fy += 20.0),
        ];
        for (name, plant) in planted {
            let mut wrong = truth.clone();
            plant(&mut wrong);
            let e = error(assumed.check_exact_against(&wrong));
            assert!(e.contains(name), "{e}");
            assert_eq!(assumed.exact_with_error(&wrong).unwrap(), [name]);
        }
    }

    #[test]
    fn a_robot_stated_without_error_may_not_have_a_simulated_one() {
        let joints = |sigma: &[f64]| {
            let sigma_rad = sigma.to_vec();
            RobotUncertainty::new(Some(RobotError::Joints { sigma_rad }), None).unwrap()
        };
        let error_rad = [0.0, 1e-3];
        joints(&[0.0, 1e-3])
            .check_exact_against(&error_rad, 0.0)
            .unwrap();
        let e = error(joints(&[1e-3, 0.0]).check_exact_against(&error_rad, 0.0));
        assert!(e.contains("joint 2"), "{e}");
        joints(&[0.0, 0.0])
            .check_exact_against(&[0.0; 2], 0.0)
            .unwrap();
        let e = error(joints(&[1e-3; 6]).check_exact_against(&[0.0; 7], 0.0));
        assert!(e.contains("6 joint sigmas for a robot with 7"), "{e}");

        let flange = |mm, deg| RobotUncertainty::from_sigmas(mm, deg, 0.0).unwrap();
        flange(1.0, 0.1)
            .check_exact_against(&error_rad, 0.0)
            .unwrap();
        assert!(
            flange(1.0, 0.0)
                .check_exact_against(&error_rad, 0.0)
                .is_err()
        );
        flange(0.0, 0.0)
            .check_exact_against(&[0.0; 2], 0.0)
            .unwrap();
        RobotUncertainty::default()
            .check_exact_against(&error_rad, 0.0)
            .unwrap();

        let noise = |sigma: Option<f64>, simulated: f64| {
            let robot = RobotUncertainty::new(None, sigma).unwrap();
            robot.check_exact_against(&[0.0; 2], simulated)
        };
        assert!(error(noise(Some(0.0), 1e-4)).contains("joint noise"));
        noise(Some(0.0), 0.0).unwrap();
        noise(Some(1e-4), 1e-4).unwrap();
        noise(None, 1e-4).unwrap();
    }

    /// The simulation knows whether a zero is right; a user does not. So every result says it.
    #[test]
    fn a_robot_sigma_of_zero_is_named_in_the_result() {
        let named = |error: RobotError| {
            let mut set = cell(Some(
                CalibrationCovariance::independent(sigmas("wrist_camera")).unwrap(),
            ));
            set.robot_uncertainty = Some(RobotUncertainty::new(Some(error), None).unwrap());
            let effect = position_effect(Isometry3::identity(), Point3::new(0.0, 0.0, 0.5));
            let seen = set.covariance_seen_by(Observer::WristCamera, |s| match s {
                Source::Joints(n) => Jacobian::from_element_generic(Const, Dyn(n), 0.5),
                other => effect(other),
            });
            seen.unwrap().taken_as_exact
        };
        let sigma_rad = vec![1e-4, 0.0, 1e-4];
        assert_eq!(named(RobotError::Joints { sigma_rad }), ["robot.joint2"]);
        assert_eq!(
            named(flange_from_sigmas(0.0, 1e-4).unwrap()),
            ["robot.flange.rx", "robot.flange.ry", "robot.flange.rz"]
        );
        assert!(named(flange_from_sigmas(1e-4, 1e-4).unwrap()).is_empty());
    }

    /// A statement about a parameter that no camera of the cell has cannot be used, so it must
    /// not be dropped in silence.
    #[test]
    fn a_stated_parameter_that_the_cell_does_not_have_is_refused() {
        let effect = || position_effect(Isometry3::identity(), Point3::new(0.0, 0.0, 0.5));
        let with = |name: &str| {
            let mut stated = sigmas("external_camera");
            stated.push((name.to_owned(), 0.01));
            cell(Some(CalibrationCovariance::independent(stated).unwrap()))
        };
        let check = |set: &CalibrationSet| {
            let seen = set.covariance_seen_by(Observer::ExternalCamera, effect());
            assert_eq!(seen.is_ok(), set.check_exact_against(set).is_ok());
            seen
        };
        check(&with("board.pose.tx")).unwrap();
        check(&with("wrist_camera.fx")).unwrap();
        for name in ["external_camera.k1", "wrist_camera.p2"] {
            assert!(error(check(&with(name))).contains("not a parameter"));
        }
        let mut no_stereo = with("wrist_stereo.left.fx");
        check(&no_stereo).unwrap();
        no_stereo.wrist_stereo = None;
        let why = error(check(&no_stereo));
        assert_eq!(why, "the calibration has no wrist stereo pair");
    }

    #[test]
    fn a_jacobian_of_the_wrong_size_is_refused() {
        let mut set = cell(Some(
            CalibrationCovariance::independent(sigmas("wrist_camera")).unwrap(),
        ));
        let joints = RobotError::Joints {
            sigma_rad: vec![1e-3; 7],
        };
        set.robot_uncertainty = Some(RobotUncertainty::new(Some(joints), None).unwrap());
        // `robot` is what a caller knows its robot to have; the file says 7.
        let effect = |lens: usize, robot: usize| {
            move |s: Source| {
                let n = match s {
                    Source::Lens => lens,
                    Source::Joints(7) => robot,
                    Source::CameraPose | Source::Flange => 6,
                    Source::Joints(_) | Source::LaserPlane => panic!("{s:?}"),
                };
                Jacobian::<1>::from_element_generic(Const, Dyn(n), 1.0)
            }
        };
        let seen = |lens, robot| set.covariance_seen_by(Observer::WristCamera, effect(lens, robot));
        assert!(error(seen(9, 7)).contains("9 columns instead of 4"));
        assert!(error(seen(4, 6)).contains("6 columns instead of 7"));
        let camera: f64 = sigmas("wrist_camera").iter().map(|s| s.1 * s.1).sum();
        let got = seen(4, 7).unwrap().covariance[0];
        assert!((got - camera - 7e-6).abs() < 1e-12);

        let none = RobotError::Joints {
            sigma_rad: Vec::new(),
        };
        assert!(error(RobotUncertainty::new(Some(none), None)).contains("no joint"));
    }

    /// Six joints and the six axes of the flange have equally many columns. The caller is told
    /// which of them the robot's error is stated in.
    #[test]
    fn the_caller_learns_in_which_form_the_robot_error_is_stated() {
        let mut set = cell(Some(
            CalibrationCovariance::independent(sigmas("wrist_camera")).unwrap(),
        ));
        let asked = |set: &CalibrationSet| {
            let seen = std::cell::RefCell::new(Vec::new());
            set.covariance_seen_by(Observer::WristCamera, |s| {
                seen.borrow_mut().push(s);
                Jacobian::<1>::zeros_generic(Const, Dyn(if s == Source::Lens { 4 } else { 6 }))
            })
            .unwrap();
            let seen = seen.into_inner();
            assert_eq!(seen.len(), 3);
            (
                seen.contains(&Source::Flange),
                seen.contains(&Source::Joints(6)),
            )
        };
        set.robot_uncertainty = Some(RobotUncertainty::from_sigmas(2.0, 0.1, 0.01).unwrap());
        assert_eq!(asked(&set), (true, false));
        let joints = RobotError::Joints {
            sigma_rad: vec![1e-3; 6],
        };
        set.robot_uncertainty = Some(RobotUncertainty::new(Some(joints), None).unwrap());
        assert_eq!(asked(&set), (false, true));
    }

    #[test]
    fn a_jacobian_that_is_not_finite_is_refused() {
        let mut set = cell(Some(
            CalibrationCovariance::independent(sigmas("wrist_camera")).unwrap(),
        ));
        set.robot_uncertainty = Some(RobotUncertainty::from_sigmas(2.0, 0.1, 0.01).unwrap());
        for source in [Source::CameraPose, Source::Lens, Source::Flange] {
            for (value, why) in [
                (f64::NAN, "not a number"),
                (f64::INFINITY, "not a number"),
                (1e200, "not finite"),
            ] {
                let e = error(set.covariance_seen_by(Observer::WristCamera, |s| {
                    let mut j =
                        position_effect(Isometry3::identity(), Point3::new(0.0, 0.0, 0.5))(s);
                    if s == source {
                        j[(1, 2)] = value;
                    }
                    j
                }));
                assert!(e.contains(why), "{source:?} {value}: {e}");
            }
        }
    }

    /// Two cameras on a robot, a full random covariance over all their parameters in random
    /// order, a full robot covariance and a different random Jacobian for every source: the
    /// result is `J Σ Jᵀ` with one row of blocks, built here column by column.
    #[test]
    fn a_full_covariance_propagates_as_the_product_of_the_matrices() {
        let mut rng = crate::DeterministicRng::new(11);
        let mut random = |rows: usize, cols: usize| {
            DMatrix::from_fn(rows, cols, |_, _| rng.uniform_range(-1.0, 1.0))
        };
        let spread = |a: &DMatrix<f64>| a * a.transpose();
        let lens = |side: &str| parameters(side, &LENS);
        let (left, right) = (lens("wrist_stereo.left"), lens("wrist_stereo.right"));
        let labels: Vec<String> = left.iter().chain(&right).cloned().collect();
        let n = labels.len();
        assert_eq!(n, 30);
        let sigma = spread(&random(n, n));
        let robot = spread(&random(6, 6));
        // The file lists the parameters in another order.
        let order: Vec<usize> = (0..n).map(|i| (7 * i + 3) % n).collect();
        let covariance = CalibrationCovariance::new(
            order.iter().map(|&i| labels[i].clone()).collect(),
            order
                .iter()
                .map(|&i| order.iter().map(|&j| sigma[(i, j)]).collect())
                .collect(),
            Vec::new(),
            None,
        )
        .unwrap();
        let mut set = cell(Some(covariance));
        let distorted = camera(
            r#"{"type":"brown_conrady5","k1":-0.2,"k2":0.1,"k3":0.0,"p1":0.0,"p2":0.0,"iters":8}"#,
        );
        let rig = set.wrist_stereo.as_mut().unwrap();
        (rig.left, rig.right) = (distorted.clone(), distorted);
        let flange = RobotError::Flange {
            matrix: robot
                .row_iter()
                .map(|r| r.iter().copied().collect())
                .collect(),
            basis: FlangeBasis::Corrections { views: 30 },
        };
        set.robot_uncertainty = Some(RobotUncertainty::new(Some(flange), None).unwrap());

        // Pose, lens and flange of each camera.
        let blocks = [6, 9, 6, 6, 9, 6].map(|columns| random(2, columns));
        let effect = |first: usize| {
            let blocks = &blocks;
            move |s: Source| {
                let b = &blocks[first
                    + match s {
                        Source::CameraPose => 0,
                        Source::Lens => 1,
                        Source::Flange => 2,
                        Source::Joints(_) | Source::LaserPlane => panic!("{s:?}"),
                    }];
                Jacobian::<2>::from_fn_generic(Const, Dyn(b.ncols()), |i, k| b[(i, k)])
            }
        };
        let want = |sign_left: f64, sign_right: f64| {
            let mut j = DMatrix::zeros(2, 36);
            for (block, at, sign) in [
                (0, 0, sign_left),
                (1, 6, sign_left),
                (3, 15, sign_right),
                (4, 21, sign_right),
                (2, 30, sign_left),
                (5, 30, sign_right),
            ] {
                let b = &blocks[block];
                let mut part = j.view_mut((0, at), (2, b.ncols()));
                part += b * sign;
            }
            let mut all = DMatrix::zeros(36, 36);
            all.view_mut((0, 0), (30, 30)).copy_from(&sigma);
            all.view_mut((30, 30), (6, 6)).copy_from(&robot);
            &j * all * j.transpose()
        };
        let (l, r) = (Observer::WristStereoLeft, Observer::WristStereoRight);
        let cases = [
            (set.covariance_seen_by(l, effect(0)), want(1.0, 0.0)),
            (set.covariance_seen_by(r, effect(3)), want(0.0, 1.0)),
            (
                set.covariance_of_difference((l, effect(0)), (r, effect(3))),
                want(1.0, -1.0),
            ),
        ];
        for (got, want) in cases {
            let got = got.unwrap().covariance;
            for (g, w) in got.iter().zip(want.iter()) {
                assert!((g - w).abs() < 1e-12 * want.norm(), "{got} {want}");
            }
        }
    }

    #[test]
    fn a_shared_error_cancels_in_the_difference_of_two_observers() {
        let mut both = sigmas("wrist_stereo.left");
        both.extend(sigmas("wrist_stereo.right"));
        let independent = CalibrationCovariance::independent(both.clone()).unwrap();
        // The same errors in both cameras.
        let n = both.len();
        let matrix = (0..n)
            .map(|i| {
                (0..n)
                    .map(|j| {
                        if i % 10 == j % 10 {
                            both[i].1 * both[j].1
                        } else {
                            0.0
                        }
                    })
                    .collect()
            })
            .collect();
        let labels = independent.labels().to_vec();
        let shared = CalibrationCovariance::new(labels, matrix, Vec::new(), None).unwrap();
        let effect = || position_effect(Isometry3::identity(), Point3::new(0.1, 0.0, 0.5));
        let trace = |c: &CalibrationCovariance, difference: bool| {
            let mut set = cell(Some(c.clone()));
            set.robot_uncertainty = Some(RobotUncertainty::from_sigmas(2.0, 0.1, 0.01).unwrap());
            let (l, r) = (Observer::WristStereoLeft, Observer::WristStereoRight);
            if difference {
                set.covariance_of_difference((l, effect()), (r, effect()))
            } else {
                set.covariance_seen_by(l, effect())
            }
            .unwrap()
            .covariance
            .trace()
        };
        // One camera carries the robot's 2 mm per axis, the difference does not.
        let robot = 3.0 * 0.002_f64.powi(2);
        let one = trace(&independent, false) - robot;
        assert!(one > 0.0);
        assert!((trace(&independent, true) - 2.0 * one).abs() < 1e-9 * one);
        assert!(trace(&shared, true).abs() < 1e-9 * one);
    }

    #[test]
    fn the_robot_sigmas_of_a_cell_file_are_kept() {
        let r = RobotUncertainty::from_sigmas(0.2, 0.03, 0.004).unwrap();
        let Some(RobotError::Flange { matrix, basis }) = r.systematic() else {
            panic!("{r:?}");
        };
        assert_eq!(*basis, FlangeBasis::StatedSigmas);
        for (i, row) in matrix.iter().enumerate() {
            let sigma = row[i].sqrt();
            let (got, want) = if i < 3 {
                (sigma.to_degrees(), 0.03)
            } else {
                (1e3 * sigma, 0.2)
            };
            assert!((got - want).abs() < 1e-12, "axis {i}: {got}");
            assert!((0..6).all(|j| i == j || row[j] == 0.0));
        }
        let noise = r.joint_noise_sigma_rad().unwrap().to_degrees();
        assert!((noise - 0.004).abs() < 1e-15);
        for bad in [
            [-0.1, 0.0, 0.0],
            [0.0, -0.1, 0.0],
            [0.0, 0.0, -0.1],
            [f64::NAN, 0.0, 0.0],
        ] {
            assert!(
                RobotUncertainty::from_sigmas(bad[0], bad[1], bad[2]).is_err(),
                "{bad:?}"
            );
        }
    }

    #[test]
    fn json_keeps_every_field_and_older_files_stay_the_same() {
        let c = CalibrationCovariance::new(
            vec!["board.pose.tx".to_owned(), "external_camera.fx".to_owned()],
            vec![vec![0.1, 0.03], vec![0.03, 0.7]],
            vec![
                "external_camera.fy".to_owned(),
                "external_camera.cx".to_owned(),
            ],
            Some(52.976_339_303_205_194),
        )
        .unwrap();
        let mut set = cell(Some(c));
        set.assume_exact(&["external_camera.cx"]).unwrap();
        set.robot_uncertainty = Some(
            RobotUncertainty::new(
                Some(flange_from_corrections(&[Vector6::new(
                    1e-3, 2e-3, -1e-3, 0.1, 0.2, 0.3,
                )])),
                Some(1.5e-4),
            )
            .unwrap(),
        );
        let text = serde_json::to_string(&set).unwrap();
        let back: CalibrationSet = serde_json::from_str(&text).unwrap();
        assert_eq!(back.calibration_covariance, set.calibration_covariance);
        assert_eq!(back.robot_uncertainty, set.robot_uncertainty);

        // A file cannot bypass the checks.
        assert!(serde_json::from_str::<CalibrationSet>(&text.replace("0.7", "-0.7")).is_err());
        assert!(serde_json::from_str::<CalibrationSet>(&text.replace("0.00015", "-1.0")).is_err());

        // A set without them has no new key, so its logs and their hashes do not change.
        let plain = serde_json::to_string(&cell(None)).unwrap();
        assert!(!plain.contains("covariance") && !plain.contains("robot_uncertainty"));
    }
}
