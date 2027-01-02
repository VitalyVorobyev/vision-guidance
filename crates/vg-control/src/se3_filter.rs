//! Constant-velocity error-state Kalman filter on SE(3) for a moving workpiece (G7).
//!
//! State (assumed world frame): position `p`, orientation `R`, linear velocity `v` and angular
//! velocity `ω`. The 12-dimensional error state is `[δp, δθ, δv, δω]` with a left rotation
//! perturbation `R = Exp(δθ)·R̂`, matching [`vg_core::ObjectPoseObservation`]'s convention.
//! Process noise is white acceleration (linear and angular).
//!
//! The filter only ever sees measurements (pose plus covariance in the assumed world frame)
//! and their capture times. It never sees the true motion.

use nalgebra::{
    Isometry3, Matrix3, Matrix6, SMatrix, SVector, Translation3, UnitQuaternion, Vector3,
};
use serde::{Deserialize, Serialize};
use vg_core::ObjectPoseUpdate;

use crate::safety::{STALE_EPS, future_stamp_reason};

type Mat12 = SMatrix<f64, 12, 12>;
type Mat6x12 = SMatrix<f64, 6, 12>;
type Vec6 = SVector<f64, 6>;
type Vec12 = SVector<f64, 12>;

/// χ²₆ quantile at 0.999, the default NIS gate.
pub const CHI2_6_999: f64 = 22.458;

/// Shortest time that rejected measurements must span before the filter starts again from them (s). One
/// wrong view looks the same in every image of some ten milliseconds, whatever the number of images. Three
/// images at 30 per second span 67 ms.
pub const MIN_REINIT_SPAN_S: f64 = 0.05;

/// Tuning of [`Se3CvFilter`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct Se3FilterConfig {
    /// Linear white-acceleration spectral density (m²/s³).
    pub accel_psd: f64,
    /// Angular white-acceleration spectral density (rad²/s³).
    pub ang_accel_psd: f64,
    /// Initial linear velocity standard deviation (m/s).
    pub init_vel_sigma_m_s: f64,
    /// Initial angular velocity standard deviation (rad/s).
    pub init_ang_vel_sigma_rad_s: f64,
    /// Extra isotropic position noise added to every measurement (m), for example hand-eye
    /// and kinematic uncertainty that the camera-frame covariance does not contain.
    pub extra_pos_sigma_m: f64,
    /// Extra isotropic rotation noise added to every measurement (rad).
    pub extra_rot_sigma_rad: f64,
    /// Largest squared Mahalanobis distance at which a measurement is accepted (no unit; a quantile
    /// of χ² with 6 degrees of freedom).
    pub nis_gate: f64,
    /// Consecutive rejected measurements that must agree with each other before the filter
    /// re-initialises from the last of them. They agree when each passes `nis_gate` (squared
    /// Mahalanobis distance, dimensionless) against a constant-velocity track started from the
    /// first of them. They must also span at least 50 ms, so a dense sequence needs
    /// more of them.
    pub reinit_after_rejects: u32,
}

impl Default for Se3FilterConfig {
    fn default() -> Self {
        Self {
            accel_psd: 0.05_f64.powi(2),
            ang_accel_psd: 0.5_f64.powi(2),
            init_vel_sigma_m_s: 0.05,
            init_ang_vel_sigma_rad_s: 0.5,
            extra_pos_sigma_m: 0.3e-3,
            extra_rot_sigma_rad: 0.2_f64.to_radians(),
            nis_gate: CHI2_6_999,
            reinit_after_rejects: 3,
        }
    }
}

/// A pose measurement in the assumed world frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Se3Measurement {
    /// Capture (exposure) time (s).
    pub capture_time_s: f64,
    /// Measured `world_se3_object`.
    pub world_se3_object: Isometry3<f64>,
    /// 6×6 covariance of `[δp; δθ]` in the world frame (left perturbation).
    pub covariance: Matrix6<f64>,
}

/// Outcome of [`Se3CvFilter::update`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Se3UpdateOutcome {
    /// First measurement: state initialised from it.
    Initialized,
    /// Measurement fused; `nis` is the normalised innovation squared.
    Accepted {
        /// Normalised innovation squared.
        nis: f64,
    },
    /// Measurement rejected by the NIS gate.
    Rejected {
        /// Normalised innovation squared.
        nis: f64,
    },
    /// Enough consecutive rejections that agree with each other
    /// ([`Se3FilterConfig::reinit_after_rejects`]): state re-initialised from this measurement.
    Reinitialized {
        /// Normalised innovation squared that triggered the reset.
        nis: f64,
    },
    /// Capture time earlier than the last fused one: dropped.
    OutOfOrder,
    /// Capture time further ahead of the control clock than [`crate::MAX_CAPTURE_LEAD_S`]:
    /// dropped. Taking it would make every later good measurement out of order.
    FutureStamp,
}

impl Se3UpdateOutcome {
    /// The logged kind of this update ([`vg_core::ObjectPoseStep::update`]). A future stamp is
    /// logged as out of order, the other way a capture time can disagree with the clock.
    #[must_use]
    pub const fn kind(self) -> ObjectPoseUpdate {
        match self {
            Self::Initialized => ObjectPoseUpdate::Initialized,
            Self::Accepted { .. } => ObjectPoseUpdate::Accepted,
            Self::Rejected { .. } => ObjectPoseUpdate::Rejected,
            Self::Reinitialized { .. } => ObjectPoseUpdate::Reinitialized,
            Self::OutOfOrder | Self::FutureStamp => ObjectPoseUpdate::OutOfOrder,
        }
    }

    /// Normalised innovation squared, when the update computed one.
    #[must_use]
    pub const fn nis(self) -> Option<f64> {
        match self {
            Self::Accepted { nis } | Self::Rejected { nis } | Self::Reinitialized { nis } => {
                Some(nis)
            }
            Self::Initialized | Self::OutOfOrder | Self::FutureStamp => None,
        }
    }
}

/// The filter's estimate at one time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Se3Estimate {
    /// Time of the estimate (s).
    pub t_s: f64,
    /// `world_se3_object`.
    pub world_se3_object: Isometry3<f64>,
    /// Linear velocity of the object origin (world frame, m/s).
    pub velocity_m_s: Vector3<f64>,
    /// Angular velocity (world frame, rad/s).
    pub angular_velocity_rad_s: Vector3<f64>,
    /// 12×12 error-state covariance `[δp, δθ, δv, δω]`.
    pub covariance: Mat12,
}

impl Se3Estimate {
    /// 6×6 pose block of the covariance.
    #[must_use]
    pub fn pose_covariance(&self) -> Matrix6<f64> {
        self.covariance.fixed_view::<6, 6>(0, 0).into_owned()
    }

    /// Velocity of a point rigidly attached to the object, given in the world frame.
    #[must_use]
    pub fn point_velocity(&self, p_world: &Vector3<f64>) -> Vector3<f64> {
        self.velocity_m_s
            + self
                .angular_velocity_rad_s
                .cross(&(p_world - self.world_se3_object.translation.vector))
    }
}

/// A second track, built from measurements the main one rejects.
#[derive(Clone, Copy, Debug)]
struct Candidate {
    track: Se3Estimate,
    /// Capture time of its first measurement (s).
    since_s: f64,
    /// Measurements in the track, all in agreement.
    agreeing: u32,
}

/// Measurements in a row that the track rejected.
#[derive(Clone, Copy, Debug)]
struct Rejected {
    count: u32,
    /// Capture times of the first and of the last of them (s).
    since_s: f64,
    last_s: f64,
    offset: Offset,
}

/// How far a measured object is from where the track has it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Offset {
    pub distance_m: f64,
    pub angle_rad: f64,
}

/// A measurement compared with a track predicted to its capture time.
struct Innovation {
    pred: Se3Estimate,
    /// Measured rotation, unwrapped to the symmetric copy nearest the prediction.
    r_meas: UnitQuaternion<f64>,
    /// `[δp; δθ]` from the prediction to the measurement (m, rad).
    y: Vec6,
    s_inv: Matrix6<f64>,
    /// Normalised innovation squared (dimensionless).
    nis: f64,
}

/// Constant-velocity error-state Kalman filter on SE(3).
#[derive(Clone, Debug)]
pub struct Se3CvFilter {
    cfg: Se3FilterConfig,
    symmetry: Vec<UnitQuaternion<f64>>,
    state: Option<Se3Estimate>,
    candidate: Option<Candidate>,
    rejected: Option<Rejected>,
}

fn so3_exp(w: &Vector3<f64>) -> UnitQuaternion<f64> {
    UnitQuaternion::from_scaled_axis(*w)
}

/// `H`: the pose block of the error state.
fn pose_selector() -> Mat6x12 {
    let mut h = Mat6x12::zeros();
    h.fixed_view_mut::<6, 6>(0, 0)
        .copy_from(&Matrix6::identity());
    h
}

fn so3_log(q: &UnitQuaternion<f64>) -> Vector3<f64> {
    q.scaled_axis()
}

impl Se3CvFilter {
    /// A filter for an object whose model is invariant under the given rotations about the
    /// object `+Z` axis (`object_se3_object'`, identity included or not).
    #[must_use]
    pub fn new(cfg: Se3FilterConfig, symmetry: &[Isometry3<f64>]) -> Self {
        let mut sym: Vec<UnitQuaternion<f64>> = symmetry.iter().map(|s| s.rotation).collect();
        if sym.is_empty() {
            sym.push(UnitQuaternion::identity());
        }
        Self {
            cfg,
            symmetry: sym,
            state: None,
            candidate: None,
            rejected: None,
        }
    }

    /// Forget the state.
    pub fn reset(&mut self) {
        self.state = None;
        self.candidate = None;
        self.rejected = None;
    }

    /// Whether a measurement has initialised the filter.
    #[must_use]
    pub const fn is_initialized(&self) -> bool {
        self.state.is_some()
    }

    /// Time of the last fused (or initialising) measurement.
    #[must_use]
    pub fn last_update_s(&self) -> Option<f64> {
        self.state.map(|s| s.t_s)
    }

    /// The estimate at the last update time.
    #[must_use]
    pub const fn estimate(&self) -> Option<&Se3Estimate> {
        self.state.as_ref()
    }

    /// The estimate predicted to time `t_s` (no change to the filter).
    #[must_use]
    pub fn predict_to(&self, t_s: f64) -> Option<Se3Estimate> {
        self.state.map(|s| self.propagate(&s, t_s))
    }

    fn propagate(&self, s: &Se3Estimate, t_s: f64) -> Se3Estimate {
        let dt = t_s - s.t_s;
        if dt.abs() < 1e-12 {
            return *s;
        }
        let rot_step = so3_exp(&(s.angular_velocity_rad_s * dt));
        let p = s.world_se3_object.translation.vector + s.velocity_m_s * dt;
        let r = rot_step * s.world_se3_object.rotation;

        let mut f = Mat12::identity();
        let i3 = Matrix3::identity();
        f.fixed_view_mut::<3, 3>(0, 6).copy_from(&(i3 * dt));
        f.fixed_view_mut::<3, 3>(3, 3)
            .copy_from(rot_step.to_rotation_matrix().matrix());
        f.fixed_view_mut::<3, 3>(3, 9).copy_from(&(i3 * dt));

        let adt = dt.abs();
        let (q3, q2, q1) = (adt.powi(3) / 3.0, adt.powi(2) / 2.0, adt);
        let mut q = Mat12::zeros();
        for (off_pos, off_vel, psd) in [(0, 6, self.cfg.accel_psd), (3, 9, self.cfg.ang_accel_psd)]
        {
            q.fixed_view_mut::<3, 3>(off_pos, off_pos)
                .copy_from(&(i3 * (q3 * psd)));
            q.fixed_view_mut::<3, 3>(off_pos, off_vel)
                .copy_from(&(i3 * (q2 * psd)));
            q.fixed_view_mut::<3, 3>(off_vel, off_pos)
                .copy_from(&(i3 * (q2 * psd)));
            q.fixed_view_mut::<3, 3>(off_vel, off_vel)
                .copy_from(&(i3 * (q1 * psd)));
        }
        let cov = f * s.covariance * f.transpose() + q;
        Se3Estimate {
            t_s,
            world_se3_object: Isometry3::from_parts(Translation3::from(p), r),
            velocity_m_s: s.velocity_m_s,
            angular_velocity_rad_s: s.angular_velocity_rad_s,
            covariance: 0.5 * (cov + cov.transpose()),
        }
    }

    fn measurement_noise(&self, m: &Se3Measurement) -> Matrix6<f64> {
        let mut r = m.covariance;
        for i in 0..3 {
            r[(i, i)] += self.cfg.extra_pos_sigma_m.powi(2);
            r[(i + 3, i + 3)] += self.cfg.extra_rot_sigma_rad.powi(2);
        }
        r
    }

    /// The symmetric copy `T·S_k` of a measured pose whose rotation is nearest `reference`.
    fn unwrap(
        &self,
        measured: &Isometry3<f64>,
        reference: &UnitQuaternion<f64>,
    ) -> UnitQuaternion<f64> {
        let mut best = measured.rotation;
        let mut best_angle = f64::INFINITY;
        for s in &self.symmetry {
            let cand = measured.rotation * s;
            let a = cand.angle_to(reference);
            if a < best_angle {
                best_angle = a;
                best = cand;
            }
        }
        best
    }

    /// The state of a track that starts with `m`.
    fn started_from(&self, m: &Se3Measurement) -> Se3Estimate {
        let r = self.measurement_noise(m);
        let mut cov = Mat12::zeros();
        cov.fixed_view_mut::<6, 6>(0, 0).copy_from(&r);
        for i in 6..9 {
            cov[(i, i)] = self.cfg.init_vel_sigma_m_s.powi(2);
            cov[(i + 3, i + 3)] = self.cfg.init_ang_vel_sigma_rad_s.powi(2);
        }
        Se3Estimate {
            t_s: m.capture_time_s,
            world_se3_object: m.world_se3_object,
            velocity_m_s: Vector3::zeros(),
            angular_velocity_rad_s: Vector3::zeros(),
            covariance: cov,
        }
    }

    fn initialize(&mut self, m: &Se3Measurement) {
        self.state = Some(self.started_from(m));
        self.candidate = None;
        self.rejected = None;
    }

    /// Compare `m` with `track` at the capture time. `None` when the innovation covariance is
    /// singular.
    fn innovation(&self, track: &Se3Estimate, m: &Se3Measurement) -> Option<Innovation> {
        let pred = self.propagate(track, m.capture_time_s);
        let r_meas = self.unwrap(&m.world_se3_object, &pred.world_se3_object.rotation);
        let mut y = Vec6::zeros();
        y.fixed_rows_mut::<3>(0).copy_from(
            &(m.world_se3_object.translation.vector - pred.world_se3_object.translation.vector),
        );
        y.fixed_rows_mut::<3>(3).copy_from(&so3_log(
            &(r_meas * pred.world_se3_object.rotation.inverse()),
        ));

        let h = pose_selector();
        let s = h * pred.covariance * h.transpose() + self.measurement_noise(m);
        let s_inv = s.try_inverse()?;
        let nis = (y.transpose() * s_inv * y)[(0, 0)];
        Some(Innovation {
            pred,
            r_meas,
            y,
            s_inv,
            nis,
        })
    }

    /// The track updated with the measurement `m` that gave `inn`.
    fn fused(&self, inn: &Innovation, m: &Se3Measurement) -> Se3Estimate {
        let pred = &inn.pred;
        let h = pose_selector();
        let k = pred.covariance * h.transpose() * inn.s_inv;
        let dx: Vec12 = k * inn.y;
        let ikh = Mat12::identity() - k * h;
        let cov =
            ikh * pred.covariance * ikh.transpose() + k * self.measurement_noise(m) * k.transpose();

        let p = pred.world_se3_object.translation.vector + dx.fixed_rows::<3>(0);
        let r = so3_exp(&dx.fixed_rows::<3>(3).into_owned()) * pred.world_se3_object.rotation;
        Se3Estimate {
            t_s: m.capture_time_s,
            world_se3_object: Isometry3::from_parts(Translation3::from(p), r),
            velocity_m_s: pred.velocity_m_s + dx.fixed_rows::<3>(6),
            angular_velocity_rad_s: pred.angular_velocity_rad_s + dx.fixed_rows::<3>(9),
            covariance: 0.5 * (cov + cov.transpose()),
        }
    }

    /// Add a rejected measurement to the candidate track, or start a new one from it when the
    /// two disagree. Returns whether enough of them agree for long enough to start again.
    fn extend_candidate(&mut self, m: &Se3Measurement) -> bool {
        let extended = match &self.candidate {
            // Older than the candidate: it neither supports nor contradicts it.
            Some(c) if m.capture_time_s < c.track.t_s => return false,
            Some(c) => self
                .innovation(&c.track, m)
                .filter(|inn| inn.nis <= self.cfg.nis_gate)
                .map(|inn| Candidate {
                    track: self.fused(&inn, m),
                    since_s: c.since_s,
                    agreeing: c.agreeing + 1,
                }),
            None => None,
        };
        let candidate = extended.unwrap_or_else(|| Candidate {
            track: self.started_from(m),
            since_s: m.capture_time_s,
            agreeing: 1,
        });
        self.candidate = Some(candidate);
        let span_s = m.capture_time_s - candidate.since_s;
        candidate.agreeing >= self.cfg.reinit_after_rejects
            && span_s >= MIN_REINIT_SPAN_S - STALE_EPS
    }

    /// Count a rejected measurement. Whether it agrees with the others does not matter here.
    fn count_rejected(&mut self, t_s: f64, inn: &Innovation) {
        let before = self.rejected;
        // An older one says nothing about where the object is now.
        if before.is_some_and(|r| t_s < r.last_s) {
            return;
        }
        self.rejected = Some(Rejected {
            count: before.map_or(0, |r| r.count).saturating_add(1),
            since_s: before.map_or(t_s, |r| r.since_s),
            last_s: t_s,
            offset: Offset {
                distance_m: inn.y.fixed_rows::<3>(0).norm(),
                angle_rad: inn.y.fixed_rows::<3>(3).norm(),
            },
        });
    }

    /// Where the object was seen last, compared with the track, if the track has rejected so many
    /// measurements in a row that it cannot be right any more: as many and for as long as a new start
    /// needs ([`Se3FilterConfig::reinit_after_rejects`]), but they do not agree with each other. An
    /// accepted measurement and a new start end it.
    pub(crate) fn contradiction(&self) -> Option<Offset> {
        let rejected = self.rejected.as_ref()?;
        let span_s = rejected.last_s - rejected.since_s;
        (rejected.count >= self.cfg.reinit_after_rejects && span_s >= MIN_REINIT_SPAN_S - STALE_EPS)
            .then_some(rejected.offset)
    }

    /// Fuse one measurement taken at `m.capture_time_s`, with the control clock at `t_now_s`.
    ///
    /// A measurement with a non-finite time, pose or covariance is rejected without touching the
    /// state or the measurements that lead to a re-initialisation.
    pub fn update(&mut self, t_now_s: f64, m: &Se3Measurement) -> Se3UpdateOutcome {
        let pose = &m.world_se3_object;
        if !m.capture_time_s.is_finite()
            || !pose.translation.vector.iter().all(|v| v.is_finite())
            || !pose.rotation.coords.iter().all(|v| v.is_finite())
            || !m.covariance.iter().all(|v| v.is_finite())
        {
            return Se3UpdateOutcome::Rejected { nis: f64::INFINITY };
        }
        if future_stamp_reason(t_now_s, m.capture_time_s).is_some() {
            return Se3UpdateOutcome::FutureStamp;
        }
        let Some(prev) = self.state else {
            self.initialize(m);
            return Se3UpdateOutcome::Initialized;
        };
        if m.capture_time_s < prev.t_s {
            return Se3UpdateOutcome::OutOfOrder;
        }
        let Some(inn) = self.innovation(&prev, m) else {
            return Se3UpdateOutcome::Rejected { nis: f64::INFINITY };
        };
        let nis = inn.nis;
        if nis.is_nan() || nis > self.cfg.nis_gate {
            if self.extend_candidate(m) {
                self.initialize(&Se3Measurement {
                    world_se3_object: Isometry3::from_parts(
                        m.world_se3_object.translation,
                        inn.r_meas,
                    ),
                    ..*m
                });
                return Se3UpdateOutcome::Reinitialized { nis };
            }
            self.count_rejected(m.capture_time_s, &inn);
            return Se3UpdateOutcome::Rejected { nis };
        }
        self.candidate = None;
        self.rejected = None;
        self.state = Some(self.fused(&inn, m));
        Se3UpdateOutcome::Accepted { nis }
    }
}

/// Map a camera-frame `[δp; δθ]` covariance (left perturbation) into the world frame through
/// the rotation `world_R_camera`.
#[must_use]
pub fn covariance_camera_to_world(
    cov_cam: &Matrix6<f64>,
    world_rot_camera: &UnitQuaternion<f64>,
) -> Matrix6<f64> {
    let r = world_rot_camera.to_rotation_matrix().into_inner();
    let mut m = Matrix6::zeros();
    m.fixed_view_mut::<3, 3>(0, 0).copy_from(&r);
    m.fixed_view_mut::<3, 3>(3, 3).copy_from(&r);
    m * cov_cam * m.transpose()
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::SeedableRng;
    use rand_chacha::ChaCha8Rng;
    use rand_distr::{Distribution, Normal};

    fn truth(t: f64) -> Isometry3<f64> {
        let v = Vector3::new(0.015, -0.004, 0.002);
        let w = Vector3::new(0.02, -0.03, 0.10);
        Isometry3::from_parts(
            Translation3::from(Vector3::new(0.5, 0.1, 0.05) + v * t),
            so3_exp(&(w * t)) * UnitQuaternion::from_euler_angles(0.05, -0.02, 0.4),
        )
    }

    fn meas(t: f64, pose: Isometry3<f64>, sigma_p: f64, sigma_r: f64) -> Se3Measurement {
        let mut c = Matrix6::zeros();
        for i in 0..3 {
            c[(i, i)] = sigma_p * sigma_p;
            c[(i + 3, i + 3)] = sigma_r * sigma_r;
        }
        Se3Measurement {
            capture_time_s: t,
            world_se3_object: pose,
            covariance: c,
        }
    }

    fn quiet() -> Se3FilterConfig {
        Se3FilterConfig {
            extra_pos_sigma_m: 0.0,
            extra_rot_sigma_rad: 0.0,
            ..Se3FilterConfig::default()
        }
    }

    #[test]
    fn noise_free_constant_twist_is_recovered() {
        let mut f = Se3CvFilter::new(quiet(), &[]);
        for k in 0..200 {
            let t = f64::from(k) * 0.02;
            f.update(t, &meas(t, truth(t), 1e-5, 1e-5));
        }
        let e = f.predict_to(4.5).unwrap();
        let err = truth(4.5).inverse() * e.world_se3_object;
        assert!(
            err.translation.vector.norm() < 2e-5,
            "{}",
            err.translation.vector.norm()
        );
        assert!(err.rotation.angle() < 1e-4, "{}", err.rotation.angle());
        assert!((e.angular_velocity_rad_s.z - 0.10).abs() < 1e-3);
        assert!((e.velocity_m_s.x - 0.015).abs() < 1e-4);
    }

    #[test]
    fn pose_nees_is_consistent_over_monte_carlo_runs() {
        let (sp, sr) = (0.5e-3, 0.3_f64.to_radians());
        let normal = Normal::new(0.0, 1.0).unwrap();
        let mut nees_sum = 0.0;
        let mut n = 0.0;
        for run in 0..200_u64 {
            let mut rng = ChaCha8Rng::seed_from_u64(run);
            // The truth has no acceleration: with matched (near-zero) process noise the pose
            // NEES must average its dimension, 6.
            let cfg = Se3FilterConfig {
                accel_psd: 1e-10,
                ang_accel_psd: 1e-10,
                ..quiet()
            };
            let mut f = Se3CvFilter::new(cfg, &[]);
            for k in 0..60 {
                let t = f64::from(k) * 1.0 / 30.0;
                let tr = truth(t);
                let dp = Vector3::from_fn(|_, _| normal.sample(&mut rng) * sp);
                let dth = Vector3::from_fn(|_, _| normal.sample(&mut rng) * sr);
                let noisy = Isometry3::from_parts(
                    Translation3::from(tr.translation.vector + dp),
                    so3_exp(&dth) * tr.rotation,
                );
                f.update(t, &meas(t, noisy, sp, sr));
            }
            let e = f.estimate().unwrap();
            let tr = truth(e.t_s);
            let mut err = Vec6::zeros();
            err.fixed_rows_mut::<3>(0)
                .copy_from(&(tr.translation.vector - e.world_se3_object.translation.vector));
            err.fixed_rows_mut::<3>(3).copy_from(&so3_log(
                &(tr.rotation * e.world_se3_object.rotation.inverse()),
            ));
            let p = e.pose_covariance().try_inverse().unwrap();
            nees_sum += (err.transpose() * p * err)[(0, 0)];
            n += 1.0;
        }
        let mean = nees_sum / n;
        assert!((5.4..=6.6).contains(&mean), "mean pose NEES {mean}");
    }

    #[test]
    fn delayed_prediction_extrapolates_the_motion() {
        let mut f = Se3CvFilter::new(quiet(), &[]);
        for k in 0..100 {
            let t = f64::from(k) * 0.02;
            f.update(t, &meas(t, truth(t), 1e-5, 1e-5));
        }
        let ahead = f.predict_to(2.08).unwrap();
        let err =
            (truth(2.08).translation.vector - ahead.world_se3_object.translation.vector).norm();
        assert!(err < 1e-4, "prediction error {err}");
        assert!(
            f.estimate().unwrap().t_s < 2.0,
            "prediction does not change the state"
        );
    }

    #[test]
    fn outliers_are_gated_and_old_captures_dropped() {
        let mut f = Se3CvFilter::new(quiet(), &[]);
        for k in 0..30 {
            let t = f64::from(k) * 0.033;
            f.update(t, &meas(t, truth(t), 0.3e-3, 0.002));
        }
        let t = 30.0 * 0.033;
        let mut bad = truth(t);
        bad.translation.vector.x += 0.020;
        assert!(matches!(
            f.update(t, &meas(t, bad, 0.3e-3, 0.002)),
            Se3UpdateOutcome::Rejected { .. }
        ));
        assert_eq!(
            f.update(0.5, &meas(0.5, truth(0.5), 0.3e-3, 0.002)),
            Se3UpdateOutcome::OutOfOrder
        );
        // Persistent disagreement re-initialises.
        let outcomes: Vec<Se3UpdateOutcome> = (1..=2)
            .map(|k| {
                let tk = t + f64::from(k) * 0.033;
                let mut b = truth(tk);
                b.translation.vector.x += 0.020;
                f.update(tk, &meas(tk, b, 0.3e-3, 0.002))
            })
            .collect();
        assert!(matches!(outcomes[0], Se3UpdateOutcome::Rejected { .. }));
        assert!(matches!(
            outcomes[1],
            Se3UpdateOutcome::Reinitialized { .. }
        ));
    }

    #[test]
    fn symmetric_measurements_are_unwrapped_to_the_track() {
        let sym: Vec<Isometry3<f64>> = (0..4)
            .map(|k| {
                Isometry3::from_parts(
                    Translation3::identity(),
                    UnitQuaternion::from_axis_angle(
                        &Vector3::z_axis(),
                        std::f64::consts::FRAC_PI_2 * f64::from(k),
                    ),
                )
            })
            .collect();
        let mut f = Se3CvFilter::new(quiet(), &sym);
        for k in 0..40 {
            let t = f64::from(k) * 0.033;
            let mut m = truth(t);
            if k % 3 == 1 {
                // The detector reports an equivalent pose rotated by 90° about object +Z.
                m *= sym[1];
            }
            let out = f.update(t, &meas(t, m, 0.3e-3, 0.003));
            assert!(
                !matches!(
                    out,
                    Se3UpdateOutcome::Rejected { .. } | Se3UpdateOutcome::Reinitialized { .. }
                ),
                "step {k}: {out:?}"
            );
        }
        let e = f.estimate().unwrap();
        assert!(truth(e.t_s).rotation.angle_to(&e.world_se3_object.rotation) < 0.01);
    }

    #[test]
    fn camera_covariance_rotates_into_the_world() {
        let mut c = Matrix6::zeros();
        c[(0, 0)] = 4.0;
        c[(1, 1)] = 1.0;
        let rot = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), std::f64::consts::FRAC_PI_2);
        let w = covariance_camera_to_world(&c, &rot);
        assert!((w[(1, 1)] - 4.0).abs() < 1e-12 && (w[(0, 0)] - 1.0).abs() < 1e-12);
    }

    #[test]
    fn non_finite_measurement_is_rejected_and_leaves_the_state_alone() {
        let mut bad_pose = meas(0.0, truth(0.0), 1e-3, 1e-3);
        bad_pose.world_se3_object.translation.vector.x = f64::NAN;
        let mut bad_cov = meas(0.0, truth(0.0), 1e-3, 1e-3);
        bad_cov.covariance[(2, 2)] = f64::NAN;
        for bad in [bad_pose, bad_cov] {
            let mut f = Se3CvFilter::new(quiet(), &[]);
            assert!(matches!(
                f.update(0.0, &bad),
                Se3UpdateOutcome::Rejected { .. }
            ));
            assert!(!f.is_initialized());

            f.update(0.0, &meas(0.0, truth(0.0), 1e-3, 1e-3));
            // More rejections than `reinit_after_rejects`: it must not re-initialise from them.
            for k in 1..8 {
                let m = Se3Measurement {
                    capture_time_s: f64::from(k) * 0.02,
                    ..bad
                };
                assert!(matches!(
                    f.update(m.capture_time_s, &m),
                    Se3UpdateOutcome::Rejected { .. }
                ));
            }
            let e = f.estimate().unwrap();
            assert!(
                e.world_se3_object
                    .translation
                    .vector
                    .iter()
                    .all(|v| v.is_finite())
            );
            assert!(e.covariance.iter().all(|v| v.is_finite()));
        }
    }

    /// Feed `n` measurements after a settled track, each displaced along x by `offset_m(k)`.
    fn after_a_settled_track(
        n: u32,
        offset_m: impl Fn(u32) -> f64,
    ) -> (Se3CvFilter, Vec<Se3UpdateOutcome>) {
        let mut f = Se3CvFilter::new(quiet(), &[]);
        let dt = 0.033;
        for k in 0..30 {
            let t = f64::from(k) * dt;
            f.update(t, &meas(t, truth(t), 0.3e-3, 0.002));
        }
        let outcomes = (0..n)
            .map(|k| {
                let t = f64::from(30 + k) * dt;
                let mut pose = truth(t);
                pose.translation.vector.x += offset_m(k);
                f.update(t, &meas(t, pose, 0.3e-3, 0.002))
            })
            .collect();
        (f, outcomes)
    }

    #[test]
    fn scattered_outliers_never_reinitialise_the_track() {
        // Each measurement is 20 to 60 mm off, and at least 20 mm from the one before it.
        let scatter = [0.020, -0.040, 0.060, -0.020, 0.040, -0.060];
        let (f, outcomes) = after_a_settled_track(6, |k| scatter[k as usize]);
        for o in &outcomes {
            assert!(
                matches!(o, Se3UpdateOutcome::Rejected { .. }),
                "{outcomes:?}"
            );
        }
        let e = f.predict_to(35.0 * 0.033).unwrap();
        let err =
            (e.world_se3_object.translation.vector - truth(35.0 * 0.033).translation.vector).norm();
        assert!(err < 1e-3, "track error {err} m");
    }

    #[test]
    fn one_scattered_outlier_restarts_the_count_of_agreeing_rejections() {
        let jump = |k: u32| if k == 1 { -0.040 } else { 0.020 };
        let (_, outcomes) = after_a_settled_track(5, jump);
        assert!(
            outcomes[..4]
                .iter()
                .all(|o| matches!(o, Se3UpdateOutcome::Rejected { .. })),
            "{outcomes:?}"
        );
        assert!(matches!(
            outcomes[4],
            Se3UpdateOutcome::Reinitialized { .. }
        ));
    }

    #[test]
    fn rejections_that_differ_only_in_rotation_disagree_too() {
        let mut f = Se3CvFilter::new(quiet(), &[]);
        f.update(0.0, &meas(0.0, truth(0.0), 0.3e-3, 0.002));
        // The pose turns by 90 degrees about another axis in every frame.
        for (k, axis) in [Vector3::x_axis(), Vector3::y_axis(), Vector3::z_axis()]
            .into_iter()
            .enumerate()
        {
            let t = 0.033 * (k + 1) as f64;
            let mut pose = truth(t);
            pose.rotation =
                UnitQuaternion::from_axis_angle(&axis, std::f64::consts::FRAC_PI_2) * pose.rotation;
            let out = f.update(t, &meas(t, pose, 0.3e-3, 0.002));
            assert!(matches!(out, Se3UpdateOutcome::Rejected { .. }), "{out:?}");
        }
    }
}
