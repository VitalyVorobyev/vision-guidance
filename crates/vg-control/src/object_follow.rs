//! Follow a moving 3D workpiece at a fixed relative camera pose (G7).
//!
//! Each tick the controller:
//! 1. fuses a new model-based pose measurement ([`ObjectPoseObservation`], camera frame) into a
//!    constant-velocity SE(3) filter, mapped into the assumed world through the assumed camera
//!    pose at capture;
//! 2. predicts the object pose to now (plus an optional lookahead);
//! 3. builds the goal camera pose `T̂·S_k*·object_se3_cam_goal`, where the symmetry index `k*`
//!    is fixed at lock-on to the copy nearest the current camera;
//! 4. commands PBVS feedback on the remaining camera pose error **plus velocity feedforward**:
//!    the twist the camera needs to move rigidly with the object, from the filter's estimated
//!    object twist;
//! 5. resolves it with damped least squares and passes it through the FOV reference governor
//!    on the projected model points.
//!
//! The controller coasts on the filter prediction for at most `max_coast_s` without a fused
//! measurement, then holds; after `max_dropout_s`, which also limits the wait for the first
//! measurement, it latches `Stopped`. It only receives task
//! knowledge (`ObjectFollowTask`) and measurements, never the simulated motion.

use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Point3, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::{
    AssumedCalibration, CalibrationBridge, ControllerStatus, ObjectPoseObservation,
    ObjectTrackState, ObservationEnvelope, RobotCommand, StopCause,
};

use crate::error::{Result, check_joints};
use crate::governor::{FovGovernorConfig, FovReferenceGovernor};
use crate::jacobian::{DlsConfig, DlsVelocityResolver, camera_twist_to_tcp_base_twist};
use crate::pbvs::cartesian_pose_error_frame;
use crate::safety::{DEFAULT_MAX_STALE_S, Halt, HoldTimer, STALE_EPS, TimeGuard};
use crate::se3_filter::{
    Se3CvFilter, Se3Estimate, Se3FilterConfig, Se3Measurement, Se3UpdateOutcome,
    covariance_camera_to_world,
};

/// Tuning of [`ObjectFollowController`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct ObjectFollowConfig {
    /// Linear proportional gain on the camera pose error (1/s).
    pub gain_pos: f64,
    /// Angular proportional gain (1/s).
    pub gain_rot: f64,
    /// Add the estimated object twist as velocity feedforward.
    pub feedforward: bool,
    /// Extra prediction horizon beyond the current time (s), for actuator lag.
    pub lookahead_s: f64,
    /// Longest time to follow the filter prediction without a fused measurement (s).
    pub max_coast_s: f64,
    /// Time without a fused measurement after which the controller latches `Stopped` (s). The
    /// first measurement must arrive within the same time, counted from the first step. The time on
    /// hold, less the time in motion on a current view since, may not pass this limit either.
    pub max_dropout_s: f64,
    /// Factor on the covariance of a measurement from a `Degraded` track (no unit).
    pub degraded_cov_inflation: f64,
    /// Filter of the measured poses of the object.
    pub filter: Se3FilterConfig,
    /// Keeps the object in the image of the wrist camera. On by default, because a moving object
    /// must stay in view. Not used with a fixed camera.
    pub fov: FovGovernorConfig,
    /// How the motion of the camera becomes joint velocities.
    pub dls: DlsConfig,
}

impl Default for ObjectFollowConfig {
    fn default() -> Self {
        Self {
            gain_pos: 2.0,
            gain_rot: 2.0,
            feedforward: true,
            lookahead_s: 0.0,
            max_coast_s: 0.30,
            max_dropout_s: 1.0,
            degraded_cov_inflation: 4.0,
            filter: Se3FilterConfig::default(),
            fov: FovGovernorConfig {
                enabled: true,
                ..FovGovernorConfig::default()
            },
            dls: DlsConfig::default(),
        }
    }
}

/// Task knowledge for following one workpiece.
#[derive(Clone, Debug, PartialEq)]
pub struct ObjectFollowTask {
    /// Desired pose of the controlled frame in the object frame (the wrist camera unless
    /// [`Self::tool0_se3_controlled`] is set).
    pub object_se3_cam_goal: Isometry3<f64>,
    /// Model symmetry transforms (`object_se3_object'`), identity first; empty = none.
    pub symmetry: Vec<Isometry3<f64>>,
    /// Model points (object frame) that must stay in view, for the FOV governor.
    pub fov_points_obj_m: Vec<Vector3<f64>>,
    /// Assumed pose of the controlled frame in the tool link. `None` (the default) controls the
    /// eye-in-hand camera mount, exactly as before. `Some` controls that frame instead (for
    /// example the tool tip while a static camera observes the object); the wrist-view FOV
    /// governor is then off, since it protects the wrist camera view.
    pub tool0_se3_controlled: Option<Isometry3<f64>>,
}

/// What the controller did in its last step (for logging and metrics).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ObjectFollowStepInfo {
    /// Filter estimate predicted to the control time, once initialised.
    pub estimate: Option<Se3Estimate>,
    /// Result of fusing a new measurement in this step, if one arrived.
    pub update: Option<Se3UpdateOutcome>,
    /// Commanded goal camera pose (assumed world).
    pub goal_world_se3_cam: Option<Isometry3<f64>>,
    /// Remaining camera position error to the goal, as seen through the assumed calibration (mm).
    pub pos_err_mm: f64,
    /// Remaining camera orientation error (deg).
    pub rot_err_deg: f64,
    /// Time since the last fused measurement (s).
    pub coast_s: f64,
}

/// PBVS-plus-feedforward follower of a moving, model-tracked workpiece.
#[derive(Clone, Debug)]
pub struct ObjectFollowController {
    cfg: ObjectFollowConfig,
    task: ObjectFollowTask,
    filter: Se3CvFilter,
    resolver: DlsVelocityResolver,
    fov: FovReferenceGovernor,
    last_seq: Option<u64>,
    /// Whether the filter took the measurement of the newest image.
    newest_is_used: bool,
    goal_symmetry: Option<usize>,
    /// Time of the first step while no measurement has started the track.
    acquiring_since_s: Option<f64>,
    /// Why the search in the latest image named no pose; part of the reason of a hold or stop.
    search_refusal: Option<String>,
    stopped: Option<Halt>,
    time: TimeGuard,
    /// Counts every hold, so that also one that has nothing to do with the track ends in a stop, and
    /// so does a track that is lost again and again.
    timer: HoldTimer,
    info: ObjectFollowStepInfo,
}

impl ObjectFollowController {
    /// A controller for one task.
    #[must_use]
    pub fn new(cfg: ObjectFollowConfig, task: ObjectFollowTask) -> Self {
        Self {
            filter: Se3CvFilter::new(cfg.filter, &task.symmetry),
            resolver: DlsVelocityResolver::new(cfg.dls),
            fov: FovReferenceGovernor::new(cfg.fov),
            cfg,
            task,
            last_seq: None,
            newest_is_used: false,
            goal_symmetry: None,
            acquiring_since_s: None,
            search_refusal: None,
            stopped: None,
            time: TimeGuard::new(),
            timer: HoldTimer::new(DEFAULT_MAX_STALE_S),
            info: ObjectFollowStepInfo::default(),
        }
    }

    /// Clear the track, the symmetry choice and any latched stop.
    pub fn reset(&mut self) {
        self.filter.reset();
        self.last_seq = None;
        self.newest_is_used = false;
        self.goal_symmetry = None;
        self.acquiring_since_s = None;
        self.search_refusal = None;
        self.stopped = None;
        self.time.restart();
        self.timer = HoldTimer::new(DEFAULT_MAX_STALE_S);
        self.info = ObjectFollowStepInfo::default();
    }

    /// Why the search in the latest image named no pose, or `None` if it did not refuse one. The
    /// reason of a hold or stop names it, before the first track and after a lost one.
    pub fn explain_search(&mut self, refusal: Option<String>) {
        self.search_refusal = refusal;
    }

    /// The object filter.
    #[must_use]
    pub const fn filter(&self) -> &Se3CvFilter {
        &self.filter
    }

    /// Diagnostics of the last [`Self::step`].
    #[must_use]
    pub const fn last_info(&self) -> &ObjectFollowStepInfo {
        &self.info
    }

    fn fuse(
        &mut self,
        t_sim: f64,
        env: &ObservationEnvelope<ObjectPoseObservation>,
        refused: bool,
    ) -> Option<Se3UpdateOutcome> {
        if self.last_seq == Some(env.seq) {
            return None;
        }
        self.last_seq = Some(env.seq);
        self.newest_is_used = false;
        if !env.status.is_usable() {
            return None;
        }
        let obs = env.payload.as_ref()?;
        if !obs.track_state.is_usable() {
            return None;
        }
        if refused {
            return Some(Se3UpdateOutcome::FutureStamp);
        }
        // A pose whose error nobody knows cannot be weighed against the track.
        let Some(covariance) = &obs.covariance else {
            return Some(Se3UpdateOutcome::Rejected { nis: f64::INFINITY });
        };
        let world_se3_cam = env.assumed_world_se3_camera_at_capture;
        let mut cov = covariance_camera_to_world(covariance, &world_se3_cam.rotation);
        if obs.track_state == ObjectTrackState::Degraded {
            cov *= self.cfg.degraded_cov_inflation;
        }
        let outcome = self.filter.update(
            t_sim,
            &Se3Measurement {
                capture_time_s: env.capture_time_s,
                world_se3_object: world_se3_cam * obs.camera_se3_object,
                covariance: cov,
            },
        );
        self.newest_is_used = matches!(
            outcome,
            Se3UpdateOutcome::Initialized
                | Se3UpdateOutcome::Accepted { .. }
                | Se3UpdateOutcome::Reinitialized { .. }
        );
        Some(outcome)
    }

    fn choose_symmetry(&self, est: &Isometry3<f64>, cam_now: &Isometry3<f64>) -> usize {
        if self.task.symmetry.is_empty() {
            return 0;
        }
        let mut best = (0, f64::INFINITY);
        for (k, s) in self.task.symmetry.iter().enumerate() {
            let goal = est * s * self.task.object_se3_cam_goal;
            let d = goal.rotation.angle_to(&cam_now.rotation)
                + (goal.translation.vector - cam_now.translation.vector).norm() / 0.1;
            if d < best.1 {
                best = (k, d);
            }
        }
        best.0
    }

    /// Latch a stop and command zero velocity.
    fn stop(&mut self, dof: usize, cause: StopCause, reason: String) -> RobotCommand {
        self.stopped
            .insert(Halt::stop(cause, reason))
            .clone()
            .into_command(dof)
    }

    /// One control tick at `t_sim` with the latest delivered observation.
    ///
    /// # Errors
    /// [`crate::ControlError::InvalidInput`] when `q` does not fit the robot. The observation is then
    /// not used. The time of any error counts as a hold: after `max_dropout_s` of it the next good
    /// step finds a latched stop.
    pub fn step(
        &mut self,
        t_sim: f64,
        model: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        latest: Option<&ObservationEnvelope<ObjectPoseObservation>>,
    ) -> Result<RobotCommand> {
        let result =
            check_joints(model, q).and_then(|()| self.command(t_sim, model, q, assumed, latest));
        let error = match result {
            Ok(command) => return Ok(self.judge(t_sim, command, latest)),
            Err(error) => error,
        };
        self.info = ObjectFollowStepInfo::default();
        // The stamp and the clock are judged in every step, as in a good one.
        if let Some(env) = latest {
            self.time.refusal(t_sim, env);
        }
        self.time.advance(t_sim);
        if self.stopped.is_none() {
            let hold = Halt::hold(error.to_string()).into_command(model.dof());
            self.judge(t_sim, hold, latest);
        }
        Err(error)
    }

    /// Count the time on hold, and make a stop of a hold that has lasted too long.
    fn judge(
        &mut self,
        t_sim: f64,
        command: RobotCommand,
        latest: Option<&ObservationEnvelope<ObjectPoseObservation>>,
    ) -> RobotCommand {
        let clock = self.time.has_fault()
            || latest.is_some_and(|env| self.time.refusal(t_sim, env).is_some());
        let cause = clock.then_some(StopCause::ClockFault);
        // The age of the newest image too, because a camera can fall silent while the robot coasts.
        let on_view = self.newest_is_used && self.info.coast_s <= DEFAULT_MAX_STALE_S + STALE_EPS;
        let bad_s = self.timer.advance(t_sim, &command, cause, on_view);
        if command.status != ControllerStatus::Hold || bad_s <= self.cfg.max_dropout_s + STALE_EPS {
            return command;
        }
        let (cause, why) = self.timer.last_hold();
        let reason = format!("on hold for {:.0} ms in total: {why}", bad_s * 1000.0);
        self.stop(
            command.joint_vel_rad_s.len(),
            cause.unwrap_or(StopCause::ObservationLost),
            reason,
        )
    }

    fn command(
        &mut self,
        t_sim: f64,
        model: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        latest: Option<&ObservationEnvelope<ObjectPoseObservation>>,
    ) -> Result<RobotCommand> {
        let dof = model.dof();
        self.info = ObjectFollowStepInfo::default();
        // Before any return, so that a frame from the future stays refused after a reset.
        let refused = latest.and_then(|env| self.time.refusal(t_sim, env));
        if let Some(halt) = self.stopped.clone() {
            return Ok(halt.into_command(dof));
        }
        if let Some(fault) = self.time.advance(t_sim) {
            let halt = fault.halt(self.cfg.max_dropout_s);
            if halt.status == ControllerStatus::Stopped {
                self.stopped = Some(halt.clone());
            }
            return Ok(halt.into_command(dof));
        }
        self.info.update = latest.and_then(|env| self.fuse(t_sim, env, refused.is_some()));
        if matches!(
            self.info.update,
            Some(Se3UpdateOutcome::Reinitialized { .. })
        ) {
            // A re-initialised track may be a different symmetric copy: choose again.
            self.goal_symmetry = None;
        }
        // The reason of a hold or stop. A robot that still moves gives none for a refused search.
        let why = refused.clone().or_else(|| {
            let refusal = self.search_refusal.as_ref()?;
            Some(format!("ambiguous, {refusal}"))
        });
        let because = |what: String| match &why {
            Some(w) => format!("{what}: {w}"),
            None => what,
        };
        // The cause of a stop follows from refused time stamps only, not from a refused search.
        let clock = refused.is_some();
        let stop_cause = |cause| if clock { StopCause::ClockFault } else { cause };
        let Some(last_update) = self.filter.last_update_s() else {
            let waited = t_sim - *self.acquiring_since_s.get_or_insert(t_sim);
            if waited > self.cfg.max_dropout_s {
                let reason = because(format!(
                    "object not acquired within {:.0} ms",
                    waited * 1000.0
                ));
                return Ok(self.stop(dof, stop_cause(StopCause::AcquisitionTimeout), reason));
            }
            let reason = because("acquiring object".to_owned());
            return Ok(Halt::hold(reason).into_command(dof));
        };
        // Negative only within the clock tolerance: later stamps are refused.
        let coast = (t_sim - last_update).max(0.0);
        self.info.coast_s = coast;
        if coast > self.cfg.max_dropout_s {
            let reason = because(format!("object track lost for {:.0} ms", coast * 1000.0));
            return Ok(self.stop(dof, stop_cause(StopCause::ObservationLost), reason));
        }
        let Some(est) = self.filter.predict_to(t_sim + self.cfg.lookahead_s) else {
            return Ok(Halt::hold("acquiring object".to_owned()).into_command(dof));
        };
        self.info.estimate = Some(est);
        if coast > self.cfg.max_coast_s {
            let reason = because("coasting limit reached".to_owned());
            return Ok(Halt::hold(reason).into_command(dof));
        }

        let base_se3_tool0 = model.tcp_pose(q);
        let tool0_se3_controlled = self
            .task
            .tool0_se3_controlled
            .unwrap_or(assumed.inner().eye_in_hand.parent_se3_camera);
        let cam_now = base_se3_tool0 * tool0_se3_controlled;
        let k = match self.goal_symmetry {
            Some(k) => k,
            None => {
                let k = self.choose_symmetry(&est.world_se3_object, &cam_now);
                self.goal_symmetry = Some(k);
                k
            }
        };
        let sym = self
            .task
            .symmetry
            .get(k)
            .copied()
            .unwrap_or_else(Isometry3::identity);
        let goal = est.world_se3_object * sym * self.task.object_se3_cam_goal;
        self.info.goal_world_se3_cam = Some(goal);

        let err = cartesian_pose_error_frame(model, q, &tool0_se3_controlled, &goal)?;
        self.info.pos_err_mm = err.p_err.norm() * 1000.0;
        self.info.rot_err_deg = err.r_err.norm().to_degrees();

        let mut v_cam = err.p_err * self.cfg.gain_pos;
        let mut w_cam = err.r_err * self.cfg.gain_rot;
        if self.cfg.feedforward {
            // The camera moves rigidly with the object: v = v_o + ω × (p_cam − p_o).
            let r_cw = err.assumed_world_se3_cam_now.rotation.inverse();
            v_cam += r_cw * est.point_velocity(&err.assumed_world_se3_cam_now.translation.vector);
            w_cam += r_cw * est.angular_velocity_rad_s;
        }
        let twist_cam = [v_cam.x, v_cam.y, v_cam.z, w_cam.x, w_cam.y, w_cam.z];
        let tcp_twist = camera_twist_to_tcp_base_twist(
            &err.base_se3_tool0,
            &err.assumed_tool0_se3_cam,
            &twist_cam,
        );
        let cmd =
            self.resolver
                .resolve(model, q, tcp_twist, ControllerStatus::Tracking, refused)?;
        self.govern_fov(model, q, assumed, &est.world_se3_object, &cam_now, cmd)
    }

    fn govern_fov(
        &self,
        model: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        world_se3_obj: &Isometry3<f64>,
        cam_now: &Isometry3<f64>,
        cmd: RobotCommand,
    ) -> Result<RobotCommand> {
        if !self.cfg.fov.enabled
            || self.task.fov_points_obj_m.is_empty()
            || self.task.tool0_se3_controlled.is_some()
        {
            return Ok(cmd);
        }
        let Ok(cam) = CalibrationBridge::to_calib_camera(&assumed.inner().eye_in_hand.params)
        else {
            return Ok(cmd);
        };
        let cam_se3_obj = cam_now.inverse() * world_se3_obj;
        let mut pixels = Vec::with_capacity(self.task.fov_points_obj_m.len());
        let mut depths = Vec::with_capacity(self.task.fov_points_obj_m.len());
        for p in &self.task.fov_points_obj_m {
            let pc = cam_se3_obj * Point3::from(*p);
            if pc.z <= 1e-3 {
                continue;
            }
            if let Some(px) = cam.project_point(&pc) {
                pixels.push([px.x, px.y]);
                depths.push(pc.z);
            }
        }
        self.fov
            .govern_pixels(model, q, assumed, &pixels, Some(&depths), cmd)
    }
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{
        CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
    };
    use nalgebra::{Translation3, UnitQuaternion};
    use vg_core::{
        CalibrationSet, CalibrationUncertainty, CameraCalibration, CameraId, ObservationStatus,
        ObservationTimings, WorkpieceAssetId,
    };

    use super::*;
    use crate::error::ControlError;

    fn robot() -> RobotModel {
        let manifest: etendue_scene::RobotManifest =
            serde_json::from_str(include_str!("../../../assets/robots/ur5e/robot.json")).unwrap();
        RobotModel::from_urdf_str(
            include_str!("../../../assets/robots/ur5e/robot.urdf"),
            &manifest,
        )
        .unwrap()
    }

    fn assumed() -> AssumedCalibration {
        let cam_cal = CameraCalibration {
            params: CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 600.0,
                    fy: 600.0,
                    cx: 320.0,
                    cy: 240.0,
                },
            ),
            resolution: [640, 480],
            parent_se3_camera: Isometry3::translation(0.0, 0.0, 0.04),
        };
        AssumedCalibration::new(CalibrationSet {
            eye_in_hand: cam_cal.clone(),
            external: cam_cal,
            stereo_eih: None,
            stereo_ext: None,
            world_se3_table: Isometry3::identity(),
            uncertainty: CalibrationUncertainty::default(),
            calibration_covariance: None,
            robot_uncertainty: None,
            laser_plane: None,
            version: "test".to_owned(),
        })
    }

    fn goal() -> Isometry3<f64> {
        Isometry3::from_parts(
            Translation3::new(0.0, 0.0, 0.25),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        )
    }

    fn object_motion(t: f64, start: &Isometry3<f64>) -> Isometry3<f64> {
        let shift = Isometry3::from_parts(
            Translation3::new(0.02 * t, -0.006 * t, 0.0),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 6f64.to_radians() * t),
        );
        Isometry3::from_parts(
            Translation3::from(start.translation.vector + shift.translation.vector),
            shift.rotation * start.rotation,
        )
    }

    /// Kinematic closed loop with perfect, latency-free 30 Hz measurements. Returns the RMS
    /// camera position error to the true goal over the last second (mm).
    fn follow_rms_mm(feedforward: bool) -> f64 {
        let robot = robot();
        let assumed = assumed();
        let mut q = vec![0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let tool0_se3_cam = assumed.inner().eye_in_hand.parent_se3_camera;
        let start = robot.tcp_pose(&q) * tool0_se3_cam * goal().inverse();
        let cfg = ObjectFollowConfig {
            feedforward,
            ..ObjectFollowConfig::default()
        };
        let mut ctl = ObjectFollowController::new(
            cfg,
            ObjectFollowTask {
                object_se3_cam_goal: goal(),
                symmetry: Vec::new(),
                fov_points_obj_m: vec![Vector3::zeros()],
                tool0_se3_controlled: None,
            },
        );
        let dt = 0.004;
        let mut env: Option<ObservationEnvelope<ObjectPoseObservation>> = None;
        let mut seq = 0;
        let mut sq = 0.0;
        let mut n = 0.0;
        for i in 0..1000 {
            let t = f64::from(i) * dt;
            if i % 8 == 0 {
                let cam = robot.tcp_pose(&q) * tool0_se3_cam;
                let cov = nalgebra::Matrix6::from_diagonal(&nalgebra::Vector6::new(
                    1e-8, 1e-8, 1e-8, 1e-6, 1e-6, 1e-6,
                ));
                seq += 1;
                env = Some(ObservationEnvelope {
                    seq,
                    camera_id: CameraId::EyeInHand,
                    capture_time_s: t,
                    arrival_time_s: t,
                    frame_id: "cam_eih".to_owned(),
                    assumed_world_se3_camera_at_capture: cam,
                    quality: 1.0,
                    status: ObservationStatus::Valid,
                    timings: ObservationTimings::default(),
                    payload: Some(ObjectPoseObservation {
                        object_id: WorkpieceAssetId::DomeFixture.into(),
                        camera_se3_object: cam.inverse() * object_motion(t, &start),
                        covariance: Some(cov),
                        inlier_ratio: 1.0,
                        residual_px: 0.1,
                        n_samples: 200,
                        symmetry_index: 0,
                        track_state: ObjectTrackState::Tracked,
                    }),
                });
            }
            let cmd = ctl.step(t, &robot, &q, &assumed, env.as_ref()).unwrap();
            assert_ne!(cmd.status, ControllerStatus::Stopped);
            for (qi, v) in q.iter_mut().zip(&cmd.joint_vel_rad_s) {
                *qi += v * dt;
            }
            if t >= 3.0 {
                let true_goal = object_motion(t + dt, &start) * goal();
                let cam = robot.tcp_pose(&q) * tool0_se3_cam;
                sq += (cam.translation.vector - true_goal.translation.vector).norm_squared();
                n += 1.0;
            }
        }
        (sq / n).sqrt() * 1000.0
    }

    #[test]
    fn feedforward_removes_the_steady_state_following_lag() {
        let with_ff = follow_rms_mm(true);
        let without = follow_rms_mm(false);
        eprintln!("follow RMS: feedforward {with_ff:.4} mm, feedback only {without:.4} mm");
        assert!(with_ff < 0.5, "with feedforward {with_ff:.3} mm");
        assert!(
            without > 4.0 * with_ff,
            "without {without:.3} vs with {with_ff:.3} mm"
        );
    }

    #[test]
    fn holds_without_measurements_and_stops_after_the_dropout_limit() {
        let robot = robot();
        let assumed = assumed();
        let q = vec![0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let mut ctl = ObjectFollowController::new(
            ObjectFollowConfig::default(),
            ObjectFollowTask {
                object_se3_cam_goal: goal(),
                symmetry: Vec::new(),
                fov_points_obj_m: Vec::new(),
                tool0_se3_controlled: None,
            },
        );
        let cmd = ctl.step(0.0, &robot, &q, &assumed, None).unwrap();
        assert_eq!(cmd.status, ControllerStatus::Hold);
        let cam = robot.tcp_pose(&q) * assumed.inner().eye_in_hand.parent_se3_camera;
        let env = ObservationEnvelope {
            seq: 1,
            camera_id: CameraId::EyeInHand,
            capture_time_s: 0.0,
            arrival_time_s: 0.0,
            frame_id: "cam_eih".to_owned(),
            assumed_world_se3_camera_at_capture: cam,
            quality: 1.0,
            status: ObservationStatus::Valid,
            timings: ObservationTimings::default(),
            payload: Some(ObjectPoseObservation {
                object_id: WorkpieceAssetId::DomeFixture.into(),
                camera_se3_object: goal().inverse(),
                covariance: Some(nalgebra::Matrix6::zeros()),
                inlier_ratio: 1.0,
                residual_px: 0.1,
                n_samples: 200,
                symmetry_index: 0,
                track_state: ObjectTrackState::Tracked,
            }),
        };
        let cmd = ctl.step(0.01, &robot, &q, &assumed, Some(&env)).unwrap();
        assert!(matches!(
            cmd.status,
            ControllerStatus::Tracking | ControllerStatus::Converged
        ));
        assert_eq!(
            ctl.step(0.5, &robot, &q, &assumed, Some(&env))
                .unwrap()
                .status,
            ControllerStatus::Hold
        );
        assert_eq!(
            ctl.step(1.2, &robot, &q, &assumed, Some(&env))
                .unwrap()
                .status,
            ControllerStatus::Stopped
        );
    }

    /// Whatever the track state says, a pose with an unknown covariance starts no track.
    #[test]
    fn a_pose_with_an_unknown_covariance_is_not_fused() {
        let (robot, assumed) = (robot(), assumed());
        let q = vec![0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let cam = robot.tcp_pose(&q) * assumed.inner().eye_in_hand.parent_se3_camera;
        let mut ctl = ObjectFollowController::new(
            ObjectFollowConfig::default(),
            ObjectFollowTask {
                object_se3_cam_goal: goal(),
                symmetry: Vec::new(),
                fov_points_obj_m: Vec::new(),
                tool0_se3_controlled: None,
            },
        );
        let env = ObservationEnvelope {
            seq: 1,
            camera_id: CameraId::EyeInHand,
            capture_time_s: 0.0,
            arrival_time_s: 0.0,
            frame_id: "cam_eih".to_owned(),
            assumed_world_se3_camera_at_capture: cam,
            quality: 1.0,
            status: ObservationStatus::Valid,
            timings: ObservationTimings::default(),
            payload: Some(ObjectPoseObservation {
                object_id: WorkpieceAssetId::DomeFixture.into(),
                camera_se3_object: goal().inverse(),
                covariance: None,
                inlier_ratio: 1.0,
                residual_px: 0.1,
                n_samples: 200,
                symmetry_index: 0,
                track_state: ObjectTrackState::Tracked,
            }),
        };
        let cmd = ctl.step(0.0, &robot, &q, &assumed, Some(&env)).unwrap();
        assert_eq!(cmd.status, ControllerStatus::Hold);
        assert!(ctl.filter().last_update_s().is_none());
        let rejected = Se3UpdateOutcome::Rejected { nis: f64::INFINITY };
        assert_eq!(ctl.last_info().update, Some(rejected));
    }

    #[test]
    fn a_refused_search_is_named_before_the_track_and_after_it() {
        let (robot, assumed) = (robot(), assumed());
        let q = vec![0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let mut ctl = ObjectFollowController::new(
            ObjectFollowConfig::default(),
            ObjectFollowTask {
                object_se3_cam_goal: goal(),
                symmetry: Vec::new(),
                fov_points_obj_m: Vec::new(),
                tool0_se3_controlled: None,
            },
        );
        let cam = robot.tcp_pose(&q) * assumed.inner().eye_in_hand.parent_se3_camera;
        let refused_at = |t: f64, seq: u64| ObservationEnvelope {
            seq,
            camera_id: CameraId::EyeInHand,
            capture_time_s: t,
            arrival_time_s: t,
            frame_id: "cam_eih".to_owned(),
            assumed_world_se3_camera_at_capture: cam,
            quality: 0.0,
            status: ObservationStatus::Ambiguous,
            timings: ObservationTimings::default(),
            payload: None,
        };
        let started_at = |t: f64, seq: u64| ObservationEnvelope {
            quality: 1.0,
            status: ObservationStatus::Valid,
            payload: Some(ObjectPoseObservation {
                object_id: WorkpieceAssetId::DomeFixture.into(),
                camera_se3_object: goal().inverse(),
                covariance: Some(nalgebra::Matrix6::zeros()),
                inlier_ratio: 1.0,
                residual_px: 0.1,
                n_samples: 200,
                symmetry_index: 0,
                track_state: ObjectTrackState::Tracked,
            }),
            ..refused_at(t, seq)
        };
        let mut step = |t: f64, env: &ObservationEnvelope<_>, refusal: Option<&str>| {
            ctl.explain_search(refusal.map(str::to_owned));
            let cmd = ctl.step(t, &robot, &q, &assumed, Some(env)).unwrap();
            // A refused search is no clock fault.
            let stopped = cmd.status == ControllerStatus::Stopped;
            assert_eq!(
                cmd.stop_cause,
                stopped.then_some(StopCause::ObservationLost)
            );
            (cmd.status, cmd.reason.unwrap_or_default())
        };
        let tie = Some("another pose fits about as well");
        let why = "ambiguous, another pose fits about as well";

        let (status, reason) = step(0.0, &refused_at(0.0, 1), tie);
        assert_eq!(status, ControllerStatus::Hold);
        assert_eq!(reason, format!("acquiring object: {why}"));

        let (status, _) = step(0.1, &started_at(0.1, 2), None);
        assert!(status.is_following());

        let (status, reason) = step(0.2, &refused_at(0.2, 3), tie);
        assert!(status.is_following());
        assert_eq!(reason, "");

        let (status, reason) = step(0.6, &refused_at(0.6, 4), tie);
        assert_eq!(status, ControllerStatus::Hold);
        assert_eq!(reason, format!("coasting limit reached: {why}"));

        let (status, reason) = step(1.2, &refused_at(1.2, 5), tie);
        assert_eq!(status, ControllerStatus::Stopped);
        assert_eq!(reason, format!("object track lost for 1100 ms: {why}"));
    }

    #[test]
    fn controlled_frame_on_the_goal_has_zero_error() {
        let robot = robot();
        let assumed = assumed();
        let q = vec![0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        // A tool-tip frame, not the wrist camera, observed by a static camera.
        let tool0_se3_tip = Isometry3::from_parts(
            Translation3::new(0.01, -0.02, 0.15),
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), 0.3),
        );
        let tip_world = robot.tcp_pose(&q) * tool0_se3_tip;
        // The object sits so that the tip is exactly on the goal.
        let world_se3_obj = tip_world * goal().inverse();
        let static_cam = Isometry3::from_parts(
            Translation3::new(0.4, -0.6, 1.2),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 2.5),
        );
        let env = ObservationEnvelope {
            seq: 1,
            camera_id: CameraId::External,
            capture_time_s: 0.0,
            arrival_time_s: 0.0,
            frame_id: "cam_ext".to_owned(),
            assumed_world_se3_camera_at_capture: static_cam,
            quality: 1.0,
            status: ObservationStatus::Valid,
            timings: ObservationTimings::default(),
            payload: Some(ObjectPoseObservation {
                object_id: WorkpieceAssetId::DomeFixture.into(),
                camera_se3_object: static_cam.inverse() * world_se3_obj,
                covariance: Some(nalgebra::Matrix6::zeros()),
                inlier_ratio: 1.0,
                residual_px: 0.1,
                n_samples: 200,
                symmetry_index: 0,
                track_state: ObjectTrackState::Tracked,
            }),
        };
        let task = |controlled| ObjectFollowTask {
            object_se3_cam_goal: goal(),
            symmetry: Vec::new(),
            fov_points_obj_m: vec![Vector3::zeros()],
            tool0_se3_controlled: controlled,
        };
        let mut on_goal =
            ObjectFollowController::new(ObjectFollowConfig::default(), task(Some(tool0_se3_tip)));
        let _ = on_goal.step(0.01, &robot, &q, &assumed, Some(&env));
        let info = on_goal.last_info();
        assert!(info.pos_err_mm < 1e-6, "pos {}", info.pos_err_mm);
        assert!(info.rot_err_deg < 1e-6, "rot {}", info.rot_err_deg);

        // The same scene with the default (wrist camera) frame is far from its goal.
        let mut wrist = ObjectFollowController::new(ObjectFollowConfig::default(), task(None));
        let _ = wrist.step(0.01, &robot, &q, &assumed, Some(&env));
        assert!(wrist.last_info().pos_err_mm > 10.0);
    }

    fn wrist_env(
        seq: u64,
        t: f64,
        world_se3_cam: Isometry3<f64>,
    ) -> ObservationEnvelope<ObjectPoseObservation> {
        ObservationEnvelope {
            seq,
            camera_id: CameraId::EyeInHand,
            capture_time_s: t,
            arrival_time_s: t,
            frame_id: "cam_eih".to_owned(),
            assumed_world_se3_camera_at_capture: world_se3_cam,
            quality: 1.0,
            status: ObservationStatus::Valid,
            timings: ObservationTimings::default(),
            payload: Some(ObjectPoseObservation {
                object_id: WorkpieceAssetId::DomeFixture.into(),
                camera_se3_object: goal().inverse(),
                covariance: Some(nalgebra::Matrix6::zeros()),
                inlier_ratio: 1.0,
                residual_px: 0.1,
                n_samples: 200,
                symmetry_index: 0,
                track_state: ObjectTrackState::Tracked,
            }),
        }
    }

    fn follower() -> ObjectFollowController {
        ObjectFollowController::new(
            ObjectFollowConfig::default(),
            ObjectFollowTask {
                object_se3_cam_goal: goal(),
                symmetry: Vec::new(),
                fov_points_obj_m: Vec::new(),
                tool0_se3_controlled: None,
            },
        )
    }

    #[test]
    fn a_frame_from_the_future_neither_starts_nor_blocks_the_track() {
        let robot = robot();
        let assumed = assumed();
        let q = vec![0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let cam = robot.tcp_pose(&q) * assumed.inner().eye_in_hand.parent_se3_camera;
        let mut ctl = follower();
        // One frame stamped 100 s ahead of the control clock.
        let cmd = ctl
            .step(0.0, &robot, &q, &assumed, Some(&wrist_env(1, 100.0, cam)))
            .unwrap();
        assert_eq!(cmd.status, ControllerStatus::Hold);
        assert!(cmd.reason.unwrap().contains("ahead"));
        assert!(!ctl.filter().is_initialized());
        // The next good frame starts the track.
        let cmd = ctl
            .step(0.04, &robot, &q, &assumed, Some(&wrist_env(2, 0.04, cam)))
            .unwrap();
        assert_eq!(cmd.status, ControllerStatus::Tracking);
        assert_eq!(ctl.last_info().update, Some(Se3UpdateOutcome::Initialized));
        // A later future stamp is refused as well, and good frames are still fused.
        let cmd = ctl
            .step(0.08, &robot, &q, &assumed, Some(&wrist_env(3, 100.0, cam)))
            .unwrap();
        assert_eq!(cmd.status, ControllerStatus::Tracking);
        assert!(cmd.reason.unwrap().contains("ahead"));
        let _ = ctl
            .step(0.12, &robot, &q, &assumed, Some(&wrist_env(4, 0.12, cam)))
            .unwrap();
        assert!(matches!(
            ctl.last_info().update,
            Some(Se3UpdateOutcome::Accepted { .. })
        ));
    }

    #[test]
    fn an_object_that_is_never_found_latches_a_stop() {
        let robot = robot();
        let assumed = assumed();
        let q = vec![0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let mut ctl = follower();
        // The clock does not start at zero. The default dropout limit is 1 s.
        for (t, expected) in [
            (50.0, ControllerStatus::Hold),
            (50.95, ControllerStatus::Hold),
            (51.05, ControllerStatus::Stopped),
        ] {
            let cmd = ctl.step(t, &robot, &q, &assumed, None).unwrap();
            assert_eq!(cmd.status, expected, "t = {t}");
        }
        ctl.reset();
        let cmd = ctl.step(52.0, &robot, &q, &assumed, None).unwrap();
        assert_eq!(cmd.status, ControllerStatus::Hold);
    }

    #[test]
    fn a_camera_clock_ahead_beyond_the_tolerance_latches_a_stop() {
        let (robot, assumed) = (robot(), assumed());
        let q = vec![0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let cam = robot.tcp_pose(&q) * assumed.inner().eye_in_hand.parent_se3_camera;
        for offset_s in [0.05, 0.06, 0.08, 0.10] {
            let mut ctl = follower();
            for i in 0..=110_u32 {
                let env = wrist_env(u64::from(i / 5), f64::from(i / 5) * 0.05 + offset_s, cam);
                let cmd = ctl
                    .step(f64::from(i) * 0.01, &robot, &q, &assumed, Some(&env))
                    .unwrap();
                assert!(cmd.joint_vel_rad_s.iter().all(|v| *v == 0.0));
                // The default dropout limit is 1 s.
                let stopped = cmd.status == ControllerStatus::Stopped;
                assert_eq!(stopped, i > 100, "offset {offset_s}, step {i}");
                assert!(cmd.reason.unwrap().contains("ahead"), "step {i}");
            }
        }
    }

    /// The track is lost either way, and the time of the stop is the same. The cause says whether
    /// frames were missing or came with a wrong time.
    #[test]
    fn a_track_lost_to_a_wrong_clock_names_the_clock() {
        let (robot, assumed) = (robot(), assumed());
        let q = vec![0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let cam = robot.tcp_pose(&q) * assumed.inner().eye_in_hand.parent_se3_camera;
        for (ahead_s, cause) in [
            (Some(0.5), StopCause::ClockFault),
            (None, StopCause::ObservationLost),
        ] {
            let mut ctl = follower();
            let _ = ctl
                .step(0.0, &robot, &q, &assumed, Some(&wrist_env(1, 0.0, cam)))
                .unwrap();
            let mut stops = Vec::new();
            for i in 1..=110_u32 {
                let t = f64::from(i) * 0.01;
                let env = ahead_s.map(|a| wrist_env(u64::from(i) + 1, t + a, cam));
                let cmd = ctl.step(t, &robot, &q, &assumed, env.as_ref()).unwrap();
                if cmd.status == ControllerStatus::Stopped {
                    stops.push((i, cmd.stop_cause));
                }
            }
            assert_eq!(stops[0], (101, Some(cause)));
            assert!(stops.iter().all(|s| s.1 == Some(cause)));
        }
    }

    #[test]
    fn a_control_clock_that_jumps_back_holds_and_then_stops() {
        let (robot, assumed) = (robot(), assumed());
        let q = vec![0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let cam = robot.tcp_pose(&q) * assumed.inner().eye_in_hand.parent_se3_camera;
        let mut ctl = follower();
        let cmd = ctl
            .step(5.0, &robot, &q, &assumed, Some(&wrist_env(1, 5.0, cam)))
            .unwrap();
        assert_eq!(cmd.status, ControllerStatus::Tracking);
        for i in 0..=100_u32 {
            let t = 4.0 + f64::from(i) * 0.01;
            let cmd = ctl
                .step(t, &robot, &q, &assumed, Some(&wrist_env(2, t, cam)))
                .unwrap();
            let stopped = cmd.status == ControllerStatus::Stopped;
            assert!(stopped || cmd.status == ControllerStatus::Hold, "t = {t}");
            assert_eq!(stopped, i == 100, "t = {t}");
            assert!(cmd.reason.unwrap().contains("control clock"));
        }
        ctl.reset();
        let cmd = ctl
            .step(1.0, &robot, &q, &assumed, Some(&wrist_env(3, 1.0, cam)))
            .unwrap();
        assert_eq!(cmd.status, ControllerStatus::Tracking);
    }

    #[test]
    fn a_reset_does_not_accept_a_frame_that_came_from_the_future_during_the_stop() {
        let (robot, assumed) = (robot(), assumed());
        let q = vec![0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let cam = robot.tcp_pose(&q) * assumed.inner().eye_in_hand.parent_se3_camera;
        let mut ctl = follower();
        for t in [0.0, 5.0] {
            let _ = ctl.step(t, &robot, &q, &assumed, None).unwrap();
        }
        let ahead = wrist_env(1, 5.16, cam);
        let cmd = ctl.step(5.1, &robot, &q, &assumed, Some(&ahead)).unwrap();
        assert_eq!(cmd.status, ControllerStatus::Stopped);
        ctl.reset();
        let cmd = ctl.step(5.14, &robot, &q, &assumed, Some(&ahead)).unwrap();
        assert_eq!(cmd.status, ControllerStatus::Hold);
        assert!(!ctl.filter().is_initialized());
    }

    #[test]
    fn a_control_time_that_is_not_a_number_holds_and_then_stops() {
        let (robot, assumed) = (robot(), assumed());
        let q = vec![0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let cam = robot.tcp_pose(&q) * assumed.inner().eye_in_hand.parent_se3_camera;
        let mut ctl = follower();
        for (i, (t, expected)) in [
            (1.0, ControllerStatus::Tracking),
            (f64::NAN, ControllerStatus::Hold),
            (1.4, ControllerStatus::Hold),
            (3.0, ControllerStatus::Stopped),
        ]
        .into_iter()
        .enumerate()
        {
            let env = wrist_env(i as u64, if t.is_nan() { 1.0 } else { t }, cam);
            let cmd = ctl.step(t, &robot, &q, &assumed, Some(&env)).unwrap();
            assert_eq!(cmd.status, expected, "t = {t}");
        }
    }

    /// The object is measured every 10 ms, but one joint angle is not a number or missing, so there is
    /// no command to give. That counts as a hold: the follower goes on with good joint angles after
    /// 1 s, which is the limit, and has stopped when it lasted longer.
    #[test]
    fn a_time_without_good_joint_angles_ends_in_a_stop() {
        let (robot, assumed) = (robot(), assumed());
        let q = vec![0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let cam = robot.tcp_pose(&q) * assumed.inner().eye_in_hand.parent_se3_camera;
        let mut not_a_number = q.clone();
        not_a_number[0] = f64::NAN;
        for bad in [&not_a_number[..], &q[..5]] {
            for (bad_steps, stops) in [(101_u32, false), (102, true)] {
                let mut ctl = follower();
                let mut step = |i: u32, q: &[f64]| {
                    let t = f64::from(i) * 0.01;
                    ctl.step(
                        t,
                        &robot,
                        q,
                        &assumed,
                        Some(&wrist_env(u64::from(i), t, cam)),
                    )
                };
                for i in 0..bad_steps {
                    let result = step(i, bad);
                    assert!(
                        matches!(result, Err(ControlError::InvalidInput(_))),
                        "step {i}: {result:?}"
                    );
                }
                let cmd = step(bad_steps, &q).unwrap();
                let stopped = cmd.status == ControllerStatus::Stopped;
                assert_eq!(stopped, stops, "{bad_steps} steps: {cmd:?}");
                if stops {
                    assert!(cmd.reason.unwrap().contains("joint angles"));
                }
            }
        }
    }

    /// A measurement every 0.9 s or 0.6 s, and between two of them either nothing or images without
    /// the object, one every 0.04 s. The follower coasts for 0.31 s after each measurement (the limit
    /// is set between two steps, so that rounding does not decide) and then holds. Only motion on a
    /// current view takes bad time away: 0.26 s while the last image is the measurement, or 0.04 s if
    /// the next image shows nothing. So 0.33 s, 0.03 s and 0.25 s stay each time.
    #[test]
    fn an_intermittent_measurement_ends_in_a_stop() {
        let (robot, assumed) = (robot(), assumed());
        let q = vec![0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let cam = robot.tcp_pose(&q) * assumed.inner().eye_in_hand.parent_se3_camera;
        for (period, images, stop) in [
            (90, false, Some(246)),
            (60, false, Some(1557)),
            (60, true, Some(237)),
            (4, true, None),
        ] {
            let mut ctl = follower();
            ctl.cfg.max_coast_s = 0.305;
            let stopped = (0..2000_u32).find(|&i| {
                let seen = i / period * period;
                let newest = if images { i / 4 * 4 } else { seen };
                let mut env = wrist_env(u64::from(newest), f64::from(newest) * 0.01, cam);
                if newest != seen {
                    (env.status, env.payload) = (ObservationStatus::Lost, None);
                }
                let cmd = ctl
                    .step(f64::from(i) * 0.01, &robot, &q, &assumed, Some(&env))
                    .unwrap();
                cmd.status == ControllerStatus::Stopped
            });
            assert_eq!(stopped, stop, "every {period} steps, others {images}");
        }
    }
}
