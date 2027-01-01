//! Pose reach with guidance-law comparison (roadmap item G1, ADR 0009).
//!
//! One task, one runner, one swappable guidance law:
//!
//! - **Task.** An L-bracket of known nominal shape lies on the table at a pose drawn from a
//!   declared box. The eye-in-hand camera starts at an imperfect pose drawn from a second
//!   declared box, conditioned on the whole part being in view. The goal is a camera pose
//!   defined relative to the part.
//! - **Observation.** Tier A: exact projections of the part's model points with pixel noise.
//!   Tier B: a rendered image processed by `vg_perception::measure_part_pose`. Either way
//!   the law receives a `PointSetObservation` and the assumed calibration only.
//! - **Loop.** `vg_runtime::PoseReachPerceiver` and `vg_runtime::PoseReachGuide`, as in a program with a
//!   real robot, with the law and the optional filter of `vg_control`. This module is their host: it
//!   renders, delays the results and passes them on.
//! - **Scoring.** Ground truth is used here and only here: the achieved camera pose relative
//!   to the true part pose, path length, speed, field-of-view exits and saturation.
//!
//! The draw of part and start pose and all noise streams depend only on the seed, never on
//! the law, so different laws run under identical conditions.

use anyhow::{Context, Result, ensure};
use nalgebra::{Isometry3, Vector3};
use vg_control::{GuidanceConfig, PoseReachTask, estimate_world_se3_object};
use vg_core::frames::m_to_mm;
use vg_core::{
    CalibrationBridge, DeterministicRng, FidelityTier, OverlayPoint2D, OverlayPolyline2D,
    OverlaySnapshot2D, Pose2D, RobotCommand, StepRecord, StereoPitchVerdict, StereoRigMode,
    StereoStepExt, TaskError,
};
use vg_runtime::{
    PartImages, PoseReachControl, PoseReachFrame, PoseReachPerceiver, PoseReachUpdate, WristImages,
};
use vg_sim::workcell::ResolvedCellPoses;
use vg_sim::{
    Cell, RayCache, RenderConfig, SceneShapeSpec, Workcell, observe_point_set_mode_a,
    project_target_points_with_calib, render_planar_image,
};
use vision_metrology::Image;

use crate::frame_sink::{EihFrameSink, RunOptions};
use crate::joint_limits::add_failures;
use crate::metrics::summarize_scenario;
use crate::pose_reach_host::PoseReachHost;
use crate::run_files::RunFiles;
use crate::runner::add_tool_miss;
use crate::scenarios::ScenarioConfig;
use crate::sim_loop::{LoopKernel, LoopMode, StepCtx, StepExtras, run_loop};
use crate::wall_clock::WallClock;
use crate::workcell::scenario_workcell;

mod draw;
mod monte_carlo;
mod score;
mod spec;

pub use draw::{PoseReachDraw, sample_draw};
pub use monte_carlo::{
    LawSummary, LawVariant, MonteCarloReport, Quantiles, TrialRecord, format_monte_carlo_markdown,
    run_pose_reach_monte_carlo, run_pose_reach_monte_carlo_with,
};
pub use score::{
    DetectionStats, PartDetection, PoseReachMetrics, PoseReachOutcome, PoseReachReport,
};
use score::{detection_stats, score_run};
pub use spec::{PartPoseBox, PartSpec, PoseReachSpec, PoseTolerance, StartPoseBox};

fn goal_polyline(goal: &[[f64; 2]]) -> OverlayPolyline2D {
    OverlayPolyline2D {
        label: "goal_features".to_owned(),
        points: goal.iter().map(|p| [p[0] as f32, p[1] as f32]).collect(),
        closed: true,
    }
}

/// Run one pose-reach scenario in the cell that `cfg` names. `cfg` must have the task `pose_reach`.
pub fn run_pose_reach(cfg: &ScenarioConfig) -> Result<PoseReachOutcome> {
    run_pose_reach_with(cfg.own_cell()?, cfg, RunOptions::default())
}

/// Same as [`run_pose_reach`] in `cell` and with [`RunOptions`] (e.g. a passive frame sink for every
/// tier B image fed to perception).
pub fn run_pose_reach_with(
    cell: &Cell,
    cfg: &ScenarioConfig,
    opts: RunOptions<'_>,
) -> Result<PoseReachOutcome> {
    if cfg.fidelity() == FidelityTier::SyntheticImage {
        run_with_sensor::<true>(cell, cfg, opts)
    } else {
        run_with_sensor::<false>(cell, cfg, opts)
    }
}

/// [`run_pose_reach`] for analytical scenarios (tier A) only; every other tier is refused. A program
/// that calls only this function contains neither the renderer nor the image processing (the book's
/// demos).
pub fn run_pose_reach_analytical(cfg: &ScenarioConfig) -> Result<PoseReachOutcome> {
    ensure!(
        cfg.fidelity() == FidelityTier::Analytical,
        "scenario `{}` is tier {}; this runner has only analytical observations (tier A)",
        cfg.id.slug(),
        cfg.fidelity().code()
    );
    run_with_sensor::<false>(cfg.own_cell()?, cfg, RunOptions::default())
}

/// `IMAGE`: the wrist or ceiling cameras deliver rendered images (tier B), not projected points.
fn run_with_sensor<const IMAGE: bool>(
    cell: &Cell,
    cfg: &ScenarioConfig,
    opts: RunOptions<'_>,
) -> Result<PoseReachOutcome> {
    let frame_sink = opts.frame_sink;
    let wants_images =
        frame_sink.is_some() || opts.step_sink.as_ref().is_some_and(|s| s.wants_images());
    let spec = cfg
        .pose_reach()
        .context("scenario has no pose-reach specification")?;
    let run_clock = WallClock::start();
    let files = RunFiles::for_run(cfg, opts.files, opts.workpieces)?;
    let cell = scenario_workcell(cell, cfg)?;
    let draw = sample_draw(spec, cfg.seed, &cell)?;
    // Sensor/actuator noise stream: independent of the draw and of the law.
    let rng = DeterministicRng::new(cfg.seed).fork(0x5E50_0002);
    let mode = PoseReachMode::<IMAGE>::new(cfg, spec, &cell, draw, wants_images)?;
    let q0 = mode.draw.initial_q.clone();
    let kernel = LoopKernel::new(cfg, &cell, files, rng, q0, run_clock);
    run_loop(kernel, mode, frame_sink, opts.step_sink)
}

/// `true` when every model point projects into the true eye-in-hand image.
type FovCheck = Box<dyn Fn(&Isometry3<f64>, &Isometry3<f64>) -> bool>;

/// The G1 pose-reach loop: measure the part (tier A projection or tier B perception,
/// mono or stereo), feed the guidance law (optionally through the target pose filter and
/// the FOV governor), and score the camera pose against the true part.
struct PoseReachMode<'a, const IMAGE: bool> {
    spec: &'a PoseReachSpec,
    part_plane: Isometry3<f64>,
    initial_part_pose: Pose2D,
    draw: PoseReachDraw,
    resolution: [u32; 2],
    eih_cache: Option<RayCache>,
    /// Noise of the views rendered only for a sink, so that watching a run cannot change it.
    sink_rng: DeterministicRng,
    wrist_caches: Option<(RayCache, RayCache)>,
    ceil_caches: Option<(RayCache, RayCache)>,
    scene: SceneShapeSpec,
    task: PoseReachTask,
    host: PoseReachHost,
    in_true_view: FovCheck,
    last_scored_seq: Option<u64>,
    detections: Vec<PartDetection>,
    total_frames: usize,
    lost_frames: usize,
    fov_exit_steps: usize,
    true_goal_at_start: Option<Isometry3<f64>>,
    // Per-step state.
    desired_true_cam: Isometry3<f64>,
    overlay: Option<OverlaySnapshot2D>,
    step_stereo: StereoStepExt,
}

fn stereo_rig_caches(rig: &vg_core::StereoRigCalibration) -> Result<(RayCache, RayCache)> {
    Ok((
        RayCache::build(&rig.left.params, rig.left.resolution)?,
        RayCache::build(&rig.right.params, rig.right.resolution)?,
    ))
}

impl<'a, const IMAGE: bool> PoseReachMode<'a, IMAGE> {
    fn new(
        cfg: &'a ScenarioConfig,
        spec: &'a PoseReachSpec,
        cell: &Workcell,
        draw: PoseReachDraw,
        has_sink: bool,
    ) -> Result<Self> {
        let assumed = cell.assumed_calibration();
        let true_cal = cell.true_calibration().inner();
        let true_eih = true_cal.wrist_camera()?;
        let true_eih_model = CalibrationBridge::to_calib_camera(&true_eih.params)?;
        let resolution = true_eih.resolution;
        let eih_cache = if IMAGE
            && (cfg.stereo_rig == StereoRigMode::Mono
                || (cfg.stereo_rig == StereoRigMode::CeilingStereo && has_sink))
        {
            Some(RayCache::build(&true_eih.params, resolution)?)
        } else {
            None
        };
        let wrist_caches = if IMAGE
            && matches!(
                cfg.stereo_rig,
                StereoRigMode::WristStereo | StereoRigMode::DualStereo
            ) {
            Some(stereo_rig_caches(true_cal.wrist_stereo()?)?)
        } else {
            None
        };
        let ceil_caches = if IMAGE
            && matches!(
                cfg.stereo_rig,
                StereoRigMode::CeilingStereo | StereoRigMode::DualStereo
            ) {
            Some(stereo_rig_caches(true_cal.external_stereo()?)?)
        } else {
            None
        };

        let task = spec.task();
        let control = PoseReachControl {
            law: spec.law,
            laws: GuidanceConfig {
                look_then_move: spec.look_then_move,
                pbvs: spec.pbvs,
                ibvs: spec.ibvs,
                hybrid: spec.hybrid,
            },
            filter: spec.estimator_applied().then_some(spec.filter),
            fov_governor: spec.fov_governor,
        };
        // Without images the run needs no part model and must not contain the image processing.
        let perceiver = IMAGE
            .then(|| PoseReachPerceiver::new(assumed.clone(), spec.part.model(), spec.perception))
            .transpose()?;
        let (dt_s, q0) = (cfg.dt_s, &draw.initial_q);
        let host = PoseReachHost::new(cell, dt_s, q0, task.clone(), control, perceiver)?;
        let features = task.feature_points_m.clone();
        let in_true_view: FovCheck = Box::new(move |world_se3_cam, world_se3_part| {
            project_target_points_with_calib(
                &true_eih_model,
                resolution,
                world_se3_cam,
                world_se3_part,
                &features,
                0.0,
            )
            .is_some()
        });

        Ok(Self {
            spec,
            part_plane: cfg.table_se3_part_plane(),
            initial_part_pose: draw.part_pose(),
            draw,
            resolution,
            eih_cache,
            sink_rng: DeterministicRng::new(cfg.seed).fork(0x5E50_0003),
            wrist_caches,
            ceil_caches,
            scene: SceneShapeSpec::single(spec.part.shape()),
            task,
            host,
            in_true_view,
            last_scored_seq: None,
            detections: Vec::new(),
            total_frames: 0,
            lost_frames: 0,
            fov_exit_steps: 0,
            true_goal_at_start: None,
            desired_true_cam: Isometry3::identity(),
            overlay: None,
            step_stereo: StereoStepExt::default(),
        })
    }

    /// The image of a camera at the true pose `world_se3_cam`.
    fn render(
        &self,
        cell: &Workcell,
        s: &StepCtx,
        render_cfg: &RenderConfig,
        (cache, world_se3_cam): (&RayCache, &Isometry3<f64>),
        rng: &mut DeterministicRng,
    ) -> Image<u8> {
        render_planar_image(
            cache,
            cell.render_context(),
            world_se3_cam,
            &s.true_world_se3_object,
            &self.scene,
            render_cfg,
            rng,
        )
    }

    /// The images of the left and the right eye of the wrist pair, or of the one above the cell.
    fn render_pair(
        &self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        render_cfg: &RenderConfig,
        ceiling: bool,
    ) -> Result<[Image<u8>; 2]> {
        let (caches, true_pair) = if ceiling {
            (&self.ceil_caches, &s.poses.world_se3_cam_ext_stereo)
        } else {
            (&self.wrist_caches, &s.poses.world_se3_cam_eih_stereo)
        };
        let missing = "the cell has no such stereo pair";
        let caches = caches.as_ref().context(missing)?;
        let eyes = true_pair.as_ref().context(missing)?;
        let left = self.render(k.cell, s, render_cfg, (&caches.0, &eyes.0), &mut k.rng);
        let right = self.render(k.cell, s, render_cfg, (&caches.1, &eyes.1), &mut k.rng);
        Ok([left, right])
    }

    /// Tier B: render the cameras of the run and have the part measured. `world_se3_camera` is the pose
    /// of the wrist camera at the time stamp, as the guide has it.
    fn observe_image(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        world_se3_camera: Isometry3<f64>,
        mut sink: Option<&mut dyn EihFrameSink>,
    ) -> Result<PoseReachUpdate> {
        let (cfg, t_sim) = (k.cfg, s.t_sim);
        let occluded = cfg
            .render_occlusion_window
            .is_some_and(|(s, e)| t_sim >= s && t_sim <= e);
        let render_cfg = RenderConfig {
            occlusion_rect_px: if occluded {
                Some([0, 0, self.resolution[0], self.resolution[1]])
            } else {
                cfg.render.occlusion_rect_px
            },
            ..cfg.render.clone()
        };
        let measure = |images: PartImages<'_>| {
            let frame = PoseReachFrame {
                capture_time_s: s.cap_stamp_s,
                world_se3_camera,
                images,
            };
            let update = self.host.perceive(&frame)?;
            update.context("the run has no perceiver")
        };
        let mut show = |image: &Image<u8>| {
            if let Some(sink) = sink.as_mut() {
                sink.on_eih_frame(s.step_idx, t_sim, image);
            }
        };
        let rig = cfg.stereo_rig;
        let eih = self.eih_cache.as_ref();
        let eih = eih.map(|cache| (cache, &s.poses.world_se3_cam_eih));
        let mut update = None;
        if rig == StereoRigMode::Mono {
            let camera = eih.context("the run has no wrist camera")?;
            let image = self.render(k.cell, s, &render_cfg, camera, &mut k.rng);
            show(&image);
            update = Some(measure(PartImages::Wrist(WristImages::One(&image)))?);
        } else {
            self.step_stereo.stereo_pitch_check = Some(StereoPitchVerdict::NotChecked);
        }
        if rig.has_wrist_stereo() {
            let [left, right] = self.render_pair(k, s, &render_cfg, false)?;
            show(&left);
            update = Some(measure(PartImages::Wrist(WristImages::Pair {
                left: &left,
                right: &right,
                world_se3_eyes: self.host.guide().stereo_poses_at(s.cap_stamp_s)?.value,
            }))?);
        }
        let seen = |update: &PoseReachUpdate| update.observation.status.is_usable();
        if rig.has_ceiling_stereo() && !update.as_ref().is_some_and(seen) {
            let [left, right] = self.render_pair(k, s, &render_cfg, true)?;
            update = Some(measure(PartImages::FixedPair {
                left: &left,
                right: &right,
            })?);
            // The run does not use the view of the wrist camera: it is rendered only for a sink, with
            // noise from a stream of its own.
            if let Some(camera) = eih {
                let mut rng = self.sink_rng.clone();
                show(&self.render(k.cell, s, &render_cfg, camera, &mut rng));
                self.sink_rng = rng;
            }
        }
        update.context("the run has no camera")
    }

    /// Tier A: the points of the part in the true wrist camera, with noise.
    fn observe_points(
        &self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        world_se3_camera: Isometry3<f64>,
    ) -> Result<PoseReachUpdate> {
        let (status, _, points) = observe_point_set_mode_a(
            k.cell.true_calibration(),
            &s.poses.world_se3_cam_eih,
            &s.true_world_se3_object,
            &self.task.feature_points_m,
            &[],
            k.cfg.timing.pixel_noise_std_px,
            &mut k.rng,
        )?;
        let t_s = s.cap_stamp_s;
        let Some(points) = points else {
            let why = "a point of the part is outside the image".to_owned();
            return Ok(PoseReachUpdate::not_measured(
                t_s,
                world_se3_camera,
                status,
                why,
            ));
        };
        let pixels = points.observed_pixels;
        let overlay = OverlaySnapshot2D {
            width: self.resolution[0],
            height: self.resolution[1],
            polylines: Vec::new(),
            points: pixels
                .iter()
                .map(|p| OverlayPoint2D {
                    u: p[0] as f32,
                    v: p[1] as f32,
                    valid: true,
                })
                .collect(),
        };
        let mut update =
            PoseReachUpdate::measured(t_s, world_se3_camera, points.object_points_m, pixels);
        update.overlay = Some(overlay);
        Ok(update)
    }
}

impl<const IMAGE: bool> LoopMode for PoseReachMode<'_, IMAGE> {
    type Outcome = PoseReachOutcome;

    fn true_world_se3_object(
        &self,
        k: &LoopKernel<'_>,
        poses: &ResolvedCellPoses,
        t_sim: f64,
    ) -> Isometry3<f64> {
        poses.world_se3_table
            * self.part_plane
            * k.cfg
                .object_motion
                .table_se3_object(&self.initial_part_pose, t_sim)
    }

    fn begin_step(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        self.host.push_robot_state(s.t_sim, &k.q)?;
        self.desired_true_cam = s.true_world_se3_object * self.task.part_se3_cam_goal;
        self.true_goal_at_start.get_or_insert(self.desired_true_cam);
        Ok(())
    }

    fn capture(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        sink: Option<&mut dyn EihFrameSink>,
    ) -> Result<()> {
        self.total_frames += 1;
        // Without a pose for its time stamp an image cannot be used.
        let Ok(pose) = self.host.guide().camera_pose_at(s.cap_stamp_s) else {
            return Ok(());
        };
        let mut update = if IMAGE {
            self.observe_image(k, s, pose.value, sink)?
        } else {
            self.observe_points(k, s, pose.value)?
        };
        self.overlay = update.overlay.take();
        if let Some(overlay) = &mut self.overlay {
            let goal = goal_polyline(self.host.guide().goal_pixels());
            overlay.polylines.push(goal);
        }
        self.host.send(s.t_sim, &k.cfg.timing, &mut k.rng, update);
        Ok(())
    }

    fn deliver(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        self.host.deliver(s.t_sim)?;

        // Score each delivered measurement once against the true part pose at its capture
        // time. This never reaches the law.
        let assumed = k.cell.assumed_calibration();
        if let Some(env) = self.host.guide().newest_observation()
            && self.last_scored_seq != Some(env.seq)
        {
            self.last_scored_seq = Some(env.seq);
            // Lost to perception (part clipped or not found) or to transport (dropout).
            if !env.status.is_usable() || env.payload.is_none() {
                self.lost_frames += 1;
            }
            if env.status.is_usable()
                && let Some(obs) = env.payload.as_ref()
                && let Some(world_se3_part) = estimate_world_se3_object(env, obs, assumed)?
            {
                let detected = assumed.world_se3_table()?.inverse() * world_se3_part;
                let truth = self.part_plane
                    * k.cfg
                        .object_motion
                        .table_se3_object(&self.initial_part_pose, env.capture_time_s);
                self.detections
                    .push(PartDetection::new(env.capture_time_s, &detected, &truth));
            }
        }
        Ok(())
    }

    fn control(&mut self, _k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<RobotCommand> {
        self.host.command(s.t_sim)
    }

    fn score(
        &mut self,
        _k: &LoopKernel<'_>,
        s: &StepCtx,
        _command: &RobotCommand,
    ) -> Result<StepExtras> {
        let observation = self.host.summary(s.t_sim);

        // Ground-truth scoring: achieved camera pose relative to the true part.
        let cam_err = self.desired_true_cam.inverse() * s.poses.world_se3_cam_eih;
        let pos_mm = m_to_mm(cam_err.translation.vector.norm());
        let rot_deg = cam_err.rotation.angle().to_degrees();
        let x_axis = cam_err.rotation * Vector3::x();
        let tol = &self.spec.tolerance;
        let error = TaskError {
            cross_track_mm: Some(m_to_mm(cam_err.translation.vector.y)),
            along_track_mm: m_to_mm(cam_err.translation.vector.x),
            standoff_mm: Some(-m_to_mm(cam_err.translation.vector.z)),
            yaw_deg: Some(x_axis.y.atan2(x_axis.x).to_degrees()),
            pose_pos_mm: Some(pos_mm),
            pose_rot_deg: Some(rot_deg),
            tilt_along_deg: None,
            tilt_across_deg: None,
            progress_frac: Some(if pos_mm <= tol.pos_mm && rot_deg <= tol.rot_deg {
                1.0
            } else {
                0.0
            }),
        };
        if !(self.in_true_view)(&s.poses.world_se3_cam_eih, &s.true_world_se3_object) {
            self.fov_exit_steps += 1;
        }
        Ok(StepExtras {
            overlay: self.overlay.take(),
            stereo: std::mem::take(&mut self.step_stereo),
            ..StepExtras::new(observation, error)
        })
    }

    fn finish(self, k: LoopKernel<'_>, steps: Vec<StepRecord>) -> Result<PoseReachOutcome> {
        let cfg = k.cfg;
        let spec = self.spec;
        let metrics = score_run(
            &steps,
            &spec.tolerance,
            self.lost_frames,
            self.total_frames,
            self.fov_exit_steps,
        );
        let mut summary = summarize_scenario(&steps, k.total_wall_ms(), cfg);
        add_failures(&mut summary, metrics.failure_reasons.iter().cloned());
        summary.settling_time_s = metrics.time_to_converge_s;
        add_tool_miss(&mut summary, k.cell, &self.task.part_se3_cam_goal, &steps);

        let report = PoseReachReport {
            scenario: cfg.id.slug().to_owned(),
            fidelity: cfg.fidelity(),
            seed: cfg.seed,
            law: spec.law,
            law_label: spec.law.label().to_owned(),
            use_estimator: spec.use_estimator,
            estimator_applied: spec.estimator_applied(),
            part_se3_cam_goal: self.task.part_se3_cam_goal,
            true_world_se3_cam_goal: self.true_goal_at_start.unwrap_or_else(Isometry3::identity),
            tolerance: spec.tolerance,
            feature_points_m: self.task.feature_points_m,
            goal_pixels: self.host.guide().goal_pixels().to_vec(),
            part_outline_mm: spec.part.outline_mm(),
            draw: self.draw,
            detection: detection_stats(&self.detections),
            metrics,
            time_s: steps.iter().map(|s| s.sim_time_s).collect(),
            pos_err_mm: steps.iter().filter_map(|s| s.error.pose_pos_mm).collect(),
            rot_err_deg: steps.iter().filter_map(|s| s.error.pose_rot_deg).collect(),
        };
        let log = k.experiment_log(steps, summary, Vec::new())?;
        Ok(PoseReachOutcome { log, report })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A wrong setting of the measurement must end the run, whichever camera measures: it would
    /// otherwise look as if the part were lost in every image.
    #[test]
    fn a_measurement_that_cannot_run_ends_the_run() {
        for rig in [
            StereoRigMode::Mono,
            StereoRigMode::WristStereo,
            StereoRigMode::CeilingStereo,
            StereoRigMode::DualStereo,
        ] {
            let mut cfg = ScenarioConfig::preset(crate::scenarios::ScenarioId::G1PoseReachNominal);
            cfg.duration_s = 0.1;
            cfg.stereo_rig = rig;
            let mut spec = cfg.pose_reach().unwrap().clone();
            spec.perception.rdp_eps_px = f32::NAN;
            let cell = scenario_workcell(Cell::built_in(), &cfg).unwrap();
            let draw = sample_draw(&spec, cfg.seed, &cell).unwrap();
            let files = RunFiles::for_run(&cfg, None, None).unwrap();
            let mode = PoseReachMode::<true>::new(&cfg, &spec, &cell, draw, false).unwrap();
            let (q0, rng) = (mode.draw.initial_q.clone(), DeterministicRng::new(cfg.seed));
            let kernel = LoopKernel::new(&cfg, &cell, files, rng, q0, WallClock::start());
            let Err(error) = run_loop(kernel, mode, None, None) else {
                panic!("{rig:?} ran with a wrong setting");
            };
            assert!(error.to_string().contains("epsilon"), "{rig:?}: {error:#}");
        }
    }
}
