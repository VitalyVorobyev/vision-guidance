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
//! - **Law.** `vg_control::GuidanceLaw`, optionally fed through `vg_control::TargetPoseFilter`.
//! - **Scoring.** Ground truth is used here and only here: the achieved camera pose relative
//!   to the true part pose, path length, speed, field-of-view exits and saturation.
//!
//! The draw of part and start pose and all noise streams depend only on the seed, never on
//! the law, so different laws run under identical conditions.

use anyhow::{Context, Result, ensure};
use nalgebra::{Isometry3, Point3, Vector3};
use vg_control::{
    FovReferenceGovernor, GuidanceConfig, GuidanceLaw, PoseReachTask, TargetPoseFilter,
    build_guidance_law, estimate_world_se3_object, face_normal_cam,
};
use vg_core::frames::m_to_mm;
use vg_core::{
    AssumedCalibration, CalibrationBridge, DeterministicRng, FidelityTier, ObservationEnvelope,
    ObservationStatus, OverlayPoint2D, OverlayPolyline2D, OverlaySnapshot2D, PointSetObservation,
    Pose2D, RobotCommand, StepRecord, StereoPitchVerdict, StereoRigMode, StereoStepExt, TaskError,
};
use vg_perception::{
    PartModel, PartPoseConfig, PerceptionError, StereoPartPoseConfig, StereoPartPoseMeasurement,
    measure_part_pose, measure_stereo_part_pose,
};
use vg_sim::workcell::ResolvedCellPoses;
use vg_sim::{
    Cell, RayCache, RenderConfig, SceneShapeSpec, Workcell, observe_point_set_mode_a,
    project_target_points_with_calib, render_planar_image,
};

use crate::frame_sink::{EihFrameSink, RunOptions};
use crate::joint_limits::add_failures;
use crate::metrics::summarize_scenario;
use crate::run_files::RunFiles;
use crate::runner::add_tool_miss;
use crate::scenarios::ScenarioConfig;
use crate::sim_loop::{
    Capture, LoopKernel, LoopMode, ObsChannel, StepCtx, StepExtras, base_summary, run_loop,
};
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

fn point_overlay(resolution: [u32; 2], obs: &[[f64; 2]], goal: &[[f64; 2]]) -> OverlaySnapshot2D {
    OverlaySnapshot2D {
        width: resolution[0],
        height: resolution[1],
        polylines: vec![goal_polyline(goal)],
        points: obs
            .iter()
            .map(|p| OverlayPoint2D {
                u: p[0] as f32,
                v: p[1] as f32,
                valid: true,
            })
            .collect(),
    }
}

struct ProjectedPartFeatures {
    pixels: Vec<[f64; 2]>,
    depths_m: Vec<f64>,
    normal_cam: [f64; 3],
}

fn project_measured_part_into_eih(
    assumed: &AssumedCalibration,
    assumed_cam_now: &Isometry3<f64>,
    world_se3_part: &Isometry3<f64>,
    object_points_m: &[[f64; 3]],
) -> Result<Option<ProjectedPartFeatures>> {
    let cam = CalibrationBridge::to_calib_camera(&assumed.wrist_camera()?.params)?;
    let cam_se3_part = assumed_cam_now.inverse() * world_se3_part;
    let mut pixels = Vec::with_capacity(object_points_m.len());
    let mut depths_m = Vec::with_capacity(object_points_m.len());
    for &[x, y, z] in object_points_m {
        let p = cam_se3_part * Point3::new(x, y, z);
        if p.z <= 1e-3 {
            return Ok(None);
        }
        let Some(px) = cam.project_point(&p) else {
            return Ok(None);
        };
        pixels.push([px.x, px.y]);
        depths_m.push(p.z);
    }
    Ok(Some(ProjectedPartFeatures {
        pixels,
        depths_m,
        normal_cam: face_normal_cam(&cam_se3_part, object_points_m),
    }))
}

#[allow(clippy::too_many_arguments)]
fn measure_stereo_observation(
    m: &StereoPartPoseMeasurement,
    assumed: &AssumedCalibration,
    assumed_cam_now: &Isometry3<f64>,
    task: &PoseReachTask,
    resolution: [u32; 2],
    goal_pixels: &[[f64; 2]],
    max_residual_rms_mm: f64,
) -> Result<(
    ObservationStatus,
    f64,
    Option<PointSetObservation>,
    Option<OverlaySnapshot2D>,
)> {
    let Some(projected) = project_measured_part_into_eih(
        assumed,
        assumed_cam_now,
        &m.world_se3_part,
        &task.feature_points_m,
    )?
    else {
        return Ok((ObservationStatus::OutOfView, 0.0, None, None));
    };
    let support = m.support_left.min(m.support_right);
    let quality = (support * (1.0 - m.residual_rms_mm / max_residual_rms_mm)).clamp(0.0, 1.0);
    let overlay = point_overlay(resolution, &projected.pixels, goal_pixels);
    Ok((
        ObservationStatus::Valid,
        quality,
        Some(PointSetObservation {
            object_points_m: task.feature_points_m.clone(),
            observed_pixels: projected.pixels,
            goal_pixels: goal_pixels.to_vec(),
            feature_depths_m: Some(projected.depths_m),
            surface_normal_cam: Some(projected.normal_cam),
        }),
        Some(overlay),
    ))
}

#[allow(clippy::too_many_arguments)]
fn sample_stereo_rig_pose(
    caches: &(RayCache, RayCache),
    rig: &vg_core::StereoRigCalibration,
    pose_left: &Isometry3<f64>,
    pose_right: &Isometry3<f64>,
    assumed_left: &Isometry3<f64>,
    render_ctx: &vg_sim::CellRenderContext,
    true_world_se3_part: &Isometry3<f64>,
    scene: &SceneShapeSpec,
    render_cfg: &RenderConfig,
    part_model: &PartModel,
    stereo_cfg: &StereoPartPoseConfig,
    rng: &mut DeterministicRng,
) -> (
    std::result::Result<StereoPartPoseMeasurement, PerceptionError>,
    vision_metrology::Image<u8>,
) {
    let img_l = render_planar_image(
        &caches.0,
        render_ctx,
        pose_left,
        true_world_se3_part,
        scene,
        render_cfg,
        rng,
    );
    let img_r = render_planar_image(
        &caches.1,
        render_ctx,
        pose_right,
        true_world_se3_part,
        scene,
        render_cfg,
        rng,
    );
    let meas = measure_stereo_part_pose(&img_l, &img_r, part_model, rig, assumed_left, stereo_cfg);
    (meas, img_l)
}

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

/// Measurement of one frame: status, quality and the point-set payload.
type PartObservation = (ObservationStatus, f64, Option<PointSetObservation>);

/// The observation of an image that gave no measurement: a lost frame, never a substitute
/// measurement.
///
/// # Errors
/// `why`, if the measurement cannot run with this calibration or these settings.
fn unmeasured(why: PerceptionError) -> Result<PartObservation> {
    match why {
        why if why.is_wrong_setup() => Err(why.into()),
        PerceptionError::OutOfView(_) => Ok((ObservationStatus::OutOfView, 0.0, None)),
        _ => Ok((ObservationStatus::Lost, 0.0, None)),
    }
}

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
    part_model: PartModel,
    task: PoseReachTask,
    goal_pixels: Vec<[f64; 2]>,
    law: Box<dyn GuidanceLaw>,
    fov_governor: FovReferenceGovernor,
    filter: Option<TargetPoseFilter>,
    max_stale_s: f64,
    in_true_view: FovCheck,
    channel: ObsChannel<PointSetObservation>,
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
    predicted: Option<ObservationEnvelope<PointSetObservation>>,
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
        let goal_pixels = task
            .goal_pixels(assumed)?
            .context("goal view does not contain all model points")?;
        let law: Box<dyn GuidanceLaw> = build_guidance_law(
            spec.law,
            &task,
            &GuidanceConfig {
                look_then_move: spec.look_then_move,
                pbvs: spec.pbvs,
                ibvs: spec.ibvs,
                hybrid: spec.hybrid,
            },
        );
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
            part_model: spec.part.model(),
            task,
            goal_pixels,
            law,
            fov_governor: FovReferenceGovernor::new(spec.fov_governor),
            filter: spec
                .estimator_applied()
                .then(|| TargetPoseFilter::new(spec.filter)),
            max_stale_s: spec.pbvs.safety.max_stale_s,
            in_true_view,
            channel: ObsChannel::new(),
            last_scored_seq: None,
            detections: Vec::new(),
            total_frames: 0,
            lost_frames: 0,
            fov_exit_steps: 0,
            true_goal_at_start: None,
            desired_true_cam: Isometry3::identity(),
            overlay: None,
            step_stereo: StereoStepExt::default(),
            predicted: None,
        })
    }

    /// Render the wrist (`ceiling == false`) or ceiling stereo pair and measure the part.
    fn sample_stereo(
        &self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        render_cfg: &RenderConfig,
        ceiling: bool,
    ) -> Result<(
        std::result::Result<StereoPartPoseMeasurement, PerceptionError>,
        vision_metrology::Image<u8>,
    )> {
        let cell = k.cell;
        let assumed = cell.assumed_calibration().inner();
        let (caches, rig, assumed_left, true_pair, stereo_cfg) = if ceiling {
            (
                self.ceil_caches
                    .as_ref()
                    .context("ceiling caches missing")?,
                assumed.external_stereo()?,
                cell.assumed_world_se3_cam_ext_stereo(),
                s.poses.world_se3_cam_ext_stereo,
                StereoPartPoseConfig {
                    part_pose: PartPoseConfig {
                        max_scale_deviation: 0.40,
                        ..self.spec.perception
                    },
                    z_max_m: 1.80,
                    pixel_sigma_px: assumed.uncertainty.pixel_noise_floor_px,
                    ..StereoPartPoseConfig::default()
                },
            )
        } else {
            (
                self.wrist_caches.as_ref().context("wrist caches missing")?,
                assumed.wrist_stereo()?,
                cell.assumed_world_se3_cam_eih_stereo(&s.cap_q),
                s.poses.world_se3_cam_eih_stereo,
                StereoPartPoseConfig {
                    part_pose: PartPoseConfig {
                        max_scale_deviation: 0.35,
                        ..self.spec.perception
                    },
                    pixel_sigma_px: assumed.uncertainty.pixel_noise_floor_px,
                    ..StereoPartPoseConfig::default()
                },
            )
        };
        let missing = "the cell has no such stereo pair";
        let (assumed_left, _) = assumed_left.context(missing)?;
        let (pose_left, pose_right) = true_pair.context(missing)?;
        Ok(sample_stereo_rig_pose(
            caches,
            rig,
            &pose_left,
            &pose_right,
            &assumed_left,
            cell.render_context(),
            &s.true_world_se3_object,
            &self.scene,
            render_cfg,
            &self.part_model,
            &stereo_cfg,
            &mut k.rng,
        ))
    }

    /// Stereo measurement of the wrist or ceiling pair; sets the step overlay. The pitch of the
    /// pair is not checked on this path.
    fn stereo_observation(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        meas: std::result::Result<StereoPartPoseMeasurement, PerceptionError>,
    ) -> Result<PartObservation> {
        self.step_stereo.stereo_pitch_check = Some(StereoPitchVerdict::NotChecked);
        match meas {
            Ok(m) => {
                let (st, qv, obs, ov) = measure_stereo_observation(
                    &m,
                    k.cell.assumed_calibration(),
                    &s.assumed_cam_cap,
                    &self.task,
                    self.resolution,
                    &self.goal_pixels,
                    self.spec.perception.max_residual_rms_mm,
                )?;
                self.overlay = ov;
                Ok((st, qv, obs))
            }
            Err(why) => unmeasured(why),
        }
    }

    /// Tier B mono: render the eye-in-hand image and register the part outline.
    fn observe_mono(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        render_cfg: &RenderConfig,
        sink: Option<&mut dyn EihFrameSink>,
    ) -> Result<PartObservation> {
        let cell = k.cell;
        let cache = self.eih_cache.as_ref().context("mono eih cache missing")?;
        let image = render_planar_image(
            cache,
            cell.render_context(),
            &s.poses.world_se3_cam_eih,
            &s.true_world_se3_object,
            &self.scene,
            render_cfg,
            &mut k.rng,
        );
        if let Some(sink) = sink {
            sink.on_eih_frame(s.step_idx, s.t_sim, &image);
        }
        match measure_part_pose(
            &image,
            &self.part_model,
            cell.assumed_calibration(),
            &s.assumed_cam_cap,
            &self.spec.perception,
        ) {
            Ok(m) => {
                let mut ov = m.overlay;
                ov.polylines.push(goal_polyline(&self.goal_pixels));
                self.overlay = Some(ov);
                let quality = (m.support
                    * (1.0 - m.residual_rms_mm / self.spec.perception.max_residual_rms_mm))
                    .clamp(0.0, 1.0);
                Ok((
                    ObservationStatus::Valid,
                    quality,
                    Some(PointSetObservation {
                        object_points_m: self.task.feature_points_m.clone(),
                        observed_pixels: m.feature_pixels,
                        goal_pixels: self.goal_pixels.clone(),
                        feature_depths_m: None,
                        surface_normal_cam: None,
                    }),
                ))
            }
            Err(why) => unmeasured(why),
        }
    }

    /// Tier B: render the configured rig and measure the part pose.
    fn observe_image(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        sink: Option<&mut dyn EihFrameSink>,
    ) -> Result<PartObservation> {
        let cfg = k.cfg;
        let t_sim = s.t_sim;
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
        match cfg.stereo_rig {
            StereoRigMode::Mono => self.observe_mono(k, s, &render_cfg, sink),
            StereoRigMode::WristStereo => {
                let (meas, img_l) = self.sample_stereo(k, s, &render_cfg, false)?;
                if let Some(sink) = sink {
                    sink.on_eih_frame(s.step_idx, t_sim, &img_l);
                }
                self.stereo_observation(k, s, meas)
            }
            StereoRigMode::CeilingStereo => {
                let (meas, _) = self.sample_stereo(k, s, &render_cfg, true)?;
                // The sink still sees the wrist view, which the run itself does not use: render
                // it only when a sink is attached, with noise from the sink's own stream.
                if let (Some(sink), Some(sink_cache)) = (sink, self.eih_cache.as_ref()) {
                    let eih_vis = render_planar_image(
                        sink_cache,
                        k.cell.render_context(),
                        &s.poses.world_se3_cam_eih,
                        &s.true_world_se3_object,
                        &self.scene,
                        &render_cfg,
                        &mut self.sink_rng,
                    );
                    sink.on_eih_frame(s.step_idx, t_sim, &eih_vis);
                }
                self.stereo_observation(k, s, meas)
            }
            StereoRigMode::DualStereo => {
                let (w_meas, img_wl) = self.sample_stereo(k, s, &render_cfg, false)?;
                if let Some(sink) = sink {
                    sink.on_eih_frame(s.step_idx, t_sim, &img_wl);
                }
                if w_meas.as_ref().is_err_and(|why| !why.is_wrong_setup()) {
                    let (c_meas, _) = self.sample_stereo(k, s, &render_cfg, true)?;
                    self.stereo_observation(k, s, c_meas)
                } else {
                    self.stereo_observation(k, s, w_meas)
                }
            }
        }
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

    fn begin_step(&mut self, _k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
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
        let (status, quality, payload) = if IMAGE {
            self.observe_image(k, s, sink)?
        } else {
            let out = observe_point_set_mode_a(
                k.cell.true_calibration(),
                &s.poses.world_se3_cam_eih,
                &s.true_world_se3_object,
                &self.task.feature_points_m,
                &self.goal_pixels,
                k.cfg.timing.pixel_noise_std_px,
                &mut k.rng,
            )?;
            if let Some(p) = out.2.as_ref() {
                self.overlay = Some(point_overlay(
                    self.resolution,
                    &p.observed_pixels,
                    &self.goal_pixels,
                ));
            }
            out
        };
        k.push(&mut self.channel, Capture::eih(s, status, quality, payload));
        Ok(())
    }

    fn deliver(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        self.channel.poll(s.t_sim);

        // Score each delivered measurement once against the true part pose at its capture
        // time. This never reaches the law.
        let assumed = k.cell.assumed_calibration();
        if let Some(env) = self.channel.latest()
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

    fn control(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<RobotCommand> {
        let assumed = k.cell.assumed_calibration();
        let robot = k.cell.robot();
        self.predicted = match self.filter.as_mut() {
            Some(f) => f.step(s.t_sim, self.channel.latest(), assumed, &s.assumed_cam_now)?,
            None => None,
        };
        let law_input = self.predicted.as_ref().or(self.channel.latest());
        let raw_command = self.law.step(s.t_sim, robot, &k.q, assumed, law_input)?;
        let command = self
            .fov_governor
            .govern(robot, &k.q, assumed, law_input, raw_command)?;
        let newest = self.channel.latest();
        let predicted = self
            .filter
            .as_ref()
            .is_some_and(|f| f.is_predicting(newest));
        // The governor can make a hold of a motion, and the law has not seen that. Nor can it see
        // that the filter bridges a lost image.
        Ok(self.law.judge(s.t_sim, command, predicted))
    }

    fn score(
        &mut self,
        _k: &LoopKernel<'_>,
        s: &StepCtx,
        _command: &RobotCommand,
    ) -> Result<StepExtras> {
        let mut observation = match self.predicted.as_ref() {
            Some(p) => base_summary(s.t_sim, Some(p), self.max_stale_s),
            None => self.channel.summary(s.t_sim, self.max_stale_s),
        };
        observation.is_predicted = self.predicted.is_some();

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
            goal_pixels: self.goal_pixels,
            part_outline_mm: self.part_model.outline_mm,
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
    use nalgebra::{Translation3, UnitQuaternion};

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

    /// What the image does not show is a status, and what the calibration lacks is an error.
    #[test]
    fn only_what_the_image_does_not_show_is_a_status() {
        let why = || "test".to_owned();
        let status = |e| unmeasured(e).map(|(status, ..)| status);
        assert_eq!(
            status(PerceptionError::NoValidFeature(why())).unwrap(),
            ObservationStatus::Lost
        );
        assert_eq!(
            status(PerceptionError::OutOfView(why())).unwrap(),
            ObservationStatus::OutOfView
        );
        let missing = vg_core::MissingRole {
            role: vg_core::CalibrationRole::Table,
        };
        let error = status(missing.into()).unwrap_err();
        assert_eq!(error.to_string(), "the calibration has no table");
    }

    /// A face 0.1 m beside the optical axis at 0.4 m depth whose normal points a little away from the
    /// image plane (n.z = 0.1). The camera sees its front, so the normal is that of the part.
    #[test]
    fn the_normal_of_a_face_seen_at_a_flat_angle_points_to_the_camera() {
        let part = Isometry3::from_parts(
            Translation3::new(0.1, 0.0, 0.4),
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), -0.1_f64.acos()),
        );
        let points = [[-0.02, -0.02, 0.0], [0.02, -0.02, 0.0], [0.0, 0.02, 0.0]];
        let assumed = AssumedCalibration::new(Cell::built_in().assumed_calibration().unwrap());
        let seen = project_measured_part_into_eih(&assumed, &Isometry3::identity(), &part, &points)
            .unwrap()
            .unwrap();
        let normal = part.rotation * Vector3::z();
        let agreement = normal.dot(&Vector3::from_row_slice(&seen.normal_cam));
        assert!((agreement - 1.0).abs() < 1e-9, "{agreement}");
    }
}
