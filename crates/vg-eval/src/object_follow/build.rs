//! Building the loop mode for one run (its follower, perception state and the G8 static camera
//! or G9 scene stage it uses), the object's true motion, and the camera frame rendered at
//! the true pose.

use std::sync::Arc;

use anyhow::Result;
use nalgebra::{Isometry3, Vector3};
use vg_control::{ObjectFollowController, ObjectFollowTask};
use vg_core::{CameraProjection, ObjectModel};
use vg_sim::{
    MeshRenderConfig, Motion6Dof, RayCache, Workcell, render_mesh_scene, robot_occluders,
};
use vision_metrology::Image;

use crate::object_scene::{PlacedDistractor, SceneLayout, mesh_scene};
use crate::scenarios::ScenarioConfig;
use crate::sim_loop::{LoopKernel, ObsChannel, Stage as TimedStage, StepCtx};
use crate::static_camera::{OcclusionScore, StaticCameraError};

use super::setup::start_q_for_model;
use super::{
    FollowFrameCounts, FollowOccluder, ObjectFollowMode, ObjectFollowSpec, PerceptionState,
    SceneState, Stage, StaticState,
};

/// Share of the model footprint the FOV governor keeps in view.
const FOV_FOOTPRINT_FRACTION: f64 = 0.6;

impl<'a> ObjectFollowMode<'a> {
    pub(super) fn new(
        cfg: &'a ScenarioConfig,
        spec: &'a ObjectFollowSpec,
        cell: &Workcell,
        motion: Motion6Dof,
        model: Arc<ObjectModel>,
        layout: Option<SceneLayout>,
        distractors: Vec<PlacedDistractor>,
    ) -> Result<Self> {
        let symmetry = model.symmetry_transforms();
        let object_se3_cam_goal = spec.goal.object_se3_cam(&model);
        let true_eih = cell.true_calibration().inner().wrist_camera()?.clone();
        let cache = RayCache::build(&true_eih.params, true_eih.resolution)?;
        let render_cfg = MeshRenderConfig {
            threads: spec.render_threads,
            ..MeshRenderConfig::from_render_config(&cfg.render, 0.0)?
        };
        // Points that must stay in view: the model's central area (60 % of its footprint at
        // mid height) and its centre. The full footprint corners would keep the governor
        // retreating from a goal framed tightly around the object.
        let (lo, hi) = model.bounds();
        let c = model.center_obj_m().coords;
        let half = (hi - lo) * 0.5 * FOV_FOOTPRINT_FRACTION;
        let fov_points_obj_m = vec![
            Vector3::new(c.x - half.x, c.y - half.y, c.z),
            Vector3::new(c.x + half.x, c.y - half.y, c.z),
            Vector3::new(c.x + half.x, c.y + half.y, c.z),
            Vector3::new(c.x - half.x, c.y + half.y, c.z),
            c,
        ];
        let stat = match &spec.static_camera {
            None => None,
            Some(sc) => {
                let true_cal = cell.true_calibration().inner().external_camera()?.clone();
                let assumed_cal = cell
                    .assumed_calibration()
                    .inner()
                    .external_camera()?
                    .clone();
                let view = sc.view(cell.assumed_calibration())?;
                let mut tracker = view.scaled(sc, &spec.tracker);
                tracker.detect_hidden_lines = true;
                let mask_margin_rad =
                    sc.mask.margin_px / CameraProjection::new(&assumed_cal)?.focal_px();
                Some(StaticState {
                    cache: RayCache::build(&true_cal.params, true_cal.resolution)?,
                    true_world_se3_cam: true_cal.parent_se3_camera,
                    assumed_world_se3_cam: assumed_cal.parent_se3_camera,
                    true_proj: CameraProjection::new(&true_cal)?,
                    true_cal,
                    assumed_cal,
                    plate: sc.plate(),
                    tracker,
                    mask_margin_rad,
                    seen: view,
                    error: StaticCameraError::stated(cell.assumed_calibration().inner()).ok(),
                    tool0_se3_tool: sc.tool0_se3_tool.isometry(),
                    object_se3_tool: sc.object_se3_tool.isometry(),
                    spec: sc.clone(),
                    view: None,
                    first_detection: None,
                    capture_score: None,
                    cold_start: None,
                    measured: None,
                    last_visible_s: None,
                    captures_after_lock: 0,
                    blind_after_lock: 0,
                    last_capture_blind: false,
                    true_blind_after_lock: 0,
                    last_capture_true_blind: false,
                    last_hidden: (None, None),
                    mask_score: OcclusionScore::default(),
                    final_tool: (f64::NAN, f64::NAN),
                    tool_left: None,
                })
            }
        };
        let task = match &stat {
            None => ObjectFollowTask {
                object_se3_cam_goal,
                symmetry: symmetry.clone(),
                fov_points_obj_m,
                tool0_se3_controlled: None,
            },
            Some(st) => ObjectFollowTask {
                object_se3_cam_goal: st.object_se3_tool,
                symmetry: symmetry.clone(),
                fov_points_obj_m,
                tool0_se3_controlled: Some(st.tool0_se3_tool),
            },
        };
        let start_pose = layout
            .as_ref()
            .map_or(spec.initial_object_pose, |l| l.target_start);
        let scene = match (spec.scene.as_ref(), layout) {
            (Some(s), Some(layout)) => Some(SceneState {
                spec: s.clone(),
                layout,
                distractors,
                teach: s
                    .appearance
                    .as_ref()
                    .map(|a| crate::object_scene::teach_appearance(cfg, cell, &model, a))
                    .transpose()?,
                stage: Stage::Survey(0),
                attempts: 0,
                last_est: None,
                last_outcome: None,
                last_latency_s: 0.0,
                capture_s: 0.0,
                result_arrival_s: None,
                record: None,
            }),
            _ => None,
        };
        Ok(Self {
            spec,
            motion,
            model,
            scene,
            stat,
            start_pose,
            symmetry,
            object_se3_cam_goal,
            cache,
            true_eih,
            render_cfg,
            controller: ObjectFollowController::new(spec.follow, task),
            channel: ObsChannel::new(),
            perception: PerceptionState::default(),
            max_stale_s: spec.follow.max_coast_s,
            overlay: None,
            detection_this_step: false,
            search_blind: false,
            detect_evidence: None,
            search_refusals: Vec::new(),
            candidate_outlines: Vec::new(),
            frames: FollowFrameCounts::default(),
            lock_time_s: None,
            est_symmetry: None,
            symmetry_flips: 0,
            fov_exit_steps: 0,
            max_coast_s: 0.0,
            reacquire_s: None,
            follow_cam_mm: Vec::new(),
            estimates: Vec::new(),
            stopped: false,
        })
    }

    pub(super) fn true_object(
        &self,
        cell: &Workcell,
        cfg: &ScenarioConfig,
        t: f64,
    ) -> Isometry3<f64> {
        let _ = cfg;
        cell.true_world_se3_table() * self.motion.table_se3_object(&self.start_pose, t)
    }

    pub(super) fn initial_q(&self, cell: &Workcell, cfg: &ScenarioConfig) -> Result<Vec<f64>> {
        start_q_for_model(cfg, cell, &self.model)
    }

    pub(super) fn render(&self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Image<u8> {
        let clock = k.stages.start();
        let distractors = self
            .scene
            .as_ref()
            .map_or(&[][..], |sc| &sc.distractors[..]);
        let mut scene = mesh_scene(self.spec, &self.model, s.true_world_se3_object, distractors);
        let (cache, world_se3_cam) = match &self.stat {
            // The static camera sees the robot at its true joints, with the held plate.
            Some(st) => {
                scene.robot = robot_occluders(k.cell, &k.true_q, st.plate.as_ref());
                (&st.cache, st.true_world_se3_cam)
            }
            None => (&self.cache, s.poses.world_se3_cam_eih),
        };
        let mut img = render_mesh_scene(
            cache,
            k.cell.render_context(),
            &world_se3_cam,
            &scene,
            &self.render_cfg,
            &mut k.rng,
        );
        // The scenario-wide dropout window blanks the whole frame, as in the image runner.
        let full = k
            .cfg
            .render_occlusion_window
            .filter(|(a, b)| s.t_sim >= *a && s.t_sim <= *b)
            .map(|_| FollowOccluder {
                start_s: s.t_sim,
                end_s: s.t_sim,
                rect_frac: [0.0, 0.0, 1.0, 1.0],
                dn: k.cfg.render.bg_dn.round().clamp(0.0, 255.0) as u8,
            });
        if let Some(o) = full.or(self.spec.occluder)
            && s.t_sim >= o.start_s
            && s.t_sim <= o.end_s
        {
            paint_occluder(&mut img, &o);
        }
        k.stages.stop(TimedStage::Render, clock);
        img
    }
}

/// Paint `o.rect_frac` of the image at `o.dn`.
fn paint_occluder(img: &mut Image<u8>, o: &FollowOccluder) {
    let (w, h) = (img.width(), img.height());
    let data = img.data_mut();
    let px = |f: f64, n: usize| ((f.clamp(0.0, 1.0) * n as f64).round() as usize).min(n);
    let (u0, v0, u1, v1) = (
        px(o.rect_frac[0], w),
        px(o.rect_frac[1], h),
        px(o.rect_frac[2], w),
        px(o.rect_frac[3], h),
    );
    for v in v0..v1 {
        data[v * w + u0..v * w + u1].fill(o.dn);
    }
}
