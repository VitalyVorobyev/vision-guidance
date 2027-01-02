//! Building the loop mode for one run (its perceiver and guide and the G8 static camera
//! or G9 scene stage it uses), the object's true motion, and the camera frame rendered at
//! the true pose.

use std::sync::Arc;

use anyhow::Result;
use nalgebra::{Isometry3, Point3, Translation3};
use vg_core::{CameraProjection, ObjectModel};
use vg_perception::SupportPlaneHint;
use vg_runtime::{PartCamera, PartFollowConfig, PartFollowPerceiver, PartGoal};
use vg_sim::{
    MeshRenderConfig, Motion6Dof, RayCache, Workcell, render_mesh_scene, robot_occluders,
};
use vision_metrology::Image;

use crate::object_scene::{PlacedDistractor, SceneLayout, mesh_scene};
use crate::part_follow_host::PartFollowHost;
use crate::scenarios::ScenarioConfig;
use crate::sim_loop::{ImagesWithoutPose, LoopKernel, Stage as TimedStage, StepCtx};
use crate::static_camera::{OcclusionScore, StaticCameraError};

use super::setup::nominal_station;
use super::static_cam::arm_mask;
use super::{
    FollowFrameCounts, FollowOccluder, ObjectFollowMode, ObjectFollowSpec, SceneState, Stage,
    StaticState,
};

/// Task knowledge for the search: the nominal height of the support on the assumed table, and where the
/// object should be. For a static camera that is its working area, else the nominal station, which is not
/// where the simulator put the part unless the two were configured alike.
fn search_area(
    cell: &Workcell,
    spec: &ObjectFollowSpec,
    motion: &Motion6Dof,
) -> Result<SupportPlaneHint> {
    let world_se3_table = cell.assumed_calibration().inner().world_se3_table()?;
    let nominal = nominal_station(spec);
    let station =
        world_se3_table * Translation3::new(nominal.x_m, nominal.y_m, motion.base_height_mm * 1e-3);
    let station = station.translation;
    let (center, half_mm) = match &spec.static_camera {
        None => ([station.x, station.y], spec.detect_half_extent_mm),
        Some(st) => {
            let [x, y, _] = st.search_center_mm.map(|v| v * 1e-3);
            let center = world_se3_table * Point3::new(x, y, 0.0);
            ([center.x, center.y], st.search_half_extent_mm)
        }
    };
    Ok(SupportPlaneHint {
        world_z_m: station.z,
        search_center_m: center,
        search_half_extent_m: [half_mm * 1e-3; 2],
        axes_yaw_rad: world_se3_table.rotation.euler_angles().2,
    })
}

impl<'a> ObjectFollowMode<'a> {
    pub(super) fn new(
        cfg: &'a ScenarioConfig,
        spec: &'a ObjectFollowSpec,
        cell: &Workcell,
        q0: &[f64],
        motion: Motion6Dof,
        model: Arc<ObjectModel>,
        (layout, distractors): (Option<SceneLayout>, Vec<PlacedDistractor>),
    ) -> Result<Self> {
        let symmetry = model.symmetry_transforms();
        let object_se3_cam_goal = spec.goal.object_se3_cam(&model);
        let true_eih = cell.true_calibration().inner().wrist_camera()?.clone();
        let cache = RayCache::build(&true_eih.params, true_eih.resolution)?;
        let render_cfg = MeshRenderConfig {
            threads: spec.render_threads,
            ..MeshRenderConfig::from_render_config(&cfg.render, 0.0)?
        };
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
        let goal = match &stat {
            None => PartGoal::Camera {
                part_se3_camera: object_se3_cam_goal,
            },
            Some(st) => PartGoal::Tool {
                flange_se3_tool: st.tool0_se3_tool,
                part_se3_tool: st.object_se3_tool,
                arm: arm_mask(cell, &st.spec),
            },
        };
        let perceiver = PartFollowPerceiver::new(
            cell.assumed_calibration(),
            Arc::clone(&model),
            PartFollowConfig {
                camera: stat
                    .as_ref()
                    .map_or(PartCamera::Wrist, |_| PartCamera::Fixed),
                search: search_area(cell, spec, &motion)?,
                tracker: stat.as_ref().map_or(spec.tracker, |st| st.tracker),
                redetect_after_lost: spec.redetect_after_lost,
            },
        )?;
        let host = PartFollowHost::new(cell, cfg.dt_s, q0, &model, goal, spec.follow, perceiver)?;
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
            host,
            overlay: None,
            detection_this_step: false,
            detect_evidence: None,
            recovery_event: None,
            without_pose: ImagesWithoutPose::default(),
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
