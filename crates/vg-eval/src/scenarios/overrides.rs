//! [`ScenarioOverrides`]: the optional run-request knobs applied on top of a preset.
//!
//! One override path for every front end: the HTTP server (`RunRequest`), the CLI
//! (`vg-cli run`, `pose-reach-mc`, `compare`) and the book's wasm demos
//! (`PoseReachOptions`). [`ScenarioOverrides::apply`] sets the fields, validates the result
//! with [`ScenarioConfig::validate`] (the only validation), then rejects knobs that belong to
//! another scenario family and applies the family knobs `validate` does not bound.

use serde::{Deserialize, Serialize};
use vg_control::GuidanceLawKind;
use vg_core::{FidelityTier, StereoRigMode, WorkpieceRef};
use vg_sim::ObjectMotion;

use super::config::{ControllerMode, PlanarContourSpec, ScenarioConfig, SetPointSpec, ShapePreset};
use super::id::ScenarioId;
use super::read::{chosen_settings, named};
use super::task::{Task, TaskKind};
use super::validate::{ConfigError, part_plane_without_effect};
use crate::pose_reach::StartPoseBox;

/// Fraction of the run duration at which a requested step disturbance happens.
const DISTURBANCE_AT_FRACTION: f64 = 0.42;

/// `[start_s, end_s]` of the camera outage a `dropout_enabled` request switches on.
const DROPOUT_WINDOW_S: (f64, f64) = (0.8, 1.45);

/// Optional changes to a scenario configuration requested for one run. `None` keeps the
/// preset's value.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ScenarioOverrides {
    /// Simulated duration (s).
    pub duration_s: Option<f64>,
    /// RNG seed.
    pub seed: Option<u64>,
    /// Procedural workpiece shape (tier B planar scenarios).
    pub shape_preset: Option<ShapePreset>,
    /// Controller mode. Without images it also decides between following a contour and moving to a
    /// set point.
    pub controller: Option<ControllerMode>,
    /// Capture-to-arrival observation delay (ms). Negative values count as 0. The
    /// delay replaces a staged latency model of the scenario.
    pub delay_ms: Option<f64>,
    /// Gaussian pixel noise on every analytical feature coordinate (px).
    pub pixel_noise_std_px: Option<f64>,
    /// `true` adds a camera outage at 0.8–1.45 s (a fully occluded eye-in-hand image at
    /// tier B, dropped frames otherwise) to a scenario without one; `false` removes every
    /// scheduled outage.
    pub dropout_enabled: Option<bool>,
    /// Lateral (Y) step shift of the workpiece (mm). It changes the step of the scenario, or
    /// replaces another motion by a step at 42 % of the run. A step of zero is a static part.
    pub disturbance_mm: Option<f64>,
    /// Yaw step shift of the workpiece (deg), as `disturbance_mm`.
    pub disturbance_yaw_deg: Option<f64>,
    /// True minus assumed hand-eye translation along the flange X axis (mm).
    pub handeye_dx_mm: Option<f64>,
    /// True minus assumed hand-eye translation along the flange Y axis (mm).
    pub handeye_dy_mm: Option<f64>,
    /// True minus assumed hand-eye translation along the optical axis (mm).
    pub handeye_dz_mm: Option<f64>,
    /// True minus assumed hand-eye rotation about the optical axis (deg).
    pub handeye_dyaw_deg: Option<f64>,
    /// Metric offset of the followed path from the extracted contour (mm); sets both the
    /// contour offset and the follower's desired lateral offset.
    pub contour_offset_mm: Option<f32>,
    /// Stereo camera rig.
    pub stereo_rig: Option<StereoRigMode>,
    /// Workpiece plane elevation above the table (mm).
    pub part_elevation_mm: Option<f64>,
    /// Workpiece plane `[roll, pitch]` tilt (deg).
    pub part_tilt_deg: Option<[f64; 2]>,
    /// Guidance law (pose-reach scenarios only).
    pub guidance_law: Option<GuidanceLawKind>,
    /// Target pose filter in the loop (pose-reach scenarios only).
    pub use_estimator: Option<bool>,
    /// FOV-safe reference governor (pose-reach and object-follow scenarios only).
    pub fov_governor: Option<bool>,
    /// Random start-pose box (pose-reach scenarios only).
    pub start_box: Option<StartPoseBox>,
    /// Delay-compensating edge Kalman filter (contour closed-loop scenarios only).
    pub delay_filter: Option<bool>,
    /// BoundMPC corridor speed governor (planar contour scenarios only).
    pub bound_mpc: Option<bool>,
    /// Velocity feedforward of the object follower (object-follow scenarios only).
    pub feedforward: Option<bool>,
    /// Workpiece of an object-follow scenario: a built-in asset or a local slug (object-follow
    /// scenarios only). Whether a local slug exists is checked when the run resolves it
    /// through its `WorkpieceLibrary`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub asset: Option<WorkpieceRef>,
}

/// Why a [`ScenarioOverrides`] could not be applied.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum OverrideError {
    /// The resulting configuration fails [`ScenarioConfig::validate`] (one message per check).
    Invalid(Vec<ConfigError>),
    /// A family-specific knob was requested for a scenario of another family.
    NotApplicable(String),
}

impl std::fmt::Display for OverrideError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Invalid(errors) => {
                write!(f, "invalid ScenarioConfig: {}", ConfigError::join(errors))
            }
            Self::NotApplicable(msg) => f.write_str(msg),
        }
    }
}

impl std::error::Error for OverrideError {}

impl ScenarioOverrides {
    /// The preset of `id` with these overrides applied.
    ///
    /// # Errors
    ///
    /// See [`Self::apply`].
    pub fn build(&self, id: ScenarioId) -> Result<ScenarioConfig, OverrideError> {
        let mut cfg = ScenarioConfig::preset(id);
        self.apply(&mut cfg)?;
        Ok(cfg)
    }

    /// Apply the overrides to `cfg`, then validate it. The answer has one sentence for each setting
    /// that was taken out of `cfg` because the task that `controller` asks for cannot have it.
    ///
    /// # Errors
    ///
    /// [`OverrideError::Invalid`] when the result fails [`ScenarioConfig::validate`] (checked
    /// first); [`OverrideError::NotApplicable`] when a pose-reach knob is set on another
    /// family, `bound_mpc` on a scenario without the planar contour follower, or
    /// `delay_filter` on one that is not contour closed-loop. `cfg` may be partly modified on
    /// error.
    pub fn apply(&self, cfg: &mut ScenarioConfig) -> Result<Vec<String>, OverrideError> {
        if cfg.task.kind() == TaskKind::PartFollowing {
            self.reject_outside_object_follow(cfg.id.slug())?;
        } else if self.feedforward.is_some() || self.asset.is_some() {
            let name = if self.feedforward.is_some() {
                "feedforward"
            } else {
                "asset"
            };
            return Err(OverrideError::NotApplicable(format!(
                "`{name}` applies to object-follow (g7_*) scenarios only, not `{}`",
                cfg.id.slug()
            )));
        }
        let notes = self.apply_fields(cfg);
        // A task without this plane cannot say so itself. Zero is what such a run has.
        let raised = self.part_elevation_mm.is_some_and(|mm| mm != 0.0);
        let tilted = self.part_tilt_deg.is_some_and(|deg| deg != [0.0; 2]);
        if (raised || tilted) && cfg.part_plane_mut().is_none() {
            let error = part_plane_without_effect(cfg, "", raised);
            return Err(OverrideError::Invalid(vec![error]));
        }
        cfg.validate().map_err(OverrideError::Invalid)?;
        self.apply_family_knobs(cfg)?;
        Ok(notes)
    }

    /// Set every field that exists on `cfg` (pose-reach fields only when it has that block), with the
    /// notes of [`Self::apply`].
    fn apply_fields(&self, cfg: &mut ScenarioConfig) -> Vec<String> {
        let mut notes = Vec::new();
        if let Some(duration_s) = self.duration_s {
            cfg.duration_s = duration_s;
        }
        if let Some(seed) = self.seed {
            cfg.seed = seed;
        }
        if let Some(controller) = self.controller {
            notes.extend(change_controller(cfg, controller));
        }
        if let (Some(shape), Some(run)) = (self.shape_preset, cfg.planar_mut()) {
            run.shape_preset = shape;
        }
        if let Some(delay_ms) = self.delay_ms {
            // Negative delays count as zero; a non-finite one is left for `validate`.
            let delay_ms = if delay_ms.is_finite() {
                delay_ms.max(0.0)
            } else {
                delay_ms
            };
            cfg.timing.set_delay(delay_ms * 1e-3);
        }
        if let Some(px) = self.pixel_noise_std_px {
            cfg.timing.pixel_noise_std_px = px;
        }
        if self.disturbance_mm.is_some() || self.disturbance_yaw_deg.is_some() {
            // What is not given stays as the step of the scenario has it.
            let (at_s, dx, dy, dyaw) = match cfg.object_motion {
                ObjectMotion::StepShift {
                    at_s,
                    delta_x_mm,
                    delta_y_mm,
                    delta_yaw_deg,
                } => (at_s, delta_x_mm, delta_y_mm, delta_yaw_deg),
                _ => (cfg.duration_s * DISTURBANCE_AT_FRACTION, 0.0, 0.0, 0.0),
            };
            let dy = self.disturbance_mm.unwrap_or(dy);
            let dyaw = self.disturbance_yaw_deg.unwrap_or(dyaw);
            cfg.object_motion = if [dx, dy, dyaw].iter().any(|d| d.abs() > 1e-6) {
                ObjectMotion::StepShift {
                    at_s,
                    delta_x_mm: dx,
                    delta_y_mm: dy,
                    delta_yaw_deg: dyaw,
                }
            } else {
                ObjectMotion::Static
            };
        }
        match self.dropout_enabled {
            Some(true) if cfg.has_outage() => {}
            Some(true) if cfg.fidelity() == FidelityTier::SyntheticImage => {
                cfg.render_occlusion_window = Some(DROPOUT_WINDOW_S);
                cfg.timing.dropout_windows.clear();
            }
            Some(true) => cfg.timing.dropout_windows = vec![DROPOUT_WINDOW_S],
            Some(false) => {
                cfg.render_occlusion_window = None;
                cfg.timing.dropout_windows.clear();
            }
            None => {}
        }
        let m = &mut cfg.calibration_mismatch;
        for (value, field) in [
            (self.handeye_dx_mm, &mut m.eih_dx_mm),
            (self.handeye_dy_mm, &mut m.eih_dy_mm),
            (self.handeye_dz_mm, &mut m.eih_dz_mm),
            (self.handeye_dyaw_deg, &mut m.eih_dyaw_deg),
        ] {
            if let Some(v) = value {
                *field = v;
            }
        }
        if let (Some(offset), Some(run)) = (self.contour_offset_mm, cfg.planar_mut()) {
            run.contour_offset_mm = offset;
            run.contour.desired_lateral_offset_mm = f64::from(offset);
        }
        if let Some(stereo) = self.stereo_rig {
            cfg.stereo_rig = stereo;
        }
        if let Some((elevation_mm, tilt_deg)) = cfg.part_plane_mut() {
            *elevation_mm = self.part_elevation_mm.unwrap_or(*elevation_mm);
            *tilt_deg = self.part_tilt_deg.unwrap_or(*tilt_deg);
        }
        if let Some(pr) = cfg.pose_reach_mut() {
            if let Some(law) = self.guidance_law {
                pr.law = law;
            }
            if let Some(on) = self.use_estimator {
                pr.use_estimator = on;
            }
            if let Some(on) = self.fov_governor {
                pr.fov_governor.enabled = on;
            }
            if let Some(start_box) = self.start_box {
                pr.start_box = start_box;
            }
        }
        notes
    }

    /// Object-follow scenarios take the timing, seed, duration, dropout and hand-eye knobs,
    /// plus their own governor and feedforward switches and workpiece; every other knob is
    /// rejected.
    fn reject_outside_object_follow(&self, slug: &str) -> Result<(), OverrideError> {
        let foreign = [
            ("shape_preset", self.shape_preset.is_some()),
            ("controller", self.controller.is_some()),
            ("disturbance_mm", self.disturbance_mm.is_some()),
            ("disturbance_yaw_deg", self.disturbance_yaw_deg.is_some()),
            ("contour_offset_mm", self.contour_offset_mm.is_some()),
            ("stereo_rig", self.stereo_rig.is_some()),
            ("part_elevation_mm", self.part_elevation_mm.is_some()),
            ("part_tilt_deg", self.part_tilt_deg.is_some()),
            ("guidance_law", self.guidance_law.is_some()),
            ("use_estimator", self.use_estimator.is_some()),
            ("start_box", self.start_box.is_some()),
            ("delay_filter", self.delay_filter.is_some()),
            ("bound_mpc", self.bound_mpc.is_some()),
        ];
        match foreign.iter().find(|(_, set)| *set) {
            Some((name, _)) => Err(OverrideError::NotApplicable(format!(
                "`{name}` does not apply to object-follow scenarios such as `{slug}`"
            ))),
            None => Ok(()),
        }
    }

    /// Reject knobs of another family and apply the family knobs `validate` does not bound.
    fn apply_family_knobs(&self, cfg: &mut ScenarioConfig) -> Result<(), OverrideError> {
        let slug = cfg.id.slug();
        if let Some(of) = cfg.object_follow_mut() {
            if let Some(on) = self.fov_governor {
                of.follow.fov.enabled = on;
            }
            if let Some(on) = self.feedforward {
                of.follow.feedforward = on;
            }
            if let Some(asset) = &self.asset {
                of.asset = asset.clone();
            }
            return Ok(());
        }
        if cfg.task.kind() == TaskKind::PoseReach {
            if self.bound_mpc.is_some() {
                return Err(bound_mpc_elsewhere());
            }
            if self.delay_filter.is_some() {
                return Err(delay_filter_elsewhere(slug));
            }
            return Ok(());
        }
        if self.guidance_law.is_some()
            || self.use_estimator.is_some()
            || self.fov_governor.is_some()
            || self.start_box.is_some()
        {
            return Err(OverrideError::NotApplicable(format!(
                "`guidance_law` / `use_estimator` / `start_box` apply to pose-reach (g1_*) scenarios only and `fov_governor` to pose-reach and object-follow (g7_*) scenarios, not `{slug}`"
            )));
        }
        if let Some(on) = self.bound_mpc {
            let run = cfg.planar_mut().ok_or_else(bound_mpc_elsewhere)?;
            run.contour.bound_mpc.enabled = on;
        }
        if let Some(on) = self.delay_filter {
            let run = cfg.planar_mut().filter(|run| run.is_closed_loop());
            let run = run.ok_or_else(|| delay_filter_elsewhere(slug))?;
            run.contour.use_delay_filter = on;
        }
        Ok(())
    }
}

/// Set the controller. Without images it decides between following a contour and moving to a set
/// point, so `cfg` can get the other task: its settings have the values of the presets, and the
/// start stays. The answer names what the user had chosen for the task that is gone.
fn change_controller(cfg: &mut ScenarioConfig, controller: ControllerMode) -> Option<String> {
    let task = set_controller(&mut cfg.task, controller)?;
    let chosen = match &cfg.task {
        Task::PlanarContour(spec) => chosen_settings(spec),
        Task::SetPoint(spec) => chosen_settings(spec),
        Task::Seam(_) | Task::PoseReach(_) | Task::PartFollowing(_) => Vec::new(),
    };
    cfg.task = task;
    let kept = [
        "controller",
        "fidelity",
        "initial_offset_mm_deg",
        "initial_object_pose",
    ];
    let left_out: Vec<_> = chosen
        .into_iter()
        .filter(|name| !kept.contains(&name.split('.').next().unwrap_or_default()))
        .collect();
    let are = if left_out.len() == 1 { "is" } else { "are" };
    (!left_out.is_empty()).then(|| {
        format!(
            "{} {are} left out: the changed controller makes this a run of the task {}, which \
             cannot have {}.",
            named(&left_out),
            cfg.task.kind().slug(),
            if left_out.len() == 1 { "it" } else { "them" }
        )
    })
}

/// Set the controller of `task`, or give the other task that this controller asks for, with the
/// start of `task`. The tasks that have no such setting stay as they are.
pub(crate) fn set_controller(task: &mut Task, controller: ControllerMode) -> Option<Task> {
    match (task, controller.to_set_point()) {
        (Task::SetPoint(spec), Some(controller)) => spec.controller = controller,
        (Task::PlanarContour(spec), Some(controller))
            if spec.fidelity == FidelityTier::Analytical =>
        {
            return Some(Task::SetPoint(Box::new(SetPointSpec {
                controller,
                initial_offset_mm_deg: spec.initial_offset_mm_deg,
                initial_object_pose: spec.initial_object_pose,
                ..SetPointSpec::default()
            })));
        }
        // With images a run follows a contour with every controller.
        (Task::PlanarContour(spec), _) => spec.controller = controller,
        (Task::SetPoint(spec), None) => {
            return Some(Task::PlanarContour(Box::new(PlanarContourSpec {
                controller,
                initial_offset_mm_deg: spec.initial_offset_mm_deg,
                initial_object_pose: spec.initial_object_pose,
                ..PlanarContourSpec::straight_line()
            })));
        }
        (Task::Seam(_) | Task::PoseReach(_) | Task::PartFollowing(_), _) => {}
    }
    None
}

fn bound_mpc_elsewhere() -> OverrideError {
    OverrideError::NotApplicable("`bound_mpc` applies to planar contour scenarios only".to_owned())
}

fn delay_filter_elsewhere(slug: &str) -> OverrideError {
    OverrideError::NotApplicable(format!(
        "`delay_filter` (the contour edge filter) applies to contour closed-loop scenarios only, not `{slug}`"
    ))
}
