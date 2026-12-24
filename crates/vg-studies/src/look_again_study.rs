//! Starts of the closed loop on a part at rest that lies partly outside the image, with one look
//! from another place after a refusal (ADR 0016).
//!
//! Each trial places the workpiece of an object-follow scenario at a seeded random position and yaw
//! around the station, as `run_cold_start_study` does, and starts the wrist camera where a random
//! share of the part's visible edges is in its image. The run ends with the first pose that the
//! follower uses, or when it stops. Truth only places the camera at the start and scores the pose.

use std::ops::ControlFlow;

use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};
use vg_core::{ControllerStatus, DeterministicRng, Pose2D, StepRecord, WorkpieceLibrary};
use vg_eval::object_follow::run_object_follow_with;
use vg_eval::{
    RunCancelled, RunOptions, ScenarioConfig, ScenarioId, StepSink, object_follow_true_pose,
    scenario_workcell,
};
use vg_sim::{Cell, Motion6Dof, ObjectMotion};
use vision_metrology::Image;

use crate::object_follow_study::{COLD_START_RIGHT_DEG, COLD_START_RIGHT_MM, camera_that_sees};

/// Configuration of [`run_look_again_study`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LookAgainConfig {
    /// Object-follow scenario whose workpiece, camera, render and tracker settings are used. Its
    /// part is at rest here.
    pub scenario: ScenarioId,
    /// Number of placements.
    pub trials: usize,
    /// Seed of trial 0; trial `k` uses `base_seed + k`.
    pub base_seed: u64,
    /// Half extent of the random placement around the station (mm, both axes).
    pub placement_half_mm: f64,
    /// Range of the share of the part's visible edges in the first image.
    pub in_view: [f64; 2],
    /// Look again after a refusal (`ObjectFollowSpec::look_again`).
    pub look_again: bool,
    /// The camera is this much farther along its axis than the calibration says (mm), so that the
    /// support plane seems to lie at another height.
    pub camera_dz_mm: f64,
}

/// Outcome of one start.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StartOutcome {
    /// Started with a pose within [`COLD_START_RIGHT_MM`] and [`COLD_START_RIGHT_DEG`].
    Right,
    /// Started with another pose.
    Off,
    /// Did not start.
    Refused,
}

/// One start of the closed loop.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LookAgainTrial {
    /// Seed of the placement and of the run.
    pub seed: u64,
    /// Placement offset from the station `[x mm, y mm, yaw deg]`.
    pub placement_mm_deg: [f64; 3],
    /// Share of the model's visible edges in the image at the true pose, before a move.
    pub in_view: f64,
    /// Outcome.
    pub outcome: StartOutcome,
    /// Error of the first pose that the follower used, modulo symmetry (mm, deg).
    pub error_mm_deg: Option<[f64; 2]>,
    /// Reason of the last command before the first pose or the stop.
    pub reason: Option<String>,
    /// The look from another place, if there was one.
    pub moved: Option<MoveRecord>,
    /// When the run ended (s).
    pub end_s: f64,
}

/// What the robot did to look from another place. Lengths and speeds are those of the true camera.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MoveRecord {
    /// Separate moves.
    pub moves: usize,
    /// Time in motion (s).
    pub time_s: f64,
    /// Farthest distance from the start (mm).
    pub way_mm: f64,
    /// Largest change of height (mm).
    pub height_mm: f64,
    /// Largest turn (deg).
    pub turn_deg: f64,
    /// Highest commanded speed of the tool link (mm/s).
    pub command_mm_s: f64,
    /// Highest speed of the camera between two steps (mm/s).
    pub speed_mm_s: f64,
    /// Smallest distance of a joint from its limit (rad).
    pub joint_margin_rad: f64,
}

/// Report of [`run_look_again_study`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LookAgainReport {
    /// Configuration used.
    pub config: LookAgainConfig,
    /// Every start.
    pub trials: Vec<LookAgainTrial>,
}

/// Follows a run until its first pose or its stop.
#[derive(Default)]
struct StartWatch {
    first: Option<StepRecord>,
    last: Option<StepRecord>,
    moved: Option<MoveRecord>,
    error_mm_deg: Option<[f64; 2]>,
    reason: Option<String>,
}

impl StepSink for StartWatch {
    fn on_step(&mut self, step: &StepRecord, _: Option<&Image<u8>>) -> ControlFlow<()> {
        let pose = step.object_pose.as_ref();
        self.error_mm_deg = pose.and_then(|p| Some([p.est_pos_err_mm?, p.est_rot_err_deg?]));
        if self.error_mm_deg.is_none() {
            self.reason.clone_from(&step.command.reason);
        }
        let moving = |s: &StepRecord| s.command.status == ControllerStatus::Searching;
        let was_moving = self.last.as_ref().is_some_and(moving);
        if moving(step) || was_moving {
            let first = self.first.as_ref().unwrap_or(step);
            let previous = self.last.as_ref().unwrap_or(step);
            let (from, to) = (&first.true_world_se3_cam, &step.true_world_se3_cam);
            let way = to.translation.vector - from.translation.vector;
            let dt_s = step.sim_time_s - previous.sim_time_s;
            let step_m = to.translation.vector - previous.true_world_se3_cam.translation.vector;
            let v = step.command.tcp_twist_base;
            let m = self.moved.get_or_insert(MoveRecord {
                joint_margin_rad: f64::INFINITY,
                ..MoveRecord::default()
            });
            m.moves += usize::from(moving(step) && !was_moving);
            m.time_s += if was_moving { dt_s } else { 0.0 };
            m.way_mm = m.way_mm.max(way.norm() * 1e3);
            m.height_mm = m.height_mm.max(way.z.abs() * 1e3);
            m.turn_deg = (m.turn_deg).max(to.rotation.angle_to(&from.rotation).to_degrees());
            m.command_mm_s = (m.command_mm_s).max(v[0].hypot(v[1]).hypot(v[2]) * 1e3);
            m.speed_mm_s = m.speed_mm_s.max(step_m.norm() * 1e3 / dt_s.max(1e-9));
            m.joint_margin_rad = m.joint_margin_rad.min(step.min_joint_margin_rad);
        }
        self.first.get_or_insert_with(|| step.clone());
        self.last = Some(step.clone());
        if self.error_mm_deg.is_some() || step.command.status == ControllerStatus::Stopped {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    }

    fn wants_images(&self) -> bool {
        false
    }
}

/// Run the study, resolving the workpiece through `workpieces`.
///
/// # Errors
/// `config.scenario` is not an object-follow scenario of one part under the wrist camera, the
/// workpiece is unknown, or a run cannot start.
pub fn run_look_again_study(
    config: &LookAgainConfig,
    workpieces: &WorkpieceLibrary,
) -> Result<LookAgainReport> {
    let mut cfg = ScenarioConfig::preset(config.scenario);
    let ObjectMotion::Rigid6Dof(motion) = cfg.object_motion else {
        bail!("object following needs a rigid6_dof object motion");
    };
    cfg.object_motion = ObjectMotion::Rigid6Dof(Motion6Dof {
        base_height_mm: motion.base_height_mm,
        ..Motion6Dof::default()
    });
    cfg.calibration_mismatch.eih_dz_mm = config.camera_dz_mm;
    // Longer than the time for a start, the longest move and a second start.
    cfg.duration_s = 9.0;
    let station = cfg.initial_object_pose;
    let spec = cfg
        .object_follow
        .as_mut()
        .with_context(|| format!("`{}` is not an object-follow scenario", cfg.id.slug()))?;
    spec.look_again = config.look_again;
    spec.station = Some(station);
    let goal = spec.goal;
    let model = workpieces.model(&spec.asset)?;
    let cell = scenario_workcell(Cell::built_in(), &cfg)?;
    let eih = cell.assumed_calibration().inner().eye_in_hand.clone();
    let over_station = object_follow_true_pose(&cfg, &cell, 0.0)? * goal.object_se3_cam(&model);

    let mut trials = Vec::with_capacity(config.trials);
    for k in 0..config.trials {
        let seed = config.base_seed + k as u64;
        let mut rng = DeterministicRng::new(seed);
        let half = config.placement_half_mm;
        let (dx, dy) = (
            rng.uniform_range(-half, half),
            rng.uniform_range(-half, half),
        );
        let dyaw = rng.uniform_range(0.0, 360.0);
        let share = rng.uniform_range(config.in_view[0], config.in_view[1]);
        let direction = rng.uniform_range(0.0, std::f64::consts::TAU);
        cfg.seed = seed;
        cfg.initial_object_pose = Pose2D {
            x_m: station.x_m + dx * 1e-3,
            y_m: station.y_m + dy * 1e-3,
            yaw_rad: station.yaw_rad + dyaw.to_radians(),
        };
        let truth = object_follow_true_pose(&cfg, &cell, 0.0)?;
        let (cam, in_view) =
            camera_that_sees(&model, &eih, &over_station, &truth, share, direction)?;
        let beside = (over_station.inverse() * cam).translation.vector * 1e3;
        if let Some(spec) = cfg.object_follow.as_mut() {
            spec.start_offset_mm_deg = [beside.x, beside.y, 0.0, 0.0];
        }
        cfg.validate()
            .map_err(|e| anyhow::anyhow!("seed {seed}: {}", e.join("; ")))?;
        let mut watch = StartWatch::default();
        let options = RunOptions {
            workpieces: Some(workpieces),
            step_sink: Some(&mut watch),
            ..RunOptions::default()
        };
        if let Err(error) = run_object_follow_with(Cell::built_in(), &cfg, options)
            && error.downcast_ref::<RunCancelled>().is_none()
        {
            return Err(error.context(format!("seed {seed}")));
        }
        let outcome = match watch.error_mm_deg {
            None => StartOutcome::Refused,
            Some([mm, deg]) if mm < COLD_START_RIGHT_MM && deg < COLD_START_RIGHT_DEG => {
                StartOutcome::Right
            }
            Some(_) => StartOutcome::Off,
        };
        trials.push(LookAgainTrial {
            seed,
            placement_mm_deg: [dx, dy, dyaw],
            in_view,
            outcome,
            error_mm_deg: watch.error_mm_deg,
            reason: watch.reason,
            moved: watch.moved,
            end_s: watch.last.map_or(0.0, |s| s.sim_time_s),
        });
    }
    Ok(LookAgainReport {
        config: config.clone(),
        trials,
    })
}

/// Markdown summary of a [`LookAgainReport`].
#[must_use]
pub fn format_look_again_markdown(r: &LookAgainReport) -> String {
    let count = |o| r.trials.iter().filter(|t| t.outcome == o).count();
    let mut out = format!(
        "Starts of `{}` with {} to {} of the visible edges in the first image (seeds {} to {}), look again: {}\n\n",
        r.config.scenario.slug(),
        r.config.in_view[0],
        r.config.in_view[1],
        r.config.base_seed,
        r.config.base_seed + r.trials.len().saturating_sub(1) as u64,
        if r.config.look_again { "on" } else { "off" },
    );
    out.push_str("| Starts | Right | Off | Refused | Moved |\n|---:|---:|---:|---:|---:|\n");
    out.push_str(&format!(
        "| {} | {} | {} | {} | {} |\n",
        r.trials.len(),
        count(StartOutcome::Right),
        count(StartOutcome::Off),
        count(StartOutcome::Refused),
        r.trials.iter().filter(|t| t.moved.is_some()).count(),
    ));
    out
}
