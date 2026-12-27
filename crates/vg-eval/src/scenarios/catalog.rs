//! Scenario listing for the CLI and the Studio: descriptors (texts from the registry,
//! everything else derived from the preset that runs), guidance-law metadata, the
//! processing pipeline and the scheduled perturbation events of a configuration.

use serde::{Deserialize, Serialize};
use vg_control::{ContourControlConfig, GuidanceLawKind};
use vg_core::FidelityTier;
use vg_sim::{ObjectMotion, TimingPerturbations};

use super::config::{
    ControllerMode, ExternalPriorMode, LaserSensorMode, PlanarContourSpec, ScenarioConfig,
};
use super::fmt_num;
use super::id::{ScenarioCategory, ScenarioId};
use super::registry::SCENARIOS;
use super::stop_event::UnknownStop;
use super::task::TaskKind;
use crate::pose_reach::PoseTolerance;
use crate::runner::{RunnerKind, runner_kind};

/// Human-readable metadata for scenario listing.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ScenarioDescriptor {
    /// Scenario ID.
    pub id: ScenarioId,
    /// CLI/API slug.
    pub slug: String,
    /// Display title.
    pub title: String,
    /// Short summary.
    pub description: String,
    /// What its run does.
    pub task: TaskKind,
    /// Evidence fidelity tier.
    pub fidelity: FidelityTier,
    /// Controller of a contour or a set-point scenario. The other tasks have none.
    pub default_controller: Option<ControllerMode>,
    /// Whether this preset belongs to primary experiments or the engineering regression suite.
    #[serde(default)]
    pub category: ScenarioCategory,
    /// Experiment family (`"E0"` … `"E6"`, `"G1"`).
    #[serde(default)]
    pub experiment: String,
    /// What the experiment family studies, in a few words (for grouping in a picker).
    #[serde(default)]
    pub experiment_title: String,
    /// Short facets for filtering and at-a-glance reading: the sensor, open or closed loop,
    /// and notable conditions (moving part, safe stop, guidance law choice).
    #[serde(default)]
    pub tags: Vec<String>,
    /// Plain-language statement of what the robot is trying to achieve and why it is hard.
    #[serde(default)]
    pub goal: String,
    /// Human-readable pass criteria generated from the preset [`AcceptanceGate`](crate::AcceptanceGate).
    #[serde(default)]
    pub success_criteria: Vec<String>,
    /// The built-in cell that the scenario is made for, if it is not the bench.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cell: Option<String>,
    /// Why the scenario fails as it is, for a scenario that does.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub known_failure: Option<KnownFailure>,
    /// Ordered processing chain the scenario actually runs.
    #[serde(default)]
    pub pipeline: Vec<PipelineStage>,
    /// One sentence describing how observations are produced.
    #[serde(default)]
    pub fidelity_note: String,
    /// Guidance laws this scenario can be run with (empty unless it is a pose-reach scenario).
    #[serde(default)]
    pub guidance_laws: Vec<GuidanceLawInfo>,
    /// Law used when a run request names none (pose-reach scenarios only).
    #[serde(default)]
    pub default_guidance_law: Option<GuidanceLawKind>,
    /// Declared final-pose tolerance (pose-reach scenarios only).
    #[serde(default)]
    pub pose_tolerance: Option<PoseTolerance>,
}

/// What a run does, for a reader. It follows from the settings and not from the name of the scenario,
/// so it holds for a changed one too.
#[derive(Clone, Debug, Serialize)]
pub struct RunDescription {
    /// As [`ScenarioDescriptor::tags`].
    pub tags: Vec<String>,
    /// As [`ScenarioDescriptor::pipeline`].
    pub pipeline: Vec<PipelineStage>,
    /// As [`ScenarioDescriptor::fidelity_note`].
    pub fidelity_note: String,
}

/// Why a scenario fails, in whole sentences for the reader of a result.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct KnownFailure {
    /// For the scenario as it is.
    pub as_is: String,
    /// For a run with changed values, which can fail for another reason.
    pub changed: String,
    /// About the scenario and not about a run: for a saved log, of which nobody knows whether it
    /// is the scenario as it is, and for another cell.
    pub scenario: String,
}

/// How [`KnownFailure::scenario`] starts.
const SCENARIO: &str = "The scenario as it is fails because";

/// How [`KnownFailure::changed`] starts.
const CHANGED: &str = "Without your changes this scenario fails because";

/// A guidance law a pose-reach scenario supports, for display.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GuidanceLawInfo {
    /// Identifier accepted as `guidance_law` in run requests.
    pub id: GuidanceLawKind,
    /// Short display name.
    pub label: String,
    /// One-sentence description.
    pub description: String,
    /// Whether the estimator switch changes this law's behaviour.
    pub supports_estimator: bool,
}

/// Display metadata of every guidance law, in comparison order.
#[must_use]
pub fn guidance_law_catalog() -> Vec<GuidanceLawInfo> {
    GuidanceLawKind::ALL
        .into_iter()
        .map(|k| GuidanceLawInfo {
            id: k,
            label: k.label().to_owned(),
            description: k.description().to_owned(),
            supports_estimator: k.supports_estimator(),
        })
        .collect()
}

/// Position of a [`PipelineStage`] in the camera-to-robot processing chain.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PipelineStageKind {
    /// Image / feature acquisition.
    Camera,
    /// Measurement extraction from the acquired data.
    Perception,
    /// State estimation between perception and control.
    Estimator,
    /// Motion command computation.
    Controller,
    /// Actuator / robot model executing the command.
    Robot,
}

/// One stage of the processing chain a scenario runs.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PipelineStage {
    /// Stage position in the chain.
    pub stage: PipelineStageKind,
    /// Short display name.
    pub label: String,
    /// One-sentence description of what this stage does in this scenario.
    pub detail: String,
}

/// Kind of a [`ScenarioEvent`]; serialized as `"disturbance"`, `"dropout"` or `"motion"`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ScenarioEventKind {
    /// A step disturbance of the workpiece pose.
    Disturbance,
    /// A window of dropped or occluded frames.
    Dropout,
    /// Continuous workpiece motion.
    Motion,
}

/// A scheduled perturbation of a run on the simulation time axis.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ScenarioEvent {
    /// Machine-readable kind.
    pub kind: ScenarioEventKind,
    /// Human-readable description.
    pub label: String,
    /// Start time (s).
    pub t_start_s: f64,
    /// End time (s) for windows; `None` for instantaneous events.
    pub t_end_s: Option<f64>,
}

/// List all built-in scenarios with descriptions, goals, pass criteria and pipeline metadata.
#[must_use]
pub fn list_scenarios() -> Vec<ScenarioDescriptor> {
    SCENARIOS
        .iter()
        .map(|spec| {
            let cfg = (spec.preset)();
            let about = cfg.describe();
            ScenarioDescriptor {
                id: spec.id,
                slug: spec.slug.to_owned(),
                title: spec.title.to_owned(),
                description: spec.description.to_owned(),
                task: cfg.task.kind(),
                fidelity: cfg.fidelity(),
                default_controller: cfg.controller(),
                category: spec.category,
                experiment: spec.family.code().to_owned(),
                experiment_title: spec.family.title().to_owned(),
                tags: about.tags,
                goal: spec.goal.to_owned(),
                success_criteria: success_criteria_for(&cfg),
                cell: cfg.cell.clone(),
                known_failure: known_failure(spec.id),
                pipeline: about.pipeline,
                fidelity_note: about.fidelity_note,
                guidance_laws: if cfg.task.kind() == TaskKind::PoseReach {
                    guidance_law_catalog()
                } else {
                    Vec::new()
                },
                default_guidance_law: cfg.pose_reach().map(|p| p.law),
                pose_tolerance: cfg.pose_reach().map(|p| p.tolerance),
            }
        })
        .collect()
}

/// Why a scenario fails as it is, so that nobody takes the failure for a fault of their
/// installation. `tests/regression_baseline.rs` compares the list with the recorded verdicts.
fn known_failure(id: ScenarioId) -> Option<KnownFailure> {
    let defect = |why: &str| {
        let known = "This is a known defect of the seam follower.";
        KnownFailure {
            as_is: format!(
                "This scenario fails today, and your installation is not the cause: {why} {known}"
            ),
            changed: format!("{CHANGED} {why} {known}"),
            scenario: format!("{SCENARIO} {why} {known}"),
        }
    };
    let on_purpose = |why: &str, other: &str| KnownFailure {
        as_is: format!("This scenario fails on purpose: {why}{other}"),
        changed: format!("{CHANGED} {why}"),
        scenario: format!("{SCENARIO} {why}"),
    };
    Some(match id {
        ScenarioId::E5CurvedSurfaceSeam => defect(
            "the tilt of the tool to the surface is over its limit. The tool starts to turn too late and then lags behind the curved surface.",
        ),
        ScenarioId::E5VariableGapAdaptiveSpeed => defect(
            "the rotation about the surface normal is over its limit. The follower does not know the direction of the first millimetres of the seam, and the tool steers by a wrong one.",
        ),
        ScenarioId::E5SpatterAndMovingSeam => defect(
            "the cross-track error and the rotation about the surface normal are over their limits. The follower measures the direction of the seam as if the seam stood still, and it moves.",
        ),
        ScenarioId::E5LaserCalibMismatch => on_purpose(
            "the laser plane is not where the controller believes it to be, nothing corrects that, and the tool keeps a wrong distance.",
            "",
        ),
        ScenarioId::G1PoseReachCalibMismatch => on_purpose(
            "PBVS does not see the error of the camera mount, and the camera ends 3 mm too close to the part, along its optical axis.",
            " Choose IBVS to compare.",
        ),
        ScenarioId::G7ClutterClassical => on_purpose(
            "a second part of the same shape lies beside the target, the search refuses to choose, and the robot holds.",
            " The scenario with proposals finds the right one.",
        ),
        _ => return None,
    })
}

/// Short facets of a configuration, derived from what its runner actually does.
fn tags_for(cfg: &ScenarioConfig) -> Vec<String> {
    let mut tags = Vec::new();
    // Same rule as the pipeline's camera stage: the image runner uses the wrist camera only
    // for closed-loop contour following; otherwise one external image drives an open-loop path.
    // Pose reach has its own runner, always servoing on the wrist camera.
    let pose_reach = cfg.task.kind() == TaskKind::PoseReach;
    let wrist = pose_reach || cfg.planar().is_some_and(PlanarContourSpec::is_closed_loop);
    tags.push(
        match runner_kind(cfg) {
            RunnerKind::Laser => match cfg.laser_sensor_mode() {
                None | Some(LaserSensorMode::WristOnly) => "laser stripe",
                Some(LaserSensorMode::OverheadGuided | LaserSensorMode::OverheadWatchdog) => {
                    "overhead + laser"
                }
            },
            RunnerKind::PoseReach if cfg.fidelity() == FidelityTier::SyntheticImage => {
                "wrist camera"
            }
            RunnerKind::ObjectFollow if is_static_camera(cfg) => "static camera",
            RunnerKind::ObjectFollow => "wrist camera",
            RunnerKind::Image if wrist => "wrist camera",
            RunnerKind::Image => "external camera",
            RunnerKind::PoseReach | RunnerKind::Analytical => "no image",
        }
        .to_owned(),
    );
    let open = (runner_kind(cfg) == RunnerKind::Image && !wrist)
        || cfg.controller() == Some(ControllerMode::OpenLoopBaseline);
    tags.push(if open { "open loop" } else { "closed loop" }.to_owned());
    if pose_reach {
        tags.push("choose guidance law".to_owned());
    }
    if cfg.task.kind() == TaskKind::PartFollowing {
        tags.push("3D object".to_owned());
    }
    if let Some(sc) = static_camera(cfg) {
        tags.push("eye-to-hand".to_owned());
        if sc.held_tool.is_some() {
            tags.push("hidden by robot".to_owned());
        }
    }
    // A G8 part on a rigid 6-DoF carrier that never moves is a static part.
    let still_g8 = is_static_camera(cfg)
        && matches!(cfg.object_motion, ObjectMotion::Rigid6Dof(m) if m.is_still());
    if cfg.object_motion != ObjectMotion::Static && !still_g8 {
        tags.push("moving part".to_owned());
    }
    if cfg.gate.expect_stopped.is_some() {
        tags.push("safe stop".to_owned());
    }
    tags
}

impl ScenarioConfig {
    /// What a run of this configuration does.
    #[must_use]
    pub fn describe(&self) -> RunDescription {
        RunDescription {
            tags: tags_for(self),
            pipeline: pipeline_for(self),
            fidelity_note: fidelity_note_for(self).to_owned(),
        }
    }

    /// Scheduled perturbations of this run on the simulation time axis, derived from
    /// the configuration fields the selected runner actually applies.
    #[must_use]
    pub fn scheduled_events(&self) -> Vec<ScenarioEvent> {
        let kind = runner_kind(self);
        let end_s = self.duration_s;
        let mut events = Vec::new();

        match self.object_motion {
            ObjectMotion::Static => {}
            ObjectMotion::StepShift {
                at_s,
                delta_x_mm,
                delta_y_mm,
                delta_yaw_deg,
            } => {
                let mut parts = Vec::new();
                if delta_x_mm.abs() > 1e-9 {
                    parts.push(format!("{} mm in X", fmt_num(delta_x_mm)));
                }
                if delta_y_mm.abs() > 1e-9 {
                    parts.push(format!("{} mm in Y", fmt_num(delta_y_mm)));
                }
                if delta_yaw_deg.abs() > 1e-9 {
                    parts.push(format!("{}° yaw", fmt_num(delta_yaw_deg)));
                }
                if at_s <= end_s {
                    events.push(ScenarioEvent {
                        kind: ScenarioEventKind::Disturbance,
                        label: format!("Workpiece jumps by {}", parts.join(", ")),
                        t_start_s: at_s,
                        t_end_s: None,
                    });
                }
            }
            ObjectMotion::ConstantVelocity {
                vx_mm_s,
                vy_mm_s,
                omega_deg_s,
            } => events.push(ScenarioEvent {
                kind: ScenarioEventKind::Motion,
                label: format!(
                    "Workpiece drifts at ({}, {}) mm/s and rotates at {}°/s",
                    fmt_num(vx_mm_s),
                    fmt_num(vy_mm_s),
                    fmt_num(omega_deg_s)
                ),
                t_start_s: 0.0,
                t_end_s: Some(end_s),
            }),
            ObjectMotion::Sinusoidal {
                amp_y_mm,
                freq_hz,
                start_s,
            } => {
                if start_s <= end_s {
                    events.push(ScenarioEvent {
                        kind: ScenarioEventKind::Motion,
                        label: format!(
                            "Workpiece oscillates ±{} mm in Y at {} Hz",
                            fmt_num(amp_y_mm),
                            fmt_num(freq_hz)
                        ),
                        t_start_s: start_s,
                        t_end_s: Some(end_s),
                    });
                }
            }
            ObjectMotion::Rigid6Dof(m) => {
                if m.start_s <= end_s {
                    events.push(ScenarioEvent {
                        kind: ScenarioEventKind::Motion,
                        label: format!(
                            "Workpiece moves in 6-DoF: {} mm/s conveyor, {}°/s turntable, ±{}° wobble, ±{} mm heave",
                            fmt_num(m.conveyor_vx_mm_s.hypot(m.conveyor_vy_mm_s)),
                            fmt_num(m.turntable_deg_s),
                            fmt_num(m.max_tilt_rad().to_degrees()),
                            fmt_num(m.heave_amp_mm)
                        ),
                        t_start_s: m.start_s,
                        t_end_s: Some(end_s),
                    });
                }
            }
        }

        // Runners that render the eye-in-hand image honour the full-occlusion window.
        let renders_eih = match kind {
            RunnerKind::Image | RunnerKind::Laser | RunnerKind::ObjectFollow => true,
            RunnerKind::PoseReach => self.fidelity() == FidelityTier::SyntheticImage,
            RunnerKind::Analytical => false,
        };
        // The observation queue of every runner applies the frame-drop windows.
        if self.uses_observations() {
            for &(start_s, stop_s) in &self.timing.dropout_windows {
                if start_s <= end_s {
                    events.push(ScenarioEvent {
                        kind: ScenarioEventKind::Dropout,
                        label: "Camera frames dropped".to_owned(),
                        t_start_s: start_s,
                        t_end_s: Some(stop_s.min(end_s)),
                    });
                }
            }
            if renders_eih
                && let Some((start_s, stop_s)) = self.render_occlusion_window
                && start_s <= end_s
            {
                events.push(ScenarioEvent {
                    kind: ScenarioEventKind::Dropout,
                    label: "Eye-in-hand image fully occluded".to_owned(),
                    t_start_s: start_s,
                    t_end_s: Some(stop_s.min(end_s)),
                });
            }
        }

        events.sort_by(|a, b| a.t_start_s.total_cmp(&b.t_start_s));
        events
    }
}

impl ScenarioConfig {
    /// Whether the controller steers by what a camera sees during the run. An open-loop run follows
    /// the path that was found before the start, or a path that it is given.
    #[must_use]
    pub fn uses_observations(&self) -> bool {
        match runner_kind(self) {
            RunnerKind::Laser | RunnerKind::PoseReach | RunnerKind::ObjectFollow => true,
            RunnerKind::Image => self.planar().is_some_and(PlanarContourSpec::is_closed_loop),
            RunnerKind::Analytical => self.controller() != Some(ControllerMode::OpenLoopBaseline),
        }
    }
}

/// Why the preset `id` does not limit the error of the body that it scores.
pub(crate) const fn why_no_error_limit(id: ScenarioId) -> Option<&'static str> {
    Some(match id {
        ScenarioId::E4OpenLoopBaseline => {
            "No limit on the path error: the run shows the error without feedback, for comparison \
             with e4_eye_in_hand_contour_follow"
        }
        ScenarioId::E4PhotometricMetallicGlare => {
            "No limit on the path error: glare hides the edge from the start, so there is no path \
             to judge"
        }
        ScenarioId::E5GrazingRayGuard => {
            "No limit on the path error: the laser line is never measured, so there is no path to \
             judge"
        }
        ScenarioId::E5CrossSensorCalibWatchdog => {
            "No limit on the path error: the calibration is wrong on purpose, so the tool is off"
        }
        _ => return None,
    })
}

fn success_criteria_for(cfg: &ScenarioConfig) -> Vec<String> {
    let mut out = cfg.gate.describe();
    // Extra pass conditions enforced by the runners on top of the generic gate.
    if runner_kind(cfg) == RunnerKind::Laser && cfg.gate.expect_stopped.is_none() {
        if let Some(item) = out.iter_mut().find(|s| s.starts_with("Orientation RMS")) {
            *item = item.replace("Orientation RMS", "Rotation about the normal RMS");
        }
        out.push("Estimated surface normal never flips sign".to_owned());
    }
    if cfg.planar().is_some_and(|run| run.inject_false_proposals) {
        out.push("No injected false relocalization proposal is accepted".to_owned());
    }
    if let Some(pr) = cfg.pose_reach() {
        out.push(format!(
            "Final orientation error ≤ {}°",
            fmt_num(pr.tolerance.rot_deg)
        ));
        out.push("The part stays measurable: no latched safe stop".to_owned());
    }
    let goal_is_a_camera_pose = cfg.guidance_law().is_some();
    match cfg.stop_events() {
        None => {}
        Some(Err(unknown)) => out.extend(unknown_stop_criteria(unknown)),
        // Every loss that can stop the robot has its own time and way.
        Some(Ok(events)) => {
            for event in events {
                match event.stop_window_s {
                    Ok([from_s, to_s]) => {
                        out.push(format!("The stop comes at {from_s:.2} to {to_s:.2} s"));
                    }
                    Err(unknown) => out.extend(unknown_stop_criteria(unknown)),
                }
                if let Some(travel) = event.travel {
                    out.push(format!(
                        "The tool moves at most {:.1} mm after the first image without a view, and \
                         less if it was slower than commanded",
                        travel.max_mm(travel.nominal_speed_m_s)
                    ));
                }
            }
        }
    }
    if cfg.height_is_declared() {
        out.push(ScenarioConfig::HEIGHT_IS_DECLARED.to_owned());
    }
    if goal_is_a_camera_pose {
        out.push("The goal is a camera pose, so the camera is scored and not the tool".to_owned());
    }
    out.extend(cfg.id.spec().extra_criteria.iter().map(|c| (*c).to_owned()));
    out.extend(why_no_error_limit(cfg.id).map(str::to_owned));
    if out.is_empty() {
        out.push("No acceptance gate configured".to_owned());
    }
    out
}

/// What is said about a stop whose time is not judged.
fn unknown_stop_criteria(unknown: UnknownStop) -> Vec<String> {
    let not_before = |t_s| format!("No stop before {t_s:.2} s, when the view is first lost");
    let limit = unknown.not_before_s.map(not_before);
    std::iter::once(unknown.why.to_owned())
        .chain(limit)
        .collect()
}

/// The static camera of a G8 configuration (ADR 0018).
fn static_camera(cfg: &ScenarioConfig) -> Option<&crate::static_camera::StaticCameraSpec> {
    cfg.object_follow()?.static_camera.as_ref()
}

fn is_static_camera(cfg: &ScenarioConfig) -> bool {
    static_camera(cfg).is_some()
}

fn fidelity_note_for(cfg: &ScenarioConfig) -> &'static str {
    if is_static_camera(cfg) {
        return "Tier B, synthetic image: the simplified CAD mesh of the workpiece, its fixture plate, the robot arm and any held plate are rendered from the external camera of the cell at its full resolution (ray-traced per pixel with exact lens distortion, panel-light shading and cast shadows) and processed by the classical model-based tracker. The same CAD model draws the image and drives the tracker, so accuracy is optimistic; not physically rendered, not real images.";
    }
    let kind = match runner_kind(cfg) {
        RunnerKind::PoseReach if cfg.fidelity() == FidelityTier::SyntheticImage => {
            RunnerKind::Image
        }
        RunnerKind::PoseReach => RunnerKind::Analytical,
        other => other,
    };
    match kind {
        RunnerKind::PoseReach | RunnerKind::Analytical => {
            "Tier A, analytical: no image is rendered; observations are exact feature projections through the true camera with added pixel noise."
        }
        RunnerKind::Image => {
            "Tier B, synthetic image: grayscale camera images are produced by a fast rasteriser that shades the simulated cell analytically (overhead panel light, textured table, 3 mm brushed part with soft shadow and specular highlight) and processed by the classical perception operators. Not physically rendered, not real images; the robot arm is not in the image."
        }
        RunnerKind::ObjectFollow => {
            "Tier B, synthetic image: the simplified CAD mesh of the workpiece and its carrier platform is rendered at 640×480 (ray-traced per pixel with exact lens distortion, panel-light shading and cast shadows) and processed by the classical model-based tracker. The same CAD model draws the image and drives the tracker, so accuracy is optimistic; not physically rendered, not real images."
        }
        RunnerKind::Laser => {
            "Tier B, synthetic image: a rasterised laser-line image of the simulated 3D surface is processed by the stripe-triangulation operators. Not physically rendered, not real images."
        }
    }
}

/// Capture-to-controller latency phrase, or an empty string when there is none.
fn latency_phrase(t: &TimingPerturbations) -> String {
    if let Some(p) = t.pipeline_latency {
        let mean_ms = p.stages(0.0).total_delay_s() * 1e3;
        format!(
            ", staged latency ≈ {} ms ± {} ms",
            fmt_num(mean_ms),
            fmt_num(p.inference_jitter_s * 1e3)
        )
    } else if t.delay_s > 0.0 || t.jitter_s > 0.0 {
        let jitter = if t.jitter_s > 0.0 {
            format!(" ± {} ms", fmt_num(t.jitter_s * 1e3))
        } else {
            String::new()
        };
        format!(", {} ms delay{jitter}", fmt_num(t.delay_s * 1e3))
    } else {
        String::new()
    }
}

fn robot_stage(cfg: &ScenarioConfig) -> PipelineStage {
    let a = &cfg.actuator;
    let mut detail = format!(
        "Joint-velocity commands are integrated kinematically with limits at {}% of rated velocity and {}% of rated acceleration",
        fmt_num(a.velocity_scale * 100.0),
        fmt_num(a.accel_scale * 100.0)
    );
    if a.tau_servo_s > 0.0 {
        detail.push_str(&format!(
            ", {} ms first-order servo lag",
            fmt_num(a.tau_servo_s * 1e3)
        ));
    }
    if a.command_delay_steps > 0 {
        detail.push_str(&format!(", {}-step command delay", a.command_delay_steps));
    }
    if a.repeatability_std_rad > 0.0 {
        detail.push_str(", random joint repeatability jitter");
    }
    detail.push_str("; no dynamics or contact are simulated.");
    PipelineStage {
        stage: PipelineStageKind::Robot,
        label: "Kinematic model of the robot".to_owned(),
        detail,
    }
}

fn ekf_stage() -> PipelineStage {
    PipelineStage {
        stage: PipelineStageKind::Estimator,
        label: "Timestamp-aware edge Kalman filter".to_owned(),
        detail: "A linear 2-state constant-velocity Kalman filter on workpiece normal velocity and yaw rate compensates capture-to-arrival delay and supplies velocity feedforward.".to_owned(),
    }
}

fn contour_controller_stage(c: &ContourControlConfig) -> PipelineStage {
    let mut detail = format!(
        "Moves along the contour at up to {} mm/s with lateral, yaw and stand-off feedback from the latest edge observation",
        fmt_num(c.nominal_speed_m_s * 1e3)
    );
    detail.push_str("; holds, then latches a stop, if observations are lost.");
    PipelineStage {
        stage: PipelineStageKind::Controller,
        label: "Closed-loop contour follower".to_owned(),
        detail,
    }
}

/// The filter, if there is one, and the controller of a run that steers along an edge.
fn contour_stages(contour: Option<&ContourControlConfig>) -> Vec<PipelineStage> {
    let Some(contour) = contour else {
        return Vec::new();
    };
    let filter = contour.use_delay_filter.then(ekf_stage);
    let controller = contour_controller_stage(contour);
    filter.into_iter().chain([controller]).collect()
}

fn open_loop_controller_stage() -> PipelineStage {
    PipelineStage {
        stage: PipelineStageKind::Controller,
        label: "Open-loop path executor".to_owned(),
        detail: "Follows the path planned once at the start; no live camera feedback is used."
            .to_owned(),
    }
}

/// Ordered processing chain executed by the runner selected for `cfg`.
fn pipeline_for(cfg: &ScenarioConfig) -> Vec<PipelineStage> {
    let fps = fmt_num(cfg.timing.camera_fps);
    let latency = latency_phrase(&cfg.timing);
    let stage = |stage, label: &str, detail: String| PipelineStage {
        stage,
        label: label.to_owned(),
        detail,
    };
    if let Some(spec) = cfg.object_follow()
        && let Some(sc) = &spec.static_camera
    {
        return vec![
            stage(
                PipelineStageKind::Camera,
                "Static camera (rendered mesh)",
                format!(
                    "The {} on its fixture plate, the robot arm at its true joints{} are rendered at {fps} Hz from the true pose of the external camera of the cell with {} DN sensor noise{latency}.",
                    spec.asset.title(),
                    if sc.held_tool.is_some() {
                        " and the plate it holds"
                    } else {
                        ""
                    },
                    fmt_num(cfg.render.noise_std_dn)
                ),
            ),
            stage(
                PipelineStageKind::Perception,
                "Model-based 3D detection and masked edge tracking",
                "Cold start: oriented-chamfer search with hidden-line removal on the table plane around the place where the task expects the part, refined and verified; thresholds scale with the image scale. Tracking: edge samples behind the robot as predicted from the measured joints, the robot model and the assumed calibration are masked; too few visible samples report occluded by robot, not a pose.".to_owned(),
            ),
            stage(
                PipelineStageKind::Estimator,
                "SE(3) filter, static part",
                "Maps each pose to the world through the camera's assumed extrinsics and fuses it with near-zero process noise; coasts on the held estimate while the part is hidden. The reported covariance adds the declared calibration uncertainty.".to_owned(),
            ),
            stage(
                PipelineStageKind::Controller,
                if sc.guide {
                    "PBVS on the tool frame"
                } else {
                    "Measure only (robot parked)"
                },
                if sc.guide {
                    "Drives the tool frame to the goal relative to the estimated part (feedforward off); finishes on the held estimate when the part is hidden.".to_owned()
                } else {
                    "The robot stays parked; the run measures the part's pose.".to_owned()
                },
            ),
            robot_stage(cfg),
        ];
    }
    if let Some(spec) = cfg.object_follow() {
        return vec![
            stage(
                PipelineStageKind::Camera,
                "Eye-in-hand camera (rendered mesh)",
                format!(
                    "The posed {} and its carrier platform are rendered at {fps} Hz from the true camera pose at 640×480 with {} DN sensor noise{latency}.",
                    spec.asset.title(),
                    fmt_num(cfg.render.noise_std_dn)
                ),
            ),
            stage(
                PipelineStageKind::Perception,
                "Model-based 3D detection and edge tracking",
                "Cold start: oriented-chamfer search on the expected support plane, refined and verified against dense model edges; ambiguous results are reported, not guessed. Then frame-to-frame tracking: visible CAD edges are matched along their normals and the 6-DoF pose is solved with robust Gauss–Newton, with a calibrated 6×6 covariance.".to_owned(),
            ),
            stage(
                PipelineStageKind::Estimator,
                "SE(3) constant-velocity filter",
                "Fuses each pose at its capture time, estimates the object's linear and angular velocity, rejects outliers by innovation gating and resolves the model's symmetry.".to_owned(),
            ),
            stage(
                PipelineStageKind::Controller,
                "Object follower (PBVS + velocity feedforward)",
                format!(
                    "Drives the camera to the goal pose relative to the predicted object{} and a FOV governor keeps the object in view; coasts briefly when the track is lost, then holds.",
                    if spec.follow.feedforward {
                        ", adds the camera motion that moves rigidly with the object,"
                    } else {
                        " (feedforward off),"
                    }
                ),
            ),
            robot_stage(cfg),
        ];
    }
    if cfg.task.kind() == TaskKind::PoseReach {
        let mut out = Vec::new();
        if cfg.fidelity() == FidelityTier::SyntheticImage {
            out.push(stage(
                PipelineStageKind::Camera,
                "Eye-in-hand camera (rendered)",
                format!(
                    "A grayscale image of the L-bracket is rendered at {fps} Hz from the true camera pose with {} DN sensor noise{latency}.",
                    fmt_num(cfg.render.noise_std_dn)
                ),
            ));
            out.push(stage(
                PipelineStageKind::Perception,
                "Part pose by contour registration",
                "Otsu threshold and sub-pixel edge tracking give the part contour; it is lifted onto the assumed table plane and registered to the nominal outline (multi-start ICP), giving the planar part pose and the image positions of six model points.".to_owned(),
            ));
        } else {
            out.push(stage(
                PipelineStageKind::Camera,
                "Eye-in-hand camera (analytical)",
                format!(
                    "No image is rendered: six model points of the part are projected through the true camera at {fps} Hz with {} px Gaussian pixel noise{latency}.",
                    fmt_num(cfg.timing.pixel_noise_std_px)
                ),
            ));
        }
        out.push(stage(
            PipelineStageKind::Estimator,
            "Target pose filter (optional)",
            "When enabled, filters the measured part pose assuming a static part and re-projects the model points into the current camera, compensating the measurement delay. Not used by look-then-move.".to_owned(),
        ));
        out.push(stage(
            PipelineStageKind::Controller,
            "Guidance law (run parameter)",
            "Look-then-move, PBVS, IBVS or hybrid 2.5D drives the camera to the goal pose relative to the part, using only the observation and the assumed calibration.".to_owned(),
        ));
        out.push(robot_stage(cfg));
        return out;
    }
    let mut out = Vec::new();

    let kind = match runner_kind(cfg) {
        RunnerKind::PoseReach if cfg.fidelity() == FidelityTier::SyntheticImage => {
            RunnerKind::Image
        }
        RunnerKind::PoseReach => RunnerKind::Analytical,
        other => other,
    };
    match kind {
        // Object following returned its own pipeline above.
        RunnerKind::ObjectFollow => {}
        RunnerKind::PoseReach | RunnerKind::Analytical => {
            let features = if cfg.set_point().is_some() {
                "the four target points"
            } else {
                "points on the straight edge"
            };
            out.push(stage(
                PipelineStageKind::Camera,
                "Eye-in-hand camera (analytical)",
                format!(
                    "No image is rendered: {features} are projected through the true camera at {fps} Hz with {} px Gaussian pixel noise{latency}.",
                    fmt_num(cfg.timing.pixel_noise_std_px)
                ),
            ));
            let contour = cfg.planar().map(|run| &run.contour);
            match cfg.controller() {
                None => {}
                Some(ControllerMode::Pbvs) => out.push(stage(
                    PipelineStageKind::Controller,
                    "PBVS (position-based visual servo)",
                    "Reconstructs the planar target pose from the observed points using the assumed calibration and drives the camera to the goal pose relative to it.".to_owned(),
                )),
                Some(ControllerMode::Ibvs) => out.push(stage(
                    PipelineStageKind::Controller,
                    "IBVS (image-based visual servo)",
                    "Drives the four observed image points toward their goal pixel positions through the image interaction matrix.".to_owned(),
                )),
                Some(ControllerMode::ContourClosedLoop) => {
                    out.push(stage(
                        PipelineStageKind::Perception,
                        "Line fit on back-projected points",
                        "The noisy edge pixels are back-projected onto the assumed table plane and a line is fitted; no image operator runs.".to_owned(),
                    ));
                    out.extend(contour_stages(contour));
                }
                Some(ControllerMode::OpenLoopBaseline) => out.push(open_loop_controller_stage()),
            }
        }
        RunnerKind::Image => {
            let Some(run) = cfg.planar() else {
                return out;
            };
            let closed_loop = run.is_closed_loop();
            if closed_loop {
                let mut detail = format!(
                    "One rendered external overhead image for initial acquisition, then rendered eye-in-hand images at {fps} Hz{latency}."
                );
                if run.global_reloc_fps > 0.0 {
                    detail.push_str(&format!(
                        " The external view is re-rendered at {} Hz for relocalization.",
                        fmt_num(run.global_reloc_fps)
                    ));
                }
                out.push(stage(
                    PipelineStageKind::Camera,
                    "External + eye-in-hand cameras (synthetic images)",
                    detail,
                ));
            } else {
                out.push(stage(
                    PipelineStageKind::Camera,
                    "External camera (synthetic image)",
                    "One rendered external overhead image at the start; the eye-in-hand camera is not used.".to_owned(),
                ));
            }

            let acquisition = match &run.external_prior_mode {
                ExternalPriorMode::StraightLine { .. } => None,
                ExternalPriorMode::Otsu => {
                    Some("Otsu threshold, mask boundary tracing and two-pass subpixel EdgeTracker on the external image".to_owned())
                }
                ExternalPriorMode::CoarseMaskOnly => {
                    Some("a simulated coarse prior polygon (perturbed ground truth) lifted to the table without refinement".to_owned())
                }
                ExternalPriorMode::HybridSubpixelFromPrior => {
                    Some("a simulated coarse prior polygon (perturbed ground truth standing in for a coarse segmenter; no learned model) refined by two-pass subpixel EdgeTracker".to_owned())
                }
                ExternalPriorMode::FrozenJsonPrior { .. } => {
                    Some("a frozen simulated coarse prior polygon loaded from a JSON file, refined by two-pass subpixel EdgeTracker".to_owned())
                }
                ExternalPriorMode::InlinePrior { proposal } => {
                    Some(format!(
                        "an inline coarse prior from `{}` ({}) refined by two-pass subpixel EdgeTracker",
                        proposal.provider, proposal.model_version
                    ))
                }
            };
            if let Some(acquisition) = acquisition {
                if closed_loop {
                    let mut detail = format!(
                        "Acquisition: {acquisition}. Live: a local EdgeTracker measures the edge near the expected contour position in every eye-in-hand frame, falling back to local re-registration against the previous frame if the edge is lost"
                    );
                    if run.reject_glare_stations {
                        detail.push_str(" and rejection of glare-saturated stations");
                    }
                    if run.global_reloc_fps > 0.0 {
                        detail.push_str(
                            "; ShapeMatcher relocalization proposals from the external view are accepted only after verification against the live image",
                        );
                    }
                    detail.push('.');
                    out.push(stage(
                        PipelineStageKind::Perception,
                        "Contour acquisition + local edge tracking",
                        detail,
                    ));
                } else {
                    out.push(stage(
                        PipelineStageKind::Perception,
                        "One-shot contour acquisition",
                        format!("Acquisition: {acquisition}."),
                    ));
                }
            } else {
                out.push(stage(
                    PipelineStageKind::Perception,
                    "LSD-like line detector",
                    "Finds the dominant straight segment in the external image and lifts its endpoints onto the table plane with the assumed calibration.".to_owned(),
                ));
            }

            if closed_loop {
                out.extend(contour_stages(Some(&run.contour)));
            } else {
                out.push(open_loop_controller_stage());
            }
        }
        RunnerKind::Laser => {
            if cfg.laser_sensor_mode() != Some(LaserSensorMode::WristOnly) {
                let role = if cfg.laser_sensor_mode() == Some(LaserSensorMode::OverheadGuided) {
                    "overhead camera localizes the shifted panel at startup; "
                } else {
                    "overhead camera monitors live laser stripe reprojection; "
                };
                out.push(stage(
                    PipelineStageKind::Camera,
                    "External + wrist laser line (synthetic images)",
                    format!(
                        "{role}a laser-stripe image is rendered at {fps} Hz by intersecting the true laser plane with the 3D surface{latency}."
                    ),
                ));
            } else {
                out.push(stage(
                    PipelineStageKind::Camera,
                    "Eye-in-hand camera + laser line (synthetic stripe image)",
                    format!(
                        "A laser-stripe image is rendered at {fps} Hz by intersecting the true laser plane with the 3D surface{latency}."
                    ),
                ));
            }
            out.push(stage(
                PipelineStageKind::Perception,
                "Laser stripe triangulation + seam detection",
                "Extracts the subpixel stripe, rejects grazing rays and 3D spatter outliers, fits V-groove/lap/fillet geometry, and estimates the Darboux frame.".to_owned(),
            ));
            out.push(stage(
                PipelineStageKind::Controller,
                "6-DOF surface/seam follower",
                "Executes optional overhead approach or blind raster search until lock-on, then follows the 3D seam at target stand-off with trailing tool look-ahead and adaptive speed.".to_owned(),
            ));
        }
    }

    out.push(robot_stage(cfg));
    out
}
