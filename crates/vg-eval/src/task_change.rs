//! Another task for a configuration that a user is editing: [`change_task`].

use anyhow::Result;
use serde::{Deserialize, Serialize};
use vg_control::DEFAULT_STANDOFF_M;
use vg_core::FidelityTier;
use vg_sim::{Cell, ObjectMotion, Shading};

use crate::runner::editable_preset;
use crate::scenarios::{
    ControllerMode, ScenarioConfig, ScenarioId, Task, TaskKind, set_controller,
};
use crate::tip::PRESET_TOOL_GAP_MM;

/// What the user has chosen. Without images the controller decides between following a contour and
/// moving to a set point, so all three can lead to another task.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TaskChange {
    /// The task itself.
    Kind(TaskKind),
    /// The controller of a contour or set-point run.
    Controller(ControllerMode),
    /// How the run measures.
    Fidelity(FidelityTier),
}

/// Settings of the user that the task of the configuration has no place for. They come back with
/// the task that has one.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct KeptSettings {
    /// The blocks of the tasks that the user has left, at most one of each kind.
    pub tasks: Vec<Task>,
    /// The `cell` of the configuration for each of these tasks that had one.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub cells: Vec<(TaskKind, String)>,
    /// The other `object_motion`: a 3D part moves only with its platform, and a flat part usually
    /// without one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub object_motion: Option<ObjectMotion>,
    /// The `render.shading` that a seam run, with its own renderer, cannot have.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub shading: Option<Shading>,
    /// `tool_gap_mm` and `tool_error_mm_deg` of a contour run in a cell with a tool, while the run is
    /// in one without.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub at_tool: Option<(f64, Option<[f64; 6]>)>,
}

/// The scenario whose settings a task gets that the scenario of the configuration does not have.
const fn usual_scenario(kind: TaskKind) -> ScenarioId {
    match kind {
        TaskKind::PlanarContour => ScenarioId::E4EyeInHandContourFollow,
        TaskKind::Seam => ScenarioId::E5TiltedPlaneLaser,
        TaskKind::PoseReach => ScenarioId::G1PoseReachNominal,
        TaskKind::PartFollowing => ScenarioId::G7DomeConveyorWobble,
        TaskKind::SetPoint => ScenarioId::E0PbvsConverge,
    }
}

const fn is_platform(motion: &ObjectMotion) -> bool {
    matches!(motion, ObjectMotion::Rigid6Dof(_))
}

/// `cfg` after `change`, for `cell`, and what is kept of it.
///
/// Another task gets the block that `kept` has of it. Without one it gets that of a preset: of the
/// scenario of `cfg` if it has this task. A changed controller gives the same block as in a request
/// ([`crate::ScenarioOverrides::controller`]). A contour and a set point have the same start, except
/// if the user asks for a task by its name and `kept` has it: then it is as it was. The
/// settings beside the task stay, except an `object_motion` that a 3D part cannot have and a
/// `render.shading` that a seam run cannot have.
///
/// `cell` is the one that the user has chosen for the runs. With `None` they are made in the cell
/// that the configuration names ([`ScenarioConfig::own_cell`]). A block of a preset brings the name
/// of the cell that the preset is made for, and one of `kept` the name that it was left with.
///
/// The result is not validated: `cfg` may have any values.
///
/// # Errors
/// If the geometry of a preset does not fit into the cell, or `cfg` names a cell that there is not.
pub fn change_task(
    cell: Option<&Cell>,
    mut cfg: ScenarioConfig,
    mut kept: KeptSettings,
    change: TaskChange,
) -> Result<(ScenarioConfig, KeptSettings)> {
    let was = cfg.task.clone();
    let own = ScenarioConfig::preset(cfg.id);
    let preset = |own_fits, kind| {
        let id = if own_fits {
            own.id
        } else {
            usual_scenario(kind)
        };
        let made_for = ScenarioConfig::preset(id).own_cell()?;
        editable_preset(cell.unwrap_or(made_for), id)
    };
    let of_preset = |own_fits, kind| {
        let from = preset(own_fits, kind)?;
        anyhow::Ok(Some((from.task, from.cell)))
    };
    let was_cell = cfg.cell.clone();
    // A controller gives the block of the other task without images. It fits into every cell.
    let in_this_cell = |new: Option<Task>| new.map(|task| (task, was_cell.clone()));
    let new = match change {
        TaskChange::Kind(kind) if kind == was.kind() => None,
        TaskChange::Kind(kind) => of_preset(own.task.kind() == kind, kind)?,
        TaskChange::Controller(controller) => {
            in_this_cell(set_controller(&mut cfg.task, controller))
        }
        TaskChange::Fidelity(tier) => match &mut cfg.task {
            Task::PlanarContour(spec) => {
                spec.fidelity = tier;
                let controller = spec.controller;
                // On images `pbvs` and `ibvs` are words of a contour run, too.
                in_this_cell(set_controller(&mut cfg.task, controller))
            }
            Task::SetPoint(_) if tier == FidelityTier::SyntheticImage => {
                let on_images = own.fidelity() == FidelityTier::SyntheticImage;
                of_preset(own.planar().is_some() && on_images, TaskKind::PlanarContour)?
            }
            Task::PoseReach(spec) => {
                spec.fidelity = tier;
                None
            }
            Task::SetPoint(_) | Task::Seam(_) | Task::PartFollowing(_) => None,
        },
    };
    if let Some((new, made_for)) = new {
        let kind = new.kind();
        let mine = kept.tasks.iter().position(|task| task.kind() == kind);
        let named = kept.cells.iter().position(|(of, _)| *of == kind);
        let named = named.map(|i| kept.cells.remove(i).1);
        (cfg.task, cfg.cell) = match mine {
            Some(i) => (kept.tasks.remove(i), named),
            None => (new, made_for),
        };
        choose(&mut cfg.task, change);
        // Who asks for a task again gets it as it was. A choice within the run goes on from there.
        if mine.is_none() || !matches!(change, TaskChange::Kind(_)) {
            keep_start(&was, &mut cfg.task);
        }
        let cell = match cell {
            Some(chosen) => chosen,
            None => cfg.own_cell()?,
        };
        fit_to_cell(cell, &mut cfg.task, &mut kept.at_tool);
        kept.tasks.retain(|task| task.kind() != was.kind());
        kept.cells.retain(|(of, _)| *of != was.kind());
        kept.cells.extend(was_cell.map(|cell| (was.kind(), cell)));
        kept.tasks.push(was);
    }

    let platform = cfg.task.kind() == TaskKind::PartFollowing;
    // One that would fit now is older than the one in use.
    let fitting = kept.object_motion.take_if(|m| is_platform(m) == platform);
    if is_platform(&cfg.object_motion) != platform {
        let motion = match fitting {
            None if platform => {
                let from = preset(is_platform(&own.object_motion), TaskKind::PartFollowing)?;
                Some(from.object_motion)
            }
            fitting => fitting,
        };
        if let Some(motion) = motion {
            kept.object_motion = Some(std::mem::replace(&mut cfg.object_motion, motion));
        }
    }
    if cfg.seam().is_some() {
        if cfg.render.shading != Shading::Lit {
            kept.shading = Some(std::mem::replace(&mut cfg.render.shading, Shading::Lit));
        }
    } else if let Some(shading) = kept.shading.take() {
        cfg.render.shading = shading;
    }
    Ok((cfg, kept))
}

/// The choice of the user also holds for a block that was made before it.
fn choose(task: &mut Task, change: TaskChange) {
    match (task, change) {
        (Task::PlanarContour(spec), TaskChange::Controller(controller)) => {
            spec.controller = controller;
            // On images no controller leads to another task.
            spec.fidelity = FidelityTier::Analytical;
        }
        (Task::PlanarContour(spec), TaskChange::Fidelity(tier)) => spec.fidelity = tier,
        (Task::SetPoint(spec), TaskChange::Controller(controller)) => {
            spec.controller = controller.to_set_point().unwrap_or(spec.controller);
        }
        _ => {}
    }
}

/// A contour and a set point start the same way. A run on images does not read the offset, so its
/// one is not taken over.
fn keep_start(from: &Task, to: &mut Task) {
    let (pose, offset) = match from {
        Task::PlanarContour(spec) => (
            spec.initial_object_pose,
            (spec.fidelity == FidelityTier::Analytical).then_some(spec.initial_offset_mm_deg),
        ),
        Task::SetPoint(spec) => (spec.initial_object_pose, Some(spec.initial_offset_mm_deg)),
        Task::Seam(_) | Task::PoseReach(_) | Task::PartFollowing(_) => return,
    };
    match to {
        Task::PlanarContour(spec) => {
            spec.initial_object_pose = pose;
            if let Some(offset) = offset.filter(|_| spec.fidelity == FidelityTier::Analytical) {
                spec.initial_offset_mm_deg = offset;
            }
        }
        Task::SetPoint(spec) => {
            spec.initial_object_pose = pose;
            spec.initial_offset_mm_deg = offset.unwrap_or(spec.initial_offset_mm_deg);
        }
        Task::Seam(_) | Task::PoseReach(_) | Task::PartFollowing(_) => {}
    }
}

/// The block may have been made for another cell. What depends on the tool then fits to `cell`, and
/// a gap that is there stays. `at_tool` keeps what a cell without a tool has no use for.
fn fit_to_cell(cell: &Cell, task: &mut Task, at_tool: &mut Option<(f64, Option<[f64; 6]>)>) {
    let has_tool = cell.tool().is_some();
    match task {
        Task::PlanarContour(run) if has_tool => {
            run.contour.desired_standoff_m = None;
            if run.tool_gap_mm.is_none() {
                let (gap, error) = at_tool.take().unwrap_or((PRESET_TOOL_GAP_MM, None));
                run.tool_gap_mm = Some(gap);
                run.tool_error_mm_deg = run.tool_error_mm_deg.or(error);
            }
        }
        Task::PlanarContour(run) => {
            run.contour
                .desired_standoff_m
                .get_or_insert(DEFAULT_STANDOFF_M);
            let error = run.tool_error_mm_deg.take();
            if let Some(gap) = run.tool_gap_mm.take()
                && (gap, error) != (PRESET_TOOL_GAP_MM, None)
            {
                *at_tool = Some((gap, error));
            }
        }
        Task::Seam(seam) if has_tool => {
            seam.laser.control.desired_standoff_m = None;
            seam.laser.control.tool_lookahead_m = None;
        }
        Task::Seam(_) | Task::PoseReach(_) | Task::PartFollowing(_) | Task::SetPoint(_) => {}
    }
}
