//! The task of a configuration that a user is editing, changed by the task itself, the controller or
//! the fidelity.

use serde_json::{Value, json};
use vg_core::FidelityTier;
use vg_eval::{
    ControllerMode, KeptSettings, SCENARIOS, ScenarioConfig, ScenarioId, ScenarioOverrides,
    TaskChange, TaskKind, cell_notes, change_task, editable_preset, scenario_workcell,
};
use vg_sim::{Cell, FIXED_CAMERA_CELL};

mod tool_cell;
use tool_cell::with_tool;

const KINDS: [TaskKind; 5] = [
    TaskKind::PlanarContour,
    TaskKind::Seam,
    TaskKind::PoseReach,
    TaskKind::PartFollowing,
    TaskKind::SetPoint,
];
const CONTOUR: ScenarioId = ScenarioId::E4EyeInHandContourFollow;
const LINE: ScenarioId = ScenarioId::E0LineFollowDisturbance;
const POINT: ScenarioId = ScenarioId::E0PbvsConverge;

/// A configuration on the page: what it is, and what is kept of it.
#[derive(Clone)]
struct Draft<'a> {
    cell: &'a Cell,
    cfg: ScenarioConfig,
    kept: KeptSettings,
}

impl<'a> Draft<'a> {
    fn of(cell: &'a Cell, id: ScenarioId) -> Self {
        Self {
            cell,
            cfg: editable_preset(cell, id).unwrap(),
            kept: KeptSettings::default(),
        }
    }

    #[track_caller]
    fn change(&mut self, change: TaskChange) -> &mut Self {
        let (cfg, kept) = (self.cfg.clone(), self.kept.clone());
        (self.cfg, self.kept) = change_task(Some(self.cell), cfg, kept, change).unwrap();
        self
    }

    #[track_caller]
    fn starts(&self) {
        self.cfg.validate().unwrap();
        scenario_workcell(self.cell, &self.cfg).unwrap();
    }

    /// Changes one setting, as the form does.
    fn set(&mut self, pointer: &str, value: Value) {
        let mut cfg = json(&self.cfg);
        *cfg.pointer_mut(pointer).expect("a setting") = value;
        self.cfg = serde_json::from_value(cfg).unwrap();
    }
}

fn json(cfg: &ScenarioConfig) -> Value {
    serde_json::to_value(cfg).unwrap()
}

/// From every scenario to every task and back, also by way of a third one: each configuration can
/// run, and the way back gives the one from before.
#[test]
fn every_scenario_gets_every_task_and_comes_back() {
    let cell = Cell::built_in();
    for spec in SCENARIOS {
        let first = Draft::of(cell, spec.id);
        let home = TaskChange::Kind(first.cfg.task.kind());
        for kind in KINDS {
            let mut draft = first.clone();
            draft.change(TaskChange::Kind(kind)).starts();
            assert_eq!(draft.cfg.task.kind(), kind);
            assert_eq!(json(&draft.clone().change(home).cfg), json(&first.cfg));
            for third in KINDS {
                let mut draft = draft.clone();
                draft.change(TaskChange::Kind(third)).starts();
                assert_eq!(json(&draft.change(home).cfg), json(&first.cfg));
            }
        }
    }
}

/// The new block is the one of the scenario itself, if it has one.
#[test]
fn a_task_gets_the_settings_of_its_scenario() {
    let cell = Cell::built_in();
    let fast = ScenarioId::G7DomeFastMotion;
    let mut draft = Draft::of(cell, CONTOUR);
    draft.cfg.id = fast;
    draft.change(TaskChange::Kind(TaskKind::PartFollowing));
    let own = editable_preset(cell, fast).unwrap();
    assert_eq!(json(&draft.cfg)["task"], json(&own)["task"]);
    assert_eq!(draft.cfg.object_motion, own.object_motion);
}

/// Without images the controller decides the task, with the same result as in a request.
#[test]
fn a_controller_gives_the_same_run_as_in_a_request() {
    let torch = with_tool("change-request", 0.0, 0.3);
    for cell in [Cell::built_in(), &torch] {
        for (id, controller) in [
            (LINE, ControllerMode::Pbvs),
            (LINE, ControllerMode::Ibvs),
            (LINE, ControllerMode::OpenLoopBaseline),
            (POINT, ControllerMode::Ibvs),
            (POINT, ControllerMode::ContourClosedLoop),
            (POINT, ControllerMode::OpenLoopBaseline),
            (CONTOUR, ControllerMode::Pbvs),
        ] {
            let mut draft = Draft::of(cell, id);
            draft.set("/task/initial_object_pose/x_m", json!(0.01));
            let mut requested = draft.cfg.clone();
            let request = ScenarioOverrides {
                controller: Some(controller),
                ..ScenarioOverrides::default()
            };
            request.apply(&mut requested).unwrap();
            let requested = vg_eval::fit_to_tool(cell, requested);
            draft.change(TaskChange::Controller(controller)).starts();
            assert_eq!(json(&draft.cfg), json(&requested), "{id:?} {controller:?}");
        }
    }
}

/// The user goes from a contour to a set point and back, and changes settings on both sides.
#[test]
fn the_settings_of_the_user_come_back_with_a_controller() {
    let torch = with_tool("change-user", 0.0, 0.3);
    for (cell, of_tool) in [
        (Cell::built_in(), "/task/contour/desired_standoff_m"),
        (&torch, "/task/tool_gap_mm"),
    ] {
        let mut draft = Draft::of(cell, LINE);
        for (setting, value) in [(of_tool, 0.4), ("/task/contour/gain_yaw", 3.5)] {
            draft.set(setting, json!(value));
        }
        let line = json(&draft.cfg);
        draft.change(TaskChange::Controller(ControllerMode::Pbvs));
        draft.starts();
        draft.set("/task/height_m", json!(0.4));
        draft.set("/task/initial_offset_mm_deg/0", json!(12.0));
        let point = json(&draft.cfg);

        draft.change(TaskChange::Controller(ControllerMode::OpenLoopBaseline));
        draft.starts();
        // The controller is the one chosen now, and the start is that of the set point.
        let mut expected = line.clone();
        expected["task"]["controller"] = json!("open_loop_baseline");
        expected["task"]["initial_offset_mm_deg"] = point["task"]["initial_offset_mm_deg"].clone();
        assert_eq!(json(&draft.cfg), expected);
        draft.change(TaskChange::Controller(ControllerMode::Pbvs));
        assert_eq!(json(&draft.cfg), point);
    }
}

/// A set point on images is a contour run, with a controller that takes pictures.
#[test]
fn images_lead_from_a_set_point_to_a_contour() {
    let torch = with_tool("change-images", 0.0, 0.3);
    for cell in [Cell::built_in(), &torch] {
        let mut draft = Draft::of(cell, POINT);
        draft.set("/task/initial_object_pose/y_m", json!(0.02));
        draft.change(TaskChange::Fidelity(FidelityTier::SyntheticImage));
        draft.starts();
        let run = draft.cfg.planar().unwrap();
        assert_eq!(run.fidelity, FidelityTier::SyntheticImage);
        assert_eq!(run.controller, ControllerMode::ContourClosedLoop);
        assert_eq!(run.initial_object_pose.y_m, 0.02);
        assert_eq!(draft.cfg.notes(), Vec::<String>::new());

        // The other way there: `pbvs` on images, then no images.
        let mut draft = Draft::of(cell, CONTOUR);
        draft.change(TaskChange::Controller(ControllerMode::Pbvs));
        let on_images = json(&draft.cfg);
        assert_eq!(draft.cfg.task.kind(), TaskKind::PlanarContour);
        draft.change(TaskChange::Fidelity(FidelityTier::Analytical));
        draft.starts();
        assert_eq!(draft.cfg.controller(), Some(ControllerMode::Pbvs));
        assert_eq!(draft.cfg.task.kind(), TaskKind::SetPoint);
        draft.change(TaskChange::Fidelity(FidelityTier::SyntheticImage));
        assert_eq!(json(&draft.cfg), on_images);
    }
}

/// The user leaves a task in one cell and comes back in another one.
#[test]
fn a_kept_block_fits_to_the_tool_of_another_cell() {
    let torch = with_tool("change-cell", 0.0, 0.3);
    for (from, to) in [(Cell::built_in(), &torch), (&torch, Cell::built_in())] {
        for id in [CONTOUR, LINE] {
            let mut draft = Draft::of(from, id);
            draft.change(TaskChange::Kind(TaskKind::SetPoint));
            draft.cell = to;
            draft.change(TaskChange::Kind(TaskKind::PlanarContour));
            draft.starts();
            let there = editable_preset(to, id).unwrap();
            assert_eq!(json(&draft.cfg), json(&there));
        }
    }
}

/// The gap of the user is not lost when the task is in a cell without a tool for a while.
#[test]
fn a_detour_over_a_cell_without_a_tool_keeps_what_the_user_chose_for_the_tool() {
    let torch = with_tool("change-detour", 0.0, 0.3);
    let mut draft = Draft::of(&torch, CONTOUR);
    draft.set("/task/tool_gap_mm", json!(25.0));
    let mut mine = json(&draft.cfg);
    mine["task"]["tool_error_mm_deg"] = json!([0.0, 1.0, 0.0, 0.0, 0.0, 0.0]);
    draft.cfg = serde_json::from_value(mine).unwrap();
    let mine = json(&draft.cfg);
    for cell in [Cell::built_in(), &torch, Cell::built_in(), &torch] {
        draft.change(TaskChange::Kind(TaskKind::SetPoint));
        draft.cell = cell;
        // As the page keeps it.
        draft.kept = serde_json::from_str(&serde_json::to_string(&draft.kept).unwrap()).unwrap();
        draft.change(TaskChange::Kind(TaskKind::PlanarContour));
        draft.starts();
        if cell.tool().is_some() {
            assert_eq!(json(&draft.cfg), mine);
        }
    }
}

/// No seam run starts in a cell with a tool, but one can become another run there.
#[test]
fn a_seam_run_is_left_in_a_cell_with_a_tool() {
    let torch = with_tool("change-seam", 0.0, 0.3);
    let mut draft = Draft::of(Cell::built_in(), ScenarioId::E5TiltedPlaneLaser);
    draft.cell = &torch;
    for kind in KINDS.into_iter().filter(|kind| *kind != TaskKind::Seam) {
        draft.clone().change(TaskChange::Kind(kind)).starts();
    }
}

/// A 3D part needs the motion of its platform.
#[test]
fn a_motion_is_kept_like_a_block() {
    let part = TaskChange::Kind(TaskKind::PartFollowing);
    let mut draft = Draft::of(Cell::built_in(), LINE);
    let own = draft.cfg.object_motion.clone();
    draft.change(part);
    let platform = draft.cfg.object_motion.clone();
    assert_eq!(draft.kept.object_motion, Some(own.clone()));
    draft.change(TaskChange::Kind(TaskKind::Seam));
    assert_eq!(draft.cfg.object_motion, own);
    assert_eq!(draft.kept.object_motion, Some(platform.clone()));
    draft.change(part);
    assert_eq!(draft.cfg.object_motion, platform);

    // One that the user has chosen since then stays, and the same choice again repairs it.
    draft.set("/object_motion", json!({ "type": "static" }));
    let mut repaired = draft.clone();
    repaired.change(part).starts();
    assert_eq!(repaired.cfg.object_motion, platform);
    draft.change(TaskChange::Kind(TaskKind::PlanarContour));
    assert_eq!(json(&draft.cfg)["object_motion"]["type"], "static");
    assert_eq!(draft.kept.object_motion, None);

    // A run that had a platform all along keeps it.
    let mut draft = Draft::of(Cell::built_in(), ScenarioId::G7DomeFastMotion);
    let platform = draft.cfg.object_motion.clone();
    draft.change(TaskChange::Kind(TaskKind::PlanarContour));
    assert_eq!(draft.cfg.object_motion, platform);
}

/// A block is a block of the cell that its preset is made for, so it brings the name of that cell and
/// takes it away again.
#[test]
fn a_task_brings_the_cell_of_the_preset_that_gives_it() {
    let change = |cfg, kept, change| change_task(None, cfg, kept, change).unwrap();
    let fixed = Some(FIXED_CAMERA_CELL.to_owned());
    let pairs = [ScenarioId::G8StaticGuide, ScenarioId::E5GrazingRayGuard];
    let pairs = pairs.iter().flat_map(|id| KINDS.map(|kind| (*id, kind)));
    for (id, kind) in pairs {
        let own = ScenarioConfig::preset(id).own_cell().unwrap();
        let first = editable_preset(own, id).unwrap();
        assert_eq!(first.cell.as_ref(), Some(&own.id().name));
        if kind == first.task.kind() {
            continue;
        }
        let there = TaskChange::Kind(kind);
        let back = TaskChange::Kind(first.task.kind());
        let (other, kept) = change(first.clone(), KeptSettings::default(), there);
        assert_eq!(other.cell, None, "{kind:?}: a preset for the bench");
        scenario_workcell(other.own_cell().unwrap(), &other).unwrap();
        // The user's own block comes back with its cell.
        let (again, _) = change(other.clone(), kept, back);
        assert_eq!(json(&again), json(&first), "{kind:?}");
        // So does the one of the scenario, if nothing is kept.
        let (again, _) = change(other, KeptSettings::default(), back);
        assert_eq!(again.cell, first.cell, "{kind:?}");
    }

    // The controller changes how a run moves, not where it is made.
    let mut line = editable_preset(Cell::built_in(), LINE).unwrap();
    line.cell.clone_from(&fixed);
    let pbvs = TaskChange::Controller(ControllerMode::Pbvs);
    let (point, _) = change(line.clone(), KeptSettings::default(), pbvs);
    assert_eq!(
        (point.task.kind(), &point.cell),
        (TaskKind::SetPoint, &fixed)
    );
    let request = ScenarioOverrides {
        controller: Some(ControllerMode::Pbvs),
        ..ScenarioOverrides::default()
    };
    request.apply(&mut line).unwrap();
    assert_eq!(json(&line), json(&point));

    // A cell that the user has chosen stays, and the name says for which one the block was made.
    let torch = with_tool("task-of-another-cell", 0.0, 0.3);
    let contour = editable_preset(&torch, CONTOUR).unwrap();
    let mut mixed = contour.clone();
    mixed.id = ScenarioId::G8StaticGuide;
    let to_guide = TaskChange::Kind(TaskKind::PartFollowing);
    let (guided, _) = change_task(Some(&torch), mixed, KeptSettings::default(), to_guide).unwrap();
    assert_eq!(guided.cell, fixed);
    let notes = cell_notes(&torch, &guided).mismatch;
    assert!(
        notes.iter().any(|n| n.contains(FIXED_CAMERA_CELL)),
        "{notes:?}"
    );
}
