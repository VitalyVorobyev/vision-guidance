//! The start check of a run that follows an edge or a seam with the tool of the cell.

use vg_core::{CalibrationSet, CameraCalibration, StereoRigMode, m_to_mm, mm_to_m};
use vg_perception::LocalTrackerConfig;
use vg_sim::{Cell, SimError, TipView, ToolSpec};

use crate::runner::{RunnerKind, runner_kind};
use crate::scenarios::{ControllerMode, ScenarioConfig, ScenarioId};

/// The refusal of a run whose scenario does not fit its cell. The type says that the input is at
/// fault and not the program.
fn refusal(why: String) -> SimError {
    SimError::InvalidConfig(why)
}

/// Gap between tip and part that the presets use (mm).
pub const PRESET_TOOL_GAP_MM: f64 = 5.0;

/// Image scale that the search windows of the trackers are made for (px/mm).
const TRACKER_SCALE_PX_PER_MM: f64 = 1.5;

/// The preset `id` as it is made for `cell`; see [`fit_to_tool`].
#[must_use]
pub fn preset_in(cell: &Cell, id: ScenarioId) -> ScenarioConfig {
    fit_to_tool(cell, ScenarioConfig::preset(id))
}

/// A preset, also one with changes that do not concern the tool, made for `cell`: with a tool, its
/// geometry replaces the stand-off and the look-ahead of the scenario.
#[must_use]
pub fn fit_to_tool(cell: &Cell, mut cfg: ScenarioConfig) -> ScenarioConfig {
    if cell.tool().is_some() && follows_edge(&cfg) {
        cfg.contour.desired_standoff_m = None;
        cfg.laser.control.desired_standoff_m = None;
        cfg.laser.control.tool_lookahead_m = None;
        cfg.tool_gap_mm = Some(PRESET_TOOL_GAP_MM);
    }
    cfg
}

/// Whether the run brings a tool to an edge or a seam. The other tasks have a goal for the camera
/// or a tool of their own.
pub(crate) fn follows_edge(cfg: &ScenarioConfig) -> bool {
    match runner_kind(cfg) {
        RunnerKind::Laser => true,
        RunnerKind::Image | RunnerKind::Analytical => cfg.controller.guidance_law().is_none(),
        RunnerKind::ObjectFollow | RunnerKind::PoseReach => false,
    }
}

/// How the cameras of the run see the point that they must measure.
#[derive(Debug)]
struct Goal {
    /// One entry for each camera that takes images of the edge.
    views: Vec<TipView>,
    /// Distance of the laser line ahead of the tip (mm).
    laser_ahead_mm: Option<f64>,
}

impl Goal {
    /// `gap_mm` is the distance from the tip to the part.
    fn of(
        tool: &ToolSpec,
        set: &CalibrationSet,
        cfg: &ScenarioConfig,
        gap_mm: f64,
    ) -> Result<Self, SimError> {
        let gap_m = mm_to_m(gap_mm);
        let laser = runner_kind(cfg) == RunnerKind::Laser;
        let mut laser_ahead_mm = None;
        let (mut ahead_mm, mut margin_px) =
            (0.0, f64::from(LocalTrackerConfig::default().max_offset_px));
        if laser {
            let plane = set.laser_plane.as_ref();
            let ahead = plane.and_then(|p| tool.laser_ahead_mm(&set.eye_in_hand, p, gap_m));
            match ahead {
                Some(mm) if mm > 0.0 => (ahead_mm, margin_px) = (mm, 0.0),
                Some(mm) => {
                    return Err(refusal(format!(
                        "tools: the laser line is {:.1} mm behind the tip of `{}` and must be \
                         ahead of it",
                        -mm, tool.id
                    )));
                }
                None => {
                    return Err(refusal(format!(
                        "tools: the light sheet does not cross the direction of travel of `{}`",
                        tool.id
                    )));
                }
            }
            laser_ahead_mm = ahead;
        }
        let pair = [StereoRigMode::WristStereo, StereoRigMode::DualStereo];
        let cameras: Vec<(&str, &CameraCalibration)> = match &set.stereo_eih {
            // A run on a given path does not look at the edge.
            _ if cfg.controller == ControllerMode::OpenLoopBaseline
                || cfg.id == ScenarioId::E1ExternalLineOpenLoop =>
            {
                Vec::new()
            }
            Some(rig) if !laser && pair.contains(&cfg.stereo_rig) => vec![
                ("roles.wrist_stereo.left", &rig.left),
                ("roles.wrist_stereo.right", &rig.right),
            ],
            _ => vec![("roles.wrist_camera", &set.eye_in_hand)],
        };
        let mut views = Vec::new();
        for (role, camera) in cameras {
            let view = tool.seen_by(camera, gap_m, mm_to_m(ahead_mm), margin_px);
            views.push(view.map_err(|why| {
                let point = if laser {
                    "the seam at the laser line"
                } else {
                    "the edge under the tip"
                };
                refusal(format!(
                    "{role} does not see {point} with tool `{}` and a gap of {gap_mm} mm: {why}",
                    tool.id
                ))
            })?);
        }
        Ok(Self {
            views,
            laser_ahead_mm,
        })
    }
}

/// Refuse a run whose tool, scenario and cameras do not fit together.
///
/// # Errors
/// - the scenario has a field for the tool, but the cell has no tool or the run does not use it;
/// - the scenario states a distance that the tool of the cell gives, or no gap;
/// - a camera does not see the point it has to measure, or the laser line is not ahead of the tip;
/// - the run would have to steer the tip, which no controller does yet.
pub(crate) fn check_tool(cell: &Cell, cfg: &ScenarioConfig) -> Result<(), SimError> {
    let given = [
        ("tool_gap_mm", cfg.tool_gap_mm.is_some()),
        ("tool_error_mm_deg", cfg.tool_error_mm_deg.is_some()),
    ];
    let given = given.iter().find(|(_, stated)| *stated);
    let Some(tool) = cell.tool().filter(|_| follows_edge(cfg)) else {
        if let Some((field, _)) = given {
            let why = match cell.tool() {
                None => "the cell states no tool",
                Some(_) => "this run does not bring the tool to an edge or a seam",
            };
            return Err(refusal(format!("{field}: {why}; remove the field")));
        }
        return Ok(());
    };
    let stated: &[(&str, bool)] = match runner_kind(cfg) {
        RunnerKind::Laser => &[
            (
                "laser.control.desired_standoff_m",
                cfg.laser.control.desired_standoff_m.is_some(),
            ),
            (
                "laser.control.tool_lookahead_m",
                cfg.laser.control.tool_lookahead_m.is_some(),
            ),
        ],
        _ => &[(
            "contour.desired_standoff_m",
            cfg.contour.desired_standoff_m.is_some(),
        )],
    };
    for (field, stated) in stated {
        if *stated {
            return Err(refusal(format!(
                "{field}: the cell gives this distance with its tool `{}`; remove the field",
                tool.id
            )));
        }
    }
    let Some(gap_mm) = cfg.tool_gap_mm else {
        return Err(refusal(format!(
            "tool_gap_mm: missing; it is the distance from the tip of tool `{}` to the part",
            tool.id
        )));
    };
    Goal::of(tool, &cell.assumed_calibration()?, cfg, gap_mm)?;
    Err(refusal(format!(
        "tools: no controller steers the tip of a tool yet, so contour and seam runs are refused \
         in a cell with `{}`",
        tool.id
    )))
}

/// What a user should know about `gap_mm` between the tool of `cell` and the part in a run of
/// `cfg`. Empty for a run that is refused; the run itself says why.
pub(crate) fn tool_notes(cell: &Cell, cfg: &ScenarioConfig) -> Vec<String> {
    let mut notes = Vec::new();
    let tool = cell.tool().filter(|_| follows_edge(cfg));
    let (Some(tool), Some(gap_mm), Ok(set)) = (tool, cfg.tool_gap_mm, cell.assumed_calibration())
    else {
        return notes;
    };
    let Ok(goal) = Goal::of(tool, &set, cfg, gap_mm) else {
        return notes;
    };
    let sigma_mm = set.uncertainty.table_z_sigma_mm;
    if gap_mm < 3.0 * sigma_mm {
        notes.push(format!(
            "tool_gap_mm: {gap_mm} mm is less than three sigma of the table height ({sigma_mm} \
             mm), so the tool may touch the part"
        ));
    }
    for view in &goal.views {
        let scale = view.scale_px_per_mm;
        let fits = (0.8..=1.25).contains(&(scale / TRACKER_SCALE_PX_PER_MM));
        if goal.laser_ahead_mm.is_none() && !fits {
            notes.push(format!(
                "the camera is {:.0} mm above the part and sees {scale:.2} px/mm at the edge; the \
                 search windows of the tracker are made for {TRACKER_SCALE_PX_PER_MM} px/mm",
                view.camera_height_mm
            ));
        }
    }
    notes
}

/// The tool of `cell` in the units of a robot controller, and how the wrist camera sees a part
/// [`PRESET_TOOL_GAP_MM`] in front of it.
#[must_use]
pub fn describe_tool(cell: &Cell) -> Vec<String> {
    let Some(tool) = cell.tool() else {
        return Vec::new();
    };
    let pose = &tool.parent_se3_self;
    let [x, y, z] = [pose.translation.x, pose.translation.y, pose.translation.z].map(m_to_mm);
    let (roll, pitch, yaw) = pose.rotation.euler_angles();
    let [roll, pitch, yaw] = [roll, pitch, yaw].map(f64::to_degrees);
    let mut lines = vec![format!(
        "tool `{}` in `{}`: x {x:.3}, y {y:.3}, z {z:.3} mm; rotation about the fixed axes x \
         {roll:.3}, then y {pitch:.3}, then z {yaw:.3} deg",
        tool.id,
        cell.tool_frame()
    )];
    let Ok(set) = cell.assumed_calibration() else {
        return lines;
    };
    let gap_m = mm_to_m(PRESET_TOOL_GAP_MM);
    lines.push(match tool.seen_by(&set.eye_in_hand, gap_m, 0.0, 0.0) {
        Ok(view) => format!(
            "with a gap of {PRESET_TOOL_GAP_MM} mm the wrist camera is {:.1} mm above the part and \
             sees the point under the tip at ({:.1}, {:.1}) px with {:.2} px/mm",
            view.camera_height_mm, view.pixel[0], view.pixel[1], view.scale_px_per_mm
        ),
        Err(why) => format!(
            "with a gap of {PRESET_TOOL_GAP_MM} mm the wrist camera does not see the point under \
             the tip: {why}"
        ),
    });
    let plane = set.laser_plane.as_ref();
    if let Some(mm) = plane.and_then(|p| tool.laser_ahead_mm(&set.eye_in_hand, p, gap_m)) {
        lines.push(if mm > 0.0 {
            format!("the laser line is {mm:.1} mm ahead of the tip")
        } else {
            format!("the laser line is {:.1} mm behind the tip", -mm)
        });
    }
    lines
}
