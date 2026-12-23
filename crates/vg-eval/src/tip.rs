//! The start check of a run that follows an edge or a seam with the tool of the cell.

use nalgebra::{UnitQuaternion, Vector3};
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
        RunnerKind::Laser | RunnerKind::Image => true,
        // With a guidance law this runner goes to a set point.
        RunnerKind::Analytical => cfg.controller.guidance_law().is_none(),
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
        check_direction(tool, set, gap_m).map_err(refusal)?;
        let laser = runner_kind(cfg) == RunnerKind::Laser;
        let mut laser_ahead_mm = None;
        let (mut ahead_mm, mut margin_px) = (0.0, search_window_px());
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

/// How far the trackers look for the edge from where they expect it (px).
fn search_window_px() -> f64 {
    f64::from(LocalTrackerConfig::default().max_offset_px)
}

/// A camera below the part means that the tool points the wrong way, and that is nearly always a
/// rotation with its numbers in the wrong order.
fn check_direction(tool: &ToolSpec, set: &CalibrationSet, gap_m: f64) -> Result<(), String> {
    let height_mm = tool.camera_height_mm(&set.eye_in_hand, gap_m);
    if height_mm > 0.0 {
        return Ok(());
    }
    Err(format!(
        "tools: the wrist camera would be {:.1} mm below the part, because tool `{}` points along \
         {} of the tool link. The file has a rotation as x, y, z, w; an ABB controller shows w \
         first",
        -height_mm,
        tool.id,
        direction(&(tool.parent_se3_self.rotation * Vector3::z()))
    ))
}

/// `v` as it is printed with three decimals, without the sign of a zero.
fn rounded(v: f64) -> f64 {
    (v * 1e3).round() / 1e3 + 0.0
}

/// A unit vector in words, with the name of an axis if it is within 0.05 deg of one.
fn direction(v: &Vector3<f64>) -> String {
    let on_axis = 0.05_f64.to_radians().cos();
    let axis = v
        .iter()
        .zip(["X", "Y", "Z"])
        .find(|(c, _)| c.abs() > on_axis);
    match axis {
        Some((c, name)) => format!("{}{name}", if *c > 0.0 { '+' } else { '-' }),
        None => {
            let [x, y, z] = [v.x, v.y, v.z].map(rounded);
            format!("({x:.3}, {y:.3}, {z:.3})")
        }
    }
}

/// Angles about the fixed axes x, then y, then z (rad). Where y is 90 deg, only the difference or
/// the sum of the other two counts, and the one about x is 0.
fn fixed_axis_angles(rotation: &UnitQuaternion<f64>) -> [f64; 3] {
    let m = rotation.to_rotation_matrix();
    let level = m[(0, 0)].hypot(m[(1, 0)]);
    let pitch = (-m[(2, 0)]).atan2(level);
    if level < 1e-5 {
        [0.0, pitch, (-m[(0, 1)]).atan2(m[(1, 1)])]
    } else {
        let roll = m[(2, 1)].atan2(m[(2, 2)]);
        [roll, pitch, m[(1, 0)].atan2(m[(0, 0)])]
    }
}

/// Refuse a run whose tool, scenario and cameras do not fit together.
///
/// # Errors
/// - the scenario has a field for the tool, but the cell has no tool or the run does not use it;
/// - the run would have to steer the tip, which no controller does yet. The text also names the
///   first thing that [`check_fit`] finds.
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
    let also = check_fit(tool, &cell.assumed_calibration()?, cfg).err();
    Err(SimError::Unsupported(format!(
        "{}{}",
        no_controller(tool),
        also.map_or_else(String::new, |why| format!(
            ". The run also has this problem: {why}"
        ))
    )))
}

/// Why no contour or seam run starts in a cell with `tool`, and what a user can do.
pub(crate) fn no_controller(tool: &ToolSpec) -> String {
    format!(
        "tools: no controller steers the tip of a tool yet, so contour and seam runs are refused \
         in a cell with `{}`. Without `tools` and `uncertainty.tools` in the cell file they run, \
         and bring the wrist camera to the edge instead of the tool",
        tool.id
    )
}

/// Whether `cfg` and the cameras fit to `tool`.
///
/// # Errors
/// - the scenario states a distance that the tool gives, or no gap;
/// - the tool points away from the part;
/// - a camera does not see the point it has to measure, or the laser line is not ahead of the tip.
fn check_fit(tool: &ToolSpec, set: &CalibrationSet, cfg: &ScenarioConfig) -> Result<(), SimError> {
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
    Goal::of(tool, set, cfg, gap_mm).map(|_| ())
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
    let [x, y, z] =
        [pose.translation.x, pose.translation.y, pose.translation.z].map(|m| rounded(m_to_mm(m)));
    let [roll, pitch, yaw] = fixed_axis_angles(&pose.rotation).map(|a| rounded(a.to_degrees()));
    // A rotation has two quaternions; controllers show the one with a positive first number.
    let q = pose.rotation.quaternion().coords;
    let sign = if q.w < 0.0 { -1.0 } else { 1.0 };
    let q = (q * sign).map(|v| v + 0.0);
    let side = if z < 0.0 { "behind" } else { "in front of" };
    let along = |axis| direction(&(pose.rotation * axis));
    let mut lines = vec![
        format!(
            "tool `{}` in `{}`: x {x:.3}, y {y:.3}, z {z:.3} mm; rotation about the fixed axes x \
             {roll:.3}, then y {pitch:.3}, then z {yaw:.3} deg",
            tool.id,
            cell.tool_frame()
        ),
        format!(
            "the same rotation as ABB shows it, q1 to q4: {:.6}, {:.6}, {:.6}, {:.6}",
            q.w, q.x, q.y, q.z
        ),
        format!(
            "the tip is {:.1} mm {side} the tool link; the tool points along {} and travels along \
             {} of the tool link",
            z.abs(),
            along(Vector3::z()),
            along(Vector3::x())
        ),
    ];
    let Ok(set) = cell.assumed_calibration() else {
        return lines;
    };
    let gap_m = mm_to_m(PRESET_TOOL_GAP_MM);
    if let Err(why) = check_direction(tool, &set, gap_m) {
        lines.push(why);
        return lines;
    }
    lines.push(match tool.seen_by(&set.eye_in_hand, gap_m, 0.0, search_window_px()) {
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
    if let Some(plane) = &set.laser_plane {
        lines.push(match tool.laser_ahead_mm(&set.eye_in_hand, plane, gap_m) {
            Some(mm) if mm > 0.0 => format!("the laser line is {mm:.1} mm ahead of the tip"),
            Some(mm) => format!("the laser line is {:.1} mm behind the tip", -mm),
            None => "the light sheet of the laser does not cross the direction of travel, so no \
                     seam run can use it"
                .to_owned(),
        });
    }
    lines
}
