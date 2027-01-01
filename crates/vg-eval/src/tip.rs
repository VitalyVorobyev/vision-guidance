//! The tool of the cell in a run that follows an edge or a seam: the check at the start, what the
//! robot program knows of the tip, and where the tip really is.

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use vg_control::{DEFAULT_STANDOFF_M, GuidedPoint};
use vg_core::{
    AssumedCalibration, CalibrationSet, CameraCalibration, ControllerStatus, MissingRole,
    ObservationSummary, RobotCommand, RunSummary, StepRecord, StereoRigMode, m_to_mm, mm_to_m,
};
use vg_perception::LocalTrackerConfig;
use vg_sim::{Cell, SimError, TipView, ToolSpec, ToolUncertainty, pixel_in_view};

use crate::calibration_fault::fail_on;
use crate::runner::{RunnerKind, runner_kind};
use crate::scenarios::{ControllerMode, PlanarContourSpec, ScenarioConfig, ScenarioId};

/// The refusal of a run whose scenario does not fit its cell. The type says that the input is at
/// fault and not the program.
pub(crate) fn refusal(why: String) -> SimError {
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
        if let Some(run) = cfg.planar_mut() {
            run.contour.desired_standoff_m = None;
            run.tool_gap_mm = Some(PRESET_TOOL_GAP_MM);
        }
        if let Some(seam) = cfg.seam_mut() {
            seam.laser.control.desired_standoff_m = None;
            seam.laser.control.tool_lookahead_m = None;
        }
    }
    cfg
}

/// Whether the run brings a tool to an edge or a seam. The other tasks have a goal for the camera
/// or a tool of their own.
pub(crate) fn follows_edge(cfg: &ScenarioConfig) -> bool {
    cfg.planar().is_some() || cfg.seam().is_some()
}

/// The tool of a run that brings its tip to the edge.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Tip {
    /// Pose of the tip in the robot's tool link as the cell states it. The robot program knows
    /// only this one.
    stated: Isometry3<f64>,
    /// Where the tip really is in the tool link. Only the score may use it.
    real: Isometry3<f64>,
    gap_mm: f64,
    sigma: Option<ToolUncertainty>,
}

impl Tip {
    /// `None` if the cell has no tool or the run does not use it.
    pub(crate) fn of(cell: &Cell, cfg: &ScenarioConfig) -> Option<Self> {
        let (tool, run) = cell.tool().zip(cfg.planar())?;
        let error = run.tool_error_mm_deg.map_or_else(
            Isometry3::identity,
            |[x, y, z, roll, pitch, yaw]| {
                let [roll, pitch, yaw] = [roll, pitch, yaw].map(f64::to_radians);
                Isometry3::from_parts(
                    Translation3::from([x, y, z].map(mm_to_m)),
                    UnitQuaternion::from_euler_angles(roll, pitch, yaw),
                )
            },
        );
        let sigma = cell.spec().uncertainty.tools.get(&tool.id);
        Some(Self {
            stated: tool.parent_se3_self,
            real: tool.parent_se3_self * error,
            gap_mm: run.tool_gap_mm?,
            sigma: sigma.copied().flatten(),
        })
    }

    fn guided(&self) -> GuidedPoint {
        GuidedPoint::Tip {
            tool0_se3_tip: self.stated,
            gap_m: mm_to_m(self.gap_mm),
        }
    }

    /// Pose of the stated tip in the world, if the tool link is at `world_se3_link`.
    pub(crate) fn stated_at(&self, world_se3_link: &Isometry3<f64>) -> Isometry3<f64> {
        world_se3_link * self.stated
    }

    /// Where the robot program has the tip (world, m), if it has the wrist camera at
    /// `world_se3_cam`.
    pub(crate) fn seen_from(
        &self,
        world_se3_cam: &Isometry3<f64>,
        assumed: &AssumedCalibration,
    ) -> Result<Point3<f64>, MissingRole> {
        let cam_se3_link = assumed.wrist_camera()?.parent_se3_camera.inverse();
        let tip = self.stated_at(&(world_se3_cam * cam_se3_link));
        Ok(Point3::from(tip.translation.vector))
    }

    /// Pose of the real tip in the tool link.
    pub(crate) fn link_se3_real(&self) -> &Isometry3<f64> {
        &self.real
    }

    /// Pose of the real tip in the part, if the true tool link is at `part_se3_link`.
    pub(crate) fn real_at(&self, part_se3_link: &Isometry3<f64>) -> Isometry3<f64> {
        part_se3_link * self.real
    }

    /// Height of the real tip above the part against the gap (mm).
    pub(crate) fn height_error_mm(&self, part_se3_tip: &Isometry3<f64>) -> f64 {
        m_to_mm(part_se3_tip.translation.vector.z) - self.gap_mm
    }

    /// Add the uncertainty of the tool to that of the observation. It is one constant error, so it
    /// is added after everything that averages over images.
    pub(crate) fn state_sigma(&self, observation: &mut ObservationSummary) {
        let Some(tool) = self.sigma else { return };
        let with = |edge: Option<f64>, tool: f64| edge.map(|edge| edge.hypot(tool));
        observation.tip_sigma_lat_mm = with(observation.sigma_lat_mm, tool.position_sigma_mm);
        observation.tip_sigma_yaw_deg = with(observation.sigma_yaw_deg, tool.rotation_sigma_deg);
    }

    /// Fail the run if the tool touches the part.
    pub(crate) fn judge(&self, steps: &[StepRecord], summary: &mut RunSummary) {
        let touches = |s: &&StepRecord| s.error.standoff_mm.is_some_and(|mm| mm <= -self.gap_mm);
        let touch = steps.iter().find(touches).map(|s| {
            format!(
                "the tip of the tool touches the part at {:.2} s",
                s.sim_time_s
            )
        });
        fail_on(touch, summary);
    }
}

/// The point that a run of `cfg` in `cell` brings over the edge, or over the target of a set point.
pub(crate) fn guided_point(cell: &Cell, cfg: &ScenarioConfig) -> GuidedPoint {
    Tip::of(cell, cfg).map_or(
        GuidedPoint::Camera {
            standoff_m: camera_height_m(cfg),
        },
        |tip| tip.guided(),
    )
}

/// Height of the wrist camera above the part at the goal of a contour or a set-point run without a
/// tool (m).
pub(crate) fn camera_height_m(cfg: &ScenarioConfig) -> f64 {
    let contour = cfg.planar().map(PlanarContourSpec::standoff_m);
    let set_point = cfg.set_point().map(|run| run.height_m);
    contour.or(set_point).unwrap_or(DEFAULT_STANDOFF_M)
}

/// Where a run with a tool expected the edge when it lost it, for the reason of a hold or a stop.
#[derive(Debug, Default)]
pub(crate) struct LossReport {
    latest: Option<String>,
    at_stop: Option<Option<String>>,
}

impl LossReport {
    /// The last image shows the edge.
    pub(crate) fn seen(&mut self) {
        self.latest = None;
    }

    /// The last image does not show the edge, whose point nearest to the tip was expected at
    /// `edge` (world, m). `cameras` are those that look for it, each with its assumed pose.
    pub(crate) fn lost(
        &mut self,
        edge: &Point3<f64>,
        cameras: &[(&CameraCalibration, Isometry3<f64>)],
    ) {
        let view = |(camera, world_se3_cam): &(&CameraCalibration, Isometry3<f64>)| {
            let point = world_se3_cam.inverse_transform_point(edge);
            pixel_in_view(&camera.params, camera.resolution, &point, 0.0)
        };
        let views: Result<Vec<_>, _> = cameras.iter().map(view).collect();
        self.latest = match views.as_deref() {
            Ok([[x, y], ..]) => Some(format!(
                "the edge under the tip was expected at ({x:.0}, {y:.0}) px, inside the image, and \
                 not found there"
            )),
            Ok([]) => None,
            Err(why) => Some(format!(
                "the edge under the tip was expected outside the image: {why}"
            )),
        };
    }

    /// Add the report to the reason of `command` if that holds or stops the robot. A stop keeps the
    /// report of the moment when it came.
    pub(crate) fn explain(&mut self, command: &mut RobotCommand) {
        let report = match command.status {
            ControllerStatus::Hold => &self.latest,
            ControllerStatus::Stopped => self.at_stop.get_or_insert_with(|| self.latest.clone()),
            _ => return,
        };
        if let (Some(reason), Some(report)) = (&mut command.reason, report) {
            *reason = format!("{reason}; {report}");
        }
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
        let wrist = set.wrist_camera()?;
        check_direction(tool, wrist, gap_m).map_err(refusal)?;
        let laser = runner_kind(cfg) == RunnerKind::Laser;
        let mut laser_ahead_mm = None;
        let (mut ahead_mm, mut margin_px) = (0.0, search_window_px());
        if laser {
            let plane = set.laser_plane.as_ref();
            let ahead = plane.and_then(|p| tool.laser_ahead_mm(wrist, p, gap_m));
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
        let on_a_given_path = cfg.planar().is_some_and(|run| {
            run.controller == ControllerMode::OpenLoopBaseline || run.traces_a_line()
        });
        let cameras: Vec<(&str, &CameraCalibration)> = match &set.wrist_stereo {
            // A run on a given path does not look at the edge.
            _ if on_a_given_path => Vec::new(),
            Some(rig) if !laser && pair.contains(&cfg.stereo_rig) => vec![
                ("roles.wrist_stereo.left", &rig.left),
                ("roles.wrist_stereo.right", &rig.right),
            ],
            _ => vec![("roles.wrist_camera", wrist)],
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
fn check_direction(tool: &ToolSpec, wrist: &CameraCalibration, gap_m: f64) -> Result<(), String> {
    let height_mm = tool.camera_height_mm(wrist, gap_m);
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
/// - the scenario has a field for the tool, but the cell has no tool;
/// - a seam run would have to steer the tip, which its controller does not do yet. The text also
///   names the first thing that [`check_fit`] finds;
/// - what [`check_fit`] finds.
pub(crate) fn check_tool(cell: &Cell, cfg: &ScenarioConfig) -> Result<(), SimError> {
    let Some(tool) = cell.tool() else {
        let given = cfg.planar().into_iter().flat_map(|run| {
            [
                ("task.tool_gap_mm", run.tool_gap_mm.is_some()),
                ("task.tool_error_mm_deg", run.tool_error_mm_deg.is_some()),
            ]
        });
        return match given.into_iter().find(|(_, stated)| *stated) {
            Some((field, _)) => Err(refusal(format!(
                "{field}: the cell states no tool; remove the field"
            ))),
            None => Ok(()),
        };
    };
    if !follows_edge(cfg) {
        return Ok(());
    }
    let fit = check_fit(tool, &cell.assumed_calibration()?, cfg);
    if runner_kind(cfg) != RunnerKind::Laser {
        return fit;
    }
    let also = fit.err();
    Err(SimError::Unsupported(format!(
        "{}{}",
        no_controller(tool),
        also.map_or_else(String::new, |why| format!(
            ". The run also has this problem: {why}"
        ))
    )))
}

/// Why no seam run starts in a cell with `tool`, and what a user can do.
pub(crate) fn no_controller(tool: &ToolSpec) -> String {
    format!(
        "tools: the controller of the seam runs does not steer the tip of a tool yet, so they are \
         refused in a cell with `{}`. Without `tools` and `uncertainty.tools` in the cell file they \
         run, and bring a point on the axis of the wrist camera to the seam instead of the tool",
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
    let control = cfg.seam().map(|seam| &seam.laser.control);
    let stated = [
        (
            "task.laser.control.desired_standoff_m",
            control.is_some_and(|c| c.desired_standoff_m.is_some()),
        ),
        (
            "task.laser.control.tool_lookahead_m",
            control.is_some_and(|c| c.tool_lookahead_m.is_some()),
        ),
        (
            "task.contour.desired_standoff_m",
            cfg.planar()
                .is_some_and(|run| run.contour.desired_standoff_m.is_some()),
        ),
    ];
    for (field, stated) in stated {
        if stated {
            return Err(refusal(format!(
                "{field}: the cell gives this distance with its tool `{}`; remove the field",
                tool.id
            )));
        }
    }
    // A seam run has no such setting yet, so its cameras are checked at the gap of the presets.
    let gap_mm = match cfg.planar() {
        Some(run) => run.tool_gap_mm,
        None => Some(PRESET_TOOL_GAP_MM),
    };
    let Some(gap_mm) = gap_mm else {
        return Err(refusal(format!(
            "task.tool_gap_mm: missing; it is the distance from the tip of tool `{}` to the part",
            tool.id
        )));
    };
    Goal::of(tool, set, cfg, gap_mm).map(|_| ())
}

/// What a user should know about `gap_mm` between the tool of `cell` and the part in a run of
/// `cfg`. Empty for a run that is refused; the run itself says why.
pub(crate) fn tool_notes(cell: &Cell, cfg: &ScenarioConfig) -> Vec<String> {
    let mut notes = Vec::new();
    let gap_mm = cfg.planar().and_then(|run| run.tool_gap_mm);
    let (Some(tool), Some(gap_mm), Ok(set)) = (cell.tool(), gap_mm, cell.assumed_calibration())
    else {
        return notes;
    };
    let Ok(goal) = Goal::of(tool, &set, cfg, gap_mm) else {
        return notes;
    };
    let sigma_mm = set.uncertainty.table_z_sigma_mm;
    if gap_mm < 3.0 * sigma_mm {
        notes.push(format!(
            "task.tool_gap_mm: {gap_mm} mm is less than three sigma of the table height ({sigma_mm} \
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

/// What a run of `cfg` does without, if the uncertainty of its tool is not known.
pub(crate) fn unknown_tool_note(cell: &Cell, cfg: &ScenarioConfig) -> Option<String> {
    let tool = cell.tool().filter(|_| cfg.planar().is_some())?;
    let sigma = cell.spec().uncertainty.tools.get(&tool.id);
    sigma.copied().flatten().is_none().then(|| {
        format!(
            "uncertainty.tools.{}: not known, so this run states no uncertainty of the tip",
            tool.id
        )
    })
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
    let Ok(wrist) = set.wrist_camera() else {
        return lines;
    };
    let gap_m = mm_to_m(PRESET_TOOL_GAP_MM);
    if let Err(why) = check_direction(tool, wrist, gap_m) {
        lines.push(why);
        return lines;
    }
    lines.push(match tool.seen_by(wrist, gap_m, 0.0, search_window_px()) {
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
        lines.push(match tool.laser_ahead_mm(wrist, plane, gap_m) {
            Some(mm) if mm > 0.0 => format!("the laser line is {mm:.1} mm ahead of the tip"),
            Some(mm) => format!("the laser line is {:.1} mm behind the tip", -mm),
            None => "the light sheet of the laser does not cross the direction of travel, so no \
                     seam run can use it"
                .to_owned(),
        });
    }
    lines
}

#[cfg(test)]
mod tests {
    use vg_core::ControllerStatus::{Hold, Stopped, Tracking};

    use super::*;

    fn reason(loss: &mut LossReport, status: ControllerStatus) -> String {
        let mut command = RobotCommand {
            joint_vel_rad_s: Vec::new(),
            tcp_twist_base: [0.0; 6],
            status,
            reason: Some("lost".to_owned()),
            stop_cause: None,
        };
        loss.explain(&mut command);
        command.reason.expect("a reason")
    }

    /// The camera of the built-in cell has 520 px of focal length and 320 x 240 px: a point 100 mm
    /// beside its axis at 350 mm is 149 px from the centre, and one at 120 mm is outside.
    #[test]
    fn a_loss_says_on_which_side_of_the_border_the_edge_was_expected() {
        let set = Cell::built_in().assumed_calibration().expect("a cell");
        let camera = [(set.wrist_camera().unwrap(), Isometry3::identity())];
        let mut loss = LossReport::default();
        loss.lost(&Point3::new(0.10, 0.0, 0.35), &camera);
        assert_eq!(reason(&mut loss, Tracking), "lost");
        assert!(reason(&mut loss, Hold).contains("px, inside the image"));
        loss.lost(&Point3::new(0.12, 0.0, 0.35), &camera);
        let why = reason(&mut loss, Stopped);
        assert!(why.starts_with("lost; the edge under the tip"), "{why}");
        assert!(
            why.contains("expected outside the image: it is at"),
            "{why}"
        );
        // What comes after the stop is not its cause.
        loss.seen();
        assert_eq!(reason(&mut loss, Stopped), why);
        assert_eq!(reason(&mut loss, Hold), "lost");
    }
}
