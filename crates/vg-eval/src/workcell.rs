//! The simulated cell that a scenario runs in.

use anyhow::Result;
use nalgebra::{Point3, Vector3};
use serde::Serialize;
use vg_control::GuidanceLawKind;
use vg_core::{CellId, FidelityTier, StereoRigMode, m_to_mm};
use vg_sim::{Cell, CellDeviations, Shading, SimError, Surface3D, Workcell};

use crate::image_runner::external_render_config;
use crate::laser_runner::seam_surface;
use crate::runner::{RunnerKind, runner_kind};
use crate::scenarios::{
    ConfigError, LaserSensorMode, PlanarContourSpec, ScenarioConfig, SeamKind, check_search,
    list_scenarios,
};
use crate::static_camera::StaticCameraError;
use crate::tip::{check_tool, follows_edge, no_controller, tool_notes, unknown_tool_note};

impl ScenarioConfig {
    /// The cell that the scenario is made for: the one that it names ([`Self::cell`]), or the bench.
    /// Everything that runs or draws a scenario for which the user has not chosen another cell uses
    /// this one.
    ///
    /// # Errors
    /// The program has no cell with that name.
    pub fn own_cell(&self) -> Result<&'static Cell, ConfigError> {
        let Some(name) = &self.cell else {
            return Ok(Cell::built_in());
        };
        Cell::built_in_with_name(name).ok_or_else(|| {
            let known: Vec<_> = Cell::built_in_names().collect();
            let text = format!(
                "cell must be one of the cells that are part of the program ({}), not `{name}`. To \
                 run in the cell of a file, leave the setting out and give the file with --cell, or \
                 put it into the cell folder of the Studio and choose it there",
                known.join(", ")
            );
            ConfigError::new("cell", text)
        })
    }
}

/// `cell` as the runners simulate it for `cfg`: with the scenario's calibration errors and, for
/// object following, the resolution of its wrist camera. Whoever draws or
/// renders a run again must use this workcell, too.
///
/// # Errors
/// The simulator cannot run the cell, or the scenario does not fit it: an error of a sensor the
/// cell does not have, a camera or a scale that is not valid.
pub fn scenario_workcell(cell: &Cell, cfg: &ScenarioConfig) -> Result<Workcell> {
    let lacks = lacking_sensors(cell, cfg);
    if !lacks.is_empty() {
        return Err(SimError::cell_lacks(&lacks).into());
    }
    check_tool(cell, cfg)?;
    check_camera_mount(cell, cfg)?;
    let follow = cfg.object_follow();
    let deviations = CellDeviations {
        cameras: cfg.calibration_mismatch,
        laser: cfg
            .seam()
            .map_or_else(Default::default, |seam| seam.laser_mismatch),
        stereo: cfg.stereo_mismatch,
    };
    let workcell = Workcell::from_cell(cell, &deviations)?;
    check_search(cfg, workcell.assumed_calibration())?;
    let scale = follow.map_or(1.0, |f| f.eih_scale);
    Ok(workcell.with_eye_in_hand_scale(scale)?)
}

/// Sensors that `cfg` asks for and `cell` does not have, by their field in the cell file. The
/// simulator itself refuses a cell without a wrist or an external camera.
fn lacking_sensors(cell: &Cell, cfg: &ScenarioConfig) -> Vec<&'static str> {
    let spec = cell.spec();
    let stereo = |mode| [mode, StereoRigMode::DualStereo].contains(&cfg.stereo_rig);
    [
        (
            "roles.wrist_stereo",
            stereo(StereoRigMode::WristStereo) && spec.roles.wrist_stereo.is_none(),
        ),
        (
            "roles.external_stereo",
            stereo(StereoRigMode::CeilingStereo) && spec.roles.external_stereo.is_none(),
        ),
        (
            "laser_plane",
            runner_kind(cfg) == RunnerKind::Laser && spec.laser_plane.is_none(),
        ),
    ]
    .into_iter()
    .filter_map(|(field, lacks)| lacks.then_some(field))
    .collect()
}

/// Fields that `cell` states and a run of `cfg` in it does not use. A field of a camera or a rig
/// is named by its role, such as `roles.wrist_camera.resolution`.
fn unused_fields(cell: &Cell, cfg: &ScenarioConfig) -> Vec<&'static str> {
    let spec = cell.spec();
    let kind = runner_kind(cfg);
    let static_camera = cfg.object_follow();
    let static_camera = static_camera.is_some_and(|f| f.static_camera.is_some());
    // Runs that render the bench; the images of the laser runner show the panel only.
    let rendered = match kind {
        RunnerKind::Image | RunnerKind::ObjectFollow => true,
        RunnerKind::PoseReach => cfg.fidelity() == FidelityTier::SyntheticImage,
        RunnerKind::Laser | RunnerKind::Analytical => false,
    };
    let flat = cfg.render.shading == Shading::Flat
        && (kind != RunnerKind::Image || external_render_config(cfg).shading == Shading::Flat);
    let arm = static_camera
        || kind == RunnerKind::Image
            && cfg.render.shading == Shading::Photometric
            && cfg.render.photometric.enable_arm_occlusion;
    let overhead = cfg
        .laser_sensor_mode()
        .is_some_and(|m| m != LaserSensorMode::WristOnly);
    let pair = |mode| {
        rendered
            && kind != RunnerKind::ObjectFollow
            && [mode, StereoRigMode::DualStereo].contains(&cfg.stereo_rig)
    };
    let ceiling_laser = overhead && overhead_uses_the_pair(cfg);
    // Along a line the wrist camera takes no image, whatever the controller is.
    let open_loop = cfg.planar().is_some_and(PlanarContourSpec::traces_a_line);
    // The trackers of the workpiece's edge state their uncertainty from all sigmas, the laser
    // tracker from some, and nothing else does.
    let edge = kind == RunnerKind::Image && !open_loop
        || kind == RunnerKind::Analytical && cfg.planar().is_some();
    let laser = kind == RunnerKind::Laser;
    let image = kind == RunnerKind::Image;
    let ceiling = pair(StereoRigMode::CeilingStereo);
    let any_pair = pair(StereoRigMode::WristStereo) || ceiling;
    // The wrist camera takes no image in these runs; its pose still counts.
    let blind = image && (open_loop || pair(StereoRigMode::WristStereo)) || static_camera;
    let law = cfg.guidance_law();
    let (roles, lit) = (&spec.roles, rendered && !flat);
    [
        ("pedestal_size_m", false),
        ("tools", cell.tool().is_none() || follows_edge(cfg)),
        ("uncertainty.tools", cell.tool().is_none() || edge),
        ("uncertainty", edge || laser || any_pair || static_camera),
        ("uncertainty.pixel_noise_floor_px", !static_camera),
        // Whether the error of a camera is known counts only where the camera guides from a fixed
        // place. The covariance of the whole calibration uses it too, and no run asks for that.
        (
            "uncertainty.assumed_exact",
            spec.uncertainty
                .assumed_exact
                .iter()
                .all(|name| static_camera && name.starts_with("external_camera.")),
        ),
        ("uncertainty.table", edge),
        ("uncertainty.wrist_camera", edge || laser),
        ("uncertainty.wrist_camera.focal_sigma_px", edge && image),
        ("uncertainty.wrist_camera.principal_sigma_px", edge && image),
        ("uncertainty.external_camera", static_camera),
        // The simulator has one value for the lenses of both cameras, that of the wrist camera.
        // A run with a fixed camera reports no sigma if this one is not zero.
        ("uncertainty.external_camera.focal_sigma_px", static_camera),
        (
            "uncertainty.external_camera.principal_sigma_px",
            static_camera,
        ),
        // Only in a diagnostic of the stereo trackers that no run records.
        (
            "uncertainty.wrist_stereo",
            spec.uncertainty.wrist_stereo.is_none(),
        ),
        (
            "uncertainty.external_stereo",
            spec.uncertainty.external_stereo.is_none(),
        ),
        ("table_size_m", lit),
        ("appearance", lit),
        ("arm_capsules", arm || spec.arm_capsules.is_empty()),
        (
            "roles.external_camera",
            image || static_camera || overhead && !ceiling_laser || roles.external_camera.is_none(),
        ),
        (
            "roles.wrist_stereo",
            pair(StereoRigMode::WristStereo) || roles.wrist_stereo.is_none(),
        ),
        (
            "roles.external_stereo",
            ceiling || ceiling_laser || roles.external_stereo.is_none(),
        ),
        ("laser_plane", laser || spec.laser_plane.is_none()),
        ("roles.wrist_camera.params", !blind),
        ("roles.wrist_camera.resolution", !blind),
        (
            "roles.wrist_camera.params.distortion.iters",
            matches!(
                law,
                Some(GuidanceLawKind::Ibvs | GuidanceLawKind::Hybrid25d)
            ) || kind == RunnerKind::PoseReach && any_pair
                || cfg.object_follow().is_some_and(|f| f.scene.is_some()),
        ),
        // The external pair takes its place, but it still renders, and the noise of its pixels
        // comes from the same random sequence.
        ("roles.external_camera.params", !(image && ceiling)),
        ("roles.external_camera.parent_se3_self", !(image && ceiling)),
        ("roles.external_camera.params.distortion.iters", false),
        ("floor_z_m", false),
        ("appearance.floor_albedo", false),
    ]
    .into_iter()
    .filter_map(|(field, used)| (!used).then_some(field))
    .fold(Vec::new(), |mut named: Vec<&str>, field| {
        let within = |outer: &&str| {
            field
                .strip_prefix(outer)
                .is_some_and(|f| f.starts_with('.'))
        };
        if !named.iter().any(within) {
            named.push(field);
        }
        named
    })
}

/// Whether the overhead view of a laser run comes from the external stereo pair.
pub(crate) fn overhead_uses_the_pair(cfg: &ScenarioConfig) -> bool {
    cfg.laser_sensor_mode() == Some(LaserSensorMode::OverheadGuided)
        && [StereoRigMode::CeilingStereo, StereoRigMode::DualStereo].contains(&cfg.stereo_rig)
}

/// Uncertainties among `unused` that the cell file states for an item that the run does use.
fn ignored_uncertainties<'a>(unused: &[&'a str]) -> Vec<&'a str> {
    let item_unused = |field: &str| {
        let item = field.strip_prefix("uncertainty.").unwrap_or_default();
        let role = format!("roles.{}", item.split('.').next().unwrap_or_default());
        let pose = format!("{role}.parent_se3_self");
        unused.iter().any(|&u| u == item || u == role || u == pose)
    };
    let stated = |f: &&str| f.starts_with("uncertainty") && *f != "uncertainty.assumed_exact";
    let fields = unused.iter().copied().filter(stated);
    fields.filter(|f| !item_unused(f)).collect()
}

/// What a user should know about a run in a cell. Each text names its field.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize)]
pub struct CellNotes {
    /// Where the scenario does not fit the cell.
    pub mismatch: Vec<String>,
    /// Statements of the cell file that a reader of the result would expect to have an effect
    /// and that have none in this run, or another one, and what the run does without because the
    /// file says that it is not known.
    pub ignored: Vec<String>,
    /// Every field of the cell file that the run does not use, with those of `ignored`. A name
    /// stands for everything below it.
    pub unused: Vec<String>,
}

/// Why a run with a fixed camera states no uncertainty of the part, if it does not.
fn unknown_camera_note(cell: &Cell, cfg: &ScenarioConfig) -> Option<String> {
    cfg.object_follow()?.static_camera.as_ref()?;
    let unknown = StaticCameraError::stated(&cell.assumed_calibration().ok()?).err()?;
    Some(format!(
        "uncertainty.external_camera: the uncertainty of the part that this run measures is not \
         known, and its sigma and NEES with the calibration stay empty, because the run cannot \
         account for an error of: {}. A run knows it if focal_sigma_px and principal_sigma_px are \
         0 and uncertainty.assumed_exact names every other parameter of the lens",
        unknown.join(", ")
    ))
}

/// Position limit (mm) that stands in for a run without one, for [`CameraMount::findings`].
const USUAL_LIMIT_MM: f64 = 1.0;
/// The same for the rotation (deg).
const USUAL_LIMIT_DEG: f64 = 3.0;
/// Largest position limit (mm) that [`CameraMount::findings`] goes by: that of the presets. A
/// scenario with a wider one does not make a mount fit.
const LARGEST_LIMIT_MM: f64 = 7.5;
/// The same for the rotation (deg).
const LARGEST_LIMIT_DEG: f64 = 10.0;

/// How the wrist camera is mounted relative to the tool link.
struct CameraMount {
    /// Distance of the tool link from the camera's optical axis (mm).
    beside_mm: f64,
    /// Angle between the optical axis and the tool link's `+Z` (deg).
    tilt_deg: f64,
    /// Angle between the `+X` of the two, seen along the optical axis (deg).
    turn_deg: f64,
}

/// One way in which a mount that is not on the tool axis shows up at the tool.
#[derive(Clone, Copy, PartialEq, Eq)]
enum MountEffect {
    Beside,
    Leaning,
    Turned,
}

impl CameraMount {
    /// `None` for a cell with a tool, where the tool counts, and for one that cannot run; the run
    /// itself reports that.
    fn of(cell: &Cell) -> Option<Self> {
        if cell.tool().is_some() {
            return None;
        }
        let assumed = cell.assumed_calibration().ok()?;
        let camera_se3_link = assumed.wrist_camera().ok()?.parent_se3_camera.inverse();
        let link = camera_se3_link * Point3::origin();
        let along = camera_se3_link.rotation * Vector3::x();
        let tilt = (camera_se3_link.rotation * Vector3::z()).angle(&Vector3::z());
        Some(Self {
            beside_mm: m_to_mm(link.x.hypot(link.y)),
            tilt_deg: tilt.to_degrees(),
            turn_deg: along.y.atan2(along.x).abs().to_degrees(),
        })
    }

    /// What the mount does to the tool in a run of `cfg`. Contour and seam following steer by the
    /// camera; only contour following turns its `+X` along the edge and scores that of the tool.
    ///
    /// An effect counts from a tenth of the run's limit on, because it comes on top of the error
    /// that the run has anyway, and a tenth is small against that. A lean is compared with the limit
    /// of the tilt, and in a seam run with that of the normal. A limit that is wider than any of the
    /// presets counts as the widest of them.
    fn findings(&self, cfg: &ScenarioConfig) -> Vec<MountEffect> {
        let steers = follows_edge(cfg);
        let contour = cfg.planar().is_some();
        let limit =
            |stated: Option<f64>, usual: f64, largest: f64| stated.unwrap_or(usual).min(largest);
        let from_mm = 0.1
            * limit(
                cfg.gate.max_cross_track_rms_mm,
                USUAL_LIMIT_MM,
                LARGEST_LIMIT_MM,
            );
        let from_deg = |stated| 0.1 * limit(stated, USUAL_LIMIT_DEG, LARGEST_LIMIT_DEG);
        let lean_limit = if contour {
            cfg.gate.max_tilt_rms_deg
        } else {
            cfg.gate.max_normal_rms_deg
        };
        [
            (MountEffect::Beside, steers && self.beside_mm > from_mm),
            (
                MountEffect::Leaning,
                steers && self.tilt_deg > from_deg(lean_limit),
            ),
            (
                MountEffect::Turned,
                contour && self.turn_deg > from_deg(cfg.gate.max_yaw_rms_deg),
            ),
        ]
        .into_iter()
        .filter_map(|(effect, applies)| applies.then_some(effect))
        .collect()
    }

    fn text(&self, effect: MountEffect) -> String {
        match effect {
            MountEffect::Beside => format!(
                "the wrist camera is beside the tool: its axis passes the tool link at {:.1} mm",
                self.beside_mm
            ),
            MountEffect::Leaning => format!(
                "the wrist camera is tilted by {:.1} deg against the axis of the tool link",
                self.tilt_deg
            ),
            MountEffect::Turned => format!(
                "the wrist camera is turned by {:.1} deg about its axis against the tool link",
                self.turn_deg
            ),
        }
    }

    /// What `effect` means for a run, and whether its result is known to be wrong for the tool, so
    /// that the run is refused. A contour run puts the camera over the edge and turns it along the
    /// edge, so both are wrong by what the mount is off.
    fn consequence(
        effect: MountEffect,
        cfg: &ScenarioConfig,
    ) -> Result<&'static str, &'static str> {
        match effect {
            MountEffect::Beside if cfg.planar().is_some() => Err(
                "A contour run in a cell without a tool brings the camera over the edge, so the \
                 tool would run beside the edge by up to about that distance",
            ),
            MountEffect::Beside => Ok(
                "This run brings a point on the camera axis to the seam and scores that point, so \
                 its result does not hold for the tool",
            ),
            MountEffect::Leaning if cfg.planar().is_some() => Ok(
                "This run points the camera straight at the part, so the tool leans by that angle, \
                 which counts as its tilt",
            ),
            MountEffect::Leaning => Ok(
                "This run points the camera straight at the part, so the tool leans by that angle; \
                 the score does not show it",
            ),
            MountEffect::Turned => Err(
                "A contour run in a cell without a tool turns the camera along the edge, so the \
                 tool would be turned against the edge by that angle",
            ),
        }
    }
}

/// Refuse a run of `cfg` that would bring the camera to the edge although the tool link is not
/// there.
fn check_camera_mount(cell: &Cell, cfg: &ScenarioConfig) -> std::result::Result<(), SimError> {
    let Some(camera) = CameraMount::of(cell) else {
        return Ok(());
    };
    let mut problems = Vec::new();
    for effect in camera.findings(cfg) {
        if let Err(why) = CameraMount::consequence(effect, cfg) {
            problems.push((
                "tools",
                format!(
                    "missing; {}. {why}. State the tool in `tools` of the cell file; the run then \
                     brings its tip to the edge",
                    camera.text(effect)
                ),
            ));
        }
    }
    if problems.is_empty() {
        return Ok(());
    }
    Err(SimError::unsupported_cell(problems))
}

/// What a user should know about `cell` before choosing a task: that it has a tool, or that its
/// wrist camera does not look along the tool axis with the tool's `+X` to the right.
#[must_use]
pub fn camera_mount_notes(cell: &Cell) -> Vec<String> {
    if let Some(tool) = cell.tool() {
        return vec![no_controller(tool)];
    }
    let Some(camera) = CameraMount::of(cell) else {
        return Vec::new();
    };
    let presets = list_scenarios();
    let findings: Vec<_> = presets
        .iter()
        .map(|p| {
            let cfg = ScenarioConfig::preset(p.id);
            let findings = camera.findings(&cfg);
            (cfg, findings)
        })
        .collect();
    [
        MountEffect::Beside,
        MountEffect::Leaning,
        MountEffect::Turned,
    ]
    .into_iter()
    .filter_map(|effect| {
        let of_effect = || findings.iter().filter(|(_, f)| f.contains(&effect));
        let refused = |cfg: &ScenarioConfig| CameraMount::consequence(effect, cfg).is_err();
        let refusals = of_effect().filter(|(cfg, _)| refused(cfg)).count();
        let others = of_effect().count() - refusals;
        let mut text = camera.text(effect);
        if refusals > 0 {
            text += &format!(
                ". {refusals} of the {} presets follow a contour and are refused until the cell \
                 file states the tool in `tools`",
                presets.len()
            );
        }
        if others > 0 {
            text += &format!(
                ". {others} of the {} presets steer by the camera, not by the tool, and do not \
                 allow for it",
                presets.len()
            );
        }
        (refusals + others > 0).then_some(text)
    })
    .collect()
}

/// Where a laser panel stands, as `surface_3d` states it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct PanelPlace {
    /// `surface_3d.origin_world_m` (m).
    pub origin_world_m: [f64; 3],
    /// `surface_3d.yaw_deg` (deg).
    pub yaw_deg: f64,
}

impl PanelPlace {
    fn of(panel: &Surface3D) -> Self {
        Self {
            origin_world_m: panel.origin_world_m(),
            yaw_deg: panel.yaw_deg(),
        }
    }
}

/// The `surface_3d` of a seam run and the one that a run without it puts on the table of `cell`, when they stand at different places.
fn panels_apart(cell: &Cell, cfg: &ScenarioConfig) -> Option<PanelsApart> {
    let panel = cfg.seam()?.surface_3d.as_ref()?;
    // A cell that cannot run has no calibration; the run itself reports that.
    let table = cell.assumed_calibration().ok()?.world_se3_table?;
    let own = seam_surface(SeamKind::of(panel), &table);
    let (here, there) = (own.world_se3_origin(), panel.world_se3_origin());
    let by_mm = (there.translation.vector - here.translation.vector).map(m_to_mm);
    let turn_deg = there.rotation.angle_to(&here.rotation).to_degrees();
    (by_mm.norm() > 1e-6 || turn_deg > 1e-6).then(|| PanelsApart {
        place: PanelPlace::of(&own),
        by_mm,
        turn_deg,
    })
}

struct PanelsApart {
    /// The scenario's own.
    place: PanelPlace,
    /// From there to the panel of the configuration, in the world.
    by_mm: Vector3<f64>,
    turn_deg: f64,
}

/// The place of the scenario's laser panel on the table of `cell`; `None` when `surface_3d`
/// is there already or states no panel.
#[must_use]
pub fn panel_place(cell: &Cell, cfg: &ScenarioConfig) -> Option<PanelPlace> {
    panels_apart(cell, cfg).map(|p| p.place)
}

/// That `here` is another cell than the one that `cfg` is made for. A scenario that names no cell
/// may well be made for the user's own one, so only another cell of the program is worth a word then.
fn other_cell_note(here: &CellId, cfg: &ScenarioConfig) -> Option<String> {
    let made_for = cfg.own_cell().ok()?.id();
    let of_the_program = |id: &CellId| Cell::built_in_with_name(&id.name).map(Cell::id) == Some(id);
    if made_for == here || cfg.cell.is_none() && !of_the_program(here) {
        return None;
    }
    let (made, name) = (&made_for.name, &here.name);
    let text = if made == name {
        format!(
            "this scenario is made for the cell `{made}` of the program, and this run is made in \
             another cell with this name, whose content differs"
        )
    } else {
        format!(
            "this scenario is made for the cell `{made}`, and this run is made in the cell `{name}`"
        )
    };
    Some(format!("{text}: its limits may not fit there"))
}

/// What a user should know about a run of `cfg` in `cell`.
#[must_use]
pub fn cell_notes(cell: &Cell, cfg: &ScenarioConfig) -> CellNotes {
    let mut notes = CellNotes::default();
    notes.mismatch.extend(other_cell_note(cell.id(), cfg));
    let (given, joints) = (cfg.actuator.joint_bias_rad.len(), cell.robot().dof());
    if given > 0 && given != joints {
        let effect = if given > joints {
            "the last ones have no effect"
        } else {
            "the other joints have no error"
        };
        notes.mismatch.push(format!(
            "actuator.joint_bias_rad has {given} values for {joints} joints, {effect}"
        ));
    }
    if let Some(PanelsApart {
        by_mm, turn_deg, ..
    }) = panels_apart(cell, cfg)
    {
        notes.mismatch.push(format!(
            "task.surface_3d puts the panel {:.1} mm from its place on this cell's table \
             ({:.1} mm in height) and turns it by {turn_deg:.1} deg. It is stated in the \
             world frame. The Scene section of the Editor can put it in its place, and \
             `export-config --cell` writes the scenario for this cell",
            by_mm.norm(),
            by_mm.z
        ));
        if turn_deg > 90.0 && cfg.laser_sensor_mode() == Some(LaserSensorMode::OverheadGuided) {
            notes.mismatch.push(format!(
                "the overhead view takes the table's +X as the direction of travel, and the panel \
                 of task.surface_3d points the other way ({turn_deg:.0} deg): this run scans the seam \
                 backwards and fails"
            ));
        }
    }

    if let Some(camera) = CameraMount::of(cell) {
        for effect in camera.findings(cfg) {
            // A run that is refused says why itself.
            if let Ok(why) = CameraMount::consequence(effect, cfg) {
                let text = camera.text(effect);
                notes.mismatch.push(format!("{text}. {why}"));
            }
        }
    }
    notes.mismatch.extend(tool_notes(cell, cfg));

    let unused = unused_fields(cell, cfg);
    match ignored_uncertainties(&unused)[..] {
        [] => {}
        ["uncertainty"] => notes
            .ignored
            .push("uncertainty: this run uses none of the uncertainties in the file".to_owned()),
        ref fields => notes.ignored.push(format!(
            "this run uses these items of the cell, but not the uncertainty that the file states \
             for them: {}",
            fields.join(", ")
        )),
    }
    notes.ignored.extend(unknown_tool_note(cell, cfg));
    notes.ignored.extend(unknown_camera_note(cell, cfg));
    if let Some(follow) = cfg.object_follow()
        && follow.static_camera.is_none()
        && (follow.eih_scale - 1.0).abs() > 1e-12
        && let Some(wrist) = cell
            .assumed_calibration()
            .ok()
            .and_then(|c| Some(c.wrist_camera?.resolution))
    {
        let scale = follow.eih_scale;
        let [w, h] = wrist.map(|n| (f64::from(n) * scale).round());
        notes.ignored.push(format!(
            "roles.wrist_camera.resolution: the wrist images of this run have {w} x {h} pixels, \
             {scale} times the resolution of the cell's camera in each direction, with the same \
             field of view (task.eih_scale). The result is not that of the camera as \
             the cell states it"
        ));
    }
    if runner_kind(cfg) == RunnerKind::Laser && overhead_uses_the_pair(cfg) {
        notes.ignored.push(
            "the overhead view assumes 0.25 px of noise, not uncertainty.pixel_noise_floor_px"
                .to_owned(),
        );
    }

    let floor = |field: &str| field == "floor_z_m" || field == "appearance.floor_albedo";
    let fixed_camera = cfg
        .object_follow()
        .is_some_and(|f| f.static_camera.is_some());
    let texts = unused.into_iter().map(|field| match field {
        _ if floor(field) => format!("{field} (shows only if a camera sees past the table)"),
        "uncertainty.assumed_exact" if fixed_camera => {
            format!("{field} (the names of the other cameras)")
        }
        _ => field.to_owned(),
    });
    notes.unused = texts.collect();
    notes
}
