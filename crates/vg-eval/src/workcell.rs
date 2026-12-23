//! The simulated cell that a scenario runs in.

use anyhow::{Context, Result};
use vg_core::{FidelityTier, StereoRigMode, m_to_mm};
use vg_sim::{Cell, CellDeviations, Shading, Workcell};

use crate::image_runner::external_render_config;
use crate::laser_runner::surface_for_scenario;
use crate::runner::{RunnerKind, runner_kind};
use crate::scenarios::{LaserSensorMode, ScenarioConfig};

/// `cell` as the runners simulate it for `cfg`: with the scenario's calibration errors and, for
/// object following, its static camera and the resolution of its wrist camera. Whoever draws or
/// renders a run again must use this workcell, too.
///
/// # Errors
/// The simulator cannot run the cell, or the scenario does not fit it: an error of a sensor the
/// cell does not have, a camera or a scale that is not valid.
pub fn scenario_workcell(cell: &Cell, cfg: &ScenarioConfig) -> Result<Workcell> {
    let follow = cfg.object_follow.as_ref();
    let static_camera = follow.and_then(|f| f.static_camera.as_ref());
    let mut deviations = CellDeviations {
        cameras: cfg.calibration_mismatch,
        laser: cfg.laser_mismatch,
        stereo: cfg.stereo_mismatch,
    };
    let with_camera;
    let mut cell = cell;
    if let Some(camera) = static_camera {
        deviations.cameras = camera.calibration_mismatch(&cfg.calibration_mismatch);
        with_camera = cell.with_external_camera(&camera.external_override())?;
        cell = &with_camera;
    }
    let workcell = if deviations.laser.force_grazing_incidence {
        Workcell::with_known_laser_mounting(cell, &deviations)
            .with_context(|| format!("{} cannot run in this cell", cfg.id.slug()))?
    } else {
        Workcell::from_cell(cell, &deviations)?
    };
    let scale = follow.map_or(1.0, |f| f.eih_scale);
    Ok(workcell.with_eye_in_hand_scale(scale)?)
}

/// Fields that `cell` states and a run of `cfg` in it does not use.
fn unused_fields(cell: &Cell, cfg: &ScenarioConfig) -> Vec<&'static str> {
    let spec = cell.spec();
    let kind = runner_kind(cfg);
    let static_camera = cfg.object_follow.as_ref();
    let static_camera = static_camera.is_some_and(|f| f.static_camera.is_some());
    // Runs that render the bench; the images of the laser runner show the panel only.
    let rendered = match kind {
        RunnerKind::Image | RunnerKind::ObjectFollow => true,
        RunnerKind::PoseReach => cfg.fidelity == FidelityTier::SyntheticImage,
        RunnerKind::Laser | RunnerKind::Analytical => false,
    };
    let flat = cfg.render.shading == Shading::Flat
        && (kind != RunnerKind::Image || external_render_config(cfg).shading == Shading::Flat);
    let arm = static_camera
        || kind == RunnerKind::Image
            && cfg.render.shading == Shading::Photometric
            && cfg.render.photometric.enable_arm_occlusion;
    let overhead = kind == RunnerKind::Laser && cfg.laser.sensor_mode != LaserSensorMode::WristOnly;
    let pair = |mode| {
        rendered
            && kind != RunnerKind::ObjectFollow
            && [mode, StereoRigMode::DualStereo].contains(&cfg.stereo_rig)
    };
    let ceiling = [StereoRigMode::CeilingStereo, StereoRigMode::DualStereo];
    let ceiling_laser = cfg.laser.sensor_mode == LaserSensorMode::OverheadGuided
        && ceiling.contains(&cfg.stereo_rig)
        && overhead;
    let (roles, lit) = (&spec.roles, rendered && !flat);
    [
        ("pedestal_size_m", false),
        // Only in a diagnostic of the stereo trackers that no run records.
        (
            "uncertainty.wrist_stereo",
            spec.uncertainty.wrist_stereo.is_none(),
        ),
        (
            "uncertainty.external_stereo",
            spec.uncertainty.external_stereo.is_none(),
        ),
        ("floor_z_m", lit),
        ("table_size_m", lit),
        ("appearance", lit),
        ("arm_capsules", arm || spec.arm_capsules.is_empty()),
        (
            "roles.external_camera",
            kind == RunnerKind::Image
                || overhead && !ceiling_laser
                || roles.external_camera.is_none(),
        ),
        (
            "roles.wrist_stereo",
            pair(StereoRigMode::WristStereo) || roles.wrist_stereo.is_none(),
        ),
        (
            "roles.external_stereo",
            pair(StereoRigMode::CeilingStereo) || ceiling_laser || roles.external_stereo.is_none(),
        ),
        (
            "laser_plane",
            kind == RunnerKind::Laser || spec.laser_plane.is_none(),
        ),
    ]
    .into_iter()
    .filter_map(|(field, used)| (!used).then_some(field))
    .collect()
}

/// What a user should know about a run of `cfg` in `cell`: one line with the values that it does
/// not use, and one if its laser panel does not lie where this cell's table is.
#[must_use]
pub fn cell_notes(cell: &Cell, cfg: &ScenarioConfig) -> Vec<String> {
    let mut unused = unused_fields(cell, cfg).join(", ");
    let (given, joints) = (cfg.actuator.joint_bias_rad.len(), cell.robot().dof());
    if given > joints {
        unused += &format!(
            "; actuator.joint_bias_rad has {given} values for {joints} joints, the last ones have \
             no effect"
        );
    } else if given > 0 && given < joints {
        unused += &format!(
            "; actuator.joint_bias_rad has {given} values for {joints} joints, the other joints \
             have no error"
        );
    }
    let mut notes = vec![format!("this run does not use: {unused}")];

    // A cell that cannot run has no calibration; the run itself reports that.
    if let (Some(panel), Ok(assumed)) = (&cfg.surface_3d, cell.assumed_calibration()) {
        let mut preset = cfg.clone();
        preset.surface_3d = None;
        let centre = assumed.world_se3_table.translation.vector;
        let here = surface_for_scenario(&preset, centre.into()).origin_world_m();
        let there = panel.origin_world_m();
        let by = |i: usize| m_to_mm(there[i] - here[i]);
        let away = by(0).hypot(by(1)).hypot(by(2));
        if away > 1e-6 {
            notes.push(format!(
                "surface_3d puts the panel {away:.1} mm from its place on this cell's table \
                 ({:.1} mm in height). It is stated in the world frame; `export-config --cell` \
                 writes it for this cell",
                by(2)
            ));
        }
    }
    notes
}
