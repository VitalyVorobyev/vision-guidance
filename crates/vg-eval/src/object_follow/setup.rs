//! Scenario setup shared with the runner, the regression suite and the server: the nominal
//! model, the object's true pose, the starting joints and display re-renders of a
//! logged frame.

use std::sync::Arc;

use anyhow::{Context, Result, bail};
use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use vg_core::{DeterministicRng, ObjectModel, Pose2D, WorkpieceLibrary};
use vg_sim::{
    MeshRenderConfig, ObjectMotion, RayCache, Workcell, render_mesh_scene, robot_occluders,
};
use vision_metrology::Image;

use crate::object_scene::{
    PlacedDistractor, mesh_scene, object_scene_layout, object_start_pose, placed_distractors,
    survey_start_q,
};
use crate::scenarios::ScenarioConfig;
use crate::sim_loop::solve_camera_ik;
use crate::static_camera::StaticCameraSpec;

/// The workpiece model of an object-follow scenario, resolved through `workpieces`.
///
/// # Errors
/// `cfg.object_follow` is unset, or its workpiece is unknown or unreadable.
pub fn object_follow_model(
    cfg: &ScenarioConfig,
    workpieces: &WorkpieceLibrary,
) -> Result<Arc<ObjectModel>> {
    let spec = cfg
        .object_follow
        .as_ref()
        .context("scenario has no object-follow specification")?;
    Ok(workpieces.model(&spec.asset)?)
}

/// Render one view of an object-follow scene (workpiece on its platform, lit, no occluder)
/// for display: frames the run did not capture, the external camera, or a preview. The
/// workpiece is resolved through `workpieces`.
///
/// # Errors
/// `cfg.object_follow` is unset, its workpiece is unknown, or the render settings are not
/// supported by the mesh renderer.
pub fn render_object_follow_view(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    workpieces: &WorkpieceLibrary,
    cache: &RayCache,
    world_se3_cam: &Isometry3<f64>,
    world_se3_object: &Isometry3<f64>,
    rng: &mut DeterministicRng,
) -> Result<Image<u8>> {
    render_object_follow_view_with_robot(
        cfg,
        cell,
        workpieces,
        cache,
        world_se3_cam,
        world_se3_object,
        None,
        rng,
    )
}

/// [`render_object_follow_view`] with a second part of the same shape in the scene, at the given
/// world pose and with its albedo scaled by the given factor.
///
/// # Errors
/// As [`render_object_follow_view`].
#[allow(clippy::too_many_arguments)]
pub fn render_object_follow_view_with_second_part(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    workpieces: &WorkpieceLibrary,
    cache: &RayCache,
    world_se3_cam: &Isometry3<f64>,
    world_se3_object: &Isometry3<f64>,
    (world_se3_second, albedo_scale): (&Isometry3<f64>, f64),
    rng: &mut DeterministicRng,
) -> Result<Image<u8>> {
    let second = PlacedDistractor {
        label: "second_part".to_owned(),
        model: object_follow_model(cfg, workpieces)?,
        albedo_scale,
        marking: None,
        world_se3_object: *world_se3_second,
    };
    render_view(
        cfg,
        cell,
        workpieces,
        cache,
        world_se3_cam,
        world_se3_object,
        Some(second),
        None,
        rng,
    )
}

/// [`render_object_follow_view`] with the robot arm at joints `robot_q` in the image (and,
/// on a static-camera run, the plate it holds). Used to re-render G8 static-camera frames
/// for display; the logged joints are the encoder angles, so the arm can differ from the
/// tracker's input by the encoder error.
///
/// # Errors
/// As [`render_object_follow_view`].
// Public signature called by vg-server; a parameter struct would change the crate API.
#[allow(clippy::too_many_arguments)]
pub fn render_object_follow_view_with_robot(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    workpieces: &WorkpieceLibrary,
    cache: &RayCache,
    world_se3_cam: &Isometry3<f64>,
    world_se3_object: &Isometry3<f64>,
    robot_q: Option<&[f64]>,
    rng: &mut DeterministicRng,
) -> Result<Image<u8>> {
    render_view(
        cfg,
        cell,
        workpieces,
        cache,
        world_se3_cam,
        world_se3_object,
        None,
        robot_q,
        rng,
    )
}

#[allow(clippy::too_many_arguments)]
fn render_view(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    workpieces: &WorkpieceLibrary,
    cache: &RayCache,
    world_se3_cam: &Isometry3<f64>,
    world_se3_object: &Isometry3<f64>,
    second_part: Option<PlacedDistractor>,
    robot_q: Option<&[f64]>,
    rng: &mut DeterministicRng,
) -> Result<Image<u8>> {
    let spec = cfg
        .object_follow
        .as_ref()
        .context("scenario has no object-follow specification")?;
    let model = workpieces.model(&spec.asset)?;
    let mut distractors = match object_scene_layout(cfg)? {
        Some(l) => placed_distractors(cfg, cell, workpieces, &l)?,
        None => Vec::new(),
    };
    distractors.extend(second_part);
    let mut scene = mesh_scene(spec, &model, *world_se3_object, &distractors);
    if let Some(q) = robot_q {
        let plate = spec
            .static_camera
            .as_ref()
            .and_then(StaticCameraSpec::plate);
        scene.robot = robot_occluders(cell, q, plate.as_ref());
    }
    let render_cfg = MeshRenderConfig {
        threads: spec.render_threads,
        ..MeshRenderConfig::from_render_config(&cfg.render, 0.0)?
    };
    Ok(render_mesh_scene(
        cache,
        cell.render_context(),
        world_se3_cam,
        &scene,
        &render_cfg,
        rng,
    ))
}

/// The true object pose of an object-follow scenario at time `t` (world frame): what the
/// simulator moves. For display and scoring only.
///
/// # Errors
/// `cfg.object_motion` is not a rigid 6-DoF motion.
pub fn object_follow_true_pose(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    t: f64,
) -> Result<Isometry3<f64>> {
    let ObjectMotion::Rigid6Dof(motion) = cfg.object_motion else {
        bail!("object following needs a rigid6_dof object motion");
    };
    Ok(cell.true_calibration().inner().world_se3_table
        * motion.table_se3_object(&object_start_pose(cfg)?, t))
}

/// The nominal station of an object-follow run: what the task knows about where the part
/// starts (`ObjectFollowSpec::station`).
#[must_use]
pub fn nominal_station(cfg: &ScenarioConfig) -> Pose2D {
    cfg.object_follow
        .as_ref()
        .and_then(|s| s.station)
        .unwrap_or(cfg.initial_object_pose)
}

/// Start joints of an object-follow run: the goal camera over a part on its **nominal
/// station**, offset by the spec's start offset, through the **assumed** calibration. Where
/// the simulator really put the part does not enter. A cluttered scene (ADR 0017) starts at
/// its survey pose instead.
///
/// # Errors
/// `cfg` is not an object-follow scenario, its workpiece is unknown, or the start pose is
/// out of reach.
pub fn object_follow_start_q(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    workpieces: &WorkpieceLibrary,
) -> Result<Vec<f64>> {
    let model = object_follow_model(cfg, workpieces)?;
    start_q_for_model(cfg, cell, &model)
}

pub(super) fn start_q_for_model(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    model: &ObjectModel,
) -> Result<Vec<f64>> {
    let spec = cfg
        .object_follow
        .as_ref()
        .context("scenario has no object-follow specification")?;
    if spec.scene.is_some() {
        return survey_start_q(cfg, cell);
    }
    if let Some(sc) = &spec.static_camera {
        return sc.start_joints(cell, &cfg.actuator);
    }
    let [dx, dy, dz, roll] = spec.start_offset_mm_deg;
    let offset = Isometry3::from_parts(
        Translation3::new(dx * 1e-3, dy * 1e-3, -dz * 1e-3),
        UnitQuaternion::from_axis_angle(&Vector3::z_axis(), roll.to_radians()),
    );
    let goal = spec.goal.object_se3_cam(model);
    let ObjectMotion::Rigid6Dof(motion) = cfg.object_motion else {
        bail!("object following needs a rigid6_dof object motion");
    };
    let assumed = cell.assumed_calibration().inner();
    let world_se3_station =
        assumed.world_se3_table * motion.table_se3_object(&nominal_station(cfg), 0.0);
    let start_cam = world_se3_station * goal * offset;
    solve_camera_ik(
        cell,
        &start_cam,
        &assumed.eye_in_hand.parent_se3_camera,
        cell.home_q(),
        "object-follow start pose out of reach",
    )
}
