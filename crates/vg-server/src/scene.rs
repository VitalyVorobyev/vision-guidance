//! Scene geometry the Studio draws: cell, stereo rig, link frames, workpiece outlines,
//! run responses and the `t = 0` scene preview.

use nalgebra::{Isometry3, Point2};
use vg_core::frames::m_to_mm;
use vg_core::{
    CalibrationBridge, DeterministicRng, ExperimentLog, StereoRigMode, WorkpieceLibrary,
};
use vg_eval::{CellNotes, ScenarioConfig, resolve_initial_scene};
use vg_sim::{
    Cell, RayCache, SceneShapeSpec, Shading, Surface3D, Workcell, arm_capsules_for,
    render_laser_stripe_image_with_hazards, render_planar_image_with_occluders,
    render_surface_overhead_image,
};

use crate::cells::cell_url;
use crate::changes::changes;
use crate::error::ApiError;
use crate::render::encode_gray_png_base64;
use crate::state::{CachedRun, scene_shape_for_cfg};
use crate::wire::{
    CellWire, LINK_POSE_STRIDE, LightWire, LinkFrames, ObjectAssetWire, ObjectInstanceWire,
    OutlineWire, PartWire, PedestalWire, PreviewSceneResponse, RunResponse, StereoRigWire,
    SurfaceMeshWire, TableWire, WORKPIECE_ASSETS_URL, WorkpieceWire,
};

/// Links of the drawn arm chain: every link with a mesh, in the order of the robot's manifest,
/// and the tool link.
fn chain_links(cell: &Workcell) -> impl Iterator<Item = &str> {
    let manifest = cell.cell().robot_manifest();
    let drawn = manifest.visuals.iter().map(|v| v.link.as_str());
    drawn.chain([manifest.tcp_link.as_str()])
}

/// Brush texture served as `textures/part.png` of the cell: texels and texel size.
pub(crate) const PART_TEXTURE_PX: usize = 512;

pub(crate) const PART_TEXTURE_TEXEL_MM: f64 = 0.5;

pub(crate) fn outline_wire(o: &vg_sim::ShapeOutline, offset_mm: [f64; 2]) -> OutlineWire {
    let conv = |pts: &[[f64; 2]]| -> Vec<[f32; 2]> {
        pts.iter()
            .map(|p| [(p[0] + offset_mm[0]) as f32, (p[1] + offset_mm[1]) as f32])
            .collect()
    };
    OutlineWire {
        outer_mm: conv(&o.outer),
        holes_mm: o.holes.iter().map(|h| conv(h)).collect(),
    }
}

pub(crate) fn cell_wire(cached: &CachedRun) -> CellWire {
    cell_wire_from_cell(&cached.cell, &cached.cfg)
}

pub(crate) fn cell_wire_from_cell(cell: &Workcell, cfg: &ScenarioConfig) -> CellWire {
    let ctx = cell.render_context();
    let app = ctx.appearance();
    let render = vg_eval::external_render_config(cfg);
    let k = app.exposure_dn_per_albedo;
    let top = ctx.world_se3_table() * Isometry3::translation(0.0, 0.0, -ctx.thickness_m());
    let id = cell.cell().id();
    let url = cell_url(id);
    CellWire {
        id: id.clone(),
        floor_z_m: cell.cell().spec().floor_z_m,
        table: TableWire {
            world_se3_top: top,
            size_m: ctx.table_size_m(),
            albedo: render.bg_dn / k,
            texture_url: format!("{url}textures/table.png"),
        },
        light: LightWire {
            world_se3_light: ctx.world_se3_table() * app.light.table_se3_light,
            size_m: app.light.size_m,
            ambient_frac: app.ambient_frac,
        },
        part: PartWire {
            thickness_m: ctx.thickness_m(),
            albedo: render.fg_dn / k,
            roughness: app.part.roughness,
            texture_url: format!("{url}textures/part.png"),
            texture_size_m: PART_TEXTURE_PX as f64 * PART_TEXTURE_TEXEL_MM / 1000.0,
        },
        pedestal: PedestalWire {
            size_m: cell.cell().spec().pedestal_size_m,
        },
    }
}

pub(crate) fn stereo_rig_wire(cell: &Workcell, mode: StereoRigMode) -> StereoRigWire {
    let cal = cell.true_calibration().inner();
    let eih_rig = cal.stereo_eih.as_ref();
    let ext_rig = cal.stereo_ext.as_ref();
    let eih_baseline_mm =
        eih_rig.map_or(0.0, |r| m_to_mm(r.left_se3_right.translation.vector.norm()));
    let ext_baseline_mm =
        ext_rig.map_or(0.0, |r| m_to_mm(r.left_se3_right.translation.vector.norm()));
    let (eih_left_in_cam, eih_right_in_cam) =
        if matches!(mode, StereoRigMode::WristStereo | StereoRigMode::DualStereo) {
            let inv = cal.eye_in_hand.parent_se3_camera.inverse();
            (
                eih_rig.map(|r| inv * r.left.parent_se3_camera),
                eih_rig.map(|r| inv * r.right.parent_se3_camera),
            )
        } else {
            (None, None)
        };
    let (ext_left_world, ext_right_world) = if matches!(
        mode,
        StereoRigMode::CeilingStereo | StereoRigMode::DualStereo
    ) {
        (
            ext_rig.map(|r| r.left.parent_se3_camera),
            ext_rig.map(|r| r.right.parent_se3_camera),
        )
    } else {
        (None, None)
    };
    StereoRigWire {
        mode,
        eih_left_in_cam,
        eih_right_in_cam,
        eih_baseline_mm,
        ext_left_world,
        ext_right_world,
        ext_baseline_mm,
    }
}

pub(crate) fn border_rays_z1(
    params: &etendue_core::calibration::CameraParams,
    res: [u32; 2],
) -> Result<Vec<f32>, ApiError> {
    let model = CalibrationBridge::to_calib_camera(params).map_err(ApiError::internal)?;
    let w = f64::from(res[0]);
    let h = f64::from(res[1]);
    let corners = [[0.0, 0.0], [w, 0.0], [w, h], [0.0, h]];
    let mut out = Vec::with_capacity(12);
    for [u, v] in corners {
        let ray = model.backproject_pixel(&Point2::new(u, v));
        let dz = if ray.direction.z.abs() > 1e-9 {
            ray.direction.z
        } else {
            1.0
        };
        out.push((ray.direction.x / dz) as f32);
        out.push((ray.direction.y / dz) as f32);
        out.push(1.0_f32);
    }
    Ok(out)
}

pub(crate) fn pack_link_frames<'a, I>(cell: &Workcell, dt: f64, joint_states: I) -> LinkFrames
where
    I: IntoIterator<Item = &'a [f64]>,
{
    let robot = cell.robot();
    let robot_id = &cell.cell().spec().roles.robot;
    let mut frames = Vec::with_capacity(robot.links().len() + 1);
    frames.push("world".to_owned());
    frames.extend(
        robot
            .links()
            .iter()
            .map(|link| format!("{robot_id}/{link}")),
    );
    let samples = joint_states
        .into_iter()
        .map(|q| {
            let mut packed = Vec::with_capacity(frames.len() * LINK_POSE_STRIDE);
            packed.extend_from_slice(&[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]);
            for pose in cell.link_poses_world(q) {
                let t = pose.world_se3_link.translation.vector;
                let r = pose.world_se3_link.rotation.coords;
                packed.extend_from_slice(&[
                    t.x as f32, t.y as f32, t.z as f32, r.x as f32, r.y as f32, r.z as f32,
                    r.w as f32,
                ]);
            }
            packed
        })
        .collect();
    LinkFrames {
        robot_id: robot_id.clone(),
        dt,
        frames,
        samples,
    }
}

pub(crate) fn display_joint_positions_for_cell(
    cell: &Workcell,
    cfg: &ScenarioConfig,
    q: &[f64],
) -> Vec<f64> {
    let bias = &cfg.actuator.joint_bias_rad;
    if bias.iter().all(|b| *b == 0.0) {
        return q.to_vec();
    }
    let active = cell.robot().active_joints();
    q.iter()
        .enumerate()
        .map(|(i, &qi)| {
            let biased = qi + bias.get(i).copied().unwrap_or(0.0);
            match active.get(i) {
                Some(joint) => biased.clamp(joint.lower, joint.upper),
                None => biased,
            }
        })
        .collect()
}

pub(crate) fn scene_geometry_wires(
    cfg: &ScenarioConfig,
    scene_shape: &SceneShapeSpec,
    surface_3d: Option<&Surface3D>,
) -> (
    Vec<[f32; 2]>,
    Option<WorkpieceWire>,
    Option<SurfaceMeshWire>,
) {
    // A 3D workpiece (object following) is drawn from its own mesh: no planar outlines.
    if cfg.object_follow().is_some() {
        return (Vec::new(), None, None);
    }
    let true_contour_obj_mm = if surface_3d.is_some() {
        Vec::new()
    } else if let Some(pr) = cfg.pose_reach() {
        pr.part
            .outline_mm()
            .into_iter()
            .map(|[x, y]| [x as f32, y as f32])
            .collect()
    } else {
        scene_shape
            .primary
            .sample_true_boundary_mm(120)
            .into_iter()
            .map(|[x, y]| [x as f32, y as f32])
            .collect()
    };

    let workpiece = if surface_3d.is_some() {
        None
    } else {
        let mut outlines = scene_shape
            .outlines_mm(0.5)
            .into_iter()
            .map(|(o, offset)| outline_wire(&o, offset));
        outlines.next().map(|primary| WorkpieceWire {
            primary,
            distractors: outlines.collect(),
        })
    };

    let surface_mesh = surface_3d.map(|surf| {
        let mesh = surf.sample_mesh(48, 65, surf.panel_half_width_m());
        let kind = match surf {
            Surface3D::TiltedPlaneSeam { .. } => "tilted_plane",
            Surface3D::CylindricalFilletSeam { .. } => "cylindrical_fillet",
            Surface3D::LapJointSeam { .. } => "lap_joint",
            Surface3D::FilletCornerSeam { .. } => "fillet_corner",
            Surface3D::CurvedVariableGapSeam { .. } => "curved_variable_gap",
        }
        .to_owned();
        SurfaceMeshWire {
            kind,
            positions: mesh.positions_local_m,
            normals: mesh.normals_local,
            indices: mesh.indices,
            seam_curve: mesh.seam_curve_local_m,
        }
    });

    (true_contour_obj_mm, workpiece, surface_mesh)
}

/// Joint state the robot is drawn at for a logged step: the logged (encoder-side) joint
/// positions plus the scenario's hidden joint bias, clamped to the joint limits as the
/// actuator does. This is the true joint state except for per-step repeatability jitter,
/// which the log does not record.
pub(crate) fn display_joint_positions(cached: &CachedRun, q: &[f64]) -> Vec<f64> {
    display_joint_positions_for_cell(&cached.cell, &cached.cfg, q)
}

/// Bake the world pose of every link at every logged step (see [`LinkFrames`]).
pub(crate) fn bake_link_frames(cached: &CachedRun) -> LinkFrames {
    let qs: Vec<Vec<f64>> = cached
        .log
        .steps
        .iter()
        .map(|s| display_joint_positions(cached, &s.q))
        .collect();
    let dt = match cached.log.steps.as_slice() {
        [first, second, ..] if second.sim_time_s > first.sim_time_s => {
            second.sim_time_s - first.sim_time_s
        }
        _ => cached.cfg.dt_s,
    };
    pack_link_frames(&cached.cell, dt, qs.iter().map(Vec::as_slice))
}

/// World positions of the drawn arm chain ([`chain_links`]) at encoder angles `q`.
pub(crate) fn link_keyframe(cached: &CachedRun, q: &[f64]) -> Vec<[f32; 3]> {
    let q = display_joint_positions(cached, q);
    let poses = cached.cell.robot().link_poses(&q);
    chain_links(&cached.cell)
        .filter_map(|name| cached.cell.robot().link_index(name))
        .map(|idx| {
            let t = poses[idx].translation.vector;
            [t.x as f32, t.y as f32, t.z as f32]
        })
        .collect()
}

/// Packed world pose of every link at encoder angles `q` (one [`LinkFrames`] sample).
pub(crate) fn link_sample(cached: &CachedRun, q: &[f64]) -> Vec<f32> {
    let q = display_joint_positions(cached, q);
    pack_link_frames(&cached.cell, cached.cfg.dt_s, std::iter::once(q.as_slice()))
        .samples
        .pop()
        .unwrap_or_default()
}

pub(crate) fn to_run_response(run_id: String, cached: &CachedRun) -> Result<RunResponse, ApiError> {
    let link_keyframes: Vec<Vec<[f32; 3]>> = cached
        .log
        .steps
        .iter()
        .map(|s| link_keyframe(cached, &s.q))
        .collect();

    let (true_contour_obj_mm, workpiece, surface_mesh) =
        scene_geometry_wires(&cached.cfg, &cached.scene_shape, cached.surface_3d.as_ref());

    let true_cal = cached.cell.true_calibration().inner();
    let eih_border_rays_z1 = border_rays_z1(
        &true_cal.eye_in_hand.params,
        true_cal.eye_in_hand.resolution,
    )?;
    let ext_border_rays_z1 =
        border_rays_z1(&true_cal.external.params, true_cal.external.resolution)?;

    let stereo_rig = stereo_rig_wire(&cached.cell, cached.cfg.stereo_rig);
    let mut made_for = cached.cfg.clone();
    if cached.states_its_cell {
        // It brought its camera or its laser along, so it is made for the cell of the log.
        let here = cached.cell.cell().id();
        let built_in = Cell::built_in_with_name(&here.name);
        let built_in = built_in.filter(|cell| cell.id() == here);
        made_for.cell = built_in.map(|cell| cell.id().name.clone());
    }
    let changes = changes(Some(cached.cell.cell()), &cached.cfg);
    let mut run_notes = cell_notes(cached.cell.cell(), &made_for);
    if cached.log.cell.is_none() {
        // Logs name their cell since there are others than the built-in one.
        run_notes.mismatch.push(
            "The log does not name the cell it was made in. The views show the built-in cell, \
             which may have changed since then."
                .to_owned(),
        );
    }

    Ok(RunResponse {
        run_id,
        log: cached.log.clone(),
        table_centre_world_m: cached.cell.table_centre_world_m(),
        external_camera_pose: true_cal.external.parent_se3_camera,
        eih_border_rays_z1,
        ext_border_rays_z1,
        true_contour_obj_mm,
        link_keyframes,
        link_frames: bake_link_frames(cached),
        capture_stride_steps: cached.capture_stride_steps,
        events: cached.events.clone(),
        pose_reach: cached.pose_reach.clone(),
        object_asset: object_asset_wire(&cached.cfg, &cached.cell, &cached.workpieces),
        object_follow: cached.object_follow.clone(),
        workpiece,
        surface_mesh,
        cell: cell_wire(cached),
        cell_notes: run_notes,
        description: cached.cfg.describe(),
        config: read_differently(&cached.log, &cached.cfg),
        changes: changes.texts,
        changes_total: changes.total,
        left_out: cached.left_out.clone(),
        notes: cached.cfg.notes(),
        stereo_rig,
    })
}

/// `cfg`, the configuration in `log` as this version reads it, if the log has it in another form.
pub(crate) fn read_differently(
    log: &ExperimentLog,
    cfg: &ScenarioConfig,
) -> Option<ScenarioConfig> {
    let is_same = serde_json::to_value(cfg).is_ok_and(|cfg| cfg == log.config);
    (!is_same).then(|| cfg.clone())
}

/// What the user should know about a run of `cfg` in `cell`, a cell of the cell folder. A cell of
/// the program is not made by the user, so only what does not fit it is said.
fn cell_notes(cell: &Cell, cfg: &ScenarioConfig) -> CellNotes {
    let notes = vg_eval::cell_notes(cell, cfg);
    if Cell::all_built_in().any(|c| c.id() == cell.id()) {
        return CellNotes {
            mismatch: notes.mismatch,
            ..CellNotes::default()
        };
    }
    notes
}

/// The 3D workpiece of an object-follow scenario, for the Studio. `None` for other
/// scenarios, or when `workpieces` no longer resolves the asset (a replayed log naming a
/// local workpiece this server does not have).
pub(crate) fn object_asset_wire(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    workpieces: &WorkpieceLibrary,
) -> Option<ObjectAssetWire> {
    let spec = cfg.object_follow()?;
    let model = workpieces.model(&spec.asset).ok()?;
    let base_mm = match cfg.object_motion {
        vg_sim::ObjectMotion::Rigid6Dof(m) => m.base_height_mm,
        _ => 0.0,
    };
    let mut wire = ObjectAssetWire::new(
        &model,
        spec.platform,
        (base_mm - spec.platform.thickness_mm).max(0.0),
        spec.goal.object_se3_cam(&model),
    );
    if spec.scene.is_some() {
        wire.extra_instances = vg_eval::object_scene::scene_instances_for_display(cfg, cell)
            .ok()?
            .into_iter()
            .map(|d| ObjectInstanceWire {
                title: d.asset.title(),
                glb_url: format!("{WORKPIECE_ASSETS_URL}{}/model.glb", d.asset.slug()),
                asset_id: d.asset,
                label: d.label,
                scale: d.scale,
                albedo_scale: d.albedo_scale,
                world_se3_object: d.world_se3_object,
            })
            .collect();
    }
    Some(wire)
}

pub(crate) fn build_preview_scene(
    cell: &Cell,
    cfg: &ScenarioConfig,
    workpieces: &WorkpieceLibrary,
) -> Result<PreviewSceneResponse, ApiError> {
    let cell_notes = cell_notes(cell, cfg);
    let changes = changes(Some(cell), cfg).texts;
    let panel_place = vg_eval::panel_place(cell, cfg);
    let cell = vg_eval::scenario_workcell(cell, cfg).map_err(|e| ApiError::from_run(&e))?;
    let stereo_rig = stereo_rig_wire(&cell, cfg.stereo_rig);
    let true_cal = cell.true_calibration().inner();
    let scene_shape = scene_shape_for_cfg(cfg);
    let initial = resolve_initial_scene(&cell, cfg, workpieces);

    let q_disp = display_joint_positions_for_cell(&cell, cfg, &initial.q0);
    let poses = cell.resolve_true_poses(&q_disp);
    let link_frames = pack_link_frames(&cell, cfg.dt_s, std::iter::once(q_disp.as_slice()));
    let (true_contour_obj_mm, workpiece, surface_mesh) =
        scene_geometry_wires(cfg, &scene_shape, initial.surface_3d.as_ref());
    let eih_border_rays_z1 = border_rays_z1(
        &true_cal.eye_in_hand.params,
        true_cal.eye_in_hand.resolution,
    )?;
    let ext_border_rays_z1 =
        border_rays_z1(&true_cal.external.params, true_cal.external.resolution)?;

    let mut eih_png_base64 = None;
    let mut ext_png_base64 = None;
    if cfg.fidelity() == vg_core::FidelityTier::SyntheticImage {
        let mut frame_rng = DeterministicRng::new(cfg.seed);
        if cfg.object_follow().is_some() {
            let static_cam = cfg
                .object_follow()
                .is_some_and(|s| s.static_camera.is_some());
            let mut view = |params,
                            resolution,
                            pose: &Isometry3<f64>,
                            robot: bool|
             -> Result<String, ApiError> {
                let cache = RayCache::build(params, resolution).map_err(ApiError::internal)?;
                let img = vg_eval::render_object_follow_view_with_robot(
                    cfg,
                    &cell,
                    workpieces,
                    &cache,
                    pose,
                    &initial.world_se3_object,
                    robot.then_some(q_disp.as_slice()),
                    &mut frame_rng,
                )
                .map_err(ApiError::internal)?;
                encode_gray_png_base64(&img)
            };
            eih_png_base64 = Some(view(
                &true_cal.eye_in_hand.params,
                true_cal.eye_in_hand.resolution,
                &poses.world_se3_cam_eih,
                false,
            )?);
            ext_png_base64 = Some(view(
                &true_cal.external.params,
                true_cal.external.resolution,
                &true_cal.external.parent_se3_camera,
                static_cam,
            )?);
        } else if let Some(ref surf) = initial.surface_3d {
            let world_se3_origin = surf.world_se3_origin();
            let delta_inv = (initial.world_se3_object * world_se3_origin.inverse()).inverse();
            let noise_dn = cfg.render.noise_std_dn;
            let hazards = cfg
                .seam()
                .map_or_else(Default::default, |s| s.laser.hazards);
            let eih_img = render_laser_stripe_image_with_hazards(
                surf,
                &(delta_inv * poses.world_se3_cam_eih),
                &true_cal.eye_in_hand,
                true_cal
                    .laser_plane
                    .as_ref()
                    .ok_or_else(|| ApiError::bad_request("the cell has no laser plane"))?,
                noise_dn,
                &hazards,
                &mut frame_rng,
            );
            let ext_img = render_surface_overhead_image(
                surf,
                &(delta_inv * true_cal.external.parent_se3_camera),
                &true_cal.external,
                Some(&(delta_inv * poses.world_se3_cam_eih)),
                true_cal.laser_plane.as_ref(),
                noise_dn,
                &mut frame_rng,
            );
            eih_png_base64 = Some(encode_gray_png_base64(&eih_img)?);
            ext_png_base64 = Some(encode_gray_png_base64(&ext_img)?);
        } else {
            let eih_cache = RayCache::build(
                &true_cal.eye_in_hand.params,
                true_cal.eye_in_hand.resolution,
            )
            .map_err(ApiError::internal)?;
            let ext_cache =
                RayCache::build(&true_cal.external.params, true_cal.external.resolution)
                    .map_err(ApiError::internal)?;
            let arm_capsules = arm_capsules_for(&cell, &cfg.render, &q_disp);
            let eih_img = render_planar_image_with_occluders(
                &eih_cache,
                cell.render_context(),
                &poses.world_se3_cam_eih,
                &initial.world_se3_object,
                &scene_shape,
                &cfg.render,
                [0.0; 3],
                0.0,
                &arm_capsules,
                &mut frame_rng,
            );
            let ext_render = vg_eval::external_render_config(cfg);
            let ext_capsules = if ext_render.shading == Shading::Photometric
                && ext_render.photometric.enable_arm_occlusion
            {
                arm_capsules.as_slice()
            } else {
                &[]
            };
            let ext_img = render_planar_image_with_occluders(
                &ext_cache,
                cell.render_context(),
                &true_cal.external.parent_se3_camera,
                &initial.world_se3_object,
                &scene_shape,
                &ext_render,
                [0.0; 3],
                0.0,
                ext_capsules,
                &mut frame_rng,
            );
            eih_png_base64 = Some(encode_gray_png_base64(&eih_img)?);
            ext_png_base64 = Some(encode_gray_png_base64(&ext_img)?);
        }
    }

    Ok(PreviewSceneResponse {
        table_centre_world_m: cell.table_centre_world_m(),
        external_camera_pose: true_cal.external.parent_se3_camera,
        eih_border_rays_z1,
        ext_border_rays_z1,
        link_frames,
        true_world_se3_object: initial.world_se3_object,
        true_world_se3_tcp: poses.world_se3_tcp,
        true_world_se3_cam: poses.world_se3_cam_eih,
        true_contour_obj_mm,
        workpiece,
        object_asset: object_asset_wire(cfg, &cell, workpieces),
        surface_mesh,
        cell: cell_wire_from_cell(&cell, cfg),
        eih_png_base64,
        ext_png_base64,
        image_width: true_cal.eye_in_hand.resolution[0],
        image_height: true_cal.eye_in_hand.resolution[1],
        ik_warning: initial.ik_warning,
        cell_notes,
        changes,
        notes: cfg.notes(),
        panel_place,
        stereo_rig,
    })
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use serde_json::{Value, json};
    use vg_eval::ScenarioId;
    use vg_sim::{Cell, CellDeviations};

    use super::*;

    /// The 3D view shows the user's cell: table, floor, light and pedestal from its file, and the
    /// links of its robot under the id it has there.
    #[test]
    fn the_cell_view_shows_the_values_of_the_cell_file() {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../vg-sim/tests/data/other-cell.json"
        );
        let document: Value =
            serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
        let cell = Cell::load(Path::new(path)).unwrap();
        let cell = Workcell::from_cell(&cell, &CellDeviations::default()).unwrap();
        let cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
        let wire = serde_json::to_value(cell_wire_from_cell(&cell, &cfg)).unwrap();

        assert_eq!(wire["floor_z_m"], document["floor_z_m"]);
        assert_eq!(wire["pedestal"]["size_m"], document["pedestal_size_m"]);
        let links = pack_link_frames(&cell, 0.01, [cell.home_q()]);
        assert_eq!(json!(links.robot_id), document["roles"]["robot"]);
        assert!(links.frames.contains(&"arm-7/tool0".to_owned()));
        assert_eq!(wire["table"]["size_m"], document["table_size_m"]);
        let light = &document["appearance"]["light"];
        assert_eq!(wire["light"]["size_m"], light["size_m"]);
        assert_eq!(
            wire["light"]["ambient_frac"],
            document["appearance"]["ambient_fraction"]
        );
        let table = cell.true_calibration().inner().world_se3_table;
        let centre: [f64; 3] = serde_json::from_value(light["position_m"].clone()).unwrap();
        let expected = table * nalgebra::Point3::from(centre);
        let shown: [f64; 3] =
            serde_json::from_value(wire["light"]["world_se3_light"]["translation"].clone())
                .unwrap();
        assert!((expected - nalgebra::Point3::from(shown)).norm() < 1e-12);
    }

    /// The fallback arm of the Studio joins the origins of these links.
    #[test]
    fn the_drawn_chain_ends_at_the_tool_link() {
        let cell = Workcell::nominal(Cell::built_in()).unwrap();
        let links: Vec<&str> = chain_links(&cell).collect();
        assert_eq!(
            links,
            [
                "base_link_inertia",
                "shoulder_link",
                "upper_arm_link",
                "forearm_link",
                "wrist_1_link",
                "wrist_2_link",
                "wrist_3_link",
                "tool0",
            ]
        );
    }
}
