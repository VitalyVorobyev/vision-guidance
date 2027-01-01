//! Trajectory and geometry exporter for offline Blender 5.2 Cycles Tier C rendering (`R2` / `T6`).
//!
//! Exports exact workcell geometry, camera intrinsics/distortion, robot link poses, and
//! matched Tier B (`Shading::Lit` and `Shading::Photometric`) PNG datasets over the
//! identical sampled frames so Tier B vs. Tier C perception accuracy can be compared apples-to-apples.

use std::path::{Path, PathBuf};

use anyhow::{Context, Result, ensure};
use nalgebra::{Isometry3, Point3};
use serde::{Deserialize, Serialize};
use vg_core::frames::mm_to_m;
use vg_core::{CalibrationBridge, DeterministicRng, FidelityTier};
use vg_sim::{
    LinkPose, PhotometricConfig, PhotometricLightRig, PhotometricMaterialPreset,
    PhotometricPolarization, RayCache, Shading, ShapeOutline, arm_capsules_for,
    render_planar_image_with_occluders,
};

use vg_eval::scene_shape_for_config;
use vg_eval::{AcceptanceGate, ScenarioConfig};
use vg_eval::{ReplayDatasetManifest, ReplayDatasetProvenance, ReplayFrameEntry, save_gray_png};
use vg_eval::{run_scenario, scenario_workcell};

/// Radial & tangential Brown-Conrady 5-parameter camera distortion coefficients.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BlenderDistortionSpec {
    pub k1: f64,
    pub k2: f64,
    pub k3: f64,
    pub p1: f64,
    pub p2: f64,
    pub iters: usize,
}

/// Camera intrinsics and optional Brown-Conrady distortion exported for Blender.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BlenderCameraSpec {
    pub width: u32,
    pub height: u32,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub distortion: Option<BlenderDistortionSpec>,
}

/// Static physical workcell layout matching `vg-sim` and Studio 3D.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BlenderCellSpec {
    pub world_se3_table: Isometry3<f64>,
    pub table_size_m: [f64; 2],
    pub floor_z_world_m: f64,
    pub pedestal_size_m: [f64; 2],
    pub part_thickness_m: f64,
    pub light_table_se3_panel: Isometry3<f64>,
    pub light_size_m: [f64; 2],
}

/// Per-frame state and projection verification data exported for Blender Cycles rendering.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BlenderFrameSpec {
    pub frame_id: u64,
    pub capture_time_s: f64,
    pub arrival_time_s: f64,
    pub image_path: String,
    pub q_at_capture: Vec<f64>,
    pub true_world_se3_camera: Isometry3<f64>,
    pub assumed_world_se3_camera: Isometry3<f64>,
    pub true_world_se3_object: Isometry3<f64>,
    pub true_world_se3_tcp: Isometry3<f64>,
    pub link_poses: Vec<LinkPose>,
    /// Known boundary points in object-frame mm (`z_obj = 0`) for camera alignment self-check.
    pub check_vertices_obj_mm: Vec<[f64; 2]>,
    /// Expected pinhole `[u, v]` projections (for pre-distortion Blender camera verification).
    pub pinhole_check_pixels: Vec<[f64; 2]>,
    /// Expected distorted `[u, v]` projections from `CalibrationBridge::to_calib_camera`.
    pub expected_check_pixels: Vec<[f64; 2]>,
}

/// Top-level JSON bundle read by `scripts/render_tier_c_blender.py`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BlenderSceneExport {
    pub schema_version: u32,
    pub scenario_id: String,
    pub seed: u64,
    pub camera: BlenderCameraSpec,
    pub cell: BlenderCellSpec,
    pub part_outline_mm: ShapeOutline,
    pub frames: Vec<BlenderFrameSpec>,
    pub manifest_template: ReplayDatasetManifest,
}

/// File paths written by [`export_blender_trajectory`].
#[derive(Clone, Debug)]
pub struct BlenderExportPaths {
    pub scene_json: PathBuf,
    pub tier_b_lit_manifest: PathBuf,
    pub tier_b_photometric_manifest: PathBuf,
}

/// Export an executable scenario trajectory into `out_dir/blender_scene.json` plus matched
/// Tier B (`Lit` & `Photometric`) reference datasets over the identical sampled frames.
///
/// A scenario with joint errors is refused.
pub fn export_blender_trajectory(
    out_dir: &Path,
    cfg: &ScenarioConfig,
    max_frames: usize,
) -> Result<BlenderExportPaths> {
    // The frames draw the arm at the logged joint angles, which are the encoder's.
    let joints = &cfg.actuator;
    ensure!(
        joints.repeatability_std_rad == 0.0 && joints.joint_bias_rad.iter().all(|b| *b == 0.0),
        "cannot export {}: with joint errors the arm is not where its encoders say, and the log holds only the encoder angles",
        cfg.id.slug()
    );
    let run = cfg
        .planar()
        .context("only a contour run can be exported for Blender")?;
    std::fs::create_dir_all(out_dir)
        .with_context(|| format!("failed to create export dir {}", out_dir.display()))?;

    let log = run_scenario(cfg)?;
    let cell = scenario_workcell(cfg.own_cell()?, cfg)?;
    let true_cal = cell.true_calibration().inner();
    let eih = true_cal.wrist_camera()?;
    let eih_cache = RayCache::build(&eih.params, eih.resolution)?;
    let scene_shape = scene_shape_for_config(run);

    let initial_obj = run.initial_object_pose.to_isometry();
    let pts_mm = scene_shape.primary.sample_true_boundary_mm(96);
    let initial_prior_table_mm: Vec<[f32; 2]> = pts_mm
        .iter()
        .map(|&[x, y]| {
            let p_tbl = initial_obj * Point3::new(mm_to_m(x), mm_to_m(y), 0.0);
            [
                vg_core::m_to_mm(p_tbl.x) as f32,
                vg_core::m_to_mm(p_tbl.y) as f32,
            ]
        })
        .collect();

    let vm_cam = CalibrationBridge::to_vm_camera(&eih.params)?;
    let d = &vm_cam.distortion;
    let has_dist = d.k1 != 0.0 || d.k2 != 0.0 || d.k3 != 0.0 || d.p1 != 0.0 || d.p2 != 0.0;
    let distortion = has_dist.then(|| BlenderDistortionSpec {
        k1: f64::from(d.k1),
        k2: f64::from(d.k2),
        k3: f64::from(d.k3),
        p1: f64::from(d.p1),
        p2: f64::from(d.p2),
        iters: 8,
    });

    let camera = BlenderCameraSpec {
        width: eih.resolution[0],
        height: eih.resolution[1],
        fx: eih.params.intrinsics.fx,
        fy: eih.params.intrinsics.fy,
        cx: eih.params.intrinsics.cx,
        cy: eih.params.intrinsics.cy,
        distortion,
    };
    let calib_cam = CalibrationBridge::to_calib_camera(&eih.params)?;

    let check_indices = [0usize, 16, 32, 48, 64, 80];
    let check_vertices_obj_mm: Vec<[f64; 2]> = check_indices
        .iter()
        .filter_map(|&i| pts_mm.get(i).copied())
        .collect();

    let (spec, appearance) = (cell.cell().spec(), cell.appearance());
    let cell_spec = BlenderCellSpec {
        world_se3_table: *true_cal.world_se3_table()?,
        table_size_m: cell.render_context().table_size_m(),
        floor_z_world_m: spec.floor_z_m,
        pedestal_size_m: spec.pedestal_size_m,
        part_thickness_m: cell.render_context().thickness_m(),
        light_table_se3_panel: appearance.light.table_se3_light,
        light_size_m: appearance.light.size_m,
    };

    let lit_dir = out_dir.join("tier_b_lit");
    let photo_dir = out_dir.join("tier_b_photometric");
    std::fs::create_dir_all(lit_dir.join("frames"))?;
    std::fs::create_dir_all(photo_dir.join("frames"))?;

    let mut rng_lit = DeterministicRng::new(cfg.seed ^ 0xBEEF);
    let mut rng_photo = DeterministicRng::new(cfg.seed ^ 0xCAFE);
    let mut cfg_lit = cfg.render.clone();
    cfg_lit.shading = Shading::Lit;
    let mut cfg_photo = cfg.render.clone();
    if cfg_photo.shading != Shading::Photometric {
        cfg_photo.shading = Shading::Photometric;
        cfg_photo.photometric = PhotometricConfig {
            part_material: PhotometricMaterialPreset::BrushedSteel,
            table_material: PhotometricMaterialPreset::AnodizedDark,
            light_rig: PhotometricLightRig::CoaxialRing,
            polarization: PhotometricPolarization::CrossPolarized,
            total_optical_power_w: 0.85,
            ..PhotometricConfig::default()
        };
    }

    let stride = (log.steps.len() / max_frames.max(1)).max(1);
    let mut frame_specs = Vec::new();
    let mut entries = Vec::new();

    for (frame_idx, step) in log
        .steps
        .iter()
        .step_by(stride)
        .take(max_frames.max(1))
        .enumerate()
    {
        let rel_path = format!("frames/frame_{frame_idx:04}.png");
        let capsules = arm_capsules_for(&cell, &cfg_photo, &step.q);

        let img_lit = render_planar_image_with_occluders(
            &eih_cache,
            cell.render_context(),
            &step.true_world_se3_cam,
            &step.true_world_se3_object,
            &scene_shape,
            &cfg_lit,
            [0.0; 3],
            0.0,
            &[],
            &mut rng_lit,
        );
        save_gray_png(&lit_dir.join(&rel_path), &img_lit)?;

        let img_photo = render_planar_image_with_occluders(
            &eih_cache,
            cell.render_context(),
            &step.true_world_se3_cam,
            &step.true_world_se3_object,
            &scene_shape,
            &cfg_photo,
            [0.0; 3],
            0.0,
            &capsules,
            &mut rng_photo,
        );
        save_gray_png(&photo_dir.join(&rel_path), &img_photo)?;

        let cam_se3_obj = step.true_world_se3_cam.inverse() * step.true_world_se3_object;
        let mut pinhole_check_pixels = Vec::with_capacity(check_vertices_obj_mm.len());
        let mut expected_check_pixels = Vec::with_capacity(check_vertices_obj_mm.len());
        for &[vx_mm, vy_mm] in &check_vertices_obj_mm {
            let p_cam = cam_se3_obj * Point3::new(mm_to_m(vx_mm), mm_to_m(vy_mm), 0.0);
            if p_cam.z > 1e-3 {
                let u_pin = camera.fx * (p_cam.x / p_cam.z) + camera.cx;
                let v_pin = camera.fy * (p_cam.y / p_cam.z) + camera.cy;
                pinhole_check_pixels.push([u_pin, v_pin]);
                if let Some(px) = calib_cam.project_point(&p_cam) {
                    expected_check_pixels.push([px.x, px.y]);
                } else {
                    expected_check_pixels.push([u_pin, v_pin]);
                }
            }
        }

        let assumed_cam = cell.assumed_world_se3_cam_eih(&step.q);
        let frame_id = frame_idx as u64;
        entries.push(ReplayFrameEntry {
            frame_id,
            capture_time_s: step.sim_time_s,
            arrival_time_s: step.sim_time_s + 0.01,
            image_path: rel_path.clone(),
            assumed_world_se3_camera: assumed_cam,
            q_at_capture: step.q.clone(),
            optional_true_world_se3_object: Some(step.true_world_se3_object),
            optional_true_world_se3_camera: Some(step.true_world_se3_cam),
            optional_true_world_se3_tcp: Some(step.true_world_se3_tcp),
        });
        frame_specs.push(BlenderFrameSpec {
            frame_id,
            capture_time_s: step.sim_time_s,
            arrival_time_s: step.sim_time_s + 0.01,
            image_path: rel_path,
            q_at_capture: step.q.clone(),
            true_world_se3_camera: step.true_world_se3_cam,
            assumed_world_se3_camera: assumed_cam,
            true_world_se3_object: step.true_world_se3_object,
            true_world_se3_tcp: step.true_world_se3_tcp,
            link_poses: cell.link_poses_world(&step.q),
            check_vertices_obj_mm: check_vertices_obj_mm.clone(),
            pinhole_check_pixels,
            expected_check_pixels,
        });
    }

    let base_gate = AcceptanceGate {
        max_cross_track_rms_mm: Some(1.0),
        max_final_pos_mm: None,
        max_yaw_rms_deg: None,
        max_tilt_rms_deg: None,
        max_normal_rms_deg: None,
        max_standoff_rms_mm: None,
        max_final_standoff_mm: None,
        max_height_approach_frac: None,
        expect_stopped: None,
        view_lost_from_start: false,
        max_cross_track_before_event_mm: None,
        max_yaw_before_event_deg: None,
        min_progress_frac: None,
        min_tracking_coverage_pct: None,
        min_watchdog_evaluated_frac: None,
        expect_calibration_fault: false,
    };

    let manifest_lit = ReplayDatasetManifest {
        schema_version: ReplayDatasetManifest::SCHEMA_VERSION,
        dataset_id: format!("{}_tier_b_lit", cfg.id.slug()),
        fidelity: FidelityTier::SyntheticImage,
        provenance: Some(ReplayDatasetProvenance {
            renderer: "vg_sim_lit".to_owned(),
            renderer_version: env!("CARGO_PKG_VERSION").to_owned(),
            samples_per_pixel: None,
            device: Some("cpu".to_owned()),
            source_scenario: Some(cfg.id.slug().to_owned()),
            seed: Some(cfg.seed),
            notes: Some("Matched Tier B Lit frames on identical Blender trajectory".to_owned()),
        }),
        assumed_calibration: cell.assumed_calibration().inner().clone(),
        shape_preset: Some(run.shape_preset),
        initial_prior_table_mm: initial_prior_table_mm.clone(),
        closed: true,
        contour_control: run.contour,
        gate: base_gate,
        frames: entries.clone(),
    };
    let tier_b_lit_manifest = lit_dir.join("manifest.json");
    std::fs::write(
        &tier_b_lit_manifest,
        serde_json::to_string_pretty(&manifest_lit)?,
    )?;

    let manifest_photo = ReplayDatasetManifest {
        schema_version: ReplayDatasetManifest::SCHEMA_VERSION,
        dataset_id: format!("{}_tier_b_photometric", cfg.id.slug()),
        fidelity: FidelityTier::SyntheticImage,
        provenance: Some(ReplayDatasetProvenance {
            renderer: "vg_sim_photometric".to_owned(),
            renderer_version: env!("CARGO_PKG_VERSION").to_owned(),
            samples_per_pixel: None,
            device: Some("cpu".to_owned()),
            source_scenario: Some(cfg.id.slug().to_owned()),
            seed: Some(cfg.seed),
            notes: Some(
                "Matched Tier B Photometric (calib-light-physics) frames on identical Blender trajectory"
                    .to_owned(),
            ),
        }),
        assumed_calibration: cell.assumed_calibration().inner().clone(),
        shape_preset: Some(run.shape_preset),
        initial_prior_table_mm: initial_prior_table_mm.clone(),
        closed: true,
        contour_control: run.contour,
        gate: base_gate,
        frames: entries.clone(),
    };
    let tier_b_photometric_manifest = photo_dir.join("manifest.json");
    std::fs::write(
        &tier_b_photometric_manifest,
        serde_json::to_string_pretty(&manifest_photo)?,
    )?;

    let manifest_template = ReplayDatasetManifest {
        schema_version: ReplayDatasetManifest::SCHEMA_VERSION,
        dataset_id: format!("{}_tier_c_cycles", cfg.id.slug()),
        fidelity: FidelityTier::PhysicallyRendered,
        provenance: Some(ReplayDatasetProvenance {
            renderer: "blender_cycles".to_owned(),
            renderer_version: "5.2.2 LTS".to_owned(),
            samples_per_pixel: Some(64),
            device: None,
            source_scenario: Some(cfg.id.slug().to_owned()),
            seed: Some(cfg.seed),
            notes: None,
        }),
        assumed_calibration: cell.assumed_calibration().inner().clone(),
        shape_preset: Some(run.shape_preset),
        initial_prior_table_mm,
        closed: true,
        contour_control: run.contour,
        gate: base_gate,
        frames: entries,
    };

    let export = BlenderSceneExport {
        schema_version: 1,
        scenario_id: cfg.id.slug().to_owned(),
        seed: cfg.seed,
        camera,
        cell: cell_spec,
        part_outline_mm: scene_shape.primary.outline_mm(0.5),
        frames: frame_specs,
        manifest_template,
    };
    let scene_json = out_dir.join("blender_scene.json");
    std::fs::write(&scene_json, serde_json::to_string_pretty(&export)?)?;

    Ok(BlenderExportPaths {
        scene_json,
        tier_b_lit_manifest,
        tier_b_photometric_manifest,
    })
}
