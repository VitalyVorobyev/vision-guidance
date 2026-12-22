//! Camera images served per step: the tracker's captured input or an on-demand
//! re-render from the logged true poses, PNG encoding and the cell textures.

use std::sync::Arc;

use base64::Engine;
use base64::engine::general_purpose::STANDARD as BASE64_STANDARD;
use nalgebra::Isometry3;
use vg_core::{DeterministicRng, OverlaySnapshot2D, StereoRigMode};
use vg_sim::{
    RenderConfig, Workcell, arm_capsules_for, render_laser_stripe_image_with_hazards,
    render_planar_image_with_occluders, render_surface_overhead_image, render_surface_stereo_view,
};

use crate::error::ApiError;
use crate::scene::{
    PART_TEXTURE_PX, PART_TEXTURE_TEXEL_MM, display_joint_positions, stereo_rig_wire,
};
use crate::state::{CachedRun, EncodedFrame, FrameCamera, FrameKey};
use crate::wire::{FrameResponse, FrameSource, StereoFrameResponse};

/// Encode a relative-albedo raster (mean 1) as 8-bit grayscale PNG bytes, 128 = 1.0.
pub(crate) fn encode_albedo_png(
    width: usize,
    height: usize,
    data: &[f32],
) -> Result<Vec<u8>, ApiError> {
    let bytes: Vec<u8> = data
        .iter()
        .map(|&v| (f64::from(v) * 128.0).round().clamp(0.0, 255.0) as u8)
        .collect();
    let mut buf = Vec::with_capacity(bytes.len() / 2 + 128);
    {
        let mut encoder = png::Encoder::new(&mut buf, width as u32, height as u32);
        encoder.set_color(png::ColorType::Grayscale);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().map_err(ApiError::internal)?;
        writer
            .write_image_data(&bytes)
            .map_err(ApiError::internal)?;
    }
    Ok(buf)
}

/// Encoded `(table, part)` texture PNGs, or why they could not be built.
pub(crate) type CellTextures = Result<(Vec<u8>, Vec<u8>), String>;

/// The cell textures, encoded once per process (the appearance is fixed).
pub(crate) fn cell_texture_png(name: &str) -> Result<&'static [u8], ApiError> {
    static TEXTURES: std::sync::OnceLock<CellTextures> = std::sync::OnceLock::new();
    let textures = TEXTURES.get_or_init(|| {
        let cell =
            Workcell::new(&vg_sim::CalibrationMismatch::default()).map_err(|e| e.to_string())?;
        let ctx = cell.render_context();
        let table = ctx.table_albedo();
        let table_png =
            encode_albedo_png(table.width(), table.height(), table.data()).map_err(|e| e.error)?;
        let part = ctx.part_albedo_raster(PART_TEXTURE_PX, PART_TEXTURE_TEXEL_MM);
        let part_png =
            encode_albedo_png(PART_TEXTURE_PX, PART_TEXTURE_PX, &part).map_err(|e| e.error)?;
        Ok((table_png, part_png))
    });
    let (table, part) = textures.as_ref().map_err(ApiError::internal)?;
    match name {
        "table.png" => Ok(table),
        "part.png" => Ok(part),
        other => Err(ApiError::not_found(format!("no cell texture `{other}`"))),
    }
}

pub(crate) fn encode_gray_png_base64(
    img: &vision_metrology::Image<u8>,
) -> Result<String, ApiError> {
    let mut buf = Vec::with_capacity(img.width() * img.height() + 128);
    {
        let mut encoder = png::Encoder::new(&mut buf, img.width() as u32, img.height() as u32);
        encoder.set_color(png::ColorType::Grayscale);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().map_err(ApiError::internal)?;
        writer
            .write_image_data(img.data())
            .map_err(ApiError::internal)?;
    }
    Ok(BASE64_STANDARD.encode(buf))
}

/// Render and PNG-encode the image for `step_index` from the logged true poses.
pub(crate) fn re_render_frame(
    cached: &CachedRun,
    step_index: usize,
    camera: FrameCamera,
) -> Result<EncodedFrame, ApiError> {
    let step = cached
        .log
        .steps
        .get(step_index)
        .ok_or_else(|| ApiError::not_found(format!("step {step_index} out of range")))?;
    let true_cal = cached.cell.true_calibration().inner();
    let eih_inv = true_cal.eye_in_hand.parent_se3_camera.inverse();
    let (cache, cam_pose, eye_cal) = match camera {
        FrameCamera::Eih => (
            &cached.eih_cache,
            step.true_world_se3_cam,
            &true_cal.eye_in_hand,
        ),
        FrameCamera::Ext => (
            &cached.ext_cache,
            true_cal.external.parent_se3_camera,
            &true_cal.external,
        ),
        FrameCamera::EihLeft | FrameCamera::EihRight => {
            let rig = true_cal
                .stereo_eih
                .as_ref()
                .ok_or_else(|| ApiError::bad_request("wrist stereo rig unavailable"))?;
            let caches = cached.eih_stereo_caches.as_ref().ok_or_else(|| {
                ApiError::bad_request("wrist stereo rig is not active for this run")
            })?;
            let (cache, eye) = if camera == FrameCamera::EihLeft {
                (&caches.0, &rig.left)
            } else {
                (&caches.1, &rig.right)
            };
            (
                cache,
                step.true_world_se3_cam * eih_inv * eye.parent_se3_camera,
                eye,
            )
        }
        FrameCamera::ExtLeft | FrameCamera::ExtRight => {
            let rig = true_cal
                .stereo_ext
                .as_ref()
                .ok_or_else(|| ApiError::bad_request("ceiling stereo rig unavailable"))?;
            let caches = cached.ext_stereo_caches.as_ref().ok_or_else(|| {
                ApiError::bad_request("ceiling stereo rig is not active for this run")
            })?;
            let (cache, eye) = if camera == FrameCamera::ExtLeft {
                (&caches.0, &rig.left)
            } else {
                (&caches.1, &rig.right)
            };
            (cache, eye.parent_se3_camera, eye)
        }
    };
    let res = eye_cal.resolution;
    let is_ext = camera.is_ext_family();

    let occluded = !is_ext
        && cached
            .cfg
            .render_occlusion_window
            .is_some_and(|(s, e)| step.sim_time_s >= s && step.sim_time_s <= e);
    // The external view shows the image external acquisition saw; the eye-in-hand view the
    // scenario's camera settings.
    let base_cfg = if is_ext {
        vg_eval::external_render_config(&cached.cfg)
    } else {
        cached.cfg.render.clone()
    };
    let render_cfg = RenderConfig {
        occlusion_rect_px: if occluded {
            Some([0, 0, res[0], res[1]])
        } else {
            base_cfg.occlusion_rect_px
        },
        ..base_cfg
    };

    let mut frame_rng =
        DeterministicRng::new(cached.cfg.seed ^ ((step_index as u64).wrapping_mul(0x9E37_79B9)));
    let arm_q = display_joint_positions(cached, &step.q);
    let img = if cached.cfg.object_follow.is_some() {
        if occluded {
            let w = res[0] as usize;
            let h = res[1] as usize;
            let dn = cached.cfg.render.bg_dn.round().clamp(0.0, 255.0) as u8;
            vision_metrology::Image::from_vec(w, h, vec![dn; w * h]).expect("valid image dims")
        } else {
            // A G8 static camera sees the arm where its joints truly are, and the plate it
            // holds; the wrist camera never does.
            let static_cam = is_ext
                && cached
                    .cfg
                    .object_follow
                    .as_ref()
                    .is_some_and(|s| s.static_camera.is_some());
            vg_eval::render_object_follow_view_with_robot(
                &cached.cfg,
                &cached.cell,
                &cached.workpieces,
                cache,
                &cam_pose,
                &step.true_world_se3_object,
                static_cam.then_some(arm_q.as_slice()),
                &mut frame_rng,
            )
            .map_err(ApiError::internal)?
        }
    } else if let Some(ref surf) = cached.surface_3d {
        let origin = surf.origin_world_m();
        let world_se3_origin = Isometry3::translation(origin[0], origin[1], origin[2]);
        let world_se3_delta = step.true_world_se3_object * world_se3_origin.inverse();
        let delta_inv = world_se3_delta.inverse();
        let noise_dn = cached.cfg.render.noise_std_dn;
        if camera == FrameCamera::Ext {
            render_surface_overhead_image(
                surf,
                &(delta_inv * cam_pose),
                eye_cal,
                Some(&(delta_inv * step.true_world_se3_cam)),
                true_cal.laser_plane.as_ref(),
                noise_dn,
                &mut frame_rng,
            )
        } else if matches!(
            camera,
            FrameCamera::ExtLeft
                | FrameCamera::ExtRight
                | FrameCamera::EihLeft
                | FrameCamera::EihRight
        ) && !occluded
        {
            render_surface_stereo_view(
                surf,
                &(delta_inv * cam_pose),
                eye_cal,
                noise_dn,
                &mut frame_rng,
            )
        } else if occluded {
            let w = res[0] as usize;
            let h = res[1] as usize;
            let mut data = vec![20u8; w * h];
            if noise_dn > 0.0 {
                for px in &mut data {
                    *px = (20.0 + frame_rng.normal(0.0, noise_dn))
                        .round()
                        .clamp(0.0, 255.0) as u8;
                }
            }
            vision_metrology::Image::from_vec(w, h, data).expect("valid occluded image dims")
        } else {
            render_laser_stripe_image_with_hazards(
                surf,
                &(delta_inv * cam_pose),
                eye_cal,
                true_cal
                    .laser_plane
                    .as_ref()
                    .ok_or_else(|| ApiError::bad_request("the cell has no laser plane"))?,
                noise_dn,
                &cached.cfg.laser.hazards,
                &mut frame_rng,
            )
        }
    } else {
        let arm_capsules = arm_capsules_for(&cached.cell, &render_cfg, &arm_q);
        render_planar_image_with_occluders(
            cache,
            cached.cell.render_context(),
            &cam_pose,
            &step.true_world_se3_object,
            &cached.scene_shape,
            &render_cfg,
            [0.0; 3],
            0.0,
            &arm_capsules,
            &mut frame_rng,
        )
    };
    Ok(EncodedFrame {
        step_index,
        sim_time_s: step.sim_time_s,
        source: FrameSource::ReRender,
        width: img.width() as u32,
        height: img.height() as u32,
        png_base64: encode_gray_png_base64(&img)?,
    })
}

/// Resolve the encoded image for a frame request, using the per-run cache.
///
/// Eye-in-hand requests (and left wrist eye under active wrist stereo) use the tracker's
/// captured input when the run recorded one; everything else is re-rendered.
pub(crate) fn encoded_frame_for(
    cached: &CachedRun,
    step_index: usize,
    camera: FrameCamera,
    allow_snap: bool,
) -> Result<Arc<EncodedFrame>, ApiError> {
    let uses_captured_eih = camera == FrameCamera::Eih
        || (camera == FrameCamera::EihLeft
            && matches!(
                cached.cfg.stereo_rig,
                StereoRigMode::WristStereo | StereoRigMode::DualStereo
            ));
    let captured = if uses_captured_eih && !cached.eih_frames.is_empty() {
        if allow_snap {
            let n_before = cached
                .eih_frames
                .partition_point(|f| f.step_index <= step_index);
            n_before.checked_sub(1).map(|i| &cached.eih_frames[i])
        } else {
            cached
                .eih_frames
                .binary_search_by_key(&step_index, |f| f.step_index)
                .ok()
                .map(|i| &cached.eih_frames[i])
        }
    } else {
        None
    };
    let key: FrameKey = match captured {
        Some(frame) => (frame.step_index, camera, FrameSource::TrackerInput),
        None => (step_index, camera, FrameSource::ReRender),
    };
    if let Some(hit) = cached
        .frame_cache
        .lock()
        .expect("frame cache lock")
        .get(&key)
    {
        return Ok(hit);
    }
    let encoded = Arc::new(match captured {
        Some(frame) => EncodedFrame {
            step_index: frame.step_index,
            sim_time_s: frame.sim_time_s,
            source: FrameSource::TrackerInput,
            width: frame.image.width() as u32,
            height: frame.image.height() as u32,
            png_base64: encode_gray_png_base64(&frame.image)?,
        },
        None => re_render_frame(cached, step_index, camera)?,
    });
    cached
        .frame_cache
        .lock()
        .expect("frame cache lock")
        .insert(key, Arc::clone(&encoded));
    Ok(encoded)
}

pub(crate) fn overlay_for_step(
    cached: &CachedRun,
    step_index: usize,
    width: u32,
    height: u32,
    is_ext: bool,
) -> OverlaySnapshot2D {
    let empty_overlay = || OverlaySnapshot2D {
        width,
        height,
        polylines: Vec::new(),
        points: Vec::new(),
    };
    // On a G8 static-camera run the per-step overlays are in the static (external) camera's
    // pixels: they belong to the `ext` frame, and the wrist frame has none.
    let static_cam = cached
        .cfg
        .object_follow
        .as_ref()
        .is_some_and(|s| s.static_camera.is_some());
    if static_cam {
        if !is_ext {
            return empty_overlay();
        }
        return cached.log.steps[..=step_index]
            .iter()
            .rev()
            .find_map(|s| s.overlay.clone())
            .unwrap_or_else(empty_overlay);
    }
    if !is_ext {
        cached.log.steps[..=step_index]
            .iter()
            .rev()
            .find_map(|s| s.overlay.clone())
            .unwrap_or_else(empty_overlay)
    } else {
        cached
            .ext_overlay
            .clone()
            .or_else(|| cached.log.steps.first().and_then(|s| s.overlay.clone()))
            .unwrap_or_else(empty_overlay)
    }
}

pub(crate) fn build_frame_response(
    cached: &CachedRun,
    run_id: String,
    step_index: usize,
    requested_step_index: usize,
    camera: FrameCamera,
    allow_snap: bool,
) -> Result<FrameResponse, ApiError> {
    if step_index >= cached.log.steps.len() {
        return Err(ApiError::not_found(format!(
            "step {step_index} out of range"
        )));
    }
    let frame = encoded_frame_for(cached, step_index, camera, allow_snap)?;
    let overlay = overlay_for_step(
        cached,
        step_index,
        frame.width,
        frame.height,
        camera.is_ext_family(),
    );

    Ok(FrameResponse {
        run_id,
        step_index: frame.step_index,
        requested_step_index,
        sim_time_s: frame.sim_time_s,
        source: frame.source,
        camera: camera.slug().to_owned(),
        width: frame.width,
        height: frame.height,
        png_base64: frame.png_base64.clone(),
        overlay,
    })
}

pub(crate) fn build_stereo_frame_response(
    cached: &CachedRun,
    run_id: String,
    requested_step_index: usize,
    rig: &str,
) -> Result<StereoFrameResponse, ApiError> {
    if requested_step_index >= cached.log.steps.len() {
        return Err(ApiError::not_found(format!(
            "step {requested_step_index} out of range"
        )));
    }
    let (left_cam, right_cam, baseline_mm, sync_step) = match rig {
        "eih" => {
            let sync_step = if !cached.eih_frames.is_empty() {
                let n_before = cached
                    .eih_frames
                    .partition_point(|f| f.step_index <= requested_step_index);
                n_before
                    .checked_sub(1)
                    .map_or(requested_step_index, |i| cached.eih_frames[i].step_index)
            } else {
                requested_step_index
            };
            let baseline = stereo_rig_wire(&cached.cell, cached.cfg.stereo_rig).eih_baseline_mm;
            (
                FrameCamera::EihLeft,
                FrameCamera::EihRight,
                baseline,
                sync_step,
            )
        }
        "ext" => {
            let baseline = stereo_rig_wire(&cached.cell, cached.cfg.stereo_rig).ext_baseline_mm;
            (
                FrameCamera::ExtLeft,
                FrameCamera::ExtRight,
                baseline,
                requested_step_index,
            )
        }
        other => {
            return Err(ApiError::bad_request(format!(
                "unknown stereo rig `{other}` (expected eih or ext)"
            )));
        }
    };

    let left = build_frame_response(
        cached,
        run_id.clone(),
        sync_step,
        requested_step_index,
        left_cam,
        false,
    )?;
    let right = build_frame_response(
        cached,
        run_id.clone(),
        sync_step,
        requested_step_index,
        right_cam,
        false,
    )?;
    Ok(StereoFrameResponse {
        run_id,
        step_index: left.step_index,
        requested_step_index,
        sim_time_s: left.sim_time_s,
        rig: rig.to_owned(),
        baseline_mm,
        left,
        right,
    })
}
