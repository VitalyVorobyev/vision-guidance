//! L3 / Q3a Multi-Frame Sequence Tracking & Occlusion/Glare Re-acquisition Protocol (`#66`, `LIT-011`).
//!
//! Model-facing contract:
//! - `sequence.json` (`vg-l3-sequence/1`) contains only camera calibration, worktable transform,
//!   frame-0 taught 16-pt contour pixels, and per-frame timestamped image paths + assumed camera
//!   poses. Zero ground-truth object poses or occlusion/glare labels are exposed.
//! - `ground_truth.json` holds evaluator-only true 16-pt contours and `occluded` / `glare_active` flags.
//! - `evaluate_l3_sequence` compares classical frame-by-frame contour registration (`classical_template_seq`)
//!   against frozen sequence proposals (`vg-l3-proposals/1`) after Rust subpixel Sobel snapping.

use std::collections::BTreeMap;
use std::path::Path;
use std::time::Instant;

use anyhow::{Context, Result, bail};
use nalgebra::Isometry3;
use serde::{Deserialize, Serialize};
use vg_core::frames::{Pose2D, m_to_mm, mm_to_m};
use vg_core::{CameraCalibration, DeterministicRng};
use vg_perception::{PartPoseConfig, measure_part_pose};
use vg_perception::{extract_subpixel_edge_peaks, snap_transferred_keypoints};
use vg_sim::{
    Cell, GlareSpot, RayCache, RenderConfig, SceneShapeSpec, Shading, Workcell, render_planar_image,
};
use vision_metrology::metric::plane_to_pixel;
use vision_metrology::{Image, Point2f};

use crate::variant_transfer::{L4_SNAP_RADIUS_MM, L4CameraContext, canonical_l_bracket_params};
use vg_eval::PartSpec;
use vg_eval::wilson_interval_95;
use vg_eval::{load_gray_png, save_gray_png};

/// Schema version for model-facing L3 sequence manifests (`sequence.json`).
pub const L3_SEQUENCE_SCHEMA: &str = "vg-l3-sequence/1";
/// Schema version for frozen sequence tracking proposals (`vg-l3-proposals/1`).
pub const L3_PROPOSAL_SCHEMA: &str = "vg-l3-proposals/1";
/// Visible frame success error threshold after subpixel edge snapping (mm).
pub const L3_TRACK_MAX_MEAN_ERR_MM: f64 = 3.0;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L3FrameSpec {
    pub frame_idx: usize,
    pub sim_time_s: f64,
    pub image_path: String,
    pub assumed_world_se3_camera: Isometry3<f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L3SequenceManifest {
    pub schema: String,
    pub sequence_id: String,
    pub fidelity: String,
    pub camera: CameraCalibration,
    pub world_se3_table: Isometry3<f64>,
    pub teach_contour_px: Vec<[f64; 2]>,
    pub frames: Vec<L3FrameSpec>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L3FrameTruth {
    pub frame_idx: usize,
    pub true_table_se3_object: Pose2D,
    pub true_contour_px: Vec<[f64; 2]>,
    pub true_contour_table_mm: Vec<[f64; 2]>,
    pub occluded: bool,
    pub glare_active: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L3GroundTruth {
    pub schema: String,
    pub sequence_id: String,
    pub frames: Vec<L3FrameTruth>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L3FrameProposal {
    pub frame_idx: usize,
    pub contour_px: Vec<[f64; 2]>,
    pub confidence: f64,
    pub lost: bool,
    pub latency_ms: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L3ProposalManifest {
    pub schema: String,
    pub method: String,
    pub provider: String,
    pub model_id: String,
    #[serde(default)]
    pub revision: String,
    #[serde(default)]
    pub weights_sha256: String,
    pub layer_index: Option<usize>,
    pub frames: Vec<L3FrameProposal>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L3MethodSummary {
    pub method: String,
    pub visible_frames: usize,
    pub visible_tracked: usize,
    pub visible_coverage_pct: f64,
    pub coverage_ci95_pct: [f64; 2],
    pub mean_err_mm: Option<f64>,
    pub p95_err_mm: Option<f64>,
    pub occluded_frames: usize,
    /// Share of the occluded frames without a pose (%). Absent without an occluded frame.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub occlusion_true_reject_pct: Option<f64>,
    pub reacquire_frames: Option<usize>,
    /// Absent when the method has no frame.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mean_latency_ms: Option<f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L3SequenceReport {
    pub sequence_id: String,
    pub total_frames: usize,
    pub visible_frames: usize,
    pub occluded_frames: usize,
    pub glare_frames: usize,
    pub summaries: Vec<L3MethodSummary>,
}

/// Deterministically export a 24-frame Tier B Lit sequence (`l3_occlusion_seq`) with moving
/// L-bracket motion, full occlusion over frames `9..=13`, and coaxial glare over frames `17..=19`.
pub fn export_l3_occlusion_sequence(out_dir: &Path) -> Result<()> {
    let frames_dir = out_dir.join("frames");
    std::fs::create_dir_all(&frames_dir)?;

    let cell = Workcell::nominal(Cell::built_in())?;
    let mut cal_set = cell.assumed_calibration().inner().clone();
    // Use wider eye-in-hand standoff (`320x240`, fx=475) centered over the table so full L-bracket fits across motion.
    let res = [320_u32, 240_u32];
    let cam_params = vg_sim::workcell::default_camera_params(475.0, res);
    let cam_cal = CameraCalibration {
        params: cam_params,
        resolution: res,
        parent_se3_camera: cal_set.external.parent_se3_camera,
    };
    cal_set.eye_in_hand = cam_cal.clone();
    let assumed = vg_core::AssumedCalibration::new(cal_set);
    let cam_pose = cam_cal.parent_se3_camera;

    let cache = RayCache::build(&cam_cal.params, cam_cal.resolution)?;
    let part = PartSpec::default();
    let shape = SceneShapeSpec::single(part.shape());
    let corners = part.corners_mm();
    let canonical_kps_local: Vec<[f64; 2]> = canonical_l_bracket_params()
        .iter()
        .map(|p| {
            let a = corners[p.segment_id];
            let b = corners[(p.segment_id + 1) % 6];
            [a[0] + p.t * (b[0] - a[0]), a[1] + p.t * (b[1] - a[1])]
        })
        .collect();

    let vm_cam = vg_core::CalibrationBridge::to_vm_camera(&cam_cal.params)?;
    let vm_pose = vg_core::CalibrationBridge::world_poses_to_vm_pose3(
        &cam_pose,
        &assumed.inner().world_se3_table,
    );

    let mut rng = DeterministicRng::new(301);
    let mut frame_specs = Vec::with_capacity(24);
    let mut frame_truths = Vec::with_capacity(24);
    let mut teach_contour_px = Vec::new();

    for idx in 0..24usize {
        let t = idx as f64 * 0.1;
        let pose2d = Pose2D::from_mm_deg(
            -18.0 + 14.0 * t,
            10.0 - 9.0 * t,
            8.0 + 6.0 * (0.7 * t).sin(),
        );
        let true_world_se3_obj = assumed.inner().world_se3_table * pose2d.to_isometry();

        let (occluded, glare_active) = ((9..=13).contains(&idx), (17..=19).contains(&idx));
        let mut rcfg = RenderConfig {
            bg_dn: 58.0,
            fg_dn: 158.0,
            edge_sigma_mm: 0.32,
            grad_x_dn_per_m: 14.0,
            noise_std_dn: 5.5,
            occlusion_rect_px: if occluded {
                Some([40, 20, 280, 220])
            } else {
                None
            },
            fg_texture_amp_dn: 10.0,
            bg_texture_amp_dn: 16.0,
            texture_freq_per_mm: 0.22,
            glare_spots: Vec::new(),
            motion_blur_samples: 1,
            shading: Shading::Lit,
            photometric: Default::default(),
            lit_lens_psf: false,
        };

        let mut true_kps_table = Vec::with_capacity(canonical_kps_local.len());
        let mut true_kps_px = Vec::with_capacity(canonical_kps_local.len());
        for &p in &canonical_kps_local {
            let pw = true_world_se3_obj * nalgebra::Point3::new(mm_to_m(p[0]), mm_to_m(p[1]), 0.0);
            let pt_tbl = assumed.inner().world_se3_table.inverse() * pw;
            let tbl_mm = [m_to_mm(pt_tbl.x), m_to_mm(pt_tbl.y)];
            let px = plane_to_pixel(
                &vm_cam,
                &vm_pose,
                Point2f::new(tbl_mm[0] as f32, tbl_mm[1] as f32),
            )
            .with_context(|| format!("keypoint out of view on L3 frame {idx}"))?;
            true_kps_table.push(tbl_mm);
            true_kps_px.push([f64::from(px.x), f64::from(px.y)]);
        }
        if idx == 0 {
            teach_contour_px = true_kps_px.clone();
        }
        if glare_active {
            // Place a strong specular bloom centered on top/inner-corner L-bracket area in object mm.
            rcfg.glare_spots.push(GlareSpot {
                center_obj_mm: [canonical_kps_local[2][0], canonical_kps_local[2][1]],
                radius_mm: 24.0,
                peak_dn: 255.0,
                specular_lobe_rad: None,
            });
        }

        let img = render_planar_image(
            &cache,
            cell.render_context(),
            &cam_pose,
            &true_world_se3_obj,
            &shape,
            &rcfg,
            &mut rng,
        );
        let rel_path = format!("frames/frame_{idx:03}.png");
        save_gray_png(&out_dir.join(&rel_path), &img)?;

        frame_specs.push(L3FrameSpec {
            frame_idx: idx,
            sim_time_s: t,
            image_path: rel_path,
            assumed_world_se3_camera: cam_pose,
        });
        frame_truths.push(L3FrameTruth {
            frame_idx: idx,
            true_table_se3_object: pose2d,
            true_contour_px: true_kps_px,
            true_contour_table_mm: true_kps_table,
            occluded,
            glare_active,
        });
    }

    let seq = L3SequenceManifest {
        schema: L3_SEQUENCE_SCHEMA.to_owned(),
        sequence_id: "l3_occlusion_seq".to_owned(),
        fidelity: "tier_b_lit".to_owned(),
        camera: cam_cal,
        world_se3_table: assumed.inner().world_se3_table,
        teach_contour_px,
        frames: frame_specs,
    };
    let gt = L3GroundTruth {
        schema: "vg-l3-truth/1".to_owned(),
        sequence_id: "l3_occlusion_seq".to_owned(),
        frames: frame_truths,
    };

    std::fs::write(
        out_dir.join("sequence.json"),
        serde_json::to_string_pretty(&seq)?,
    )?;
    std::fs::write(
        out_dir.join("ground_truth.json"),
        serde_json::to_string_pretty(&gt)?,
    )?;
    Ok(())
}

fn eval_classical_seq(
    dataset_dir: &Path,
    seq: &L3SequenceManifest,
) -> Result<Vec<L3FrameProposal>> {
    let mut cal_set = Workcell::nominal(Cell::built_in())?
        .assumed_calibration()
        .inner()
        .clone();
    cal_set.eye_in_hand = seq.camera.clone();
    cal_set.world_se3_table = seq.world_se3_table;
    let assumed = vg_core::AssumedCalibration::new(cal_set);

    let part = PartSpec::default();
    let corners = part.corners_mm();
    let kps_local_mm: Vec<[f64; 2]> = canonical_l_bracket_params()
        .iter()
        .map(|p| {
            let a = corners[p.segment_id];
            let b = corners[(p.segment_id + 1) % 6];
            [a[0] + p.t * (b[0] - a[0]), a[1] + p.t * (b[1] - a[1])]
        })
        .collect();
    let mut model = part.model();
    model.feature_points_m = kps_local_mm
        .iter()
        .map(|&[x, y]| [mm_to_m(x), mm_to_m(y), 0.0])
        .collect();
    let cfg = PartPoseConfig::default();

    let mut out = Vec::with_capacity(seq.frames.len());
    for f in &seq.frames {
        let img: Image<u8> = load_gray_png(&dataset_dir.join(&f.image_path))?;
        let t0 = Instant::now();
        let meas = measure_part_pose(&img, &model, &assumed, &f.assumed_world_se3_camera, &cfg);
        let lat_ms = t0.elapsed().as_secs_f64() * 1000.0;
        match meas {
            Ok(m) if m.feature_pixels.len() == kps_local_mm.len() => out.push(L3FrameProposal {
                frame_idx: f.frame_idx,
                contour_px: m.feature_pixels,
                confidence: 1.0,
                lost: false,
                latency_ms: lat_ms,
            }),
            _ => out.push(L3FrameProposal {
                frame_idx: f.frame_idx,
                contour_px: Vec::new(),
                confidence: 0.0,
                lost: true,
                latency_ms: lat_ms,
            }),
        }
    }
    Ok(out)
}

fn score_method_proposals(
    method: String,
    dataset_dir: &Path,
    seq: &L3SequenceManifest,
    gt: &L3GroundTruth,
    props: &[L3FrameProposal],
) -> Result<L3MethodSummary> {
    let mut cal_set = Workcell::nominal(Cell::built_in())?
        .assumed_calibration()
        .inner()
        .clone();
    cal_set.eye_in_hand = seq.camera.clone();
    cal_set.world_se3_table = seq.world_se3_table;
    let assumed = vg_core::AssumedCalibration::new(cal_set);

    let by_idx: BTreeMap<usize, &L3FrameProposal> =
        props.iter().map(|p| (p.frame_idx, p)).collect();
    let mut visible_frames = 0usize;
    let mut visible_tracked = 0usize;
    let mut occluded_frames = 0usize;
    let mut occ_rejected = 0usize;
    let mut errs_mm = Vec::new();
    let mut latencies = Vec::new();
    let mut last_occ_end: Option<usize> = None;
    let mut reacquire_frames: Option<usize> = None;

    for (f_spec, f_gt) in seq.frames.iter().zip(&gt.frames) {
        let prop = by_idx.get(&f_spec.frame_idx).copied();
        if let Some(p) = prop {
            latencies.push(p.latency_ms);
        }
        if f_gt.occluded {
            occluded_frames += 1;
            last_occ_end = Some(f_gt.frame_idx);
            if prop.is_none_or(|p| p.lost) {
                occ_rejected += 1;
            }
            continue;
        }
        visible_frames += 1;
        let Some(p) = prop else { continue };
        if p.lost || p.contour_px.len() != f_gt.true_contour_table_mm.len() {
            continue;
        }
        let img = load_gray_png(&dataset_dir.join(&f_spec.image_path))?;
        let ctx =
            L4CameraContext::from_camera(&assumed, &seq.camera, f_spec.assumed_world_se3_camera)?;
        let peaks = extract_subpixel_edge_peaks(&img, |uv| ctx.pixel_to_table_mm(uv));
        let snapped_mm =
            snap_transferred_keypoints(&peaks, &p.contour_px, L4_SNAP_RADIUS_MM, |uv| {
                ctx.pixel_to_table_mm(uv)
            })
            .snapped_mm;
        let mean_d: f64 = snapped_mm
            .iter()
            .zip(&f_gt.true_contour_table_mm)
            .map(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1]))
            .sum::<f64>()
            / snapped_mm.len() as f64;
        errs_mm.push(mean_d);
        if mean_d <= L3_TRACK_MAX_MEAN_ERR_MM {
            visible_tracked += 1;
            if let Some(occ_end) = last_occ_end
                && reacquire_frames.is_none()
                && f_gt.frame_idx > occ_end
            {
                reacquire_frames = Some(f_gt.frame_idx - occ_end);
            }
        }
    }

    errs_mm.sort_by(|a, b| a.total_cmp(b));
    let mean_err_mm =
        (!errs_mm.is_empty()).then(|| errs_mm.iter().sum::<f64>() / errs_mm.len() as f64);
    let p95_err_mm = if errs_mm.is_empty() {
        None
    } else {
        Some(vg_core::stats::percentile_rounded_index(&errs_mm, 0.95))
    };
    let cov_pct = 100.0 * visible_tracked as f64 / visible_frames.max(1) as f64;
    let ci = wilson_interval_95(visible_tracked, visible_frames.max(1));
    let occ_pct =
        (occluded_frames > 0).then(|| 100.0 * occ_rejected as f64 / occluded_frames as f64);
    let mean_lat =
        (!latencies.is_empty()).then(|| latencies.iter().sum::<f64>() / latencies.len() as f64);

    Ok(L3MethodSummary {
        method,
        visible_frames,
        visible_tracked,
        visible_coverage_pct: cov_pct,
        coverage_ci95_pct: [ci[0] * 100.0, ci[1] * 100.0],
        mean_err_mm,
        p95_err_mm,
        occluded_frames,
        occlusion_true_reject_pct: occ_pct,
        reacquire_frames,
        mean_latency_ms: mean_lat,
    })
}

/// Evaluate `classical_template_seq` and any frozen L3 JSON proposals in `priors_dir`.
pub fn evaluate_l3_sequence(
    dataset_dir: &Path,
    priors_dir: Option<&Path>,
) -> Result<L3SequenceReport> {
    let seq: L3SequenceManifest =
        serde_json::from_str(&std::fs::read_to_string(dataset_dir.join("sequence.json"))?)?;
    let gt: L3GroundTruth = serde_json::from_str(&std::fs::read_to_string(
        dataset_dir.join("ground_truth.json"),
    )?)?;
    if seq.frames.len() != gt.frames.len() {
        bail!("L3 sequence frame count mismatch");
    }

    let mut summaries = Vec::new();
    let classical_props = eval_classical_seq(dataset_dir, &seq)?;
    summaries.push(score_method_proposals(
        "classical_template_seq".to_owned(),
        dataset_dir,
        &seq,
        &gt,
        &classical_props,
    )?);

    if let Some(pdir) = priors_dir
        && pdir.is_dir()
    {
        let mut paths: Vec<_> = std::fs::read_dir(pdir)?
            .filter_map(|e| e.ok().map(|v| v.path()))
            .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("json"))
            .collect();
        paths.sort();
        for p in paths {
            let raw = std::fs::read_to_string(&p)?;
            let manifest: L3ProposalManifest = serde_json::from_str(&raw)
                .with_context(|| format!("invalid L3 proposal manifest {}", p.display()))?;
            if manifest.schema != L3_PROPOSAL_SCHEMA {
                bail!("unexpected schema in {}", p.display());
            }
            summaries.push(score_method_proposals(
                manifest.method,
                dataset_dir,
                &seq,
                &gt,
                &manifest.frames,
            )?);
        }
    }

    let occluded_frames = gt.frames.iter().filter(|f| f.occluded).count();
    let glare_frames = gt.frames.iter().filter(|f| f.glare_active).count();
    Ok(L3SequenceReport {
        sequence_id: seq.sequence_id,
        total_frames: gt.frames.len(),
        visible_frames: gt.frames.len() - occluded_frames,
        occluded_frames,
        glare_frames,
        summaries,
    })
}

/// Format an [`L3SequenceReport`] as Markdown.
#[must_use]
pub fn format_l3_markdown(r: &L3SequenceReport) -> String {
    let mut out = format!(
        "## L3 / Q3a Sequence Tracking (`{}`, {} frames: {} visible, {} occluded, {} glare)\n\n",
        r.sequence_id, r.total_frames, r.visible_frames, r.occluded_frames, r.glare_frames
    );
    out.push_str("| Method | Visible Cov [95% CI] | Mean Err (mm) | P95 Err (mm) | Occl Reject | Reacquire (frames) | Mean Latency (ms) |\n");
    out.push_str("|---|---:|---:|---:|---:|---:|---:|\n");
    for s in &r.summaries {
        let mean_s = s
            .mean_err_mm
            .map_or_else(|| "—".to_owned(), |v| format!("{v:.3}"));
        let p95_s = s
            .p95_err_mm
            .map_or_else(|| "—".to_owned(), |v| format!("{v:.3}"));
        let req_s = s
            .reacquire_frames
            .map_or_else(|| "—".to_owned(), |v| v.to_string());
        out.push_str(&format!(
            "| `{}` | {}/{} ({:.1}% [{:.1}%, {:.1}%]) | {} | {} | {} | {} | {} |\n",
            s.method,
            s.visible_tracked,
            s.visible_frames,
            s.visible_coverage_pct,
            s.coverage_ci95_pct[0],
            s.coverage_ci95_pct[1],
            mean_s,
            p95_s,
            s.occlusion_true_reject_pct
                .map_or_else(|| "—".to_owned(), |v| format!("{v:.1}%")),
            req_s,
            s.mean_latency_ms
                .map_or_else(|| "—".to_owned(), |v| format!("{v:.2}"))
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sequence_manifest_contains_zero_ground_truth() {
        let dir = std::env::temp_dir().join("vg_l3_seq_unit_check");
        let _ = std::fs::remove_dir_all(&dir);
        export_l3_occlusion_sequence(&dir).unwrap();
        let seq_raw = std::fs::read_to_string(dir.join("sequence.json")).unwrap();
        assert!(!seq_raw.contains("true_table_se3_object"));
        assert!(!seq_raw.contains("occluded"));
        assert!(!seq_raw.contains("glare_active"));
        let report = evaluate_l3_sequence(&dir, None).unwrap();
        assert_eq!(report.total_frames, 24);
        assert_eq!(report.occluded_frames, 5);
        assert_eq!(report.glare_frames, 3);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
