//! Edge measurement shared by the tracker and the verification: model edge samples visible
//! at a pose (without those a predicted occluder hides), their image normals and expected
//! polarity, and the gradient-extremum search along a normal.

use nalgebra::{Isometry3, Point3, Vector3};
use vg_core::{
    LINE_OF_SIGHT_END_CLEARANCE_M, ModelEdgeSample, ObjectModel, visible_model_edge_samples,
};
use vision_metrology::Image;

use super::{Cam, ObjectTrackerConfig, OcclusionMask};

/// Pixel Jacobian `∂u/∂X_c` (2×3) of `cam` at the camera-frame point `p`, by central
/// differences.
pub(super) fn pixel_jacobian(cam: &Cam, p: &Vector3<f64>) -> Option<[[f64; 3]; 2]> {
    let h = 1e-6 * p.z.max(0.05);
    let mut j = [[0.0; 3]; 2];
    for k in 0..3 {
        let mut e = Vector3::zeros();
        e[k] = h;
        let a = cam.project(&(p + e))?;
        let b = cam.project(&(p - e))?;
        j[0][k] = (a[0] - b[0]) / (2.0 * h);
        j[1][k] = (a[1] - b[1]) / (2.0 * h);
    }
    Some(j)
}

fn bilinear(img: &Image<u8>, x: f64, y: f64) -> Option<f64> {
    let (w, h) = (img.width(), img.height());
    #[allow(clippy::cast_precision_loss)]
    if x < 0.0 || y < 0.0 || x > (w - 1) as f64 || y > (h - 1) as f64 {
        return None;
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let (x0, y0) = (x.floor() as usize, y.floor() as usize);
    let (x1, y1) = ((x0 + 1).min(w - 1), (y0 + 1).min(h - 1));
    #[allow(clippy::cast_precision_loss)]
    let (fx, fy) = (x - x0 as f64, y - y0 as f64);
    let d = img.data();
    let p = |xx: usize, yy: usize| f64::from(d[yy * w + xx]);
    Some(
        (p(x0, y0) * (1.0 - fx) + p(x1, y0) * fx) * (1.0 - fy)
            + (p(x0, y1) * (1.0 - fx) + p(x1, y1) * fx) * fy,
    )
}

/// Gradient extrema along `n` through `u0`: up to three `(offset_px, strength)` candidates.
pub(super) fn search_normal(
    img: &Image<u8>,
    u0: [f64; 2],
    n: [f64; 2],
    radius: f64,
    min_grad: f64,
) -> Vec<(f64, f64)> {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let r = radius.ceil() as usize + 1;
    let t = [-n[1], n[0]];
    let mut prof = Vec::with_capacity(2 * r + 1);
    for i in 0..=(2 * r) {
        #[allow(clippy::cast_precision_loss)]
        let s = i as f64 - r as f64;
        let mut acc = 0.0;
        for k in [-1.0, 0.0, 1.0] {
            match bilinear(
                img,
                u0[0] + s * n[0] + k * t[0],
                u0[1] + s * n[1] + k * t[1],
            ) {
                Some(v) => acc += v,
                None => return Vec::new(),
            }
        }
        prof.push(acc / 3.0);
    }
    let g: Vec<f64> = (1..prof.len() - 1)
        .map(|i| 0.5 * (prof[i + 1] - prof[i - 1]))
        .collect();
    let mut cands = Vec::new();
    for i in 1..g.len().saturating_sub(1) {
        let (a, b, c) = (g[i - 1].abs(), g[i].abs(), g[i + 1].abs());
        if b >= min_grad && b >= a && b > c {
            let denom = a - 2.0 * b + c;
            let delta = if denom.abs() > 1e-12 {
                (0.5 * (a - c) / denom).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            // g[i] sits at profile index i + 1, i.e. offset (i + 1) − r.
            #[allow(clippy::cast_precision_loss)]
            let off = (i + 1) as f64 - r as f64 + delta;
            if off.abs() <= radius {
                cands.push((off, g[i]));
            }
        }
    }
    cands.sort_by(|x, y| y.1.abs().total_cmp(&x.1.abs()));
    cands.truncate(3);
    cands
}

/// A model-edge sample (object frame; `vg_core::model_edges`).
pub(super) type Sample = ModelEdgeSample;

/// Expected sign of the intensity derivative along the image normal `n` at `xc` (`+1` when
/// the bright side lies along `+n`), or `None` for edges without a known polarity.
pub(super) fn expected_polarity(
    cam: &Cam,
    xc: &Vector3<f64>,
    bright_c: Option<Vector3<f64>>,
    u: [f64; 2],
    n: [f64; 2],
) -> Option<f64> {
    let b = bright_c?;
    let v = cam.project(&(xc + b * 0.5e-3))?;
    let d = n[0] * (v[0] - u[0]) + n[1] * (v[1] - u[1]);
    (d.abs() > 1e-6).then_some(d.signum())
}

/// Keep only candidates whose gradient sign matches the expected polarity.
pub(super) fn with_polarity(cands: Vec<(f64, f64)>, polarity: Option<f64>) -> Vec<(f64, f64)> {
    match polarity {
        Some(sign) => cands.into_iter().filter(|c| c.1 * sign > 0.0).collect(),
        None => cands,
    }
}

/// Visible edge samples of `model` at `cam_se3_obj` (at most about `cfg.max_samples`, see
/// [`visible_model_edge_samples`]) without the samples a predicted occluder of `mask` hides,
/// the count of kept samples inside the image, and the projections of the masked samples
/// (`mask = None`: nothing is masked).
pub(super) fn visible_samples_masked(
    model: &ObjectModel,
    cam: &Cam,
    cam_se3_obj: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
    mask: Option<&OcclusionMask>,
) -> (Vec<Sample>, usize, Vec<[f64; 2]>) {
    let mask_rad = mask.map_or(0.0, |m| m.margin_px / cam.focal_px());
    let to_cam =
        |p: &Vector3<f64>| cam_se3_obj.transform_vector(p) + cam_se3_obj.translation.vector;
    let mut masked = Vec::new();
    let mut in_image = 0;
    let mut out = visible_model_edge_samples(
        model,
        cam,
        cam_se3_obj,
        cfg.sample_spacing_px,
        cfg.max_samples,
    );
    out.retain(|s| {
        let xc = to_cam(&s.x_obj);
        if let Some(m) = mask
            && m.occluders.blocks_line_of_sight(
                &Point3::origin(),
                &Point3::from(xc),
                m.margin_m,
                mask_rad,
                LINE_OF_SIGHT_END_CLEARANCE_M,
            )
        {
            if let Some(u) = cam.project(&xc) {
                masked.push(u);
            }
            return false;
        }
        if cam.project(&xc).is_some_and(|u| cam.inside(u, 2.0)) {
            in_image += 1;
        }
        true
    });
    (out, in_image, masked)
}

pub(super) fn image_normal(
    cam: &Cam,
    xc: &Vector3<f64>,
    tangent_c: &Vector3<f64>,
) -> Option<([f64; 2], [f64; 2])> {
    let u = cam.project(xc)?;
    let step = 1e-3 / tangent_c.norm().max(1e-12);
    let v = cam.project(&(xc + tangent_c * step))?;
    let (tx, ty) = (v[0] - u[0], v[1] - u[1]);
    let l = tx.hypot(ty);
    if l < 1e-9 {
        return None;
    }
    Some((u, [-ty / l, tx / l]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normal_search_finds_a_step_edge_with_subpixel_accuracy() {
        // Vertical step at x = 20.3 (smoothed by a 1-px linear ramp).
        let img = Image::from_fn(40, 20, |x, _| {
            #[allow(clippy::cast_precision_loss)]
            let t = (x as f64 - 19.8).clamp(0.0, 1.0);
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let v = (40.0 + 150.0 * t).round() as u8;
            v
        });
        let c = search_normal(&img, [18.0, 10.0], [1.0, 0.0], 8.0, 5.0);
        assert!(!c.is_empty());
        assert!((18.0 + c[0].0 - 20.3).abs() < 0.3, "{c:?}");
        assert!(c[0].1 > 0.0, "dark-to-bright polarity");
    }
}
