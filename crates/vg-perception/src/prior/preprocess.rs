//! Classical pre-processing before thresholding: illumination flattening, glare-capped Otsu,
//! hole filling and binary morphology.

use serde::{Deserialize, Serialize};
use vision_metrology::Image;
use vision_metrology::segment::{otsu_threshold, threshold_binary};

/// Classical illumination flattening applied before thresholding: a box blur that
/// suppresses fine surface texture, and subtraction of a first-order (planar) background
/// fitted to block-wise low percentiles of the blurred image.
///
/// This is the standard cheap remedy for a global threshold under an illumination tilt.
/// It uses only the image.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct FlattenConfig {
    /// Box-blur radius in pixels (window `2r + 1`); `0` disables the blur.
    pub smooth_radius_px: usize,
    /// Side of the square blocks whose low percentile samples the background (px).
    pub block_px: usize,
    /// Percentile in `[0, 1]` taken in each block as the local background level.
    pub percentile: f64,
}

impl Default for FlattenConfig {
    fn default() -> Self {
        Self {
            smooth_radius_px: 3,
            block_px: 160,
            percentile: 0.2,
        }
    }
}

/// Apply [`FlattenConfig`] to `image`: blur, fit a background plane, subtract it and
/// re-centre on the mean background level.
#[must_use]
pub fn flatten_illumination(image: &Image<u8>, cfg: &FlattenConfig) -> Image<u8> {
    let (w, h) = (image.width(), image.height());
    if w == 0 || h == 0 {
        return image.clone();
    }
    // Box blur through an integral image, clamped at the border.
    let mut ii = vec![0.0_f64; (w + 1) * (h + 1)];
    for y in 0..h {
        let mut row = 0.0;
        for x in 0..w {
            row += f64::from(image.data()[y * w + x]);
            ii[(y + 1) * (w + 1) + x + 1] = ii[y * (w + 1) + x + 1] + row;
        }
    }
    let r = cfg.smooth_radius_px;
    let mut blurred = vec![0.0_f64; w * h];
    for y in 0..h {
        let (y0, y1) = (y.saturating_sub(r), (y + r + 1).min(h));
        for x in 0..w {
            let (x0, x1) = (x.saturating_sub(r), (x + r + 1).min(w));
            let sum = ii[y1 * (w + 1) + x1] - ii[y0 * (w + 1) + x1] - ii[y1 * (w + 1) + x0]
                + ii[y0 * (w + 1) + x0];
            blurred[y * w + x] = sum / ((x1 - x0) * (y1 - y0)) as f64;
        }
    }
    // Background samples: a low percentile per block, at the block centre.
    let block = cfg.block_px.max(8);
    let mut samples: Vec<[f64; 3]> = Vec::new();
    let mut buf = Vec::with_capacity(block * block);
    let mut y0 = 0;
    while y0 < h {
        let y1 = (y0 + block).min(h);
        let mut x0 = 0;
        while x0 < w {
            let x1 = (x0 + block).min(w);
            buf.clear();
            for y in y0..y1 {
                buf.extend_from_slice(&blurred[y * w + x0..y * w + x1]);
            }
            buf.sort_by(f64::total_cmp);
            let k =
                ((buf.len() as f64 * cfg.percentile.clamp(0.0, 1.0)) as usize).min(buf.len() - 1);
            samples.push([0.5 * (x0 + x1) as f64, 0.5 * (y0 + y1) as f64, buf[k]]);
            x0 = x1;
        }
        y0 = y1;
    }
    // Least-squares plane z = a + b x + c y; one pass of outlier rejection (blocks that
    // are mostly covered by a part sit far above the plane).
    let fit = |pts: &[[f64; 3]]| -> Option<[f64; 3]> {
        let n = pts.len() as f64;
        if pts.len() < 3 {
            return None;
        }
        let (mx, my, mz) = pts.iter().fold((0.0, 0.0, 0.0), |a, p| {
            (a.0 + p[0] / n, a.1 + p[1] / n, a.2 + p[2] / n)
        });
        let (mut sxx, mut sxy, mut syy, mut sxz, mut syz) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for p in pts {
            let (dx, dy, dz) = (p[0] - mx, p[1] - my, p[2] - mz);
            sxx += dx * dx;
            sxy += dx * dy;
            syy += dy * dy;
            sxz += dx * dz;
            syz += dy * dz;
        }
        let det = sxx * syy - sxy * sxy;
        if det.abs() < 1e-9 {
            return Some([mz, 0.0, 0.0]);
        }
        let b = (sxz * syy - syz * sxy) / det;
        let c = (syz * sxx - sxz * sxy) / det;
        Some([mz - b * mx - c * my, b, c])
    };
    let plane = fit(&samples).map_or([0.0, 0.0, 0.0], |first| {
        let mut res: Vec<f64> = samples
            .iter()
            .map(|p| (p[2] - (first[0] + first[1] * p[0] + first[2] * p[1])).abs())
            .collect();
        let mut sorted = res.clone();
        sorted.sort_by(f64::total_cmp);
        let mad = sorted[sorted.len() / 2].max(1.0);
        let kept: Vec<[f64; 3]> = samples
            .iter()
            .zip(res.drain(..))
            .filter(|(_, r)| *r <= 2.5 * mad)
            .map(|(p, _)| *p)
            .collect();
        fit(&kept).unwrap_or(first)
    });
    let centre = plane[0] + plane[1] * 0.5 * w as f64 + plane[2] * 0.5 * h as f64;
    let mut out = Vec::with_capacity(w * h);
    for y in 0..h {
        for x in 0..w {
            let bg = plane[0] + plane[1] * x as f64 + plane[2] * y as f64;
            out.push((blurred[y * w + x] - bg + centre).round().clamp(0.0, 255.0) as u8);
        }
    }
    Image::from_vec(w, h, out).expect("matching buffer size")
}

/// Classical glare-suppression and saturation-aware thresholding configuration (`Q1a`).
///
/// Excludes near-saturated glare pixels from Otsu threshold estimation, trims bright glare
/// halos above a robust foreground MAD fence, fills enclosed interior glare holes so the
/// silhouette stays solid, and applies optional binary morphological closing to bridge
/// minor boundary notches.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct GlareSuppressConfig {
    /// Pixels at or above this grey level (DN) are treated as glare-saturated and excluded
    /// from the Otsu histogram.
    pub glare_cap_dn: u8,
    /// Upper foreground acceptance fence in units of non-glare foreground MAD above median.
    pub fg_upper_mad_scale: f64,
    /// Morphological closing radius (px) applied to the glare-suppressed binary mask.
    pub close_radius_px: usize,
}

impl Default for GlareSuppressConfig {
    fn default() -> Self {
        Self {
            glare_cap_dn: 225,
            fg_upper_mad_scale: 4.5,
            close_radius_px: 2,
        }
    }
}

/// Otsu threshold computed strictly on histogram bins `< glare_cap_dn` so saturated
/// specular glare pixels cannot pull the threshold above normal part intensity.
#[must_use]
pub fn otsu_threshold_below(image: &Image<u8>, glare_cap_dn: u8) -> u8 {
    let cap = usize::from(glare_cap_dn.max(2));
    let mut hist = [0_u64; 256];
    let mut total = 0_u64;
    let mut sum_all = 0.0_f64;
    for &px in image.data() {
        if px < glare_cap_dn {
            let b = usize::from(px);
            hist[b] += 1;
            total += 1;
            sum_all += f64::from(px);
        }
    }
    if total == 0 {
        return otsu_threshold(image);
    }

    let mut w_bg = 0_u64;
    let mut sum_bg = 0.0_f64;
    let mut best_var = -1.0_f64;
    let mut best_t = (cap / 2) as u8;
    for (t, &count) in hist.iter().enumerate().take(cap) {
        w_bg += count;
        if w_bg == 0 {
            continue;
        }
        let w_fg = total - w_bg;
        if w_fg == 0 {
            break;
        }
        sum_bg += (t as f64) * (count as f64);
        let mean_bg = sum_bg / (w_bg as f64);
        let mean_fg = (sum_all - sum_bg) / (w_fg as f64);
        let diff = mean_bg - mean_fg;
        let between = (w_bg as f64) * (w_fg as f64) * diff * diff;
        if between > best_var {
            best_var = between;
            best_t = t as u8;
        }
    }
    best_t
}

fn fill_interior_holes(mask: &mut [u8], w: usize, h: usize) {
    if w == 0 || h == 0 {
        return;
    }
    let mut visited = vec![false; w * h];
    let mut queue = std::collections::VecDeque::new();
    let push_if_bg = |x: usize,
                      y: usize,
                      visited: &mut [bool],
                      queue: &mut std::collections::VecDeque<(usize, usize)>,
                      mask: &[u8]| {
        let idx = y * w + x;
        if mask[idx] == 0 && !visited[idx] {
            visited[idx] = true;
            queue.push_back((x, y));
        }
    };
    for x in 0..w {
        push_if_bg(x, 0, &mut visited, &mut queue, mask);
        push_if_bg(x, h - 1, &mut visited, &mut queue, mask);
    }
    for y in 0..h {
        push_if_bg(0, y, &mut visited, &mut queue, mask);
        push_if_bg(w - 1, y, &mut visited, &mut queue, mask);
    }
    while let Some((x, y)) = queue.pop_front() {
        if x > 0 {
            push_if_bg(x - 1, y, &mut visited, &mut queue, mask);
        }
        if x + 1 < w {
            push_if_bg(x + 1, y, &mut visited, &mut queue, mask);
        }
        if y > 0 {
            push_if_bg(x, y - 1, &mut visited, &mut queue, mask);
        }
        if y + 1 < h {
            push_if_bg(x, y + 1, &mut visited, &mut queue, mask);
        }
    }
    for (idx, cell) in mask.iter_mut().enumerate() {
        if *cell == 0 && !visited[idx] {
            *cell = 255;
        }
    }
}

fn morph_step(
    src: &[u8],
    w: usize,
    h: usize,
    radius: usize,
    target_val: u8,
    fill_val: u8,
) -> Vec<u8> {
    if radius == 0 || w == 0 || h == 0 {
        return src.to_vec();
    }
    let mut dst = src.to_vec();
    for y in 0..h {
        let y0 = y.saturating_sub(radius);
        let y1 = (y + radius).min(h - 1);
        for x in 0..w {
            let x0 = x.saturating_sub(radius);
            let x1 = (x + radius).min(w - 1);
            let mut hit = false;
            'search: for yy in y0..=y1 {
                let row = yy * w;
                for &val in &src[row + x0..=row + x1] {
                    if val == target_val {
                        hit = true;
                        break 'search;
                    }
                }
            }
            if hit {
                dst[y * w + x] = fill_val;
            }
        }
    }
    dst
}

pub(super) fn morph_dilate(mask: &[u8], w: usize, h: usize, radius: usize) -> Vec<u8> {
    morph_step(mask, w, h, radius, 255, 255)
}

fn morph_close(mask: &[u8], w: usize, h: usize, radius: usize) -> Vec<u8> {
    let dilated = morph_dilate(mask, w, h, radius);
    morph_step(&dilated, w, h, radius, 0, 0)
}

pub(super) fn threshold_mask_with_optional_glare(
    image: &Image<u8>,
    threshold_override: Option<u8>,
    glare_suppress: Option<GlareSuppressConfig>,
) -> Image<u8> {
    let Some(gc) = glare_suppress else {
        let thresh = threshold_override.unwrap_or_else(|| otsu_threshold(image));
        return threshold_binary(image, thresh);
    };

    let thresh = threshold_override.unwrap_or_else(|| otsu_threshold_below(image, gc.glare_cap_dn));
    let mut fg_vals: Vec<f64> = image
        .data()
        .iter()
        .copied()
        .filter(|&v| v > thresh && v < gc.glare_cap_dn)
        .map(f64::from)
        .collect();
    let upper_fence = if fg_vals.len() >= 16 {
        fg_vals.sort_by(f64::total_cmp);
        let med = fg_vals[fg_vals.len() / 2];
        let mut devs: Vec<f64> = fg_vals.iter().map(|v| (v - med).abs()).collect();
        devs.sort_by(f64::total_cmp);
        let mad = devs[devs.len() / 2].max(3.0);
        (med + gc.fg_upper_mad_scale * mad).min(f64::from(gc.glare_cap_dn) - 1.0)
    } else {
        f64::from(gc.glare_cap_dn) - 1.0
    };

    let (w, h) = (image.width(), image.height());
    let mut mask: Vec<u8> = image
        .data()
        .iter()
        .map(|&v| {
            let vf = f64::from(v);
            if v > thresh && vf <= upper_fence {
                255
            } else {
                0
            }
        })
        .collect();
    fill_interior_holes(&mut mask, w, h);
    let closed = morph_close(&mask, w, h, gc.close_radius_px);
    Image::from_vec(w, h, closed).expect("matching buffer size")
}

pub(super) fn clamp_image_above(image: &Image<u8>, cap: u8) -> Image<u8> {
    let data: Vec<u8> = image.data().iter().map(|&v| v.min(cap)).collect();
    Image::from_vec(image.width(), image.height(), data).expect("matching buffer size")
}
