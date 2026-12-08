//! Subpixel edge peaks and keypoint snapping on a calibrated plane.
//!
//! A coarse keypoint proposal (from a classical registration or a frozen learned
//! correspondence) is lifted to the work plane and moved onto the nearest strong image edge.
//! The plane lift is a caller-supplied `pixel → plane (mm)` map, so this module needs no
//! camera type of its own; the L3 and L4 studies pass the assumed-calibration lift of their
//! overhead camera.

use vision_metrology::Image;

use crate::prior::{FlattenConfig, flatten_illumination};

/// One non-maximum-suppressed Sobel gradient peak with a subpixel offset along the gradient.
#[derive(Clone, Debug, PartialEq)]
pub struct EdgePeak {
    /// Subpixel image position (`PixelCentre::Integer`).
    pub px: [f64; 2],
    /// The same position lifted to the plane (mm).
    pub plane_mm: [f64; 2],
    /// Sobel gradient magnitude at the peak pixel (DN).
    pub grad_mag: f64,
}

/// Coarse and snapped keypoints, index-aligned with the predicted pixels.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SnappedKeypoints {
    /// Predicted pixels lifted to the plane (`[0, 0]` where the lift fails).
    pub coarse_mm: Vec<[f64; 2]>,
    /// Snapped plane positions (the coarse position where no peak is in range).
    pub snapped_mm: Vec<[f64; 2]>,
    /// Snapped pixels (the predicted pixel where no peak is in range).
    pub snapped_px: Vec<[f64; 2]>,
}

/// Sobel edge peaks of the illumination-flattened image, with a parabolic subpixel offset
/// along the quantised gradient direction.
///
/// A peak must reach `max(0.14 · max_gradient, 24)` and be a local maximum along the
/// gradient; peaks whose plane lift fails are dropped. The image must be at least 5 × 5.
#[must_use]
pub fn extract_subpixel_edge_peaks(
    img: &Image<u8>,
    pixel_to_plane_mm: impl Fn([f64; 2]) -> Option<[f64; 2]>,
) -> Vec<EdgePeak> {
    let flat = flatten_illumination(img, &FlattenConfig::default());
    let w = flat.width();
    let h = flat.height();
    let mut gx = vec![0.0_f64; w * h];
    let mut gy = vec![0.0_f64; w * h];
    let mut gmag = vec![0.0_f64; w * h];

    for y in 1..(h - 1) {
        for x in 1..(w - 1) {
            let at = |xx: usize, yy: usize| f64::from(flat.data()[yy * w + xx]);
            let dx = (-at(x - 1, y - 1) + at(x + 1, y - 1))
                + 2.0 * (-at(x - 1, y) + at(x + 1, y))
                + (-at(x - 1, y + 1) + at(x + 1, y + 1));
            let dy = (-at(x - 1, y - 1) - 2.0 * at(x, y - 1) - at(x + 1, y - 1))
                + (at(x - 1, y + 1) + 2.0 * at(x, y + 1) + at(x + 1, y + 1));
            let idx = y * w + x;
            gx[idx] = dx;
            gy[idx] = dy;
            gmag[idx] = dx.hypot(dy);
        }
    }

    let max_grad = gmag.iter().copied().fold(0.0_f64, f64::max);
    let min_grad = (max_grad * 0.14).max(24.0);
    let mut peaks = Vec::new();
    for y in 2..(h - 2) {
        for x in 2..(w - 2) {
            let idx = y * w + x;
            let m = gmag[idx];
            if m < min_grad {
                continue;
            }
            let nx = gx[idx] / m;
            let ny = gy[idx] / m;
            let step_u = nx.round() as isize;
            let step_v = ny.round() as isize;
            let m_plus = gmag[(y as isize + step_v) as usize * w + (x as isize + step_u) as usize];
            let m_minus = gmag[(y as isize - step_v) as usize * w + (x as isize - step_u) as usize];
            if m >= m_plus && m >= m_minus {
                let denom = 2.0 * (m_minus - 2.0 * m + m_plus);
                let delta = if denom.abs() > 1e-6 {
                    ((m_minus - m_plus) / denom).clamp(-0.5, 0.5)
                } else {
                    0.0
                };
                let su = x as f64 + delta * f64::from(step_u as i32);
                let sv = y as f64 + delta * f64::from(step_v as i32);
                if let Some(plane_mm) = pixel_to_plane_mm([su, sv]) {
                    peaks.push(EdgePeak {
                        px: [su, sv],
                        plane_mm,
                        grad_mag: m,
                    });
                }
            }
        }
    }
    peaks
}

/// Lift each predicted pixel to the plane and snap it onto the best edge peak within
/// `snap_radius_mm`.
///
/// The cost of a peak is its plane distance plus `1.6 · (1 − grad / max_grad)`, which
/// prefers close peaks while discounting faint surface-texture gradients. A keypoint with no
/// peak in range keeps its coarse position.
#[must_use]
pub fn snap_transferred_keypoints(
    peaks: &[EdgePeak],
    predicted_px: &[[f64; 2]],
    snap_radius_mm: f64,
    pixel_to_plane_mm: impl Fn([f64; 2]) -> Option<[f64; 2]>,
) -> SnappedKeypoints {
    let mut coarse_mm = Vec::with_capacity(predicted_px.len());
    let mut snapped_mm = Vec::with_capacity(predicted_px.len());
    let mut snapped_px = Vec::with_capacity(predicted_px.len());

    let max_grad = peaks
        .iter()
        .map(|p| p.grad_mag)
        .fold(1.0_f64, f64::max)
        .max(1.0);

    for &uv in predicted_px {
        let c_mm = pixel_to_plane_mm(uv).unwrap_or([0.0, 0.0]);
        coarse_mm.push(c_mm);

        let mut best: Option<(&EdgePeak, f64)> = None;
        for pk in peaks {
            let d = (pk.plane_mm[0] - c_mm[0]).hypot(pk.plane_mm[1] - c_mm[1]);
            if d > snap_radius_mm {
                continue;
            }
            let grad_penalty = 1.6 * (1.0 - (pk.grad_mag / max_grad).min(1.0));
            let cost = d + grad_penalty;
            if best.is_none_or(|(_, b_cost)| cost < b_cost) {
                best = Some((pk, cost));
            }
        }

        if let Some((pk, _)) = best {
            snapped_mm.push(pk.plane_mm);
            snapped_px.push(pk.px);
        } else {
            snapped_mm.push(c_mm);
            snapped_px.push(uv);
        }
    }

    SnappedKeypoints {
        coarse_mm,
        snapped_mm,
        snapped_px,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Identity lift at 1 mm per pixel.
    fn lift(px: [f64; 2]) -> Option<[f64; 2]> {
        Some(px)
    }

    fn step_image(w: usize, h: usize, edge_x: usize) -> Image<u8> {
        let data = (0..w * h)
            .map(|i| if i % w < edge_x { 40 } else { 200 })
            .collect();
        Image::from_vec(w, h, data).unwrap()
    }

    #[test]
    fn vertical_step_gives_peaks_between_the_edge_columns() {
        let img = step_image(48, 32, 24);
        let peaks = extract_subpixel_edge_peaks(&img, lift);
        assert!(!peaks.is_empty());
        let interior: Vec<_> = peaks
            .iter()
            .filter(|p| p.px[1] > 8.0 && p.px[1] < 24.0)
            .collect();
        assert!(!interior.is_empty());
        for p in interior {
            // Flattening smooths the step, so the peaks sit within a few pixels of it.
            assert!((p.px[0] - 23.5).abs() <= 3.0, "peak at {:?}", p.px);
            assert_eq!(p.px, p.plane_mm);
        }
    }

    #[test]
    fn snapping_moves_in_range_keypoints_and_keeps_far_ones() {
        let peaks = vec![EdgePeak {
            px: [10.0, 5.0],
            plane_mm: [10.0, 5.0],
            grad_mag: 100.0,
        }];
        let out = snap_transferred_keypoints(&peaks, &[[8.0, 5.0], [40.0, 5.0]], 5.0, lift);
        assert_eq!(out.coarse_mm, vec![[8.0, 5.0], [40.0, 5.0]]);
        assert_eq!(out.snapped_mm, vec![[10.0, 5.0], [40.0, 5.0]]);
        assert_eq!(out.snapped_px, vec![[10.0, 5.0], [40.0, 5.0]]);
    }

    #[test]
    fn snapping_prefers_the_stronger_of_two_equidistant_peaks() {
        let peaks = vec![
            EdgePeak {
                px: [0.0, 0.0],
                plane_mm: [-1.0, 0.0],
                grad_mag: 10.0,
            },
            EdgePeak {
                px: [1.0, 0.0],
                plane_mm: [1.0, 0.0],
                grad_mag: 100.0,
            },
        ];
        let out = snap_transferred_keypoints(&peaks, &[[0.0, 0.0]], 5.0, lift);
        assert_eq!(out.snapped_mm, vec![[1.0, 0.0]]);
    }

    #[test]
    fn failed_lift_falls_back_to_the_origin_for_the_coarse_position() {
        let out = snap_transferred_keypoints(&[], &[[3.0, 4.0]], 5.0, |_| None);
        assert_eq!(out.coarse_mm, vec![[0.0, 0.0]]);
        assert_eq!(out.snapped_px, vec![[3.0, 4.0]]);
    }
}
