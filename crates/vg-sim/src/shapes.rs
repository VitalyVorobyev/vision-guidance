//! Procedural planar part library with exact SDFs and ground-truth boundary sampling.

use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

/// Procedural 2D planar workpiece geometries in object-local millimetres (`z = 0`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum PlanarShape {
    /// Rounded bar with long straight edges (E1 line localization).
    StraightEdge {
        /// Half-length along object X (mm).
        half_length_mm: f64,
        /// Half-width along object Y (mm).
        half_width_mm: f64,
    },
    /// Rectangular plate with rounded corners.
    Plate {
        /// Full width along X (mm).
        width_mm: f64,
        /// Full height along Y (mm).
        height_mm: f64,
        /// Corner fillet radius (mm).
        corner_radius_mm: f64,
    },
    /// Smooth non-convex kidney-shaped capsule arc (E2 & E4 central demonstrator).
    Kidney {
        /// Centerline arc radius (mm).
        radius_mm: f64,
        /// Half-thickness around centerline (mm).
        half_width_mm: f64,
        /// Half angular span of centerline arc (rad).
        half_angle_rad: f64,
    },
    /// Concave L-bracket with sharp/filleted inner corner.
    BracketL {
        /// Outer width along X (mm).
        outer_w_mm: f64,
        /// Outer height along Y (mm).
        outer_h_mm: f64,
        /// Arm thickness (mm).
        arm_mm: f64,
        /// Corner fillet radius (mm).
        fillet_mm: f64,
    },
    /// Rectangular plate containing an internal circular hole (topology test).
    PlateWithHole {
        /// Outer width (mm).
        width_mm: f64,
        /// Outer height (mm).
        height_mm: f64,
        /// Hole radius (mm).
        hole_radius_mm: f64,
        /// Hole center in object frame (mm).
        hole_offset_mm: [f64; 2],
    },
}

impl PlanarShape {
    /// Canonical kidney benchmark shape (~110 mm span, non-convex).
    #[must_use]
    pub const fn default_kidney() -> Self {
        Self::Kidney {
            radius_mm: 45.0,
            half_width_mm: 16.0,
            half_angle_rad: 1.65,
        }
    }

    /// Canonical L-bracket shape.
    #[must_use]
    pub const fn default_bracket() -> Self {
        Self::BracketL {
            outer_w_mm: 110.0,
            outer_h_mm: 90.0,
            arm_mm: 32.0,
            fillet_mm: 4.0,
        }
    }

    /// Canonical plate with internal hole.
    #[must_use]
    pub const fn default_plate_with_hole() -> Self {
        Self::PlateWithHole {
            width_mm: 110.0,
            height_mm: 80.0,
            hole_radius_mm: 16.0,
            hole_offset_mm: [12.0, -5.0],
        }
    }

    /// Signed distance in millimetres (`< 0` inside part, `> 0` outside).
    #[must_use]
    pub fn sdf_mm(&self, p: [f64; 2]) -> f64 {
        match *self {
            Self::StraightEdge {
                half_length_mm,
                half_width_mm,
            } => sdf_rounded_box(p, [half_length_mm, half_width_mm], 2.0),
            Self::Plate {
                width_mm,
                height_mm,
                corner_radius_mm,
            } => sdf_rounded_box(p, [width_mm * 0.5, height_mm * 0.5], corner_radius_mm),
            Self::Kidney {
                radius_mm,
                half_width_mm,
                half_angle_rad,
            } => {
                // Center the kidney visually around object origin by shifting arc center by -0.35 * R along X.
                let px = p[0] + radius_mm * 0.35;
                let py = p[1];
                let ang = py.atan2(px).clamp(-half_angle_rad, half_angle_rad);
                let cx = radius_mm * ang.cos();
                let cy = radius_mm * ang.sin();
                (px - cx).hypot(py - cy) - half_width_mm
            }
            Self::BracketL {
                outer_w_mm,
                outer_h_mm,
                arm_mm,
                fillet_mm,
            } => {
                let x0 = -outer_w_mm * 0.5;
                let y0 = -outer_h_mm * 0.5;
                let d_horiz = sdf_rounded_box(
                    [p[0] - (x0 + outer_w_mm * 0.5), p[1] - (y0 + arm_mm * 0.5)],
                    [outer_w_mm * 0.5, arm_mm * 0.5],
                    fillet_mm,
                );
                let d_vert = sdf_rounded_box(
                    [p[0] - (x0 + arm_mm * 0.5), p[1] - (y0 + outer_h_mm * 0.5)],
                    [arm_mm * 0.5, outer_h_mm * 0.5],
                    fillet_mm,
                );
                d_horiz.min(d_vert)
            }
            Self::PlateWithHole {
                width_mm,
                height_mm,
                hole_radius_mm,
                hole_offset_mm,
            } => {
                let outer = sdf_rounded_box(p, [width_mm * 0.5, height_mm * 0.5], 6.0);
                let hole =
                    (p[0] - hole_offset_mm[0]).hypot(p[1] - hole_offset_mm[1]) - hole_radius_mm;
                outer.max(-hole)
            }
        }
    }

    /// Approximate outward boundary query returning `(closest_boundary_mm, signed_dist_mm, cw_tangent_xy)`.
    ///
    /// Note: `cw_tangent_xy` matches `vision_metrology::segment::boundaries_of_mask`
    /// outer-loop travel direction when viewed from above (`+X` right, `+Y` down in image).
    #[must_use]
    pub fn nearest_boundary_and_tangent_mm(&self, p: [f64; 2]) -> ([f64; 2], f64, [f64; 2]) {
        let d = self.sdf_mm(p);
        let eps = 1e-3;
        let gx = (self.sdf_mm([p[0] + eps, p[1]]) - self.sdf_mm([p[0] - eps, p[1]])) / (2.0 * eps);
        let gy = (self.sdf_mm([p[0], p[1] + eps]) - self.sdf_mm([p[0], p[1] - eps])) / (2.0 * eps);
        let g_norm = gx.hypot(gy).max(1e-9);
        let nx = gx / g_norm;
        let ny = gy / g_norm;
        let bx = p[0] - d * nx;
        let by = p[1] - d * ny;
        // Clockwise in image (u=+X, v=-Y) corresponds to CCW in world XY: (-ny, nx) or (+ny, -nx)?
        // Wait: in image coordinates (u = +x, v = -y), clockwise rotation of (u, v) is
        // CCW in (x, y) if +y is up! Check: top of plate (x=0, y=+H/2, n_out=(0, +1)):
        // in image, top is v=-H/2, and clockwise moves RIGHT (+u = +x)!
        // (-ny, nx) at (0, +1) gives (-1, 0), whereas (ny, -nx) gives (+1, 0) = +X!
        //Wait: in world XY (+Y up), at right edge (+H/2, 0), n_out=(+1, 0);
        // in image (u right, v down), right edge clockwise moves DOWN (+v = -y)!
        // (ny, -nx) at (+1, 0) gives (0, -1) = -Y = +v!
        // So (ny, -nx) is clockwise in image AND matches boundaries_of_mask!
        ([bx, by], d, [ny, -nx])
    }

    /// Sample ordered points along the true outer boundary (object frame, mm)
    /// for independent evaluation and Studio reference rendering.
    #[must_use]
    pub fn sample_true_boundary_mm(&self, n_points: usize) -> Vec<[f64; 2]> {
        let n = n_points.max(32);
        let mut pts = Vec::with_capacity(n);
        match *self {
            Self::Kidney {
                radius_mm,
                half_width_mm,
                half_angle_rad,
            } => {
                // Parametric exact capsule-arc boundary!
                let x_shift = -radius_mm * 0.35;
                let n_arc = n / 3;
                let n_cap = (n - 2 * n_arc) / 2;
                // Outer arc from +half_angle down to -half_angle
                for i in 0..n_arc {
                    let a =
                        half_angle_rad - (2.0 * half_angle_rad) * (i as f64 / n_arc.max(1) as f64);
                    let r = radius_mm + half_width_mm;
                    pts.push([x_shift + r * a.cos(), r * a.sin()]);
                }
                // Cap at -half_angle
                let c_end = [
                    x_shift + radius_mm * (-half_angle_rad).cos(),
                    radius_mm * (-half_angle_rad).sin(),
                ];
                for i in 0..n_cap {
                    let theta = -half_angle_rad - PI * (i as f64 / n_cap.max(1) as f64);
                    pts.push([
                        c_end[0] + half_width_mm * theta.cos(),
                        c_end[1] + half_width_mm * theta.sin(),
                    ]);
                }
                // Inner arc from -half_angle up to +half_angle
                for i in 0..n_arc {
                    let a =
                        -half_angle_rad + (2.0 * half_angle_rad) * (i as f64 / n_arc.max(1) as f64);
                    let r = radius_mm - half_width_mm;
                    pts.push([x_shift + r * a.cos(), r * a.sin()]);
                }
                // Cap at +half_angle
                let c_start = [
                    x_shift + radius_mm * half_angle_rad.cos(),
                    radius_mm * half_angle_rad.sin(),
                ];
                for i in 0..n_cap {
                    let theta = half_angle_rad + PI - PI * (i as f64 / n_cap.max(1) as f64);
                    pts.push([
                        c_start[0] + half_width_mm * theta.cos(),
                        c_start[1] + half_width_mm * theta.sin(),
                    ]);
                }
            }
            _ => {
                // Polar ray-march onto SDF=0 around centroid (accurate for star-shaped outer loops).
                for i in 0..n {
                    let theta = -2.0 * PI * (i as f64 / n as f64);
                    let dir = [theta.cos(), theta.sin()];
                    // Step outward from interior origin, then refine via Newton/bisection.
                    let mut r = 10.0_f64;
                    while r < 250.0 && self.sdf_mm([dir[0] * r, dir[1] * r]) < 0.0 {
                        r += 2.0;
                    }
                    let mut lo = (r - 2.0).max(0.0);
                    let mut hi = r;
                    for _ in 0..24 {
                        let mid = 0.5 * (lo + hi);
                        if self.sdf_mm([dir[0] * mid, dir[1] * mid]) < 0.0 {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    let r_hit = 0.5 * (lo + hi);
                    pts.push([dir[0] * r_hit, dir[1] * r_hit]);
                }
            }
        }
        pts
    }
}

fn sdf_rounded_box(p: [f64; 2], half_extents: [f64; 2], radius: f64) -> f64 {
    let r = radius.min(half_extents[0]).min(half_extents[1]).max(0.0);
    let qx = p[0].abs() - (half_extents[0] - r);
    let qy = p[1].abs() - (half_extents[1] - r);
    let out = qx.max(0.0).hypot(qy.max(0.0));
    let inside = qx.max(qy).min(0.0);
    out + inside - r
}

/// Complete physical scene part layout (one primary target + optional distractors).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneShapeSpec {
    /// Primary target workpiece in object frame.
    pub primary: PlanarShape,
    /// Optional distractor objects placed at fixed `(dx_mm, dy_mm)` offsets in object frame.
    pub distractors: Vec<(PlanarShape, [f64; 2])>,
}

impl SceneShapeSpec {
    /// Single workpiece without distractors.
    #[must_use]
    pub const fn single(primary: PlanarShape) -> Self {
        Self {
            primary,
            distractors: Vec::new(),
        }
    }

    /// Evaluate combined SDF (union of primary and any distractors) in object frame (mm).
    #[must_use]
    pub fn combined_sdf_mm(&self, p: [f64; 2]) -> f64 {
        let mut d = self.primary.sdf_mm(p);
        for (shape, offset) in &self.distractors {
            let d_other = shape.sdf_mm([p[0] - offset[0], p[1] - offset[1]]);
            d = d.min(d_other);
        }
        d
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kidney_boundary_samples_lie_on_zero_level_set() {
        let k = PlanarShape::default_kidney();
        let pts = k.sample_true_boundary_mm(120);
        assert!(pts.len() >= 100);
        for p in pts {
            assert!(
                k.sdf_mm(p).abs() < 1e-6,
                "point {p:?} had sdf {}",
                k.sdf_mm(p)
            );
        }
    }

    #[test]
    fn plate_with_hole_has_positive_sdf_inside_hole() {
        let ph = PlanarShape::default_plate_with_hole();
        assert!(ph.sdf_mm([12.0, -5.0]) > 10.0);
        assert!(ph.sdf_mm([-25.0, 0.0]) < -5.0);
    }
}
