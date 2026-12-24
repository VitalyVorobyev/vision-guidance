//! Procedural planar part library with exact SDFs and ground-truth boundary sampling.

use std::f64::consts::{FRAC_PI_2, PI};

use serde::{Deserialize, Serialize};

/// Procedural 2D planar workpiece geometries in object-local millimetres (`z = 0`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum PlanarShape {
    /// Rounded bar with long straight edges.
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
        /// Radius of the corners (mm), at most half the shorter side.
        corner_radius_mm: f64,
    },
    /// Smooth, non-convex kidney shape.
    Kidney {
        /// Centerline arc radius (mm).
        radius_mm: f64,
        /// Half-thickness around centerline (mm).
        half_width_mm: f64,
        /// Half angular span of centerline arc (rad).
        half_angle_rad: f64,
    },
    /// L-shaped bracket. The inner corner is always sharp.
    BracketL {
        /// Outer width along X (mm).
        outer_w_mm: f64,
        /// Outer height along Y (mm).
        outer_h_mm: f64,
        /// Arm thickness (mm).
        arm_mm: f64,
        /// Radius of the outer corners (mm), at most half the arm thickness.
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

    /// Exact closed boundary loops of the part (object frame, mm, `+Y` up), built from its
    /// straight edges and circular arcs with a chord step of at most `max_step_mm`.
    ///
    /// The outer loop runs counter-clockwise and every hole clockwise (material on the left).
    /// Every vertex lies on the zero level set of [`Self::sdf_mm`]. Unlike a ray march from the
    /// origin this does not require a star-shaped part: the L-bracket (whose origin is outside
    /// its material) and the plate with a hole (whose origin is inside the hole) are exact.
    #[must_use]
    pub fn outline_mm(&self, max_step_mm: f64) -> ShapeOutline {
        let step = max_step_mm.max(1e-3);
        match *self {
            Self::StraightEdge {
                half_length_mm,
                half_width_mm,
            } => ShapeOutline {
                outer: rounded_box_loop([half_length_mm, half_width_mm], 2.0, step),
                holes: Vec::new(),
            },
            Self::Plate {
                width_mm,
                height_mm,
                corner_radius_mm,
            } => ShapeOutline {
                outer: rounded_box_loop([width_mm * 0.5, height_mm * 0.5], corner_radius_mm, step),
                holes: Vec::new(),
            },
            Self::PlateWithHole {
                width_mm,
                height_mm,
                hole_radius_mm,
                hole_offset_mm,
            } => {
                let half = [width_mm * 0.5, height_mm * 0.5];
                debug_assert!(
                    hole_offset_mm[0].abs() + hole_radius_mm < half[0]
                        && hole_offset_mm[1].abs() + hole_radius_mm < half[1],
                    "plate hole must lie inside the plate"
                );
                let mut hole = LoopBuilder::new(step);
                // Clockwise: material (the plate) stays on the left of the travel direction.
                hole.arc(hole_offset_mm, hole_radius_mm, 0.0, -2.0 * PI);
                ShapeOutline {
                    outer: rounded_box_loop(half, 6.0, step),
                    holes: vec![hole.finish()],
                }
            }
            Self::Kidney {
                radius_mm,
                half_width_mm,
                half_angle_rad,
            } => {
                let xs = -radius_mm * 0.35;
                let c_end = [
                    xs + radius_mm * (-half_angle_rad).cos(),
                    radius_mm * (-half_angle_rad).sin(),
                ];
                let c_start = [
                    xs + radius_mm * half_angle_rad.cos(),
                    radius_mm * half_angle_rad.sin(),
                ];
                // Counter-clockwise: inner arc, cap at +angle, outer arc back, cap at -angle.
                let mut b = LoopBuilder::new(step);
                b.arc(
                    [xs, 0.0],
                    radius_mm - half_width_mm,
                    half_angle_rad,
                    -half_angle_rad,
                );
                b.arc(c_end, half_width_mm, -half_angle_rad - PI, -half_angle_rad);
                b.arc(
                    [xs, 0.0],
                    radius_mm + half_width_mm,
                    -half_angle_rad,
                    half_angle_rad,
                );
                b.arc(c_start, half_width_mm, half_angle_rad, half_angle_rad + PI);
                ShapeOutline {
                    outer: b.finish(),
                    holes: Vec::new(),
                }
            }
            Self::BracketL {
                outer_w_mm,
                outer_h_mm,
                arm_mm,
                fillet_mm,
            } => ShapeOutline {
                outer: bracket_l_loop(outer_w_mm, outer_h_mm, arm_mm, fillet_mm, step),
                holes: Vec::new(),
            },
        }
    }

    /// Sample `n_points` (at least 32) ordered points along the true outer boundary (object
    /// frame, mm) for independent evaluation and simulated priors.
    ///
    /// The points run clockwise in object XY and start at the boundary point with the largest
    /// `x` on the `+X` axis side (ties: smallest `|y|`).
    ///
    /// - Kidney: exact parametric sampling (equal point counts per arc).
    /// - Bar and plate (star-shaped about their centre): rays from the origin at equal angles,
    ///   bisected onto the zero level set. Kept so the published simulated-prior results that
    ///   depend on these exact points do not move.
    /// - L-bracket and plate with a hole (not star-shaped about the origin, H27): uniform
    ///   arc-length samples along [`Self::outline_mm`].
    #[must_use]
    pub fn sample_true_boundary_mm(&self, n_points: usize) -> Vec<[f64; 2]> {
        let n = n_points.max(32);
        match *self {
            Self::Kidney {
                radius_mm,
                half_width_mm,
                half_angle_rad,
            } => kidney_samples(radius_mm, half_width_mm, half_angle_rad, n),
            Self::StraightEdge { .. } | Self::Plate { .. } => self.polar_samples(n),
            Self::BracketL { .. } | Self::PlateWithHole { .. } => {
                let mut cw = self.outline_mm(0.02).outer;
                cw.reverse();
                let max_x = cw.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
                let start = (0..cw.len())
                    .filter(|&i| cw[i][0] >= max_x - 1e-9)
                    .min_by(|&i, &j| cw[i][1].abs().total_cmp(&cw[j][1].abs()))
                    .unwrap_or(0);
                cw.rotate_left(start);
                resample_closed_loop(&cw, n)
            }
        }
    }

    /// Rays from the origin at equal angles (clockwise from `+X`), bisected onto the zero
    /// level set. Valid only for parts that are star-shaped about an interior origin.
    fn polar_samples(&self, n: usize) -> Vec<[f64; 2]> {
        let mut pts = Vec::with_capacity(n);
        for i in 0..n {
            let theta = -2.0 * PI * (i as f64 / n as f64);
            let dir = [theta.cos(), theta.sin()];
            // Step outward from interior origin, then refine by bisection.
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
        pts
    }
}

/// Closed boundary loops of a planar part in object-frame millimetres (`+Y` up).
///
/// The first point of a loop is not repeated at its end.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ShapeOutline {
    /// Outer boundary, counter-clockwise.
    pub outer: Vec<[f64; 2]>,
    /// Internal holes, each clockwise.
    pub holes: Vec<Vec<[f64; 2]>>,
}

/// Polyline builder for closed loops made of lines and circular arcs.
struct LoopBuilder {
    step: f64,
    pts: Vec<[f64; 2]>,
}

impl LoopBuilder {
    const fn new(step: f64) -> Self {
        Self {
            step,
            pts: Vec::new(),
        }
    }

    fn push(&mut self, p: [f64; 2]) {
        if self
            .pts
            .last()
            .is_none_or(|q| (q[0] - p[0]).hypot(q[1] - p[1]) > 1e-9)
        {
            self.pts.push(p);
        }
    }

    /// Straight segment from the current point to `p` (inclusive).
    fn line_to(&mut self, p: [f64; 2]) {
        let Some(&a) = self.pts.last() else {
            self.push(p);
            return;
        };
        let len = (p[0] - a[0]).hypot(p[1] - a[1]);
        let n = (len / self.step).ceil().max(1.0) as usize;
        for i in 1..=n {
            let t = i as f64 / n as f64;
            self.push([a[0] + t * (p[0] - a[0]), a[1] + t * (p[1] - a[1])]);
        }
    }

    /// Circular arc around `c` from angle `a0` to `a1` (either direction, inclusive).
    /// A zero radius adds the single point `c` (a sharp corner).
    fn arc(&mut self, c: [f64; 2], r: f64, a0: f64, a1: f64) {
        if r <= 1e-12 {
            self.line_to(c);
            return;
        }
        let start = [c[0] + r * a0.cos(), c[1] + r * a0.sin()];
        self.line_to(start);
        let n = (r * (a1 - a0).abs() / self.step).ceil().max(1.0) as usize;
        for i in 1..=n {
            let a = a0 + (a1 - a0) * (i as f64 / n as f64);
            self.push([c[0] + r * a.cos(), c[1] + r * a.sin()]);
        }
    }

    /// The closed loop, without repeating the first point.
    fn finish(mut self) -> Vec<[f64; 2]> {
        if self.pts.len() > 1 {
            let (f, l) = (self.pts[0], self.pts[self.pts.len() - 1]);
            if (f[0] - l[0]).hypot(f[1] - l[1]) <= 1e-9 {
                self.pts.pop();
            }
        }
        self.pts
    }
}

/// Counter-clockwise rounded box centred at the origin, with the same radius clamp as
/// `sdf_rounded_box`.
fn rounded_box_loop(half: [f64; 2], radius: f64, step: f64) -> Vec<[f64; 2]> {
    let r = radius.min(half[0]).min(half[1]).max(0.0);
    let [hx, hy] = half;
    let mut b = LoopBuilder::new(step);
    b.push([hx, 0.0]);
    b.line_to([hx, hy - r]);
    b.arc([hx - r, hy - r], r, 0.0, FRAC_PI_2);
    b.line_to([-hx + r, hy]);
    b.arc([-hx + r, hy - r], r, FRAC_PI_2, PI);
    b.line_to([-hx, -hy + r]);
    b.arc([-hx + r, -hy + r], r, PI, 1.5 * PI);
    b.line_to([hx - r, -hy]);
    b.arc([hx - r, -hy + r], r, 1.5 * PI, 2.0 * PI);
    b.line_to([hx, 0.0]);
    b.finish()
}

/// Counter-clockwise outline of the L-bracket: the union of a horizontal and a vertical
/// rounded arm. Five convex fillets and one sharp inside corner.
fn bracket_l_loop(w: f64, h: f64, arm: f64, fillet: f64, step: f64) -> Vec<[f64; 2]> {
    let (x0, y0) = (-w * 0.5, -h * 0.5);
    // Same clamps as the two `sdf_rounded_box` calls in `sdf_mm`.
    let r_h = fillet.min(w * 0.5).min(arm * 0.5).max(0.0);
    let r_v = fillet.min(arm * 0.5).min(h * 0.5).max(0.0);
    // Both arms share the bottom-left corner; the union keeps the tighter fillet.
    let r_bl = r_h.min(r_v);
    let mut b = LoopBuilder::new(step);
    b.push([x0, y0 + r_bl]);
    b.arc([x0 + r_bl, y0 + r_bl], r_bl, PI, 1.5 * PI);
    b.line_to([x0 + w - r_h, y0]);
    b.arc([x0 + w - r_h, y0 + r_h], r_h, 1.5 * PI, 2.0 * PI);
    b.line_to([x0 + w, y0 + arm - r_h]);
    b.arc([x0 + w - r_h, y0 + arm - r_h], r_h, 0.0, FRAC_PI_2);
    b.line_to([x0 + arm, y0 + arm]);
    b.line_to([x0 + arm, y0 + h - r_v]);
    b.arc([x0 + arm - r_v, y0 + h - r_v], r_v, 0.0, FRAC_PI_2);
    b.line_to([x0 + r_v, y0 + h]);
    b.arc([x0 + r_v, y0 + h - r_v], r_v, FRAC_PI_2, PI);
    b.line_to([x0, y0 + r_bl]);
    b.finish()
}

/// `n` points spaced uniformly by arc length along the closed polyline `pts`, starting at
/// `pts[0]`.
fn resample_closed_loop(pts: &[[f64; 2]], n: usize) -> Vec<[f64; 2]> {
    let m = pts.len();
    if m < 2 {
        return pts.to_vec();
    }
    let seg = |i: usize| {
        let (a, b) = (pts[i], pts[(i + 1) % m]);
        (b[0] - a[0]).hypot(b[1] - a[1])
    };
    let total: f64 = (0..m).map(seg).sum();
    let mut out = Vec::with_capacity(n);
    let (mut i, mut acc) = (0usize, 0.0_f64);
    for k in 0..n {
        let target = total * k as f64 / n as f64;
        while i < m - 1 && acc + seg(i) < target {
            acc += seg(i);
            i += 1;
        }
        let len = seg(i).max(1e-12);
        let t = ((target - acc) / len).clamp(0.0, 1.0);
        let (a, b) = (pts[i], pts[(i + 1) % m]);
        out.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]);
    }
    out
}

/// The kidney's exact clockwise parametric samples (equal point counts per arc).
fn kidney_samples(
    radius_mm: f64,
    half_width_mm: f64,
    half_angle_rad: f64,
    n: usize,
) -> Vec<[f64; 2]> {
    let mut pts = Vec::with_capacity(n);
    let x_shift = -radius_mm * 0.35;
    let n_arc = n / 3;
    let n_cap = (n - 2 * n_arc) / 2;
    // Outer arc from +half_angle down to -half_angle
    for i in 0..n_arc {
        let a = half_angle_rad - (2.0 * half_angle_rad) * (i as f64 / n_arc.max(1) as f64);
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
        let a = -half_angle_rad + (2.0 * half_angle_rad) * (i as f64 / n_arc.max(1) as f64);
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
    pts
}

fn sdf_rounded_box(p: [f64; 2], half_extents: [f64; 2], radius: f64) -> f64 {
    let r = radius.min(half_extents[0]).min(half_extents[1]).max(0.0);
    let qx = p[0].abs() - (half_extents[0] - r);
    let qy = p[1].abs() - (half_extents[1] - r);
    let out = qx.max(0.0).hypot(qy.max(0.0));
    let inside = qx.max(qy).min(0.0);
    out + inside - r
}

/// Per-object appearance and painter's occlusion order for multi-part scenes (`Q1b`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PartRenderStyle {
    /// Added to the grey level of the part, `fg_dn` (DN). Not used with `photometric` shading.
    #[serde(default)]
    pub fg_dn_offset: f64,
    /// Order of drawing: above 0 the distractor covers the primary part, below 0 it lies behind.
    #[serde(default)]
    pub z_order: i32,
}

/// Complete physical scene part layout (one primary target + optional distractors).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct SceneShapeSpec {
    /// Primary target workpiece in object frame.
    pub primary: PlanarShape,
    /// Optional distractor objects placed at fixed `(dx_mm, dy_mm)` offsets in object frame.
    pub distractors: Vec<(PlanarShape, [f64; 2])>,
    /// Grey level and order of drawing of each distractor, in the order of `distractors`. Empty:
    /// all shapes are drawn as one, in the grey level of the part.
    ///
    /// The empty list renders the union (`combined_sdf_mm`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub distractor_styles: Vec<PartRenderStyle>,
}

impl SceneShapeSpec {
    /// Single workpiece without distractors.
    #[must_use]
    pub const fn single(primary: PlanarShape) -> Self {
        Self {
            primary,
            distractors: Vec::new(),
            distractor_styles: Vec::new(),
        }
    }

    /// Look up the render style of distractor `index`, falling back to `PartRenderStyle::default()`.
    #[must_use]
    pub fn distractor_style(&self, index: usize) -> PartRenderStyle {
        self.distractor_styles
            .get(index)
            .copied()
            .unwrap_or_default()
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

    /// Exact outlines of the primary part and of every distractor, each with its offset in
    /// the object frame (mm). The primary's offset is `[0, 0]`.
    #[must_use]
    pub fn outlines_mm(&self, max_step_mm: f64) -> Vec<(ShapeOutline, [f64; 2])> {
        std::iter::once((self.primary.outline_mm(max_step_mm), [0.0, 0.0]))
            .chain(
                self.distractors
                    .iter()
                    .map(|(shape, offset)| (shape.outline_mm(max_step_mm), *offset)),
            )
            .collect()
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

    fn all_shapes() -> Vec<PlanarShape> {
        vec![
            PlanarShape::StraightEdge {
                half_length_mm: 110.0,
                half_width_mm: 24.0,
            },
            PlanarShape::Plate {
                width_mm: 120.0,
                height_mm: 70.0,
                corner_radius_mm: 8.0,
            },
            PlanarShape::default_kidney(),
            PlanarShape::default_bracket(),
            PlanarShape::default_plate_with_hole(),
        ]
    }

    fn signed_area(pts: &[[f64; 2]]) -> f64 {
        let n = pts.len();
        0.5 * (0..n)
            .map(|i| {
                let (a, b) = (pts[i], pts[(i + 1) % n]);
                a[0] * b[1] - b[0] * a[1]
            })
            .sum::<f64>()
    }

    #[test]
    fn outline_vertices_lie_on_the_zero_level_set() {
        for shape in all_shapes() {
            let o = shape.outline_mm(0.5);
            for p in o.outer.iter().chain(o.holes.iter().flatten()) {
                assert!(
                    shape.sdf_mm(*p).abs() < 1e-9,
                    "{shape:?}: {p:?} has sdf {}",
                    shape.sdf_mm(*p)
                );
            }
        }
    }

    #[test]
    fn outline_orientation_and_chord_step() {
        for shape in all_shapes() {
            let o = shape.outline_mm(0.5);
            assert!(signed_area(&o.outer) > 0.0, "{shape:?} outer must be CCW");
            for h in &o.holes {
                assert!(signed_area(h) < 0.0, "{shape:?} holes must be CW");
            }
            for lp in std::iter::once(&o.outer).chain(o.holes.iter()) {
                for i in 0..lp.len() {
                    let (a, b) = (lp[i], lp[(i + 1) % lp.len()]);
                    assert!((b[0] - a[0]).hypot(b[1] - a[1]) <= 0.5 + 1e-9);
                }
            }
        }
    }

    #[test]
    fn plate_with_hole_outline_has_its_hole() {
        let o = PlanarShape::default_plate_with_hole().outline_mm(0.25);
        assert_eq!(o.holes.len(), 1);
        let area = signed_area(&o.outer) + signed_area(&o.holes[0]);
        let exact = 110.0 * 80.0 - (4.0 - PI) * 36.0 - PI * 16.0 * 16.0;
        assert!((area - exact).abs() < 2.0, "area {area} vs {exact}");
    }

    #[test]
    fn bracket_outline_area_matches_the_analytic_area() {
        let (w, h, arm, r) = (110.0, 90.0, 32.0, 4.0);
        let o = PlanarShape::default_bracket().outline_mm(0.1);
        let exact = w * arm + arm * (h - arm) - 5.0 * (1.0 - PI / 4.0) * r * r;
        let area = signed_area(&o.outer);
        assert!((area - exact).abs() < 0.5, "area {area} vs {exact}");
        // The sharp inside corner is a vertex of the outline.
        assert!(
            o.outer
                .iter()
                .any(|p| (p[0] - (-55.0 + arm)).hypot(p[1] - (-45.0 + arm)) < 1e-9)
        );
    }

    /// H27: every shape's samples are an ordered boundary; the arc-length shapes (the
    /// non-star-shaped bracket and plate with a hole) are also evenly spaced.
    #[test]
    fn boundary_samples_are_ordered_for_every_shape() {
        for shape in all_shapes() {
            let even = matches!(
                shape,
                PlanarShape::BracketL { .. } | PlanarShape::PlateWithHole { .. }
            );
            let pts = shape.sample_true_boundary_mm(120);
            assert_eq!(pts.len(), 120);
            assert!(
                signed_area(&pts) < 0.0,
                "{shape:?} samples must run clockwise"
            );
            let gaps: Vec<f64> = (0..pts.len())
                .map(|i| {
                    let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
                    (b[0] - a[0]).hypot(b[1] - a[1])
                })
                .collect();
            let mean = gaps.iter().sum::<f64>() / gaps.len() as f64;
            let max = gaps.iter().copied().fold(0.0, f64::max);
            if even {
                assert!(
                    max <= 1.05 * mean,
                    "{shape:?}: max gap {max} vs mean {mean}"
                );
            }
            for p in &pts {
                assert!(
                    shape.sdf_mm(*p).abs() < 1e-3,
                    "{shape:?}: {p:?} off boundary"
                );
            }
        }
    }

    #[test]
    fn boundary_samples_start_at_the_largest_x() {
        let pts = PlanarShape::default_plate_with_hole().sample_true_boundary_mm(64);
        assert!((pts[0][0] - 55.0).abs() < 1e-9 && pts[0][1].abs() < 1e-9);
    }

    #[test]
    fn plate_with_hole_has_positive_sdf_inside_hole() {
        let ph = PlanarShape::default_plate_with_hole();
        assert!(ph.sdf_mm([12.0, -5.0]) > 10.0);
        assert!(ph.sdf_mm([-25.0, 0.0]) < -5.0);
    }
}
