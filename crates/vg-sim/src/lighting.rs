//! Precomputed light geometry and surface textures of the workcell for the lit tier B
//! renderer ([`crate::raster::Shading::Lit`], ADR 0012).
//!
//! All geometry is in the **table frame** `T` (metres): the work plane — the top face of a
//! part lying on the table — is `z_T = 0`, the tabletop is `z_T = -thickness`, and the floor
//! is further below. Radiometric quantities are relative: the panel has unit radiance and
//! every irradiance is divided by the irradiance at the table centre, so the renderer's
//! `bg_dn`/`fg_dn` remain the grey levels of the table and the part at nominal irradiance.

use nalgebra::{Isometry3, Point3, Vector3};
use vg_core::DeterministicRng;
use vg_core::frames::MM_PER_M;

use crate::appearance::CellAppearance;

/// Table albedo texture resolution (mm per texel).
pub const TABLE_TEXEL_MM: f64 = 0.5;
/// Part brush texture: spacing of the lattice across the brush (object Y, mm). Real brush
/// marks are finer, but a camera pixel (0.6–0.8 mm on the table here) averages them; a
/// texture finer than the pixel footprint would alias into long false lines. This is the
/// band-limited residue that survives the pixel's integration.
const BRUSH_ACROSS_MM: f64 = 1.2;
/// Part brush texture: spacing of the lattice along the brush (object X, mm).
const BRUSH_ALONG_MM: f64 = 8.0;
const BRUSH_ROWS: usize = 1024;
const BRUSH_COLS: usize = 32;

/// A relative-albedo raster (mean 1) on the tabletop.
///
/// Texel `(row, col)` covers the square centred at
/// `x = -W/2 + (col + 0.5)·res`, `y = +H/2 - (row + 0.5)·res` in table-frame millimetres:
/// row 0 is the `+Y` edge and column 0 the `-X` edge, so the raster reads like a top view
/// with `+X` right and `+Y` up. The Studio's table texture uses the same convention.
#[derive(Clone, Debug)]
pub struct AlbedoRaster {
    width: usize,
    height: usize,
    texel_mm: f64,
    data: Vec<f32>,
}

impl AlbedoRaster {
    /// Width in texels (along table `+X`).
    #[must_use]
    pub const fn width(&self) -> usize {
        self.width
    }

    /// Height in texels (along table `-Y`).
    #[must_use]
    pub const fn height(&self) -> usize {
        self.height
    }

    /// Texel size (mm).
    #[must_use]
    pub const fn texel_mm(&self) -> f64 {
        self.texel_mm
    }

    /// Relative albedo per texel, row-major.
    #[must_use]
    pub fn data(&self) -> &[f32] {
        &self.data
    }

    /// Table-frame position (mm) of the centre of texel `(row, col)`.
    #[must_use]
    pub fn texel_centre_mm(&self, row: usize, col: usize) -> [f64; 2] {
        let w_mm = self.width as f64 * self.texel_mm;
        let h_mm = self.height as f64 * self.texel_mm;
        [
            -0.5 * w_mm + (col as f64 + 0.5) * self.texel_mm,
            0.5 * h_mm - (row as f64 + 0.5) * self.texel_mm,
        ]
    }

    /// Bilinear relative albedo at table-frame `p_mm` (1.0 off the raster).
    #[must_use]
    pub fn sample(&self, p_mm: [f64; 2]) -> f64 {
        let w_mm = self.width as f64 * self.texel_mm;
        let h_mm = self.height as f64 * self.texel_mm;
        let fx = (p_mm[0] + 0.5 * w_mm) / self.texel_mm - 0.5;
        let fy = (0.5 * h_mm - p_mm[1]) / self.texel_mm - 0.5;
        if !(fx >= 0.0 && fy >= 0.0) {
            return 1.0;
        }
        let (x0, y0) = (fx as usize, fy as usize);
        if x0 + 1 >= self.width || y0 + 1 >= self.height {
            return 1.0;
        }
        let (tx, ty) = (fx - x0 as f64, fy - y0 as f64);
        let at = |x: usize, y: usize| f64::from(self.data[y * self.width + x]);
        let top = at(x0, y0) * (1.0 - tx) + at(x0 + 1, y0) * tx;
        let bottom = at(x0, y0 + 1) * (1.0 - tx) + at(x0 + 1, y0 + 1) * tx;
        top * (1.0 - ty) + bottom * ty
    }
}

/// Periodic value-noise lattice filled from a seeded [`DeterministicRng`].
#[derive(Clone, Debug)]
struct NoiseLattice {
    cols: usize,
    rows: usize,
    values: Vec<f64>,
}

impl NoiseLattice {
    fn new(cols: usize, rows: usize, rng: &mut DeterministicRng) -> Self {
        let values = (0..cols * rows)
            .map(|_| rng.uniform_range(-1.0, 1.0))
            .collect();
        Self { cols, rows, values }
    }

    /// Smooth (smoothstep-weighted bilinear) noise at lattice coordinates `(u, v)`.
    fn at(&self, u: f64, v: f64) -> f64 {
        let (fu, fv) = (u.floor(), v.floor());
        let (tu, tv) = (smooth(u - fu), smooth(v - fv));
        let iu = (fu as i64).rem_euclid(self.cols as i64) as usize;
        let iv = (fv as i64).rem_euclid(self.rows as i64) as usize;
        let (iu1, iv1) = ((iu + 1) % self.cols, (iv + 1) % self.rows);
        let g = |c: usize, r: usize| self.values[r * self.cols + c];
        let a = g(iu, iv) * (1.0 - tu) + g(iu1, iv) * tu;
        let b = g(iu, iv1) * (1.0 - tu) + g(iu1, iv1) * tu;
        a * (1.0 - tv) + b * tv
    }
}

fn smooth(t: f64) -> f64 {
    t * t * (3.0 - 2.0 * t)
}

/// Everything the lit renderer needs about the cell, built once per workcell.
#[derive(Clone, Debug)]
pub struct CellRenderContext {
    world_se3_table: Isometry3<f64>,
    table_size_m: [f64; 2],
    floor_z_table_m: f64,
    thickness_m: f64,
    appearance: CellAppearance,
    /// Panel corners (table frame), in order around the panel.
    light_corners: [Point3<f64>; 4],
    light_centre: Point3<f64>,
    /// Emission direction of the panel (its `-Z` axis) in the table frame.
    light_emit_dir: Vector3<f64>,
    light_samples: Vec<Point3<f64>>,
    light_sample_area_m2: f64,
    light_half_size_m: f64,
    /// Largest horizontal reach of a shadow cast by a part edge (mm).
    shadow_reach_mm: f64,
    e_amb: f64,
    inv_e0: f64,
    table_albedo: AlbedoRaster,
    brush: NoiseLattice,
}

impl CellRenderContext {
    /// Build the context for a table at `world_se3_table` whose top measures `table_size_m`
    /// (centred on the table frame), with the floor at world height `floor_z_world_m`.
    #[must_use]
    pub fn new(
        world_se3_table: Isometry3<f64>,
        table_size_m: [f64; 2],
        floor_z_world_m: f64,
        appearance: CellAppearance,
    ) -> Self {
        let thickness_m = appearance.part.thickness_mm / MM_PER_M;
        let floor_in_table = world_se3_table.inverse()
            * Point3::new(
                world_se3_table.translation.x,
                world_se3_table.translation.y,
                floor_z_world_m,
            );
        let light = &appearance.light;
        let [hx, hy] = [light.size_m[0] * 0.5, light.size_m[1] * 0.5];
        let lp = |x: f64, y: f64| light.table_se3_light * Point3::new(x, y, 0.0);
        let light_corners = [lp(-hx, -hy), lp(hx, -hy), lp(hx, hy), lp(-hx, hy)];
        let light_centre = lp(0.0, 0.0);
        let light_emit_dir = light.table_se3_light.rotation * -Vector3::z();
        let [nx, ny] = [light.samples[0].max(1), light.samples[1].max(1)];
        let light_samples = (0..ny)
            .flat_map(|j| {
                (0..nx).map(move |i| {
                    (
                        -hx + (i as f64 + 0.5) * 2.0 * hx / nx as f64,
                        -hy + (j as f64 + 0.5) * 2.0 * hy / ny as f64,
                    )
                })
            })
            .map(|(x, y)| lp(x, y))
            .collect::<Vec<_>>();
        let light_sample_area_m2 = 4.0 * hx * hy / light_samples.len() as f64;
        // tan of the most oblique ray from a table point under the panel to a panel corner.
        let max_tan = light_corners
            .iter()
            .map(|c| c.x.hypot(c.y).max(0.0) / (c.z + thickness_m).max(1e-6))
            .fold(0.0, f64::max)
            + 0.5;
        let shadow_reach_mm = appearance.part.thickness_mm * max_tan + 0.5;

        let mut ctx = Self {
            world_se3_table,
            table_size_m,
            floor_z_table_m: floor_in_table.z,
            thickness_m,
            light_corners,
            light_centre,
            light_emit_dir,
            light_samples,
            light_sample_area_m2,
            light_half_size_m: 0.5 * (hx + hy),
            shadow_reach_mm,
            e_amb: 0.0,
            inv_e0: 1.0,
            table_albedo: build_table_albedo(table_size_m, &appearance),
            brush: NoiseLattice::new(
                BRUSH_COLS,
                BRUSH_ROWS,
                &mut DeterministicRng::new(appearance.part.texture_seed),
            ),
            appearance,
        };
        let e_centre = ctx.irradiance_horizontal(&Point3::new(0.0, 0.0, -thickness_m));
        let f = ctx.appearance.ambient_frac.clamp(0.0, 0.95);
        ctx.e_amb = f / (1.0 - f) * e_centre;
        ctx.inv_e0 = 1.0 / (e_centre + ctx.e_amb);
        ctx
    }

    /// True pose of the table frame in the world.
    #[must_use]
    pub const fn world_se3_table(&self) -> &Isometry3<f64> {
        &self.world_se3_table
    }

    /// Size of the tabletop (metres).
    #[must_use]
    pub const fn table_size_m(&self) -> [f64; 2] {
        self.table_size_m
    }

    /// Floor height in the table frame (metres).
    #[must_use]
    pub const fn floor_z_table_m(&self) -> f64 {
        self.floor_z_table_m
    }

    /// Part thickness (metres): the tabletop is at `z_T = -thickness`.
    #[must_use]
    pub const fn thickness_m(&self) -> f64 {
        self.thickness_m
    }

    /// The appearance this context was built from.
    #[must_use]
    pub const fn appearance(&self) -> &CellAppearance {
        &self.appearance
    }

    /// The tabletop's relative albedo texture.
    #[must_use]
    pub const fn table_albedo(&self) -> &AlbedoRaster {
        &self.table_albedo
    }

    /// Panel centre in the table frame.
    #[must_use]
    pub const fn light_centre(&self) -> &Point3<f64> {
        &self.light_centre
    }

    /// Stratified sample positions over the overhead panel in the table frame (metres).
    #[must_use]
    pub fn light_samples(&self) -> &[Point3<f64>] {
        &self.light_samples
    }

    /// Whether table-frame point `p` (metres) lies on the tabletop rectangle.
    #[must_use]
    pub fn on_table(&self, p: &Point3<f64>) -> bool {
        p.x.abs() <= 0.5 * self.table_size_m[0] && p.y.abs() <= 0.5 * self.table_size_m[1]
    }

    /// Direct irradiance from the panel (unit radiance) on an upward-facing horizontal
    /// surface at table-frame `p`, by Lambert's exact contour integral. The panel must lie
    /// entirely above `p`, which holds for every point at or below the work plane.
    #[must_use]
    pub fn irradiance_horizontal(&self, p: &Point3<f64>) -> f64 {
        let r: [Vector3<f64>; 4] = std::array::from_fn(|i| (self.light_corners[i] - p).normalize());
        let mut sum = 0.0;
        for i in 0..4 {
            let (a, b) = (r[i], r[(i + 1) % 4]);
            let cross = a.cross(&b);
            let norm = cross.norm();
            if norm < 1e-15 {
                continue;
            }
            let gamma = a.dot(&b).clamp(-1.0, 1.0).acos();
            sum += gamma * cross.z / norm;
        }
        0.5 * sum.abs()
    }

    /// Direct irradiance from the panel (unit radiance) at table-frame `p` on a surface with
    /// unit normal `n`, from the stratified panel samples. Used for the part's side walls,
    /// which the panel may only partly face.
    #[must_use]
    pub fn irradiance_sampled(&self, p: &Point3<f64>, n: &Vector3<f64>) -> f64 {
        let mut e = 0.0;
        for s in &self.light_samples {
            let d = s - p;
            let r2 = d.norm_squared().max(1e-12);
            let w = d / r2.sqrt();
            let cos_r = n.dot(&w);
            let cos_e = self.light_emit_dir.dot(&-w);
            if cos_r > 0.0 && cos_e > 0.0 {
                e += cos_r * cos_e / r2;
            }
        }
        e * self.light_sample_area_m2
    }

    /// Fraction of the panel visible from tabletop point `p_tab` (table frame, at
    /// `z = -thickness`), given `sdf_table_mm` — the parts' signed distance (mm) at a
    /// table-frame XY point (metres). A ray towards a panel sample is blocked when it leaves
    /// the part's prism through its top face, i.e. when its crossing of the work plane lies
    /// inside a part.
    #[must_use]
    pub fn panel_visibility(
        &self,
        p_tab: &Point3<f64>,
        sdf_tab_mm: f64,
        sdf_table_mm: impl Fn(f64, f64) -> f64,
    ) -> f64 {
        if sdf_tab_mm <= 0.0 || sdf_tab_mm >= self.shadow_reach_mm {
            return 1.0;
        }
        let t = self.thickness_m;
        let mut visible = 0.0;
        for s in &self.light_samples {
            let lambda = t / (s.z - p_tab.z).max(1e-9);
            let qx = p_tab.x + lambda * (s.x - p_tab.x);
            let qy = p_tab.y + lambda * (s.y - p_tab.y);
            // Smooth over 0.05 mm so the penumbra has no stair steps between samples.
            visible +=
                0.5 * (1.0 + libm::erf(sdf_table_mm(qx, qy) / (0.05 * std::f64::consts::SQRT_2)));
        }
        visible / self.light_samples.len() as f64
    }

    /// Ambient occlusion of the tabletop at distance `d_mm` (> 0) from a part's wall: one
    /// minus half the view factor to a wall of the part's height.
    #[must_use]
    pub fn contact_occlusion(&self, d_mm: f64) -> f64 {
        let t = self.appearance.part.thickness_mm;
        let d = d_mm.max(0.0);
        1.0 - 0.5 * (1.0 - d / (d * d + t * t).sqrt())
    }

    /// Relative shading `(V·E_dir + AO·E_amb) / E0` of a horizontal surface.
    #[must_use]
    pub fn shade_horizontal(&self, p: &Point3<f64>, visibility: f64, occlusion: f64) -> f64 {
        (visibility * self.irradiance_horizontal(p) + occlusion * self.e_amb) * self.inv_e0
    }

    /// Relative shading of a side wall at `p` with outward normal `n` (half the room
    /// ambient reaches a vertical wall).
    #[must_use]
    pub fn shade_wall(&self, p: &Point3<f64>, n: &Vector3<f64>) -> f64 {
        (self.irradiance_sampled(p, n) + 0.5 * self.e_amb) * self.inv_e0
    }

    /// Relative specular reflection `D(h) / D(z)` of the panel on the part's top face at
    /// table-frame `p`, seen from `eye`. `brush_x_table` is the part's brush direction
    /// (object `+X`) in the table frame. GGX with the roughness widened by the panel's
    /// angular size (representative-point approximation).
    #[must_use]
    pub fn specular_ratio(
        &self,
        p: &Point3<f64>,
        eye: &Point3<f64>,
        brush_x_table: &Vector3<f64>,
    ) -> f64 {
        let to_light = self.light_centre - p;
        let dist = to_light.norm().max(1e-9);
        let h = (to_light / dist + (eye - p).normalize()).normalize();
        let by = Vector3::z().cross(brush_x_table);
        let (hx, hy, hz) = (h.dot(brush_x_table), h.dot(&by), h.z);
        let widen = 0.5 * self.light_half_size_m / dist;
        let [ax, ay] = self.appearance.part.roughness;
        let ax = ax.hypot(widen);
        let ay = ay.hypot(widen);
        let q = (hx / ax).powi(2) + (hy / ay).powi(2) + hz * hz;
        1.0 / (q * q)
    }

    /// Direct irradiance from the panel (unit radiance) at table-frame `p` on a surface of
    /// any orientation with unit normal `n`: Lambert's contour integral over the part of the
    /// panel in front of the surface's tangent plane (the panel is clipped against it). For
    /// `n = +Z` this is [`Self::irradiance_horizontal`]; unlike [`Self::irradiance_sampled`] it
    /// has no sampling error, so it is used for the faces of 3D meshes (G7).
    #[must_use]
    pub fn irradiance_oriented(&self, p: &Point3<f64>, n: &Vector3<f64>) -> f64 {
        // Sutherland–Hodgman clip of the panel quad against the half-space `n·(x − p) ≥ 0`.
        let rel: [Vector3<f64>; 4] = std::array::from_fn(|i| self.light_corners[i] - p);
        let mut poly: [Vector3<f64>; 8] = [Vector3::zeros(); 8];
        let mut len = 0;
        for i in 0..4 {
            let (a, b) = (rel[i], rel[(i + 1) % 4]);
            let (sa, sb) = (n.dot(&a), n.dot(&b));
            if sa >= 0.0 {
                poly[len] = a;
                len += 1;
            }
            if (sa >= 0.0) != (sb >= 0.0) {
                poly[len] = a + (b - a) * (sa / (sa - sb));
                len += 1;
            }
        }
        if len < 3 {
            return 0.0;
        }
        let mut sum = 0.0;
        for i in 0..len {
            let (a, b) = (poly[i], poly[(i + 1) % len]);
            let (na, nb) = (a.norm(), b.norm());
            if na < 1e-15 || nb < 1e-15 {
                continue;
            }
            let (a, b) = (a / na, b / nb);
            let cross = a.cross(&b);
            let norm = cross.norm();
            if norm < 1e-15 {
                continue;
            }
            let gamma = a.dot(&b).clamp(-1.0, 1.0).acos();
            sum += gamma * cross.dot(n) / norm;
        }
        0.5 * sum.abs()
    }

    /// Relative shading `(V·E_dir + A(n)·E_amb) / E0` of a surface with unit normal `n` (table
    /// frame) that receives the direct irradiance `e_direct` (unit panel radiance) and a share
    /// `visibility` of the panel. The room ambient reaching a tilted surface is the share of
    /// the upper hemisphere it faces, `A(n) = (1 + n_z) / 2`: the full ambient on a horizontal
    /// face (as [`Self::shade_horizontal`] with no occlusion), half on a vertical wall (as
    /// [`Self::shade_wall`]).
    #[must_use]
    pub fn shade_from_direct(&self, e_direct: f64, n: &Vector3<f64>, visibility: f64) -> f64 {
        (visibility * e_direct + 0.5 * (1.0 + n.z) * self.e_amb) * self.inv_e0
    }

    /// Relative shading of a surface of any orientation at table-frame `p` with unit normal
    /// `n` ([`Self::irradiance_oriented`] and [`Self::shade_from_direct`]).
    #[must_use]
    pub fn shade_oriented(&self, p: &Point3<f64>, n: &Vector3<f64>, visibility: f64) -> f64 {
        self.shade_from_direct(self.irradiance_oriented(p, n), n, visibility)
    }

    /// Normal-aware relative specular reflection `D(h) / D(n)` of the panel at table-frame
    /// `p` on a surface with unit normal `n`, seen from `eye`: isotropic GGX with roughness
    /// `alpha`, widened by the panel's angular size like [`Self::specular_ratio`] (which
    /// assumes a horizontal, brushed surface). Zero when the panel centre or the eye is behind
    /// the surface.
    #[must_use]
    pub fn specular_ratio_n(
        &self,
        p: &Point3<f64>,
        eye: &Point3<f64>,
        n: &Vector3<f64>,
        alpha: f64,
    ) -> f64 {
        self.specular_lobe(p, eye, n, alpha)
            .map_or(0.0, |(ratio, _, _)| ratio)
    }

    /// Specular reflection of the panel on a glossy dielectric face, in the same relative
    /// units as [`Self::shade_oriented`] per unit Fresnel reflectance `F0`: the grey level is
    /// `exposure_dn_per_albedo · F0 · specular_shade_n`.
    ///
    /// The panel (unit radiance, solid angle `Ω`) reflects with radiance
    /// `F0 · D_w(h) · Ω / 4`, where `D_w` is the GGX distribution widened by the panel's
    /// angular size (`α'² = α² + w²`, `w` as in [`Self::specular_ratio`]); the widening keeps
    /// the lobe normalised, so a mirror (`α → 0`) reflects about `F0` times the panel
    /// radiance (within 25 %: `w` is a rough angular radius of the rectangle) and a rough face
    /// tends to the point-light limit. Shadowing–masking and the Fresnel angle dependence are
    /// ignored.
    #[must_use]
    pub fn specular_shade_n(
        &self,
        p: &Point3<f64>,
        eye: &Point3<f64>,
        n: &Vector3<f64>,
        alpha: f64,
    ) -> f64 {
        let Some((ratio, alpha_w2, to_light)) = self.specular_lobe(p, eye, n, alpha) else {
            return 0.0;
        };
        let dist2 = to_light.norm_squared().max(1e-12);
        let cos_e = self
            .light_emit_dir
            .dot(&(-to_light / dist2.sqrt()))
            .max(0.0);
        let [sx, sy] = self.appearance.light.size_m;
        let omega = sx * sy * cos_e / dist2;
        ratio * omega / (4.0 * alpha_w2) * self.inv_e0
    }

    /// `(D(h)/D(n), α'², p→light)` of the widened isotropic GGX lobe, `None` when the light
    /// centre, the eye or the half vector is behind the surface.
    fn specular_lobe(
        &self,
        p: &Point3<f64>,
        eye: &Point3<f64>,
        n: &Vector3<f64>,
        alpha: f64,
    ) -> Option<(f64, f64, Vector3<f64>)> {
        let to_light = self.light_centre - p;
        let to_eye = eye - p;
        if n.dot(&to_light) <= 0.0 || n.dot(&to_eye) <= 0.0 {
            return None;
        }
        let dist = to_light.norm().max(1e-9);
        let h = (to_light / dist + to_eye.normalize()).normalize();
        let c = h.dot(n);
        if c <= 0.0 {
            return None;
        }
        let widen = 0.5 * self.light_half_size_m / dist;
        let alpha_w2 = alpha * alpha + widen * widen;
        let q = (1.0 - c * c).max(0.0) / alpha_w2 + c * c;
        Some((1.0 / (q * q), alpha_w2, to_light))
    }

    /// Grey level of the tabletop or, off the table, the floor met by the ray `o + λ·d`
    /// (table frame, `d.z < 0`) — the background of the lit model (ADR 0012). `shadow` gives
    /// the panel visibility and ambient occlusion `(V, AO)` at the tabletop point.
    #[must_use]
    pub(crate) fn table_or_floor_dn(
        &self,
        o: &Point3<f64>,
        d: &Vector3<f64>,
        bg_dn: f64,
        shadow: impl FnOnce(&Point3<f64>) -> (f64, f64),
    ) -> f64 {
        let p_tab = o + d * ((-self.thickness_m - o.z) / d.z);
        if self.on_table(&p_tab) {
            let (visibility, occlusion) = shadow(&p_tab);
            let albedo = self
                .table_albedo
                .sample([p_tab.x * MM_PER_M, p_tab.y * MM_PER_M]);
            bg_dn * self.shade_horizontal(&p_tab, visibility, occlusion) * albedo
        } else {
            let p_floor = o + d * ((self.floor_z_table_m - o.z) / d.z);
            self.floor_dn() * self.shade_horizontal(&p_floor, 1.0, 1.0)
        }
    }

    /// Relative albedo of the part's brushed surface at object-frame `p_mm`.
    #[must_use]
    pub fn part_albedo(&self, p_mm: [f64; 2]) -> f64 {
        let n = self
            .brush
            .at(p_mm[0] / BRUSH_ALONG_MM, p_mm[1] / BRUSH_ACROSS_MM);
        1.0 + self.appearance.part.brush_contrast * n
    }

    /// The part's relative brush albedo as a top-view raster in object millimetres:
    /// `size_px × size_px` texels of `texel_mm`, centred on the object origin, row 0 at
    /// object `+Y` and column 0 at `-X` (the same convention as [`AlbedoRaster`]).
    #[must_use]
    pub fn part_albedo_raster(&self, size_px: usize, texel_mm: f64) -> Vec<f32> {
        let half = 0.5 * size_px as f64 * texel_mm;
        let mut out = Vec::with_capacity(size_px * size_px);
        for row in 0..size_px {
            for col in 0..size_px {
                let x = -half + (col as f64 + 0.5) * texel_mm;
                let y = half - (row as f64 + 0.5) * texel_mm;
                out.push(self.part_albedo([x, y]) as f32);
            }
        }
        out
    }

    /// Grey level of the floor at nominal irradiance (DN).
    #[must_use]
    pub fn floor_dn(&self) -> f64 {
        self.appearance.floor_albedo * self.appearance.exposure_dn_per_albedo
    }
}

/// Grain (three octaves of value noise) and faint short scratches, mean 1.
fn build_table_albedo(table_size_m: [f64; 2], appearance: &CellAppearance) -> AlbedoRaster {
    let mat = &appearance.table;
    let width = (table_size_m[0] * MM_PER_M / TABLE_TEXEL_MM).round() as usize;
    let height = (table_size_m[1] * MM_PER_M / TABLE_TEXEL_MM).round() as usize;
    let mut rng = DeterministicRng::new(mat.texture_seed);
    let fine = NoiseLattice::new(512, 512, &mut rng);
    let mid = NoiseLattice::new(128, 128, &mut rng);
    let coarse = NoiseLattice::new(32, 32, &mut rng);
    let mut raster = AlbedoRaster {
        width,
        height,
        texel_mm: TABLE_TEXEL_MM,
        data: vec![1.0; width * height],
    };
    for row in 0..height {
        for col in 0..width {
            let [x, y] = raster.texel_centre_mm(row, col);
            let n = 0.45 * fine.at(x / 1.2, y / 1.2)
                + 0.35 * mid.at(x / 6.0, y / 6.0)
                + 0.20 * coarse.at(x / 45.0, y / 45.0);
            raster.data[row * width + col] = (1.0 + mat.grain_contrast * n) as f32;
        }
    }
    let half = [table_size_m[0] * 500.0, table_size_m[1] * 500.0];
    for _ in 0..mat.scratches {
        let c = [
            rng.uniform_range(-half[0], half[0]),
            rng.uniform_range(-half[1], half[1]),
        ];
        let len = rng.uniform_range(4.0, mat.max_scratch_len_mm.max(4.0));
        let ang = rng.uniform_range(0.0, std::f64::consts::PI);
        let contrast = rng.uniform_range(-mat.scratch_contrast, 0.5 * mat.scratch_contrast);
        let width_mm = rng.uniform_range(0.15, 0.4);
        let (dx, dy) = (ang.cos() * 0.5 * len, ang.sin() * 0.5 * len);
        let (a, b) = ([c[0] - dx, c[1] - dy], [c[0] + dx, c[1] + dy]);
        let pad = 3.0 * width_mm;
        let (x_lo, x_hi) = (a[0].min(b[0]) - pad, a[0].max(b[0]) + pad);
        let (y_lo, y_hi) = (a[1].min(b[1]) - pad, a[1].max(b[1]) + pad);
        let to_col = |x: f64| ((x + half[0]) / TABLE_TEXEL_MM).floor();
        let to_row = |y: f64| ((half[1] - y) / TABLE_TEXEL_MM).floor();
        let c0 = to_col(x_lo).max(0.0) as usize;
        let c1 = (to_col(x_hi).max(0.0) as usize).min(width.saturating_sub(1));
        let r0 = to_row(y_hi).max(0.0) as usize;
        let r1 = (to_row(y_lo).max(0.0) as usize).min(height.saturating_sub(1));
        for row in r0..=r1 {
            for col in c0..=c1 {
                let p = raster.texel_centre_mm(row, col);
                let d = point_segment_distance(p, a, b);
                let w = (-0.5 * (d / width_mm).powi(2)).exp();
                raster.data[row * width + col] *= (1.0 + contrast * w) as f32;
            }
        }
    }
    // Normalise to mean 1 so `bg_dn` stays the table's mean grey level.
    let mean = raster.data.iter().map(|&v| f64::from(v)).sum::<f64>() / raster.data.len() as f64;
    for v in &mut raster.data {
        *v = (f64::from(*v) / mean) as f32;
    }
    raster
}

fn point_segment_distance(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (abx, aby) = (b[0] - a[0], b[1] - a[1]);
    let len2 = (abx * abx + aby * aby).max(1e-12);
    let t = (((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / len2).clamp(0.0, 1.0);
    (p[0] - a[0] - t * abx).hypot(p[1] - a[1] - t * aby)
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Translation3, UnitQuaternion};

    fn ctx() -> CellRenderContext {
        CellRenderContext::new(
            Isometry3::from_parts(Translation3::new(0.5, 0.1, 0.1), UnitQuaternion::identity()),
            [0.6, 0.5],
            -0.75,
            CellAppearance::default(),
        )
    }

    #[test]
    fn contour_integral_matches_sampled_estimate() {
        let mut appearance = CellAppearance::default();
        appearance.light.samples = [64, 64];
        let c = CellRenderContext::new(Isometry3::identity(), [0.6, 0.5], -0.75, appearance);
        for p in [
            Point3::new(0.0, 0.0, -0.003),
            Point3::new(0.2, -0.15, -0.003),
            Point3::new(-0.25, 0.2, 0.0),
        ] {
            let exact = c.irradiance_horizontal(&p);
            let sampled = c.irradiance_sampled(&p, &Vector3::z());
            assert!(
                (exact - sampled).abs() < 2e-3 * exact,
                "{p:?}: exact {exact} vs sampled {sampled}"
            );
        }
    }

    #[test]
    fn shading_is_one_at_the_table_centre() {
        let c = ctx();
        let s = c.shade_horizontal(&Point3::new(0.0, 0.0, -c.thickness_m()), 1.0, 1.0);
        assert!((s - 1.0).abs() < 1e-12);
    }

    #[test]
    fn table_albedo_has_mean_one_and_faint_texture() {
        let c = ctx();
        let a = c.table_albedo();
        assert_eq!((a.width(), a.height()), (1200, 1000));
        let mean = a.data().iter().map(|&v| f64::from(v)).sum::<f64>() / a.data().len() as f64;
        assert!((mean - 1.0).abs() < 1e-6);
        let (lo, hi) = a
            .data()
            .iter()
            .fold((f32::MAX, f32::MIN), |(lo, hi), &v| (lo.min(v), hi.max(v)));
        assert!(lo > 0.85 && hi < 1.15, "albedo range [{lo}, {hi}]");
    }

    #[test]
    fn texel_convention_is_a_top_view() {
        let a = ctx().table_albedo().clone();
        let first = a.texel_centre_mm(0, 0);
        assert!(
            first[0] < 0.0 && first[1] > 0.0,
            "row 0, col 0 is the -X/+Y corner"
        );
        let last = a.texel_centre_mm(a.height() - 1, a.width() - 1);
        assert!(last[0] > 0.0 && last[1] < 0.0);
        assert!((a.sample(first) - f64::from(a.data()[0])).abs() < 1e-6);
    }

    #[test]
    fn edge_shadow_is_partial_and_far_table_is_lit() {
        let c = ctx();
        let t = c.thickness_m();
        // A straight part edge along table Y at x = 0, material at x < 0.
        let sdf = |x: f64, _y: f64| x * MM_PER_M;
        let near = Point3::new(0.0002, 0.0, -t);
        let v_near = c.panel_visibility(&near, 0.2, sdf);
        assert!(
            v_near > 0.2 && v_near < 0.95,
            "visibility next to the wall {v_near}"
        );
        let far = Point3::new(0.05, 0.0, -t);
        assert_eq!(c.panel_visibility(&far, 50.0, sdf), 1.0);
    }

    #[test]
    fn oriented_irradiance_is_exact_for_any_normal() {
        let mut appearance = CellAppearance::default();
        appearance.light.samples = [96, 96];
        let c = CellRenderContext::new(Isometry3::identity(), [0.6, 0.5], -0.75, appearance);
        let p = Point3::new(0.12, -0.08, 0.06);
        let h = c.irradiance_horizontal(&p);
        assert!((c.irradiance_oriented(&p, &Vector3::z()) - h).abs() < 1e-12 * h);
        for n in [
            Vector3::new(0.3, -0.2, 0.9),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(-0.6, 0.7, 0.2),
            Vector3::new(0.0, 0.9, -0.3),
        ] {
            let n = n.normalize();
            let exact = c.irradiance_oriented(&p, &n);
            let sampled = c.irradiance_sampled(&p, &n);
            assert!(
                (exact - sampled).abs() < 3e-3 * h,
                "{n:?}: exact {exact} vs sampled {sampled}"
            );
        }
        assert_eq!(c.irradiance_oriented(&p, &-Vector3::z()), 0.0);
        // A horizontal surface with no occlusion shades as `shade_horizontal`.
        let s = c.shade_oriented(&p, &Vector3::z(), 1.0);
        assert!((s - c.shade_horizontal(&p, 1.0, 1.0)).abs() < 1e-12);
    }

    #[test]
    fn normal_aware_specular_is_bounded_and_peaks_at_the_mirror_direction() {
        let c = ctx();
        let eye = Point3::new(0.0, 0.0, 0.5);
        let n = Vector3::z();
        for x in [-0.2, 0.0, 0.1] {
            for y in [-0.15, 0.0, 0.08, 0.2] {
                let r = c.specular_ratio_n(&Point3::new(x, y, 0.0), &eye, &n, 0.2);
                assert!(r > 0.0 && r <= 1.0 + 1e-12, "ratio {r} at ({x}, {y})");
            }
        }
        // The mirror point of the panel centre seen from `eye` (light at y = 0.18, 1.3 m).
        let mirror = Point3::new(0.0, 0.18 * 0.5 / 1.8, 0.0);
        let peak = c.specular_ratio_n(&mirror, &eye, &n, 0.2);
        assert!(peak > 0.999, "peak {peak}");
        assert!(c.specular_ratio_n(&mirror, &eye, &-n, 0.2) == 0.0);
        // A sharp lobe reflects about the panel's radiance (π·L/E0 in shading units).
        let mirror_like = c.specular_shade_n(&mirror, &eye, &n, 1e-3);
        let expected = std::f64::consts::PI * c.inv_e0;
        assert!(
            (mirror_like / expected - 1.0).abs() < 0.35,
            "mirror limit {mirror_like} vs {expected}"
        );
    }

    #[test]
    fn specular_ratio_is_bounded() {
        let c = ctx();
        let eye = Point3::new(0.0, 0.0, 0.72);
        for x in [-0.2, 0.0, 0.1] {
            for y in [-0.15, 0.0, 0.08, 0.2] {
                let r = c.specular_ratio(&Point3::new(x, y, 0.0), &eye, &Vector3::x());
                assert!(r > 0.0 && r <= 1.0 + 1e-12, "ratio {r} at ({x}, {y})");
            }
        }
    }
}
