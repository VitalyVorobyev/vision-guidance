//! Parametric 3D curved surfaces with engraved V-groove seams, analytical Darboux frames,
//! ray/laser-sheet intersection, and tier B Gaussian laser-stripe image synthesis.

use nalgebra::{Isometry3, Point3, Rotation3, Translation3, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::{CalibrationBridge, CameraCalibration, DeterministicRng, LaserPlaneCalibration};
use vision_metrology::Image;

/// True 3D workpiece surface and seam geometry in world coordinates (SI metres).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Surface3D {
    /// Planar workpiece tilted in 3D with a central V-groove seam along local `+u`.
    TiltedPlaneSeam {
        /// Seam origin `(u = 0, v = 0)` in world metres.
        origin_world_m: [f64; 3],
        /// Roll around local `+X` axis (deg).
        tilt_x_deg: f64,
        /// Pitch around local `+Y` axis (deg).
        tilt_y_deg: f64,
        /// Valid seam parameter span `[-half_len, +half_len]` (m).
        seam_half_length_m: f64,
        /// Depth of central V-groove seam (m, positive downward into surface).
        groove_depth_m: f64,
        /// Half-width of V-groove notch along cross-seam `v` (m).
        groove_half_width_m: f64,
    },
    /// Curved cylindrical arch panel with roll tilt and central V-groove seam along the arc.
    CylindricalFilletSeam {
        /// Arch crest center `(u = 0, v = 0)` in world metres.
        origin_world_m: [f64; 3],
        /// Cylinder curvature radius in `(u, z)` plane (m).
        radius_m: f64,
        /// Cross-seam roll tilt around `+X` (deg).
        roll_deg: f64,
        /// Valid seam arc half-length (m).
        seam_half_length_m: f64,
        /// Depth of central V-groove seam (m).
        groove_depth_m: f64,
        /// Half-width of V-groove notch (m).
        groove_half_width_m: f64,
    },
}

/// Exact ground-truth Darboux frame at a surface seam parameter `u`.
#[derive(Clone, Copy, Debug)]
pub struct SeamFrame3D {
    /// Seam vertex position on the ungrooved nominal surface in world metres.
    pub point_world_m: [f64; 3],
    /// Unit tangent along increasing `u` in world frame.
    pub tangent_world: [f64; 3],
    /// Outward surface unit normal in world frame.
    pub normal_world: [f64; 3],
    /// Binormal `tangent × normal` in world frame.
    pub binormal_world: [f64; 3],
}

/// Triangulated 3D surface mesh in surface-origin-local coordinates (metres) for visualisation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SurfaceMesh3D {
    /// Mesh vertices in surface-origin-local metres.
    pub positions_local_m: Vec<[f32; 3]>,
    /// Outward unit vertex normals in surface-origin-local coordinates.
    pub normals_local: Vec<[f32; 3]>,
    /// Counter-clockwise triangle index buffer.
    pub indices: Vec<u32>,
    /// Nominal seam centerline sampled along `u` in surface-origin-local metres.
    pub seam_curve_local_m: Vec<[f32; 3]>,
}

impl Surface3D {
    /// Surface origin `[x, y, z]` in world metres.
    #[must_use]
    pub const fn origin_world_m(&self) -> [f64; 3] {
        match *self {
            Self::TiltedPlaneSeam { origin_world_m, .. }
            | Self::CylindricalFilletSeam { origin_world_m, .. } => origin_world_m,
        }
    }

    const fn seam_half_length_m(&self) -> f64 {
        match *self {
            Self::TiltedPlaneSeam {
                seam_half_length_m, ..
            }
            | Self::CylindricalFilletSeam {
                seam_half_length_m, ..
            } => seam_half_length_m,
        }
    }

    const fn groove_half_width_m(&self) -> f64 {
        match *self {
            Self::TiltedPlaneSeam {
                groove_half_width_m,
                ..
            }
            | Self::CylindricalFilletSeam {
                groove_half_width_m,
                ..
            } => groove_half_width_m,
        }
    }

    fn groove_offset(&self, v: f64) -> f64 {
        let (depth, hw) = match *self {
            Self::TiltedPlaneSeam {
                groove_depth_m,
                groove_half_width_m,
                ..
            }
            | Self::CylindricalFilletSeam {
                groove_depth_m,
                groove_half_width_m,
                ..
            } => (groove_depth_m, groove_half_width_m),
        };
        let av = v.abs();
        if av >= hw {
            0.0
        } else {
            -depth * (1.0 - av / hw.max(1e-6))
        }
    }

    fn eval_surface_point_and_normal(
        &self,
        u: f64,
        v: f64,
        include_groove: bool,
    ) -> ([f64; 3], [f64; 3], [f64; 3]) {
        let g = if include_groove {
            self.groove_offset(v)
        } else {
            0.0
        };
        match *self {
            Self::TiltedPlaneSeam {
                origin_world_m,
                tilt_x_deg,
                tilt_y_deg,
                ..
            } => {
                let rot = Rotation3::from_euler_angles(
                    tilt_x_deg.to_radians(),
                    tilt_y_deg.to_radians(),
                    0.0,
                );
                let iso = Isometry3::from_parts(
                    Translation3::new(origin_world_m[0], origin_world_m[1], origin_world_m[2]),
                    nalgebra::UnitQuaternion::from_rotation_matrix(&rot),
                );
                let p = iso * Point3::new(u, v, g);
                let t = rot * Vector3::x();
                let n = rot * Vector3::z();
                ([p.x, p.y, p.z], [t.x, t.y, t.z], [n.x, n.y, n.z])
            }
            Self::CylindricalFilletSeam {
                origin_world_m,
                radius_m,
                roll_deg,
                ..
            } => {
                let r = radius_m.max(0.05);
                let theta = u / r;
                let (s, c) = theta.sin_cos();
                // Local cylinder point: along X = R*sin(theta), Z = R*(cos(theta) - 1).
                let local_p = Point3::new(r * s, v, r * (c - 1.0) + g);
                let local_t = Vector3::new(c, 0.0, -s).normalize();
                let local_n = Vector3::new(s, 0.0, c).normalize();

                let roll = Rotation3::from_euler_angles(roll_deg.to_radians(), 0.0, 0.0);
                let iso = Isometry3::from_parts(
                    Translation3::new(origin_world_m[0], origin_world_m[1], origin_world_m[2]),
                    nalgebra::UnitQuaternion::from_rotation_matrix(&roll),
                );
                let p = iso * local_p;
                let t = roll * local_t;
                let n = roll * local_n;
                ([p.x, p.y, p.z], [t.x, t.y, t.z], [n.x, n.y, n.z])
            }
        }
    }

    /// Evaluate the true seam Darboux frame `(p, t, n, b)` at parameter `u` (metres along seam).
    #[must_use]
    pub fn eval_seam(&self, u: f64) -> SeamFrame3D {
        let (p, t, n) = self.eval_surface_point_and_normal(u, 0.0, false);
        let tv = Vector3::new(t[0], t[1], t[2]);
        let nv = Vector3::new(n[0], n[1], n[2]);
        let b = tv.cross(&nv).normalize();
        SeamFrame3D {
            point_world_m: p,
            tangent_world: t,
            normal_world: n,
            binormal_world: [b.x, b.y, b.z],
        }
    }

    /// Find the closest seam Darboux frame `(point, t, n, b)` to an arbitrary 3D world point `p`.
    #[must_use]
    pub fn nearest_seam_frame(&self, world_pt_m: [f64; 3]) -> SeamFrame3D {
        let (mut lo, mut hi) = match *self {
            Self::TiltedPlaneSeam {
                seam_half_length_m, ..
            }
            | Self::CylindricalFilletSeam {
                seam_half_length_m, ..
            } => (-seam_half_length_m * 1.4, seam_half_length_m * 1.4),
        };
        let p = Vector3::new(world_pt_m[0], world_pt_m[1], world_pt_m[2]);
        let dist_sq = |u: f64| -> f64 {
            let f = self.eval_seam(u);
            let q = Vector3::new(f.point_world_m[0], f.point_world_m[1], f.point_world_m[2]);
            (q - p).norm_squared()
        };
        // Golden-section search over [lo, hi].
        let phi = 0.618_033_988_749_894_9_f64;
        let mut x1 = hi - phi * (hi - lo);
        let mut x2 = lo + phi * (hi - lo);
        let mut f1 = dist_sq(x1);
        let mut f2 = dist_sq(x2);
        for _ in 0..32 {
            if f1 < f2 {
                hi = x2;
                x2 = x1;
                f2 = f1;
                x1 = hi - phi * (hi - lo);
                f1 = dist_sq(x1);
            } else {
                lo = x1;
                x1 = x2;
                f1 = f2;
                x2 = lo + phi * (hi - lo);
                f2 = dist_sq(x2);
            }
        }
        self.eval_seam(0.5 * (lo + hi))
    }

    /// Intersect the true laser light sheet with the 3D surface across cross-seam coordinates `v`.
    #[must_use]
    pub fn intersect_laser_sheet(
        &self,
        world_se3_cam: &Isometry3<f64>,
        laser_plane: &LaserPlaneCalibration,
        n_samples: usize,
    ) -> Vec<Point3<f64>> {
        let cam_se3_world = world_se3_cam.inverse();
        let n_cam = Vector3::new(
            laser_plane.normal_cam[0],
            laser_plane.normal_cam[1],
            laser_plane.normal_cam[2],
        )
        .normalize();
        let d_m = laser_plane.offset_m;

        let eval_plane_residual = |u: f64, v: f64| -> f64 {
            let (pw, _, _) = self.eval_surface_point_and_normal(u, v, true);
            let p_cam = cam_se3_world * Point3::new(pw[0], pw[1], pw[2]);
            n_cam.dot(&p_cam.coords) + d_m
        };

        // Estimate u where nominal beam intersects the surface near camera center.
        let half_v = 0.042_f64;
        let n = n_samples.max(16);
        let mut pts = Vec::with_capacity(n);

        for i in 0..n {
            let frac = i as f64 / (n - 1) as f64;
            let v = -half_v + 2.0 * half_v * frac;
            let mut u_lo = -0.22_f64;
            let mut u_hi = 0.22_f64;
            let f_lo = eval_plane_residual(u_lo, v);
            let f_hi = eval_plane_residual(u_hi, v);
            if f_lo * f_hi > 0.0 {
                continue;
            }
            for _ in 0..28 {
                let u_mid = 0.5 * (u_lo + u_hi);
                let f_mid = eval_plane_residual(u_mid, v);
                if f_mid.abs() < 1e-9 {
                    u_lo = u_mid;
                    u_hi = u_mid;
                    break;
                }
                if f_lo * f_mid <= 0.0 {
                    u_hi = u_mid;
                } else {
                    u_lo = u_mid;
                }
            }
            let u_sol = 0.5 * (u_lo + u_hi);
            let (pw, _, _) = self.eval_surface_point_and_normal(u_sol, v, true);
            pts.push(Point3::new(pw[0], pw[1], pw[2]));
        }
        pts
    }

    /// Sample a triangulated mesh in surface-origin-local coordinates (`p_world - origin_world_m`).
    #[must_use]
    pub fn sample_mesh(&self, nu: usize, nv: usize, half_v_m: f64) -> SurfaceMesh3D {
        let nu = nu.max(4);
        let nv_target = nv.max(7);
        let origin = self.origin_world_m();
        let half_u = self.seam_half_length_m().max(0.01);
        let half_v = half_v_m.max(0.01);
        let hw = self.groove_half_width_m().clamp(1e-4, half_v * 0.9);

        // Build cross-seam v samples with explicit vertices at -hw, 0, +hw for a sharp V-groove.
        let side_n = ((nv_target.saturating_sub(5)) / 2).max(2);
        let mut v_vals = Vec::with_capacity(side_n * 2 + 5);
        for i in 0..side_n {
            let frac = i as f64 / side_n as f64;
            v_vals.push(-half_v + (half_v - hw) * frac);
        }
        v_vals.push(-hw);
        v_vals.push(-0.5 * hw);
        v_vals.push(0.0);
        v_vals.push(0.5 * hw);
        v_vals.push(hw);
        for i in 1..=side_n {
            let frac = i as f64 / side_n as f64;
            v_vals.push(hw + (half_v - hw) * frac);
        }
        let nv_actual = v_vals.len();

        let mut grid_pts: Vec<Vector3<f64>> = Vec::with_capacity(nu * nv_actual);
        let mut positions_local_m = Vec::with_capacity(nu * nv_actual);
        for iu in 0..nu {
            let u = -half_u + (2.0 * half_u) * (iu as f64 / (nu - 1) as f64);
            for &v in &v_vals {
                let (pw, _, _) = self.eval_surface_point_and_normal(u, v, true);
                let local = Vector3::new(pw[0] - origin[0], pw[1] - origin[1], pw[2] - origin[2]);
                grid_pts.push(local);
                positions_local_m.push([local.x as f32, local.y as f32, local.z as f32]);
            }
        }

        let idx_of = |iu: usize, iv: usize| -> usize { iu * nv_actual + iv };
        let mut normals_local = Vec::with_capacity(nu * nv_actual);
        for iu in 0..nu {
            let iu0 = iu.saturating_sub(1);
            let iu1 = (iu + 1).min(nu - 1);
            for iv in 0..nv_actual {
                let iv0 = iv.saturating_sub(1);
                let iv1 = (iv + 1).min(nv_actual - 1);
                let du = grid_pts[idx_of(iu1, iv)] - grid_pts[idx_of(iu0, iv)];
                let dv = grid_pts[idx_of(iu, iv1)] - grid_pts[idx_of(iu, iv0)];
                let n = du.cross(&dv);
                let unit = if n.norm_squared() > 1e-18 {
                    n.normalize()
                } else {
                    Vector3::z()
                };
                normals_local.push([unit.x as f32, unit.y as f32, unit.z as f32]);
            }
        }

        let mut indices = Vec::with_capacity((nu - 1) * (nv_actual - 1) * 6);
        for iu in 0..(nu - 1) {
            for iv in 0..(nv_actual - 1) {
                let i00 = idx_of(iu, iv) as u32;
                let i10 = idx_of(iu + 1, iv) as u32;
                let i01 = idx_of(iu, iv + 1) as u32;
                let i11 = idx_of(iu + 1, iv + 1) as u32;
                indices.extend_from_slice(&[i00, i10, i11, i00, i11, i01]);
            }
        }

        let mut seam_curve_local_m = Vec::with_capacity(nu);
        for iu in 0..nu {
            let u = -half_u + (2.0 * half_u) * (iu as f64 / (nu - 1) as f64);
            let f = self.eval_seam(u);
            seam_curve_local_m.push([
                (f.point_world_m[0] - origin[0] + 0.0005 * f.normal_world[0]) as f32,
                (f.point_world_m[1] - origin[1] + 0.0005 * f.normal_world[1]) as f32,
                (f.point_world_m[2] - origin[2] + 0.0005 * f.normal_world[2]) as f32,
            ]);
        }

        SurfaceMesh3D {
            positions_local_m,
            normals_local,
            indices,
            seam_curve_local_m,
        }
    }
}

/// Render a realistic tier B grayscale laser-stripe image (`320×240`) by intersecting
/// `true_laser_plane` with `surface` and projecting the 3D stripe into `true_cam`.
#[must_use]
pub fn render_laser_stripe_image(
    surface: &Surface3D,
    world_se3_cam: &Isometry3<f64>,
    true_cam: &CameraCalibration,
    true_laser_plane: &LaserPlaneCalibration,
    noise_std_dn: f64,
    rng: &mut DeterministicRng,
) -> Image<u8> {
    let w = true_cam.resolution[0] as usize;
    let h = true_cam.resolution[1] as usize;
    let mut data = vec![20u8; w * h];

    let Ok(calib_cam) = CalibrationBridge::to_calib_camera(&true_cam.params) else {
        return Image::from_vec(w, h, data).expect("valid dims");
    };
    let cam_se3_world = world_se3_cam.inverse();
    let pts_world = surface.intersect_laser_sheet(world_se3_cam, true_laser_plane, 160);

    let mut uv_pts: Vec<[f64; 2]> = Vec::with_capacity(pts_world.len());
    for pw in &pts_world {
        let pc = cam_se3_world * pw;
        if pc.z <= 0.05 {
            continue;
        }
        if let Some(px) = calib_cam.project_point(&pc)
            && px.y >= -2.0
            && px.y <= (h as f64 + 1.0)
        {
            uv_pts.push([px.x, px.y]);
        }
    }
    uv_pts.sort_by(|a, b| a[1].total_cmp(&b[1]));

    // Interpolate u_center(row) along v and rasterize a clean 3.0 px Gaussian laser stripe.
    let sigma_px = 1.25_f64;
    let inv_two_sig2 = 0.5 / (sigma_px * sigma_px);

    for r in 0..h {
        let vf = r as f64;
        // Find piecewise-linear bracket in uv_pts along v.
        let mut u_center = None;
        for win in uv_pts.windows(2) {
            let (u0, v0) = (win[0][0], win[0][1]);
            let (u1, v1) = (win[1][0], win[1][1]);
            if (v0 <= vf && vf <= v1) || (v1 <= vf && vf <= v0) {
                let denom = (v1 - v0).abs();
                let t = if denom > 1e-6 {
                    ((vf - v0) / (v1 - v0)).clamp(0.0, 1.0)
                } else {
                    0.5
                };
                u_center = Some(u0 + t * (u1 - u0));
                break;
            }
        }

        let row_off = r * w;
        if let Some(uc) = u_center {
            let c_min = ((uc - 6.0).floor() as isize).max(0) as usize;
            let c_max = ((uc + 6.0).ceil() as isize).min(w as isize - 1) as usize;
            for c in 0..w {
                let mut val = 20.0_f64;
                if c >= c_min && c <= c_max {
                    let du = c as f64 - uc;
                    val += 208.0 * (-du * du * inv_two_sig2).exp();
                }
                if noise_std_dn > 0.0 {
                    val += rng.normal(0.0, noise_std_dn);
                }
                data[row_off + c] = val.round().clamp(0.0, 255.0) as u8;
            }
        } else if noise_std_dn > 0.0 {
            for c in 0..w {
                let val = 20.0 + rng.normal(0.0, noise_std_dn);
                data[row_off + c] = val.round().clamp(0.0, 255.0) as u8;
            }
        }
    }

    Image::from_vec(w, h, data).expect("image dims match")
}

/// Render an overhead tier B grayscale view of a 3D [`Surface3D`] panel and optional live
/// wrist laser stripe intersection.
#[must_use]
pub fn render_surface_overhead_image(
    surface: &Surface3D,
    world_se3_cam: &Isometry3<f64>,
    true_cam: &CameraCalibration,
    world_se3_eih: Option<&Isometry3<f64>>,
    true_laser_plane: Option<&LaserPlaneCalibration>,
    noise_std_dn: f64,
    rng: &mut DeterministicRng,
) -> Image<u8> {
    let w = true_cam.resolution[0] as usize;
    let h = true_cam.resolution[1] as usize;
    let mut fb = vec![42.0_f64; w * h];
    let mut zbuf = vec![f32::INFINITY; w * h];

    let Ok(calib_cam) = CalibrationBridge::to_calib_camera(&true_cam.params) else {
        let data = fb
            .into_iter()
            .map(|v| v.round().clamp(0.0, 255.0) as u8)
            .collect();
        return Image::from_vec(w, h, data).expect("valid dims");
    };

    let cam_se3_world = world_se3_cam.inverse();
    let origin = surface.origin_world_m();
    let mesh = surface.sample_mesh(40, 49, 0.055);
    let light_dir = Vector3::new(0.12, -0.18, 0.98).normalize();

    let mut proj: Vec<Option<[f64; 3]>> = Vec::with_capacity(mesh.positions_local_m.len());
    let mut world_pts: Vec<Vector3<f64>> = Vec::with_capacity(mesh.positions_local_m.len());
    for p in &mesh.positions_local_m {
        let pw = Point3::new(
            origin[0] + f64::from(p[0]),
            origin[1] + f64::from(p[1]),
            origin[2] + f64::from(p[2]),
        );
        world_pts.push(pw.coords);
        let pc = cam_se3_world * pw;
        if pc.z > 0.05 {
            if let Some(px) = calib_cam.project_point(&pc) {
                proj.push(Some([px.x, px.y, pc.z]));
            } else {
                proj.push(None);
            }
        } else {
            proj.push(None);
        }
    }

    let edge_fn = |a: [f64; 3], b: [f64; 3], px: f64, py: f64| -> f64 {
        (px - a[0]) * (b[1] - a[1]) - (py - a[1]) * (b[0] - a[0])
    };

    for tri in mesh.indices.as_chunks::<3>().0 {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        let (Some(p0), Some(p1), Some(p2)) = (proj[i0], proj[i1], proj[i2]) else {
            continue;
        };
        let area = edge_fn(p0, p1, p2[0], p2[1]);
        if area.abs() < 1e-6 {
            continue;
        }
        let e1 = world_pts[i1] - world_pts[i0];
        let e2 = world_pts[i2] - world_pts[i0];
        let mut tri_n = e1.cross(&e2);
        if tri_n.norm_squared() < 1e-18 {
            continue;
        }
        tri_n = tri_n.normalize();
        if tri_n.z < 0.0 {
            tri_n = -tri_n;
        }
        let shade = 155.0 * (0.55 + 0.45 * tri_n.dot(&light_dir).max(0.0));

        let min_x = (p0[0].min(p1[0]).min(p2[0]).floor() as isize).max(0) as usize;
        let max_x = (p0[0].max(p1[0]).max(p2[0]).ceil() as isize).min(w as isize - 1) as usize;
        let min_y = (p0[1].min(p1[1]).min(p2[1]).floor() as isize).max(0) as usize;
        let max_y = (p0[1].max(p1[1]).max(p2[1]).ceil() as isize).min(h as isize - 1) as usize;
        let sign = area.signum();

        for y in min_y..=max_y {
            let py = y as f64;
            for x in min_x..=max_x {
                let px = x as f64;
                let w0 = edge_fn(p1, p2, px, py) * sign;
                let w1 = edge_fn(p2, p0, px, py) * sign;
                let w2 = edge_fn(p0, p1, px, py) * sign;
                if w0 >= -1e-4 && w1 >= -1e-4 && w2 >= -1e-4 {
                    let inv = 1.0 / area.abs();
                    let z = ((w0 * p0[2] + w1 * p1[2] + w2 * p2[2]) * inv) as f32;
                    let idx = y * w + x;
                    if z < zbuf[idx] {
                        zbuf[idx] = z;
                        fb[idx] = shade;
                    }
                }
            }
        }
    }

    if let (Some(eih_pose), Some(laser_plane)) = (world_se3_eih, true_laser_plane) {
        let stripe_world = surface.intersect_laser_sheet(eih_pose, laser_plane, 160);
        let mut stripe_px: Vec<[f64; 2]> = Vec::with_capacity(stripe_world.len());
        for pw in &stripe_world {
            let pc = cam_se3_world * pw;
            if pc.z > 0.05
                && let Some(px) = calib_cam.project_point(&pc)
            {
                stripe_px.push([px.x, px.y]);
            }
        }
        for win in stripe_px.windows(2) {
            let (x0, y0) = (win[0][0], win[0][1]);
            let (x1, y1) = (win[1][0], win[1][1]);
            let steps = ((x1 - x0).hypot(y1 - y0).ceil() as usize).max(1);
            for k in 0..=steps {
                let t = k as f64 / steps as f64;
                let cx = x0 + t * (x1 - x0);
                let cy = y0 + t * (y1 - y0);
                let ix0 = ((cx - 1.0).floor() as isize).max(0) as usize;
                let ix1 = ((cx + 1.0).ceil() as isize).min(w as isize - 1) as usize;
                let iy0 = ((cy - 1.0).floor() as isize).max(0) as usize;
                let iy1 = ((cy + 1.0).ceil() as isize).min(h as isize - 1) as usize;
                for iy in iy0..=iy1 {
                    for ix in ix0..=ix1 {
                        let d2 = (ix as f64 - cx).powi(2) + (iy as f64 - cy).powi(2);
                        if d2 <= 1.25 {
                            let idx = iy * w + ix;
                            fb[idx] = fb[idx].max(240.0);
                        }
                    }
                }
            }
        }
    }

    let data = fb
        .into_iter()
        .map(|mut v| {
            if noise_std_dn > 0.0 {
                v += rng.normal(0.0, noise_std_dn);
            }
            v.round().clamp(0.0, 255.0) as u8
        })
        .collect();

    Image::from_vec(w, h, data).expect("image dims match")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Workcell;

    #[test]
    fn sample_mesh_captures_groove_depth_and_valid_indices() {
        let surf = Surface3D::TiltedPlaneSeam {
            origin_world_m: [0.45, 0.0, 0.015],
            tilt_x_deg: 9.0,
            tilt_y_deg: -10.0,
            seam_half_length_m: 0.14,
            groove_depth_m: 0.0035,
            groove_half_width_m: 0.0055,
        };
        let mesh = surf.sample_mesh(24, 33, 0.055);
        assert!(!mesh.positions_local_m.is_empty());
        assert_eq!(mesh.positions_local_m.len(), mesh.normals_local.len());
        assert_eq!(mesh.indices.len() % 3, 0);
        for &idx in &mesh.indices {
            assert!((idx as usize) < mesh.positions_local_m.len());
        }
        assert_eq!(mesh.seam_curve_local_m.len(), 24);
        // Center vertex at u=0, v=0 should sit ~3.5 mm below origin along -normal.
        let min_z = mesh
            .positions_local_m
            .iter()
            .filter(|p| p[0].abs() < 0.01 && p[1].abs() < 0.002)
            .map(|p| p[2])
            .fold(f32::INFINITY, f32::min);
        assert!(min_z < -0.0025, "expected V-groove depression, got {min_z}");
    }

    #[test]
    fn overhead_surface_render_shows_panel_and_laser_stripe() {
        let cell = Workcell::new(&crate::CalibrationMismatch::default()).expect("workcell");
        let true_cal = cell.true_calibration().inner();
        let origin = cell.table_centre_world_m();
        let surf = Surface3D::TiltedPlaneSeam {
            origin_world_m: [origin[0], origin[1], origin[2] + 0.015],
            tilt_x_deg: 9.0,
            tilt_y_deg: -10.0,
            seam_half_length_m: 0.14,
            groove_depth_m: 0.0035,
            groove_half_width_m: 0.0055,
        };
        let f0 = surf.eval_seam(0.0);
        let n0 = Vector3::from_row_slice(&f0.normal_world);
        let p0 = Vector3::from_row_slice(&f0.point_world_m);
        let cam_pos = p0 + n0 * 0.35;
        let rot = nalgebra::UnitQuaternion::from_euler_angles(std::f64::consts::PI, 0.0, 0.0);
        let eih_pose = Isometry3::from_parts(Translation3::from(cam_pos), rot);
        let mut rng = DeterministicRng::new(42);
        let img = render_surface_overhead_image(
            &surf,
            &true_cal.external.parent_se3_camera,
            &true_cal.external,
            Some(&eih_pose),
            Some(&true_cal.laser_plane),
            0.0,
            &mut rng,
        );
        let bg_count = img.data().iter().filter(|&&px| px == 42).count();
        let panel_count = img.data().iter().filter(|&&px| px > 70 && px < 220).count();
        let stripe_count = img.data().iter().filter(|&&px| px >= 235).count();
        assert!(bg_count > 1000, "expected dark table background");
        assert!(panel_count > 1000, "expected shaded 3D panel pixels");
        assert!(stripe_count > 10, "expected bright laser stripe overlay");
    }
}
