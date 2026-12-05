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

impl Surface3D {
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
