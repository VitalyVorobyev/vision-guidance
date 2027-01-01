//! Parametric 3D curved surfaces with engraved V-groove seams, analytical Darboux frames,
//! ray/laser-sheet intersection, and tier B Gaussian laser-stripe image synthesis.

use std::ops::RangeInclusive;

use nalgebra::{Isometry3, Point3, Rotation3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::{
    CalibrationBridge, CameraCalibration, DeterministicRng, LaserJointKind, LaserPlaneCalibration,
};
use vision_metrology::Image;

#[expect(
    clippy::trivially_copy_pass_by_ref,
    reason = "the signature serde asks for"
)]
fn is_zero(v: &f64) -> bool {
    *v == 0.0
}

/// True 3D workpiece surface and seam geometry in world coordinates (SI metres).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Surface3D {
    /// Planar workpiece tilted in 3D with a central V-groove seam along local `+u`.
    TiltedPlaneSeam {
        /// Seam origin `(u = 0, v = 0)` in world metres.
        origin_world_m: [f64; 3],
        /// Turn about the vertical (deg), before the tilts: 0 lays local `+X` along the world's.
        /// If the overhead view guides the arm, at most 90 deg from the table's `+X`: that view
        /// takes the table's `+X` as the direction of travel.
        #[serde(default, skip_serializing_if = "is_zero")]
        yaw_deg: f64,
        /// Turn about the local `+X` axis (deg): positive raises the `+Y` side.
        tilt_x_deg: f64,
        /// Turn about the local `+Y` axis (deg): positive lowers the `+X` end.
        tilt_y_deg: f64,
        /// Half length of the seam (m). The run starts 0.055 m before the middle, 0.085 m with
        /// `adaptive_speed_enabled`, so give more than that.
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
        /// Turn about the vertical (deg), before the tilts: 0 lays local `+X` along the world's.
        /// If the overhead view guides the arm, at most 90 deg from the table's `+X`: that view
        /// takes the table's `+X` as the direction of travel.
        #[serde(default, skip_serializing_if = "is_zero")]
        yaw_deg: f64,
        /// Cylinder curvature radius in `(u, z)` plane (m).
        radius_m: f64,
        /// Turn about the local `+X` axis (deg): positive raises the `+Y` side.
        roll_deg: f64,
        /// Half length of the seam along the arc (m). The run starts 0.055 m before the middle,
        /// 0.085 m with `adaptive_speed_enabled`, so give more than that.
        seam_half_length_m: f64,
        /// Depth of central V-groove seam (m).
        groove_depth_m: f64,
        /// Half-width of V-groove notch (m).
        groove_half_width_m: f64,
    },
    /// Overlapping sheet lap joint with a discrete vertical step edge along local `+u`.
    LapJointSeam {
        /// Lower root corner `(u = 0, v = 0)` in world metres.
        origin_world_m: [f64; 3],
        /// Turn about the vertical (deg), before the tilts: 0 lays local `+X` along the world's.
        /// If the overhead view guides the arm, at most 90 deg from the table's `+X`: that view
        /// takes the table's `+X` as the direction of travel.
        #[serde(default, skip_serializing_if = "is_zero")]
        yaw_deg: f64,
        /// Turn about the local `+X` axis (deg): positive raises the `+Y` side.
        tilt_x_deg: f64,
        /// Turn about the local `+Y` axis (deg): positive lowers the `+X` end.
        tilt_y_deg: f64,
        /// Half length of the seam (m). The run starts 0.055 m before the middle, 0.085 m with
        /// `adaptive_speed_enabled`, so give more than that.
        seam_half_length_m: f64,
        /// Upper sheet overlap step height (m, positive `+Z` for `v > 0`).
        step_height_m: f64,
    },
    /// Intersecting two-plate T-joint / fillet corner crease with dihedral interior angle.
    FilletCornerSeam {
        /// Root crease `(u = 0, v = 0)` in world metres.
        origin_world_m: [f64; 3],
        /// Turn about the vertical (deg), before the tilts: 0 lays local `+X` along the world's.
        /// If the overhead view guides the arm, at most 90 deg from the table's `+X`: that view
        /// takes the table's `+X` as the direction of travel.
        #[serde(default, skip_serializing_if = "is_zero")]
        yaw_deg: f64,
        /// Turn about the local `+X` axis (deg): positive raises the `+Y` side.
        tilt_x_deg: f64,
        /// Turn about the local `+Y` axis (deg): positive lowers the `+X` end.
        tilt_y_deg: f64,
        /// Half length of the seam (m). The run starts 0.055 m before the middle, 0.085 m with
        /// `adaptive_speed_enabled`, so give more than that.
        seam_half_length_m: f64,
        /// Angle between the two plates, from 85 to 150 deg.
        dihedral_deg: f64,
    },
    /// Planar workpiece with an S-curved V-groove seam whose depth and width vary along `u`.
    CurvedVariableGapSeam {
        /// Seam origin `(u = 0, v = 0)` in world metres.
        origin_world_m: [f64; 3],
        /// Turn about the vertical (deg), before the tilts: 0 lays local `+X` along the world's.
        /// If the overhead view guides the arm, at most 90 deg from the table's `+X`: that view
        /// takes the table's `+X` as the direction of travel.
        #[serde(default, skip_serializing_if = "is_zero")]
        yaw_deg: f64,
        /// Turn about the local `+X` axis (deg): positive raises the `+Y` side.
        tilt_x_deg: f64,
        /// Turn about the local `+Y` axis (deg): positive lowers the `+X` end.
        tilt_y_deg: f64,
        /// Half length of the seam (m). The run starts 0.055 m before the middle, 0.085 m with
        /// `adaptive_speed_enabled`, so give more than that.
        seam_half_length_m: f64,
        /// Lateral S-curve sinusoidal amplitude in `v` (m).
        lateral_amp_m: f64,
        /// Spatial wavelength of S-curve modulation (m).
        lateral_wavelength_m: f64,
        /// Minimum V-groove depth at narrow ends (m).
        groove_depth_min_m: f64,
        /// Maximum V-groove depth at center bulge (m).
        groove_depth_max_m: f64,
        /// Minimum V-groove half-width at narrow ends (m).
        groove_half_width_min_m: f64,
        /// Maximum V-groove half-width at center bulge (m).
        groove_half_width_max_m: f64,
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
    /// Angles between the plates of a fillet corner with which a run can be started (deg).
    pub const DIHEDRAL_DEG: RangeInclusive<f64> = 85.0..=150.0;

    /// Classification of the joint profile represented by this surface.
    #[must_use]
    pub const fn joint_kind(&self) -> LaserJointKind {
        match *self {
            Self::TiltedPlaneSeam { .. }
            | Self::CylindricalFilletSeam { .. }
            | Self::CurvedVariableGapSeam { .. } => LaserJointKind::VGroove,
            Self::LapJointSeam { .. } => LaserJointKind::LapStep,
            Self::FilletCornerSeam { .. } => LaserJointKind::FilletCorner,
        }
    }

    /// Physical panel half-width perpendicular to the seam (metres).
    #[must_use]
    pub const fn panel_half_width_m(&self) -> f64 {
        match *self {
            Self::CurvedVariableGapSeam { .. } => 0.075,
            _ => 0.065,
        }
    }

    /// Surface origin `[x, y, z]` in world metres.
    #[must_use]
    pub const fn origin_world_m(&self) -> [f64; 3] {
        match *self {
            Self::TiltedPlaneSeam { origin_world_m, .. }
            | Self::CylindricalFilletSeam { origin_world_m, .. }
            | Self::LapJointSeam { origin_world_m, .. }
            | Self::FilletCornerSeam { origin_world_m, .. }
            | Self::CurvedVariableGapSeam { origin_world_m, .. } => origin_world_m,
        }
    }

    /// Turn about the vertical (deg).
    #[must_use]
    pub const fn yaw_deg(&self) -> f64 {
        match *self {
            Self::TiltedPlaneSeam { yaw_deg, .. }
            | Self::CylindricalFilletSeam { yaw_deg, .. }
            | Self::LapJointSeam { yaw_deg, .. }
            | Self::FilletCornerSeam { yaw_deg, .. }
            | Self::CurvedVariableGapSeam { yaw_deg, .. } => yaw_deg,
        }
    }

    /// The panel's own frame: its origin, turned by its yaw. The tilts are not part of it.
    #[must_use]
    pub fn world_se3_origin(&self) -> Isometry3<f64> {
        Isometry3::from_parts(
            Translation3::from(self.origin_world_m()),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), self.yaw_deg().to_radians()),
        )
    }

    /// Seam arc half-length along `+u` (metres).
    #[must_use]
    pub const fn seam_half_length_m(&self) -> f64 {
        match *self {
            Self::TiltedPlaneSeam {
                seam_half_length_m, ..
            }
            | Self::CylindricalFilletSeam {
                seam_half_length_m, ..
            }
            | Self::LapJointSeam {
                seam_half_length_m, ..
            }
            | Self::FilletCornerSeam {
                seam_half_length_m, ..
            }
            | Self::CurvedVariableGapSeam {
                seam_half_length_m, ..
            } => seam_half_length_m,
        }
    }

    fn variable_gap_params(&self, u: f64) -> (f64, f64, f64, f64) {
        match *self {
            Self::CurvedVariableGapSeam {
                seam_half_length_m,
                lateral_amp_m,
                lateral_wavelength_m,
                groove_depth_min_m,
                groove_depth_max_m,
                groove_half_width_min_m,
                groove_half_width_max_m,
                ..
            } => {
                let half_len = seam_half_length_m.max(0.02);
                let wl = lateral_wavelength_m.max(0.02);
                let k = std::f64::consts::TAU / wl;
                let vc = lateral_amp_m * (k * u).sin();
                let dvc = lateral_amp_m * k * (k * u).cos();
                let s_mod =
                    0.5 * (1.0 - (std::f64::consts::TAU * (u + half_len) / (2.0 * half_len)).cos());
                let depth = groove_depth_min_m + s_mod * (groove_depth_max_m - groove_depth_min_m);
                let hw = groove_half_width_min_m
                    + s_mod * (groove_half_width_max_m - groove_half_width_min_m);
                (vc, dvc, depth, hw)
            }
            _ => (0.0, 0.0, 0.0, 0.005),
        }
    }

    fn profile_offset(&self, u: f64, v: f64) -> f64 {
        match *self {
            Self::TiltedPlaneSeam {
                groove_depth_m,
                groove_half_width_m,
                ..
            }
            | Self::CylindricalFilletSeam {
                groove_depth_m,
                groove_half_width_m,
                ..
            } => {
                let av = v.abs();
                if av >= groove_half_width_m {
                    0.0
                } else {
                    -groove_depth_m * (1.0 - av / groove_half_width_m.max(1e-6))
                }
            }
            Self::LapJointSeam { step_height_m, .. } => {
                const BEVEL_HALF: f64 = 0.0004;
                if v <= -BEVEL_HALF {
                    0.0
                } else if v >= BEVEL_HALF {
                    step_height_m
                } else {
                    step_height_m * ((v + BEVEL_HALF) / (2.0 * BEVEL_HALF))
                }
            }
            Self::FilletCornerSeam { dihedral_deg, .. } => {
                let alpha = (180.0
                    - dihedral_deg.clamp(*Self::DIHEDRAL_DEG.start(), *Self::DIHEDRAL_DEG.end()))
                .to_radians()
                    * 0.5;
                v.abs() * alpha.tan()
            }
            Self::CurvedVariableGapSeam { .. } => {
                let (vc, _, depth, hw) = self.variable_gap_params(u);
                let av = (v - vc).abs();
                if av >= hw {
                    0.0
                } else {
                    -depth * (1.0 - av / hw.max(1e-6))
                }
            }
        }
    }

    fn eval_surface_point_and_normal(
        &self,
        u: f64,
        v: f64,
        include_profile: bool,
    ) -> ([f64; 3], [f64; 3], [f64; 3]) {
        let g = if include_profile {
            self.profile_offset(u, v)
        } else {
            0.0
        };
        match *self {
            Self::TiltedPlaneSeam {
                origin_world_m,
                yaw_deg,
                tilt_x_deg,
                tilt_y_deg,
                ..
            }
            | Self::LapJointSeam {
                origin_world_m,
                yaw_deg,
                tilt_x_deg,
                tilt_y_deg,
                ..
            }
            | Self::FilletCornerSeam {
                origin_world_m,
                yaw_deg,
                tilt_x_deg,
                tilt_y_deg,
                ..
            } => {
                let rot = Rotation3::from_euler_angles(
                    tilt_x_deg.to_radians(),
                    tilt_y_deg.to_radians(),
                    yaw_deg.to_radians(),
                );
                let iso = Isometry3::from_parts(
                    Translation3::new(origin_world_m[0], origin_world_m[1], origin_world_m[2]),
                    UnitQuaternion::from_rotation_matrix(&rot),
                );
                let p = iso * Point3::new(u, v, g);
                let t = rot * Vector3::x();
                let n = rot * Vector3::z();
                ([p.x, p.y, p.z], [t.x, t.y, t.z], [n.x, n.y, n.z])
            }
            Self::CurvedVariableGapSeam {
                origin_world_m,
                yaw_deg,
                tilt_x_deg,
                tilt_y_deg,
                ..
            } => {
                let rot = Rotation3::from_euler_angles(
                    tilt_x_deg.to_radians(),
                    tilt_y_deg.to_radians(),
                    yaw_deg.to_radians(),
                );
                let iso = Isometry3::from_parts(
                    Translation3::new(origin_world_m[0], origin_world_m[1], origin_world_m[2]),
                    UnitQuaternion::from_rotation_matrix(&rot),
                );
                let (vc, dvc, _, _) = self.variable_gap_params(u);
                let v_eval = if include_profile { v } else { vc };
                let p = iso * Point3::new(u, v_eval, g);
                let t = (rot * Vector3::new(1.0, dvc, 0.0)).normalize();
                let n = rot * Vector3::z();
                ([p.x, p.y, p.z], [t.x, t.y, t.z], [n.x, n.y, n.z])
            }
            Self::CylindricalFilletSeam {
                origin_world_m,
                yaw_deg,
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

                let roll =
                    Rotation3::from_euler_angles(roll_deg.to_radians(), 0.0, yaw_deg.to_radians());
                let iso = Isometry3::from_parts(
                    Translation3::new(origin_world_m[0], origin_world_m[1], origin_world_m[2]),
                    UnitQuaternion::from_rotation_matrix(&roll),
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

    /// Signed length of the seam from parameter `u0` to `u1` (metres), negative when `u1 < u0`.
    #[must_use]
    pub fn seam_length_m(&self, u0: f64, u1: f64) -> f64 {
        const SEGMENT_M: f64 = 1e-3;
        let segments = ((u1 - u0).abs() / SEGMENT_M).ceil().max(1.0);
        let point = |i: f64| {
            let u = u0 + (u1 - u0) * i / segments;
            Vector3::from(self.eval_seam(u).point_world_m)
        };
        let length: f64 = (0..segments as usize)
            .map(|i| (point(i as f64 + 1.0) - point(i as f64)).norm())
            .sum();
        length.copysign(u1 - u0)
    }

    /// Find the closest seam Darboux frame `(point, t, n, b)` to an arbitrary 3D world point `p`.
    #[must_use]
    pub fn nearest_seam_frame(&self, world_pt_m: [f64; 3]) -> SeamFrame3D {
        self.eval_seam(self.nearest_seam_parameter(world_pt_m))
    }

    /// Seam parameter `u` (metres) of the seam point closest to a world point.
    #[must_use]
    pub fn nearest_seam_parameter(&self, world_pt_m: [f64; 3]) -> f64 {
        let half_len = self.seam_half_length_m();
        let (mut lo, mut hi) = (-half_len * 1.4, half_len * 1.4);
        let p = Vector3::new(world_pt_m[0], world_pt_m[1], world_pt_m[2]);
        let dist_sq = |u: f64| -> f64 {
            let f = self.eval_seam(u);
            let q = Vector3::new(f.point_world_m[0], f.point_world_m[1], f.point_world_m[2]);
            (q - p).norm_squared()
        };
        // Coarse scan so sinusoidal S-curves never get trapped in a distant local minimum.
        let n_coarse = 16usize;
        let mut best_u = 0.0_f64;
        let mut best_d = f64::INFINITY;
        for k in 0..=n_coarse {
            let u = lo + (hi - lo) * (k as f64 / n_coarse as f64);
            let d = dist_sq(u);
            if d < best_d {
                best_d = d;
                best_u = u;
            }
        }
        let step = (hi - lo) / n_coarse as f64;
        lo = (best_u - step).max(-half_len * 1.4);
        hi = (best_u + step).min(half_len * 1.4);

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
        0.5 * (lo + hi)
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

        let half_v = self.panel_half_width_m();
        let half_u = self.seam_half_length_m().max(0.01);
        let n = n_samples.max(200);
        let n_sub = 8usize;
        let mut pts = Vec::with_capacity(n);

        for i in 0..n {
            let frac = i as f64 / (n - 1) as f64;
            let v = -half_v + 2.0 * half_v * frac;

            let mut bracket = None;
            let mut u_prev = -half_u;
            let mut f_prev = eval_plane_residual(u_prev, v);
            for k in 1..=n_sub {
                let u_curr = -half_u + (2.0 * half_u) * (k as f64 / n_sub as f64);
                let f_curr = eval_plane_residual(u_curr, v);
                if f_prev * f_curr <= 0.0 {
                    bracket = Some((u_prev, f_prev, u_curr));
                    break;
                }
                u_prev = u_curr;
                f_prev = f_curr;
            }
            let Some((mut u_lo, mut f_lo, mut u_hi)) = bracket else {
                continue;
            };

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
                    f_lo = f_mid;
                }
            }
            let u_sol = 0.5 * (u_lo + u_hi);
            let (pw, _, _) = self.eval_surface_point_and_normal(u_sol, v, true);
            let p_world = Point3::new(pw[0], pw[1], pw[2]);
            let p_cam = cam_se3_world * p_world;
            if p_cam.z > 0.05 && (p_cam.y / p_cam.z).abs() <= 0.35 {
                pts.push(p_world);
            }
        }
        pts
    }

    /// Sample a triangulated mesh in the panel's own frame ([`Self::world_se3_origin`]).
    #[must_use]
    pub fn sample_mesh(&self, nu: usize, nv: usize, half_v_m: f64) -> SurfaceMesh3D {
        let nu = nu.max(4);
        let nv_target = nv.max(7);
        let origin_se3_world = self.world_se3_origin().inverse();
        let half_u = self.seam_half_length_m().max(0.01);
        let half_v = half_v_m.max(self.panel_half_width_m());

        let v_profile = |iu: usize, side_n: usize, u: f64| -> Vec<f64> {
            let _ = iu;
            let mut v_vals = Vec::with_capacity(side_n * 2 + 7);
            match *self {
                Self::TiltedPlaneSeam {
                    groove_half_width_m,
                    ..
                }
                | Self::CylindricalFilletSeam {
                    groove_half_width_m,
                    ..
                } => {
                    let hw = groove_half_width_m.clamp(1e-4, half_v * 0.9);
                    for i in 0..side_n {
                        let frac = i as f64 / side_n as f64;
                        v_vals.push(-half_v + (half_v - hw) * frac);
                    }
                    v_vals.extend_from_slice(&[-hw, -0.5 * hw, 0.0, 0.5 * hw, hw]);
                    for i in 1..=side_n {
                        let frac = i as f64 / side_n as f64;
                        v_vals.push(hw + (half_v - hw) * frac);
                    }
                }
                Self::LapJointSeam { .. } => {
                    for i in 0..side_n {
                        let frac = i as f64 / side_n as f64;
                        v_vals.push(-half_v + (half_v - 0.002) * frac);
                    }
                    v_vals.extend_from_slice(&[-0.002, -0.0004, 0.0, 0.0004, 0.002]);
                    for i in 1..=side_n {
                        let frac = i as f64 / side_n as f64;
                        v_vals.push(0.002 + (half_v - 0.002) * frac);
                    }
                }
                Self::FilletCornerSeam { .. } => {
                    for i in 0..=side_n {
                        let frac = i as f64 / (side_n + 1) as f64;
                        v_vals.push(-half_v * (1.0 - frac));
                    }
                    v_vals.push(0.0);
                    for i in 1..=(side_n + 1) {
                        let frac = i as f64 / (side_n + 1) as f64;
                        v_vals.push(half_v * frac);
                    }
                }
                Self::CurvedVariableGapSeam { .. } => {
                    let (vc, _, _, hw) = self.variable_gap_params(u);
                    let vc_clamped = vc.clamp(-half_v * 0.45, half_v * 0.45);
                    let left_span = (half_v + vc_clamped - hw).max(1e-3);
                    let right_span = (half_v - vc_clamped - hw).max(1e-3);
                    for i in 0..side_n {
                        let frac = i as f64 / side_n as f64;
                        v_vals.push(-half_v + left_span * frac);
                    }
                    v_vals.extend_from_slice(&[
                        vc_clamped - hw,
                        vc_clamped - 0.5 * hw,
                        vc_clamped,
                        vc_clamped + 0.5 * hw,
                        vc_clamped + hw,
                    ]);
                    for i in 1..=side_n {
                        let frac = i as f64 / side_n as f64;
                        v_vals.push(vc_clamped + hw + right_span * frac);
                    }
                }
            }
            v_vals
        };

        let side_n = ((nv_target.saturating_sub(5)) / 2).max(2);
        let nv_actual = v_profile(0, side_n, -half_u).len();

        let mut grid_pts: Vec<Vector3<f64>> = Vec::with_capacity(nu * nv_actual);
        let mut positions_local_m = Vec::with_capacity(nu * nv_actual);
        for iu in 0..nu {
            let u = -half_u + (2.0 * half_u) * (iu as f64 / (nu - 1) as f64);
            let v_vals = v_profile(iu, side_n, u);
            for &v in &v_vals {
                let (pw, _, _) = self.eval_surface_point_and_normal(u, v, true);
                let local = (origin_se3_world * Point3::from(pw)).coords;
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
            let above = Point3::from(f.point_world_m) + 0.0005 * Vector3::from(f.normal_world);
            let local = origin_se3_world * above;
            seam_curve_local_m.push([local.x as f32, local.y as f32, local.z as f32]);
        }

        SurfaceMesh3D {
            positions_local_m,
            normals_local,
            indices,
            seam_curve_local_m,
        }
    }
}

/// Optional photometric hazards for tier B laser-stripe rendering: secondary specular ghost
/// stripe and bright weld spatter blobs near the stripe.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct LaserRenderHazards {
    /// Brightness of a second, false stripe: 0 = none, 1 = 150 DN (the true stripe has 208 DN).
    #[serde(default)]
    pub ghost_reflection_strength: f64,
    /// Distance of the false stripe from the true one (px), positive to the right in the image.
    #[serde(default = "default_ghost_offset_px")]
    pub ghost_offset_px: f64,
    /// Number of bright spots of weld spatter near the laser stripe.
    #[serde(default)]
    pub spatter_blob_count: usize,
    /// Peak brightness of spatter blobs (DN, `[0, 255]`).
    #[serde(default = "default_spatter_peak_dn")]
    pub spatter_peak_dn: f64,
}

const fn default_ghost_offset_px() -> f64 {
    18.0
}

const fn default_spatter_peak_dn() -> f64 {
    230.0
}

impl Default for LaserRenderHazards {
    fn default() -> Self {
        Self {
            ghost_reflection_strength: 0.0,
            ghost_offset_px: default_ghost_offset_px(),
            spatter_blob_count: 0,
            spatter_peak_dn: default_spatter_peak_dn(),
        }
    }
}

/// Render a tier B grayscale laser-stripe image by intersecting `true_laser_plane` with
/// `surface` and projecting the 3D stripe into `true_cam`, with configurable ghost reflection
/// and seeded spatter hazards.
#[must_use]
pub fn render_laser_stripe_image_with_hazards(
    surface: &Surface3D,
    world_se3_cam: &Isometry3<f64>,
    true_cam: &CameraCalibration,
    true_laser_plane: &LaserPlaneCalibration,
    noise_std_dn: f64,
    hazards: &LaserRenderHazards,
    rng: &mut DeterministicRng,
) -> Image<u8> {
    let w = true_cam.resolution[0] as usize;
    let h = true_cam.resolution[1] as usize;
    let mut fb = vec![20.0_f64; w * h];

    let Ok(calib_cam) = CalibrationBridge::to_calib_camera(&true_cam.params) else {
        let data = fb.into_iter().map(|v| v as u8).collect();
        return Image::from_vec(w, h, data).expect("valid dims");
    };
    let cam_se3_world = world_se3_cam.inverse();
    let pts_world = surface.intersect_laser_sheet(world_se3_cam, true_laser_plane, 200);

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

    let sigma_px = 1.25_f64;
    let inv_two_sig2 = 0.5 / (sigma_px * sigma_px);
    let ghost_strength = hazards.ghost_reflection_strength.clamp(0.0, 1.0);
    let ghost_sigma_px = 2.0_f64;
    let inv_two_ghost2 = 0.5 / (ghost_sigma_px * ghost_sigma_px);

    let mut row_centers: Vec<Option<f64>> = vec![None; h];
    for (r, slot) in row_centers.iter_mut().enumerate() {
        let vf = r as f64;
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
        *slot = u_center;
        if let Some(uc) = u_center {
            let row_off = r * w;
            let c_min = ((uc - 6.0).floor() as isize).max(0) as usize;
            let c_max = ((uc + 6.0).ceil() as isize).min(w as isize - 1) as usize;
            for c in c_min..=c_max {
                let du = c as f64 - uc;
                fb[row_off + c] += 208.0 * (-du * du * inv_two_sig2).exp();
            }
            if ghost_strength > 1e-4 {
                let ug = uc + hazards.ghost_offset_px;
                let gc_min = ((ug - 8.0).floor() as isize).max(0) as usize;
                let gc_max = ((ug + 8.0).ceil() as isize).min(w as isize - 1) as usize;
                for c in gc_min..=gc_max {
                    let du = c as f64 - ug;
                    fb[row_off + c] += (ghost_strength * 150.0) * (-du * du * inv_two_ghost2).exp();
                }
            }
        }
    }

    if hazards.spatter_blob_count > 0 && !uv_pts.is_empty() {
        let valid_rows: Vec<(usize, f64)> = row_centers
            .iter()
            .enumerate()
            .filter_map(|(r, opt)| opt.map(|u| (r, u)))
            .collect();
        if !valid_rows.is_empty() {
            let peak = hazards.spatter_peak_dn.clamp(0.0, 255.0);
            for b in 0..hazards.spatter_blob_count {
                let pick = ((b * 37 + 13) % valid_rows.len()).min(valid_rows.len() - 1);
                let (r_ref, u_ref) = valid_rows[pick];
                let du_shift = (rng.uniform01() * 2.0 - 1.0) * 34.0;
                let dv_shift = (rng.uniform01() * 2.0 - 1.0) * 10.0;
                let cx = (u_ref + du_shift).clamp(4.0, (w as f64) - 5.0);
                let cy = (r_ref as f64 + dv_shift).clamp(4.0, (h as f64) - 5.0);
                let radius = 2.5 + rng.uniform01() * 3.0;
                let sig = radius * 0.45;
                let inv_2s2 = 0.5 / (sig * sig);
                let rx0 = ((cx - radius * 2.0).floor() as isize).max(0) as usize;
                let rx1 = ((cx + radius * 2.0).ceil() as isize).min(w as isize - 1) as usize;
                let ry0 = ((cy - radius * 2.0).floor() as isize).max(0) as usize;
                let ry1 = ((cy + radius * 2.0).ceil() as isize).min(h as isize - 1) as usize;
                for ry in ry0..=ry1 {
                    for rx in rx0..=rx1 {
                        let d2 = (rx as f64 - cx).powi(2) + (ry as f64 - cy).powi(2);
                        let add = peak * (-d2 * inv_2s2).exp();
                        fb[ry * w + rx] = fb[ry * w + rx].max(20.0 + add);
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
    render_surface_mesh_image(
        surface,
        world_se3_cam,
        true_cam,
        world_se3_eih,
        true_laser_plane,
        false,
        noise_std_dn,
        rng,
    )
}

/// Render a passive stereo grayscale view of a 3D [`Surface3D`] panel with deterministic
/// world-anchored surface micro-texture (no laser stripe) for passive stereo matching.
#[must_use]
pub fn render_surface_stereo_view(
    surface: &Surface3D,
    world_se3_cam: &Isometry3<f64>,
    true_cam: &CameraCalibration,
    noise_std_dn: f64,
    rng: &mut DeterministicRng,
) -> Image<u8> {
    render_surface_mesh_image(
        surface,
        world_se3_cam,
        true_cam,
        None,
        None,
        true,
        noise_std_dn,
        rng,
    )
}

#[allow(clippy::too_many_arguments)]
fn render_surface_mesh_image(
    surface: &Surface3D,
    world_se3_cam: &Isometry3<f64>,
    true_cam: &CameraCalibration,
    world_se3_eih: Option<&Isometry3<f64>>,
    true_laser_plane: Option<&LaserPlaneCalibration>,
    textured_stereo: bool,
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
    let world_se3_origin = surface.world_se3_origin();
    let mesh = surface.sample_mesh(40, 49, surface.panel_half_width_m());
    // The light hangs over the panel and turns with it.
    let light_dir = world_se3_origin.rotation * Vector3::new(0.12, -0.18, 0.98).normalize();

    let mut proj: Vec<Option<[f64; 3]>> = Vec::with_capacity(mesh.positions_local_m.len());
    let mut world_pts: Vec<Vector3<f64>> = Vec::with_capacity(mesh.positions_local_m.len());
    for p in &mesh.positions_local_m {
        let pw = world_se3_origin * Point3::from(p.map(f64::from));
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

        let min_x_i = (p0[0].min(p1[0]).min(p2[0]).floor() as isize).max(0);
        let max_x_i = (p0[0].max(p1[0]).max(p2[0]).ceil() as isize).min(w as isize - 1);
        let min_y_i = (p0[1].min(p1[1]).min(p2[1]).floor() as isize).max(0);
        let max_y_i = (p0[1].max(p1[1]).max(p2[1]).ceil() as isize).min(h as isize - 1);
        if max_x_i < min_x_i || max_y_i < min_y_i {
            continue;
        }
        let (min_x, max_x) = (min_x_i as usize, max_x_i as usize);
        let (min_y, max_y) = (min_y_i as usize, max_y_i as usize);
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
                        fb[idx] = if textured_stereo {
                            let at =
                                |i: usize| Vector3::from(mesh.positions_local_m[i].map(f64::from));
                            let p = (at(i0) * w0 + at(i1) * w1 + at(i2) * w2) * inv;
                            let xm = p.x * 1000.0;
                            let ym = p.y * 1000.0;
                            let micro = 12.0
                                * (std::f64::consts::TAU * 0.16 * xm).sin()
                                * (std::f64::consts::TAU * 0.13 * ym).cos()
                                + 6.0 * (std::f64::consts::TAU * 0.08 * (xm - ym)).sin();
                            (shade + micro).clamp(55.0, 230.0)
                        } else {
                            shade
                        };
                    }
                }
            }
        }
    }

    if let (Some(eih_pose), Some(laser_plane)) = (world_se3_eih, true_laser_plane) {
        let stripe_world = surface.intersect_laser_sheet(eih_pose, laser_plane, 200);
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
                            fb[idx] = fb[idx].max(245.0);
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
            yaw_deg: 0.0,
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
        let cell = Workcell::nominal(crate::Cell::built_in()).expect("workcell");
        let true_cal = cell.true_calibration().inner();
        let origin = cell.table_centre_world_m();
        let surf = Surface3D::TiltedPlaneSeam {
            origin_world_m: [origin[0], origin[1], origin[2] + 0.015],
            yaw_deg: 0.0,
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
        let rot = UnitQuaternion::from_euler_angles(std::f64::consts::PI, 0.0, 0.0);
        let eih_pose = Isometry3::from_parts(Translation3::from(cam_pos), rot);
        let mut rng = DeterministicRng::new(42);
        let img = render_surface_overhead_image(
            &surf,
            &true_cal.external_camera().unwrap().parent_se3_camera,
            true_cal.external_camera().unwrap(),
            Some(&eih_pose),
            true_cal.laser_plane.as_ref(),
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

    #[test]
    fn lap_fillet_and_variable_gap_surfaces_intersect_and_mesh_cleanly() {
        let cell = Workcell::nominal(crate::Cell::built_in()).expect("workcell");
        let true_cal = cell.true_calibration().inner();
        let origin = cell.table_centre_world_m();

        let surfaces = vec![
            Surface3D::LapJointSeam {
                origin_world_m: [origin[0], origin[1], origin[2] + 0.015],
                yaw_deg: 0.0,
                tilt_x_deg: 6.0,
                tilt_y_deg: -7.0,
                seam_half_length_m: 0.14,
                step_height_m: 0.004,
            },
            Surface3D::FilletCornerSeam {
                origin_world_m: [origin[0], origin[1], origin[2] + 0.015],
                yaw_deg: 0.0,
                tilt_x_deg: 5.0,
                tilt_y_deg: -6.0,
                seam_half_length_m: 0.14,
                dihedral_deg: 100.0,
            },
            Surface3D::CurvedVariableGapSeam {
                origin_world_m: [origin[0], origin[1], origin[2] + 0.015],
                yaw_deg: 0.0,
                tilt_x_deg: 7.0,
                tilt_y_deg: -8.0,
                seam_half_length_m: 0.14,
                lateral_amp_m: 0.018,
                lateral_wavelength_m: 0.16,
                groove_depth_min_m: 0.0022,
                groove_depth_max_m: 0.0050,
                groove_half_width_min_m: 0.0040,
                groove_half_width_max_m: 0.0085,
            },
        ];

        for surf in &surfaces {
            let mesh = surf.sample_mesh(28, 37, surf.panel_half_width_m());
            assert!(!mesh.positions_local_m.is_empty());
            assert_eq!(mesh.positions_local_m.len(), mesh.normals_local.len());
            assert_eq!(mesh.seam_curve_local_m.len(), 28);

            let f0 = surf.eval_seam(0.0);
            let n0 = Vector3::from_row_slice(&f0.normal_world);
            let p0 = Vector3::from_row_slice(&f0.point_world_m);
            let cam_pos = p0 + n0 * 0.35;
            let rot = UnitQuaternion::from_euler_angles(std::f64::consts::PI, 0.0, 0.0);
            let eih_pose = Isometry3::from_parts(Translation3::from(cam_pos), rot);
            let hits = surf.intersect_laser_sheet(&eih_pose, &true_cal.laser_plane.unwrap(), 160);
            assert!(
                hits.len() > 80,
                "expected >80 stripe hits for {:?}, got {}",
                surf.joint_kind(),
                hits.len()
            );

            // Moving well off the panel yields empty laser hits.
            let off_pose =
                Isometry3::from_parts(Translation3::from(p0 + Vector3::new(0.0, 0.25, 0.35)), rot);
            assert!(
                surf.intersect_laser_sheet(&off_pose, &true_cal.laser_plane.unwrap(), 120)
                    .is_empty(),
                "expected off-panel laser sheet to return zero hits"
            );

            // Hazards render without panic and inject bright pixels.
            let mut rng = DeterministicRng::new(9);
            let hazards = LaserRenderHazards {
                ghost_reflection_strength: 0.55,
                ghost_offset_px: 18.0,
                spatter_blob_count: 6,
                spatter_peak_dn: 230.0,
            };
            let img = render_laser_stripe_image_with_hazards(
                surf,
                &eih_pose,
                true_cal.wrist_camera().unwrap(),
                &true_cal.laser_plane.unwrap(),
                2.0,
                &hazards,
                &mut rng,
            );
            assert!(img.data().iter().filter(|&&v| v > 150).count() > 50);
        }
    }

    #[test]
    fn passive_surface_stereo_view_renders_deterministically_with_parallax() {
        let cell = Workcell::nominal(crate::Cell::built_in()).unwrap();
        let poses = cell.resolve_true_poses(cell.home_q());
        let wrist_stereo = cell.true_calibration().inner().wrist_stereo().unwrap();
        let origin = cell.table_centre_world_m();
        let surf = Surface3D::TiltedPlaneSeam {
            origin_world_m: [origin[0], origin[1], origin[2] + 0.020],
            yaw_deg: 0.0,
            tilt_x_deg: 8.0,
            tilt_y_deg: -7.0,
            seam_half_length_m: 0.14,
            groove_depth_m: 0.0035,
            groove_half_width_m: 0.0055,
        };
        let mut rng_a = DeterministicRng::new(33);
        let mut rng_b = DeterministicRng::new(33);
        let img_l = render_surface_stereo_view(
            &surf,
            &poses.world_se3_cam_eih_stereo.unwrap().0,
            &wrist_stereo.left,
            1.5,
            &mut rng_a,
        );
        let img_l_dup = render_surface_stereo_view(
            &surf,
            &poses.world_se3_cam_eih_stereo.unwrap().0,
            &wrist_stereo.left,
            1.5,
            &mut rng_b,
        );
        assert_eq!(img_l.data(), img_l_dup.data());

        let mut rng_r = DeterministicRng::new(33);
        let img_r = render_surface_stereo_view(
            &surf,
            &poses.world_se3_cam_eih_stereo.unwrap().1,
            &wrist_stereo.right,
            1.5,
            &mut rng_r,
        );
        assert_ne!(img_l.data(), img_r.data());
        assert!(img_l.data().iter().filter(|&&v| v > 70).count() > 2000);
    }

    /// A yaw turns the panel about the vertical through its origin and changes nothing else.
    #[test]
    fn a_yaw_turns_every_kind_of_panel_as_a_whole() {
        let origin_world_m = [0.3, -0.2, 0.1];
        let panels = |yaw_deg| {
            let (tilt_x_deg, tilt_y_deg, seam_half_length_m) = (6.0, -8.0, 0.14);
            let (groove_depth_m, groove_half_width_m) = (0.0035, 0.0055);
            [
                Surface3D::TiltedPlaneSeam {
                    origin_world_m,
                    yaw_deg,
                    tilt_x_deg,
                    tilt_y_deg,
                    seam_half_length_m,
                    groove_depth_m,
                    groove_half_width_m,
                },
                Surface3D::CylindricalFilletSeam {
                    origin_world_m,
                    yaw_deg,
                    radius_m: 0.28,
                    roll_deg: 8.0,
                    seam_half_length_m,
                    groove_depth_m,
                    groove_half_width_m,
                },
                Surface3D::LapJointSeam {
                    origin_world_m,
                    yaw_deg,
                    tilt_x_deg,
                    tilt_y_deg,
                    seam_half_length_m,
                    step_height_m: 0.004,
                },
                Surface3D::FilletCornerSeam {
                    origin_world_m,
                    yaw_deg,
                    tilt_x_deg,
                    tilt_y_deg,
                    seam_half_length_m,
                    dihedral_deg: 100.0,
                },
                Surface3D::CurvedVariableGapSeam {
                    origin_world_m,
                    yaw_deg,
                    tilt_x_deg,
                    tilt_y_deg,
                    seam_half_length_m,
                    lateral_amp_m: 0.012,
                    lateral_wavelength_m: 0.24,
                    groove_depth_min_m: 0.002,
                    groove_depth_max_m: 0.0048,
                    groove_half_width_min_m: 0.0038,
                    groove_half_width_max_m: 0.008,
                },
            ]
        };
        for (straight, turned) in panels(0.0).iter().zip(&panels(37.0)) {
            let turn = turned.world_se3_origin() * straight.world_se3_origin().inverse();
            assert!((turn.rotation.angle().to_degrees() - 37.0).abs() < 1e-9);
            for u in [-0.1, 0.0, 0.07] {
                let (a, b) = (straight.eval_seam(u), turned.eval_seam(u));
                let there = turn * Point3::from(a.point_world_m);
                assert!((there - Point3::from(b.point_world_m)).norm() < 1e-12);
                for (from, to) in [
                    (a.tangent_world, b.tangent_world),
                    (a.normal_world, b.normal_world),
                    (a.binormal_world, b.binormal_world),
                ] {
                    assert!((turn * Vector3::from(from) - Vector3::from(to)).norm() < 1e-12);
                }
            }
            // The mesh is stated in the panel's own frame.
            let meshes = [straight, turned].map(|s| s.sample_mesh(8, 15, 0.065));
            let points = meshes[0].positions_local_m.iter();
            for (p, q) in points.zip(&meshes[1].positions_local_m) {
                assert!(p.iter().zip(q).all(|(p, q)| (p - q).abs() < 1e-6));
            }
        }
    }
}
