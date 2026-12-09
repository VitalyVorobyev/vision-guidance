//! G8: a static (eye-to-hand) camera measures a 3D part on the table and guides the robot's
//! tool to a pose relative to it, while the robot hides the part ([ADR 0018]).
//!
//! [`StaticCameraSpec`] turns an object-follow run (`ObjectFollowSpec::static_camera`) into a
//! static-camera run: the image comes from a camera fixed on the cell instead of the wrist,
//! the robot arm and a held plate are drawn into it from the **true** joints, and perception
//! predicts where they are from the **measured** joints, the nominal robot model and the
//! **assumed** camera calibration ([`predicted_occluders`]). The pose measured in the camera
//! frame goes to the world through the assumed extrinsics, through the SE(3) filter, and the
//! follower drives a tool frame (`tool0_se3_tool`) to `T̂_object · object_se3_tool`.
//!
//! [ADR 0018]: ../../../docs/dev/adr/0018-static-camera-guidance-and-predicted-occlusion.md

use nalgebra::{Isometry3, Matrix3, Matrix6, Point3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::{OccluderBox, OccluderCapsule, Occluders};
use vg_sim::{
    CalibrationMismatch, ExternalCameraOverride, HeldPlateSpec, OccluderSurface, Workcell,
    default_camera_params, look_at, robot_occluders,
};

/// A pose given as a translation (mm) and roll, pitch, yaw (deg; `Rz(yaw)·Ry(pitch)·Rx(roll)`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PoseMmDeg {
    /// Translation (mm).
    pub xyz_mm: [f64; 3],
    /// Roll, pitch, yaw (deg).
    pub rpy_deg: [f64; 3],
}

impl PoseMmDeg {
    /// The pose as an isometry (metres).
    #[must_use]
    pub fn isometry(&self) -> Isometry3<f64> {
        let [x, y, z] = self.xyz_mm.map(|v| v * 1e-3);
        let [r, p, w] = self.rpy_deg.map(f64::to_radians);
        Isometry3::from_parts(
            Translation3::new(x, y, z),
            UnitQuaternion::from_euler_angles(r, p, w),
        )
    }

    fn is_finite(&self) -> bool {
        self.xyz_mm
            .iter()
            .chain(&self.rpy_deg)
            .all(|v| v.is_finite())
    }
}

/// A flat plate (a calibration target, say) held at a fixed pose on the flange.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct HeldToolSpec {
    /// Half extents along the plate's X, Y, Z (mm).
    pub half_extents_mm: [f64; 3],
    /// Pose of the plate centre in `tool0`.
    pub tool0_se3_plate: PoseMmDeg,
}

impl Default for HeldToolSpec {
    fn default() -> Self {
        Self {
            half_extents_mm: [100.0, 80.0, 3.0],
            tool0_se3_plate: PoseMmDeg {
                xyz_mm: [0.0, 0.0, 3.0],
                rpy_deg: [0.0; 3],
            },
        }
    }
}

/// How perception predicts and masks the robot in the static view.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct OcclusionMaskSpec {
    /// Predict the robot occluders and mask the tracker's samples behind them (`false`: the
    /// tracker sees the arm and the plate as unexplained edges, an ablation).
    pub predict: bool,
    /// Metric growth of every predicted occluder (mm): camera-position, plate-mount and
    /// kinematic error.
    pub margin_mm: f64,
    /// Image-space growth (px): at least the tracker's first normal-search radius (a sample
    /// near the occluder outline would otherwise lock onto the occluder's edge) plus a
    /// camera-orientation error.
    pub margin_px: f64,
    /// Below this unmasked share of the visible samples the capture is blind.
    pub min_visible_fraction: f64,
}

impl Default for OcclusionMaskSpec {
    fn default() -> Self {
        Self {
            predict: true,
            margin_mm: 5.0,
            margin_px: 24.0,
            min_visible_fraction: 0.4,
        }
    }
}

/// Pre-registered gates of a static-camera run (all optional).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct StaticGates {
    /// Measured object position error at the last visible frame (mm).
    pub max_object_pos_mm: Option<f64>,
    /// Measured object rotation error at the last visible frame (deg).
    pub max_object_rot_deg: Option<f64>,
    /// Final position error of the controlled tool frame to the true goal (mm).
    pub max_final_tool_mm: Option<f64>,
    /// Final rotation error of the controlled tool frame (deg).
    pub max_final_tool_deg: Option<f64>,
    /// The object must be hidden by the robot at the end (the last capture blind).
    pub require_hidden_at_end: bool,
}

/// A static (eye-to-hand) camera and the tool goal of a G8 run (ADR 0018).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct StaticCameraSpec {
    /// Aim point of the camera in the table frame (mm; `z` above the table's work plane).
    pub aim_mm: [f64; 3],
    /// Camera azimuth about the table `+Z`, from the table `+X` (deg).
    pub azimuth_deg: f64,
    /// Camera elevation above the table plane (deg, 90 = straight down).
    pub elevation_deg: f64,
    /// Distance from the camera to the aim point (m).
    pub range_m: f64,
    /// Image size (px).
    pub resolution: [u32; 2],
    /// Focal length (px; the cell's mild Brown–Conrady distortion is kept).
    pub focal_px: f64,
    /// Half extent of the cold-start search on the support plane around the aim point (mm):
    /// the camera's working area, task knowledge.
    pub search_half_extent_mm: f64,
    /// Scale the tracker's metric-meaning thresholds to this camera's image scale
    /// (`ObjectTrackerConfig::for_image_scale` at the aim point).
    pub scale_thresholds: bool,
    /// Drive the tool to the goal (`false`: the robot stays parked; measurement only).
    pub guide: bool,
    /// The controlled tool frame in `tool0` (assumed).
    pub tool0_se3_tool: PoseMmDeg,
    /// Goal of the controlled tool frame in the object frame.
    pub object_se3_tool: PoseMmDeg,
    /// A plate held on the flange, drawn and predicted as an occluder.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub held_tool: Option<HeldToolSpec>,
    /// Eye-to-hand calibration error: true camera = assumed camera moved by this translation
    /// along its own axes (mm) ...
    pub ext_mismatch_mm: [f64; 3],
    /// ... and this rotation vector in its own frame (deg).
    pub ext_mismatch_deg: [f64; 3],
    /// Parked start joints (rad); empty = [`G8_PARKED_Q`].
    pub start_q: Vec<f64>,
    /// Occluder prediction and masking.
    pub mask: OcclusionMaskSpec,
    /// Declared 1σ of the eye-to-hand calibration, translation per camera axis (mm). It is
    /// what repeated frames of a static scene cannot average out, so it is added to the
    /// reported covariance of the measured object pose (propagated through the lever arm from
    /// the camera to the part), never fused (ADR 0018).
    pub ext_sigma_mm: f64,
    /// Declared 1σ of the eye-to-hand calibration, rotation per camera axis (deg).
    pub ext_sigma_deg: f64,
    /// Gates.
    pub gates: StaticGates,
}

/// Parked joints of the G8 presets: the default posture turned 1.1 rad about the base, the
/// tool 0.39 m above the table and clear of the static camera's view of the part.
pub const G8_PARKED_Q: [f64; 6] = [
    1.1,
    -std::f64::consts::FRAC_PI_2,
    std::f64::consts::FRAC_PI_2,
    -std::f64::consts::FRAC_PI_2,
    -std::f64::consts::FRAC_PI_2,
    0.0,
];

impl Default for StaticCameraSpec {
    fn default() -> Self {
        Self {
            aim_mm: [0.0, 0.0, 40.0],
            azimuth_deg: 180.0,
            elevation_deg: 70.0,
            range_m: 0.85,
            resolution: [1920, 1200],
            focal_px: 2730.0,
            search_half_extent_mm: 70.0,
            scale_thresholds: true,
            guide: true,
            tool0_se3_tool: PoseMmDeg::default(),
            object_se3_tool: PoseMmDeg {
                xyz_mm: [0.0, 0.0, 120.0],
                rpy_deg: [180.0, 0.0, 0.0],
            },
            held_tool: None,
            ext_mismatch_mm: [0.0; 3],
            ext_mismatch_deg: [0.0; 3],
            start_q: Vec::new(),
            mask: OcclusionMaskSpec::default(),
            ext_sigma_mm: 0.3,
            ext_sigma_deg: 0.02,
            gates: StaticGates::default(),
        }
    }
}

impl StaticCameraSpec {
    /// Assumed camera pose in the assumed table frame.
    #[must_use]
    pub fn table_se3_camera(&self) -> Isometry3<f64> {
        let target = Point3::from(self.aim_mm.map(|v| v * 1e-3));
        let (e, a) = (
            self.elevation_deg.to_radians(),
            self.azimuth_deg.to_radians(),
        );
        let dir = Vector3::new(e.cos() * a.cos(), e.cos() * a.sin(), e.sin());
        // Image +X along +Z × dir: the far side of the table is up in the image.
        let right = Vector3::z()
            .cross(&dir)
            .try_normalize(1e-9)
            .unwrap_or_else(Vector3::y);
        look_at(&(target + dir * self.range_m), &target, &right)
    }

    /// Image scale at the aim point (px per mm).
    #[must_use]
    pub fn px_per_mm(&self) -> f64 {
        self.focal_px / (self.range_m * 1e3)
    }

    /// The cell's external camera replaced by this one.
    #[must_use]
    pub fn external_override(&self) -> ExternalCameraOverride {
        ExternalCameraOverride {
            params: default_camera_params(self.focal_px, self.resolution),
            resolution: self.resolution,
            table_se3_camera: self.table_se3_camera(),
        }
    }

    /// `base` with this spec's eye-to-hand error.
    #[must_use]
    pub fn calibration_mismatch(&self, base: &CalibrationMismatch) -> CalibrationMismatch {
        CalibrationMismatch {
            ext_d_mm: self.ext_mismatch_mm,
            ext_drot_deg: self.ext_mismatch_deg,
            ..*base
        }
    }

    /// The held plate for the renderer and the occluder prediction.
    #[must_use]
    pub fn plate(&self) -> Option<HeldPlateSpec> {
        self.held_tool.map(|h| HeldPlateSpec {
            half_extents_m: h.half_extents_mm.map(|v| v * 1e-3),
            tool0_se3_plate: h.tool0_se3_plate.isometry(),
            surface: OccluderSurface::TARGET_PLATE,
        })
    }

    /// Parked start joints.
    #[must_use]
    pub fn start_joints(&self) -> Vec<f64> {
        if self.start_q.is_empty() {
            G8_PARKED_Q.to_vec()
        } else {
            self.start_q.clone()
        }
    }

    /// Bounds check (messages for `ScenarioConfig::validate`).
    #[must_use]
    pub fn validation_errors(&self) -> Vec<String> {
        let mut e = Vec::new();
        let mut check = |ok: bool, msg: &str| {
            if !ok {
                e.push(format!("object_follow.static_camera: {msg}"));
            }
        };
        check(
            self.aim_mm
                .iter()
                .all(|v| v.is_finite() && v.abs() <= 400.0),
            "aim_mm within ±400 mm",
        );
        check(
            self.azimuth_deg.is_finite() && (-360.0..=360.0).contains(&self.azimuth_deg),
            "azimuth_deg within [-360, 360]",
        );
        check(
            (30.0..=90.0).contains(&self.elevation_deg),
            "elevation_deg within [30, 90]",
        );
        check(
            (0.3..=1.5).contains(&self.range_m),
            "range_m within [0.3, 1.5]",
        );
        check(
            self.resolution.iter().all(|r| (64..=4096).contains(r)),
            "resolution within 64..4096 px per side",
        );
        check(
            (200.0..=10_000.0).contains(&self.focal_px),
            "focal_px within [200, 10000]",
        );
        check(
            (5.0..=200.0).contains(&self.search_half_extent_mm),
            "search_half_extent_mm within [5, 200]",
        );
        check(
            self.tool0_se3_tool.is_finite() && self.object_se3_tool.is_finite(),
            "tool poses must be finite",
        );
        check(
            self.held_tool.is_none_or(|h| {
                h.half_extents_mm.iter().all(|v| (0.5..=300.0).contains(v))
                    && h.tool0_se3_plate.is_finite()
            }),
            "held_tool half extents within [0.5, 300] mm",
        );
        check(
            self.ext_mismatch_mm.iter().all(|v| v.abs() <= 50.0)
                && self.ext_mismatch_deg.iter().all(|v| v.abs() <= 5.0),
            "ext_mismatch within ±50 mm / ±5 deg",
        );
        check(
            self.start_q.is_empty() || self.start_q.len() == 6,
            "start_q needs 6 joints or none",
        );
        check(
            self.start_q
                .iter()
                .all(|q| q.is_finite() && q.abs() <= 2.0 * std::f64::consts::TAU),
            "start_q within ±4π",
        );
        check(
            self.mask.margin_mm.is_finite()
                && (0.0..=100.0).contains(&self.mask.margin_mm)
                && (0.0..=200.0).contains(&self.mask.margin_px)
                && (0.0..=1.0).contains(&self.mask.min_visible_fraction),
            "mask margins within [0, 100] mm, [0, 200] px; min_visible_fraction within [0, 1]",
        );
        check(
            (0.0..=10.0).contains(&self.ext_sigma_mm) && (0.0..=5.0).contains(&self.ext_sigma_deg),
            "ext_sigma within [0, 10] mm and [0, 5] deg",
        );
        e
    }

    /// Covariance the declared calibration uncertainty adds to an object pose measured at
    /// `world_p_object` through the camera at `world_se3_camera` (world frame, `[δp; δθ]`).
    ///
    /// With the true camera at `assumed · Δ`, `Δ = (t_c, δθ_c)` in the camera frame, the
    /// measured object is moved by `δp = −R·t_c + [r]×·δθ_w` and turned by `−δθ_w`, where
    /// `δθ_w = R·δθ_c` and `r` is the object position relative to the camera. Isotropic
    /// `t_c ~ N(0, σ_t²I)`, `δθ_c ~ N(0, σ_r²I)` give `Σ_pp = σ_t²I + σ_r²[r]×[r]×ᵀ`,
    /// `Σ_pθ = −σ_r²[r]×`, `Σ_θθ = σ_r²I`.
    #[must_use]
    pub fn systematic_covariance(
        &self,
        world_se3_camera: &Isometry3<f64>,
        world_p_object: &nalgebra::Vector3<f64>,
    ) -> Matrix6<f64> {
        let st = (self.ext_sigma_mm * 1e-3).powi(2);
        let sr = self.ext_sigma_deg.to_radians().powi(2);
        let rx = (world_p_object - world_se3_camera.translation.vector).cross_matrix();
        let mut c = Matrix6::zeros();
        c.fixed_view_mut::<3, 3>(0, 0)
            .copy_from(&(Matrix3::identity() * st + rx * rx.transpose() * sr));
        c.fixed_view_mut::<3, 3>(0, 3).copy_from(&(-rx * sr));
        c.fixed_view_mut::<3, 3>(3, 0)
            .copy_from(&(-rx * sr).transpose());
        c.fixed_view_mut::<3, 3>(3, 3)
            .copy_from(&(Matrix3::identity() * sr));
        c
    }
}

/// The robot as perception predicts it in the camera frame: the UR5e link capsules and the
/// held plate at the **measured** joints `q_measured` through the nominal robot model, mapped
/// into the camera frame through the **assumed** `world_se3_camera`. No true pose enters.
#[must_use]
pub fn predicted_occluders(
    cell: &Workcell,
    q_measured: &[f64],
    plate: Option<&HeldPlateSpec>,
    assumed_world_se3_camera: &Isometry3<f64>,
) -> Occluders {
    let robot = robot_occluders(cell, q_measured, plate);
    let world = Occluders {
        capsules: robot
            .capsules
            .iter()
            .map(|c| OccluderCapsule {
                a: c.a_world,
                b: c.b_world,
                radius_m: c.radius_m,
            })
            .collect(),
        boxes: robot
            .held_box
            .iter()
            .map(|b| OccluderBox {
                frame_se3_box: b.world_se3_box,
                half_extents_m: b.half_extents_m,
            })
            .collect(),
    };
    world.transformed(&assumed_world_se3_camera.inverse())
}

/// Error of an estimated object pose against the truth, in the object frame, modulo the
/// model symmetry (the copy with the smallest rotation error).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ObjectFrameError {
    /// Time of the estimate (s).
    pub t_s: f64,
    /// Position error of the object origin (mm).
    pub pos_mm: f64,
    /// Total rotation error (deg).
    pub rot_deg: f64,
    /// Angle between the true and estimated object `+Z` axes (deg).
    pub tilt_deg: f64,
    /// Rotation about the object `+Z` axis after the tilt is removed (deg, signed).
    pub yaw_deg: f64,
    /// Reported 1σ of the position, filter plus declared systematic, per world axis (mm).
    pub sigma_pos_mm: [f64; 3],
    /// Position-block NEES (3 DoF) with the reported covariance.
    pub nees_pos: Option<f64>,
    /// Full 6-DoF NEES with the reported covariance.
    pub nees_6: Option<f64>,
}

/// [`ObjectFrameError`] of `est` (with its reported world covariance `cov`) against `truth`.
#[must_use]
pub fn object_frame_error(
    t_s: f64,
    est: &Isometry3<f64>,
    cov: &Matrix6<f64>,
    truth: &Isometry3<f64>,
    symmetry: &[Isometry3<f64>],
) -> ObjectFrameError {
    let identity = [Isometry3::identity()];
    let syms = if symmetry.is_empty() {
        &identity[..]
    } else {
        symmetry
    };
    let mut best: Option<(f64, Isometry3<f64>)> = None;
    for s in syms {
        let t = truth * s;
        let d = (t.rotation * est.rotation.inverse()).angle();
        if best.is_none_or(|(bd, _)| d < bd) {
            best = Some((d, t));
        }
    }
    let (_, t) = best.expect("at least one symmetry copy");
    let dp = t.translation.vector - est.translation.vector;
    let dth = (t.rotation * est.rotation.inverse()).scaled_axis();
    // Object-frame relative rotation est⁻¹·true, split into a swing (tilt) and a twist about Z.
    let rel = est.rotation.inverse() * t.rotation;
    let z_true = rel * Vector3::z();
    let tilt = z_true.z.clamp(-1.0, 1.0).acos();
    let q = rel.quaternion();
    let yaw = 2.0 * q.k.atan2(q.w);
    let yaw = (yaw + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
    let sigma = |i: usize| cov[(i, i)].max(0.0).sqrt() * 1e3;
    let p3: Matrix3<f64> = cov.fixed_view::<3, 3>(0, 0).into_owned();
    let nees_pos = p3
        .try_inverse()
        .map(|inv| (dp.transpose() * inv * dp)[(0, 0)]);
    let e6 = nalgebra::Vector6::new(dp.x, dp.y, dp.z, dth.x, dth.y, dth.z);
    let nees_6 = cov
        .try_inverse()
        .map(|inv| (e6.transpose() * inv * e6)[(0, 0)]);
    ObjectFrameError {
        t_s,
        pos_mm: dp.norm() * 1e3,
        rot_deg: dth.norm().to_degrees(),
        tilt_deg: tilt.to_degrees(),
        yaw_deg: yaw.to_degrees(),
        sigma_pos_mm: [sigma(0), sigma(1), sigma(2)],
        nees_pos,
        nees_6,
    }
}

/// The first cold-start detection of a static-camera run, scored against the truth.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct StaticColdStart {
    /// The detector called it ambiguous (or found nothing).
    pub ambiguous: bool,
    /// Error of its best hypothesis (mm), if any.
    pub pos_mm: Option<f64>,
    /// Error of its best hypothesis (deg), if any.
    pub rot_deg: Option<f64>,
}

/// Truth-side report of a static-camera run (evaluation only).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct StaticGuideReport {
    /// Image size (px).
    pub resolution: [u32; 2],
    /// Focal length (px).
    pub focal_px: f64,
    /// Image scale at the aim point (px/mm).
    pub px_per_mm: f64,
    /// Range to the aim point (m).
    pub range_m: f64,
    /// Elevation (deg).
    pub elevation_deg: f64,
    /// Azimuth (deg).
    pub azimuth_deg: f64,
    /// Assumed camera pose (world) — what perception and control use.
    pub assumed_world_se3_camera: Isometry3<f64>,
    /// True camera pose (world) — what rendered the image.
    pub true_world_se3_camera: Isometry3<f64>,
    /// The controlled tool frame in `tool0`.
    pub tool0_se3_tool: Isometry3<f64>,
    /// Goal of the tool frame in the object frame.
    pub object_se3_tool: Isometry3<f64>,
    /// Held plate half extents (mm), if a plate is held.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plate_half_extents_mm: Option<[f64; 3]>,
    /// Held plate pose in `tool0`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool0_se3_plate: Option<Isometry3<f64>>,
    /// The tool was guided (`false`: measurement only).
    pub guide: bool,
    /// First cold start.
    pub cold_start: Option<StaticColdStart>,
    /// Measured object pose error at the last fused (visible) frame.
    pub measured: Option<ObjectFrameError>,
    /// Time of the last fused frame (s).
    pub last_visible_s: Option<f64>,
    /// Captures after lock-on.
    pub captures_after_lock: usize,
    /// Of those, captures the robot made blind.
    pub blind_after_lock: usize,
    /// `blind_after_lock / captures_after_lock`.
    pub blind_fraction: f64,
    /// The last capture was blind (the part hidden by the robot at the end).
    pub hidden_at_end: bool,
    /// Final position error of the controlled tool frame to the true goal (mm).
    pub final_tool_mm: f64,
    /// Final rotation error (deg).
    pub final_tool_deg: f64,
    /// Static gate failures (empty = pass).
    pub failure_reasons: Vec<String>,
}

impl StaticGuideReport {
    /// Static-camera gate failures.
    #[must_use]
    pub fn gate_failures(&self, g: &StaticGates) -> Vec<String> {
        let mut out = Vec::new();
        if let Some(m) = g.max_object_pos_mm {
            match &self.measured {
                Some(e) if e.pos_mm > m => out.push(format!(
                    "measured object position error {:.2} mm > {m} mm",
                    e.pos_mm
                )),
                None => out.push("object never measured".to_owned()),
                _ => {}
            }
        }
        if let (Some(m), Some(e)) = (g.max_object_rot_deg, &self.measured)
            && e.rot_deg > m
        {
            out.push(format!(
                "measured object rotation error {:.2}° > {m}°",
                e.rot_deg
            ));
        }
        if let Some(m) = g.max_final_tool_mm
            && self.final_tool_mm > m
        {
            out.push(format!(
                "final tool error {:.2} mm > {m} mm",
                self.final_tool_mm
            ));
        }
        if let Some(m) = g.max_final_tool_deg
            && self.final_tool_deg > m
        {
            out.push(format!(
                "final tool error {:.2}° > {m}°",
                self.final_tool_deg
            ));
        }
        if g.require_hidden_at_end && !self.hidden_at_end {
            out.push("the part was still visible at the end".to_owned());
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn object_frame_error_splits_tilt_and_yaw() {
        let truth = Isometry3::from_parts(
            Translation3::new(0.1, 0.2, 0.3),
            UnitQuaternion::from_euler_angles(0.0, 0.0, 0.4),
        );
        let yawed = truth * UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 0.01);
        let e = object_frame_error(0.0, &yawed, &Matrix6::identity(), &truth, &[]);
        assert!(e.tilt_deg < 1e-9 && (e.yaw_deg.abs() - 0.01f64.to_degrees()).abs() < 1e-9);
        let tilted = truth * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 0.02);
        let e = object_frame_error(0.0, &tilted, &Matrix6::identity(), &truth, &[]);
        assert!((e.tilt_deg - 0.02f64.to_degrees()).abs() < 1e-9 && e.yaw_deg.abs() < 1e-9);
        assert!(e.pos_mm < 1e-9);
    }

    /// The declared covariance matches a Monte Carlo through the workcell's true-vs-assumed
    /// external camera chain (the error the G8 study draws).
    #[test]
    fn systematic_covariance_matches_the_calibration_chain() {
        let spec = StaticCameraSpec::default();
        let mut rng = vg_core::DeterministicRng::new(7);
        let n = 600;
        let mut acc = Matrix6::<f64>::zeros();
        let mut assumed_cam = Isometry3::identity();
        let mut obj = Isometry3::identity();
        for k in 0..n {
            let mut s = spec.clone();
            s.ext_mismatch_mm = [0; 3].map(|_| rng.normal(0.0, s.ext_sigma_mm));
            s.ext_mismatch_deg = [0; 3].map(|_| rng.normal(0.0, s.ext_sigma_deg));
            let cell = Workcell::new_with_external(
                &s.calibration_mismatch(&CalibrationMismatch::default()),
                &vg_sim::LaserCalibrationMismatch::default(),
                &vg_sim::StereoCalibrationMismatch::default(),
                Some(&s.external_override()),
            )
            .unwrap();
            let a = cell
                .assumed_calibration()
                .inner()
                .external
                .parent_se3_camera;
            let t = cell.true_calibration().inner().external.parent_se3_camera;
            if k == 0 {
                assumed_cam = a;
                let aim = cell.assumed_calibration().inner().world_se3_table
                    * Point3::from(spec.aim_mm.map(|v| v * 1e-3));
                obj = Isometry3::from_parts(
                    Translation3::from(aim.coords),
                    UnitQuaternion::identity(),
                );
            }
            // The camera measures the true object exactly; perception maps it with `a`.
            let est = a * (t.inverse() * obj);
            let dp = obj.translation.vector - est.translation.vector;
            let dth = (obj.rotation * est.rotation.inverse()).scaled_axis();
            let v = nalgebra::Vector6::new(dp.x, dp.y, dp.z, dth.x, dth.y, dth.z);
            acc += v * v.transpose();
        }
        let mc = acc / f64::from(n);
        let want = spec.systematic_covariance(&assumed_cam, &obj.translation.vector);
        for i in 0..6 {
            for j in 0..6 {
                let scale = (want[(i, i)] * want[(j, j)]).sqrt();
                assert!(
                    (mc[(i, j)] - want[(i, j)]).abs() < 0.2 * scale,
                    "({i},{j}) mc {} want {}",
                    mc[(i, j)],
                    want[(i, j)]
                );
            }
        }
    }

    #[test]
    fn default_camera_looks_at_the_aim_point_from_the_given_angles() {
        let spec = StaticCameraSpec::default();
        let t = spec.table_se3_camera();
        let aim = Point3::from(spec.aim_mm.map(|v| v * 1e-3));
        let p = t.inverse() * aim;
        assert!(p.x.abs() < 1e-9 && p.y.abs() < 1e-9);
        assert!((p.z - spec.range_m).abs() < 1e-9);
        let up = t.translation.vector.z - aim.z;
        assert!((up - spec.range_m * spec.elevation_deg.to_radians().sin()).abs() < 1e-9);
        assert!((spec.px_per_mm() - 2730.0 / 850.0).abs() < 1e-12);
    }
}
