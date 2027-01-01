//! The task as a scenario states it: the part, the goal, the boxes of the draw and the settings.

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_control::{
    FovGovernorConfig, GuidanceLawKind, Hybrid25dConfig, IbvsConfig, LookThenMoveConfig,
    PbvsConfig, PoseReachTask, TargetFilterConfig,
};
use vg_core::FidelityTier;
use vg_core::frames::mm_to_m;
use vg_perception::{PartModel, PartPoseConfig};
use vg_sim::PlanarShape;

/// Nominal geometry of the L-bracket part (origin at the centre of its bounding box).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PartSpec {
    /// Outer width along part X (mm).
    pub outer_w_mm: f64,
    /// Outer height along part Y (mm).
    pub outer_h_mm: f64,
    /// Arm thickness (mm).
    pub arm_mm: f64,
    /// Fillet radius of the convex corners (mm).
    pub fillet_mm: f64,
}

impl Default for PartSpec {
    fn default() -> Self {
        Self {
            outer_w_mm: 80.0,
            outer_h_mm: 60.0,
            arm_mm: 26.0,
            fillet_mm: 4.0,
        }
    }
}

impl PartSpec {
    /// The simulated shape rendered at tier B.
    #[must_use]
    pub const fn shape(&self) -> PlanarShape {
        PlanarShape::BracketL {
            outer_w_mm: self.outer_w_mm,
            outer_h_mm: self.outer_h_mm,
            arm_mm: self.arm_mm,
            fillet_mm: self.fillet_mm,
        }
    }

    /// The six corners of the L (sharp, without fillets), counter-clockwise, in mm.
    #[must_use]
    pub fn corners_mm(&self) -> [[f64; 2]; 6] {
        let (x0, y0) = (-0.5 * self.outer_w_mm, -0.5 * self.outer_h_mm);
        let (x1, y1) = (x0 + self.outer_w_mm, y0 + self.outer_h_mm);
        let (xa, ya) = (x0 + self.arm_mm, y0 + self.arm_mm);
        [[x0, y0], [x1, y0], [x1, ya], [xa, ya], [xa, y1], [x0, y1]]
    }

    /// Nominal outline (mm, counter-clockwise): the L with filleted convex corners and a
    /// sharp concave corner, matching the union-of-rounded-boxes shape of
    /// [`PlanarShape::BracketL`].
    #[must_use]
    pub fn outline_mm(&self) -> Vec<[f64; 2]> {
        const ARC_SEGMENTS: usize = 8;
        let corners = self.corners_mm();
        let r = self.fillet_mm.min(0.5 * self.arm_mm).max(0.0);
        let n = corners.len();
        let mut out = Vec::with_capacity(n * (ARC_SEGMENTS + 1));
        for i in 0..n {
            let v = corners[i];
            let prev = corners[(i + n - 1) % n];
            let next = corners[(i + 1) % n];
            let unit = |a: [f64; 2], b: [f64; 2]| {
                let d = [b[0] - a[0], b[1] - a[1]];
                let l = d[0].hypot(d[1]).max(1e-12);
                [d[0] / l, d[1] / l]
            };
            let d_in = unit(prev, v);
            let d_out = unit(v, next);
            let convex = d_in[0] * d_out[1] - d_in[1] * d_out[0] > 0.0;
            if !convex || r <= 0.0 {
                out.push(v);
                continue;
            }
            let c = [
                v[0] - r * d_in[0] + r * d_out[0],
                v[1] - r * d_in[1] + r * d_out[1],
            ];
            let a0 = (-d_out[1]).atan2(-d_out[0]);
            for k in 0..=ARC_SEGMENTS {
                let a = a0 + std::f64::consts::FRAC_PI_2 * k as f64 / ARC_SEGMENTS as f64;
                out.push([c[0] + r * a.cos(), c[1] + r * a.sin()]);
            }
        }
        out
    }

    /// Model points used as image features: the six sharp corners of the L (metres).
    #[must_use]
    pub fn feature_points_m(&self) -> Vec<[f64; 3]> {
        self.corners_mm()
            .iter()
            .map(|p| [mm_to_m(p[0]), mm_to_m(p[1]), 0.0])
            .collect()
    }

    /// The nominal part model handed to perception.
    #[must_use]
    pub fn model(&self) -> PartModel {
        PartModel {
            outline_mm: self.outline_mm(),
            feature_points_m: self.feature_points_m(),
        }
    }
}

/// Box from which the part pose on the table is drawn (uniform, symmetric half-ranges).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PartPoseBox {
    /// Half-range of the part position along table X (mm).
    pub x_mm: f64,
    /// Half-range of the part position along table Y (mm).
    pub y_mm: f64,
    /// Half-range of the part yaw (deg).
    pub yaw_deg: f64,
}

/// Box from which the start camera pose is drawn, as an offset from the goal pose.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct StartPoseBox {
    /// Half-range of the lateral offset along part X and Y (mm).
    pub xy_mm: f64,
    /// `[min, max]` stand-off offset along the part normal (mm, positive = farther away).
    pub z_mm: [f64; 2],
    /// Half-range of the rotation about the part normal (deg).
    pub yaw_deg: f64,
    /// Half-range of each of the two camera tilt angles (deg).
    pub tilt_deg: f64,
}

/// Declared final-pose tolerance; also the band used for the time to converge.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PoseTolerance {
    /// Maximum position error of the camera relative to the part (mm).
    pub pos_mm: f64,
    /// Maximum orientation error of the camera relative to the part (deg).
    pub rot_deg: f64,
}

/// Pose-reach task definition and run parameters carried by a [`ScenarioConfig`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PoseReachSpec {
    /// How the part is measured: computed points (`analytical`) or rendered images
    /// (`synthetic_image`). The other values are refused.
    #[serde(default = "without_images")]
    pub fidelity: FidelityTier,
    /// Guidance law of this run.
    pub law: GuidanceLawKind,
    /// Feed the law through the target pose filter / delay compensation.
    /// Ignored by look-then-move.
    pub use_estimator: bool,
    /// Nominal part geometry.
    pub part: PartSpec,
    /// Goal stand-off of the camera above the part face (m).
    pub goal_standoff_m: f64,
    /// Goal camera position over the part, in the part frame (mm).
    pub goal_offset_mm: [f64; 2],
    /// Goal rotation of the camera about the part normal (deg).
    pub goal_yaw_deg: f64,
    /// Box of part poses on the table.
    pub part_box: PartPoseBox,
    /// Box of start poses relative to the goal. A start that does not show the whole part, or that
    /// the arm cannot reach, is drawn again together with the pose of the part. After 200 draws
    /// the run ends with an error.
    pub start_box: StartPoseBox,
    /// Errors at the end within which the pose counts as reached.
    pub tolerance: PoseTolerance,
    /// Settings of the look-then-move law.
    pub look_then_move: LookThenMoveConfig,
    /// Settings of the hybrid law.
    pub hybrid: Hybrid25dConfig,
    /// Filter of the measured pose of the part. Only with `use_estimator`.
    pub filter: TargetFilterConfig,
    /// Settings of the measurement of the part in the image. Only for runs on images.
    pub perception: PartPoseConfig,
    /// Keeps the part in the image during the motion.
    #[serde(default)]
    pub fov_governor: FovGovernorConfig,
    /// Settings of the law `pbvs`. The time until an old measurement is no longer used holds for
    /// every law.
    #[serde(default)]
    pub pbvs: PbvsConfig,
    /// Settings of the law `ibvs`.
    #[serde(default)]
    pub ibvs: IbvsConfig,
    /// Height of the plane under the part above the table (mm). It is raised with `part_tilt_deg`.
    #[serde(default)]
    pub part_elevation_mm: f64,
    /// Tilt of the plane under the part: roll, pitch (deg).
    #[serde(default)]
    pub part_tilt_deg: [f64; 2],
}

const fn without_images() -> FidelityTier {
    FidelityTier::Analytical
}

impl Default for PoseReachSpec {
    fn default() -> Self {
        Self {
            fidelity: without_images(),
            law: GuidanceLawKind::Pbvs,
            use_estimator: false,
            part: PartSpec::default(),
            goal_standoff_m: 0.30,
            goal_offset_mm: [0.0, 0.0],
            goal_yaw_deg: 0.0,
            part_box: PartPoseBox {
                x_mm: 30.0,
                y_mm: 30.0,
                yaw_deg: 30.0,
            },
            start_box: StartPoseBox {
                xy_mm: 35.0,
                z_mm: [0.0, 60.0],
                yaw_deg: 25.0,
                tilt_deg: 6.0,
            },
            tolerance: PoseTolerance {
                pos_mm: 1.0,
                rot_deg: 0.5,
            },
            look_then_move: LookThenMoveConfig::default(),
            hybrid: Hybrid25dConfig::default(),
            filter: TargetFilterConfig::default(),
            perception: PartPoseConfig::default(),
            fov_governor: FovGovernorConfig::default(),
            pbvs: PbvsConfig::default(),
            ibvs: IbvsConfig::default(),
            part_elevation_mm: 0.0,
            part_tilt_deg: [0.0; 2],
        }
    }
}

impl PoseReachSpec {
    /// Goal camera pose in the part frame: above `goal_offset_mm` at the goal stand-off,
    /// optical axis along the part's inward normal, rotated by `goal_yaw_deg` about it.
    #[must_use]
    pub fn part_se3_cam_goal(&self) -> Isometry3<f64> {
        Isometry3::from_parts(
            Translation3::new(
                mm_to_m(self.goal_offset_mm[0]),
                mm_to_m(self.goal_offset_mm[1]),
                self.goal_standoff_m,
            ),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), self.goal_yaw_deg.to_radians())
                * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        )
    }

    /// The task as handed to the guidance law.
    #[must_use]
    pub fn task(&self) -> PoseReachTask {
        PoseReachTask {
            part_se3_cam_goal: self.part_se3_cam_goal(),
            feature_points_m: self.part.feature_points_m(),
        }
    }

    /// Whether the target pose filter is actually in the loop for this run.
    #[must_use]
    pub const fn estimator_applied(&self) -> bool {
        self.use_estimator && self.law.supports_estimator()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nominal_outline_lies_on_the_simulated_shape_boundary() {
        let part = PartSpec::default();
        let shape = part.shape();
        let outline = part.outline_mm();
        assert!(outline.len() > 30);
        for p in &outline {
            let d = shape.sdf_mm(*p);
            assert!(d.abs() < 1e-6, "outline point {p:?} has sdf {d}");
        }
        // Counter-clockwise.
        let area: f64 = (0..outline.len())
            .map(|i| {
                let a = outline[i];
                let b = outline[(i + 1) % outline.len()];
                a[0] * b[1] - a[1] * b[0]
            })
            .sum::<f64>()
            * 0.5;
        assert!(area > 0.0);
    }
}
