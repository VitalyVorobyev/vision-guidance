//! The tool of a cell: the point that does the work, and how the wrist camera sees its goal.

use std::collections::BTreeMap;

use etendue_scene::UNIT_QUATERNION_TOLERANCE;
use nalgebra::{Isometry3, Point3, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::{CameraCalibration, LaserPlaneCalibration, m_to_mm};

use super::validate::{COORDINATE_M, Issues, pixel_in_view};
use super::{CellSpec, QUATERNION_TOLERANCE};

/// A tool at the robot's tool link. Its tip is the point where the process happens, for a torch
/// the end of the wire.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ToolSpec {
    /// Name of the tool; the run log repeats it. Letters, digits, `_` and `-`.
    pub id: String,
    /// Pose of the tip in the tool link (metres). `+Z` points out of the tool, `+X` in the
    /// direction of travel.
    pub parent_se3_self: Isometry3<f64>,
}

/// One-sigma uncertainty of the tip in the tool link.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ToolUncertainty {
    /// Position, for each axis (mm).
    pub position_sigma_mm: f64,
    /// Rotation, about each axis (deg).
    pub rotation_sigma_deg: f64,
}

/// The uncertainty of each tool by its id. `None` is `null`: it is not known.
pub type ToolUncertainties = BTreeMap<String, Option<ToolUncertainty>>;

/// How a wrist camera sees a point on the part.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TipView {
    /// The point in the image (px).
    pub pixel: [f64; 2],
    /// Height of the camera above the part, along the axis of the tool (mm).
    pub camera_height_mm: f64,
    /// Image scale at the point (px/mm).
    pub scale_px_per_mm: f64,
}

impl ToolSpec {
    /// The point `gap_m` in front of the tip and the direction of travel, in the frame of a
    /// sensor at `tool_se3_sensor`.
    fn goal_in(&self, tool_se3_sensor: &Isometry3<f64>, gap_m: f64) -> (Point3<f64>, Vector3<f64>) {
        let sensor_se3_tip = tool_se3_sensor.inverse() * self.parent_se3_self;
        (
            sensor_se3_tip * Point3::new(0.0, 0.0, gap_m),
            sensor_se3_tip * Vector3::x(),
        )
    }

    /// Height of `camera` above the part, along the axis of the tool (mm), with the tip `gap_m`
    /// from the part.
    #[must_use]
    pub fn camera_height_mm(&self, camera: &CameraCalibration, gap_m: f64) -> f64 {
        let tip_se3_camera = self.parent_se3_self.inverse() * camera.parent_se3_camera;
        m_to_mm(gap_m - tip_se3_camera.translation.z)
    }

    /// A point on the part as `camera` sees it: `ahead_m` from the point under the tip in the
    /// direction of travel. The tip stands perpendicular to a flat part, `gap_m` above it.
    ///
    /// # Errors
    /// Why the camera does not see the point, or sees it less than `margin_px` from the edge of
    /// its image.
    pub fn seen_by(
        &self,
        camera: &CameraCalibration,
        gap_m: f64,
        ahead_m: f64,
        margin_px: f64,
    ) -> Result<TipView, String> {
        let (under, travel) = self.goal_in(&camera.parent_se3_camera, gap_m);
        let point = under + travel * ahead_m;
        let pixel = pixel_in_view(&camera.params, camera.resolution, &point, margin_px)?;
        let k = &camera.params.intrinsics;
        Ok(TipView {
            pixel,
            camera_height_mm: self.camera_height_mm(camera, gap_m),
            scale_px_per_mm: 0.5 * (k.fx + k.fy) / m_to_mm(point.z),
        })
    }

    /// Distance from the point under the tip to the laser line on a flat part (mm), positive in
    /// the direction of travel. `None` if the light sheet does not cross that direction, or at less
    /// than 0.06 deg.
    #[must_use]
    pub fn laser_ahead_mm(
        &self,
        camera: &CameraCalibration,
        plane: &LaserPlaneCalibration,
        gap_m: f64,
    ) -> Option<f64> {
        let (point, travel) = self.goal_in(&camera.parent_se3_camera, gap_m);
        let normal = Vector3::from(plane.normal_cam);
        let along = normal.dot(&travel);
        (along.abs() > 1e-3).then(|| m_to_mm(-(normal.dot(&point.coords) + plane.offset_m) / along))
    }
}

/// The names of the tools. They are keys of `uncertainty.tools`, so they are checked first.
pub(super) fn check_ids(spec: &CellSpec, issues: &mut Issues) {
    let n = spec.tools.len();
    issues.require(
        n <= 1,
        "tools",
        format!("vg-cell/1 has one tool, found {n}"),
    );
    for (i, tool) in spec.tools.iter().enumerate() {
        let plain = |c: char| c.is_ascii_alphanumeric() || c == '_' || c == '-';
        issues.require(
            !tool.id.is_empty() && tool.id.chars().all(plain),
            format!("tools[{i}].id"),
            format!(
                "must have letters, digits, `_` or `-` only, got `{}`",
                tool.id
            ),
        );
    }
}

/// Poses in range, and an entry in `uncertainty.tools` for each tool and nothing else.
pub(super) fn check_tools(spec: &CellSpec, issues: &mut Issues) {
    for (i, tool) in spec.tools.iter().enumerate() {
        let pose = &tool.parent_se3_self;
        let path = format!("tools[{i}].parent_se3_self");
        let norm = pose.rotation.quaternion().norm();
        issues.require(
            (norm - 1.0).abs() <= UNIT_QUATERNION_TOLERANCE,
            format!("{path}.rotation"),
            format!(
                "must have length 1 to within {QUATERNION_TOLERANCE}, got {norm}; write more \
                 decimals or divide the four numbers by the length"
            ),
        );
        for (axis, value) in pose.translation.vector.iter().enumerate() {
            let path = format!("{path}.translation[{axis}]");
            issues.range(&path, *value, COORDINATE_M, "m");
        }
        issues.require(
            spec.uncertainty.tools.contains_key(&tool.id),
            format!("uncertainty.tools.{}", tool.id),
            format!("missing; the cell has tools[{i}]. Write null if it is not known"),
        );
    }
    for id in spec.uncertainty.tools.keys() {
        issues.require(
            spec.tools.iter().any(|t| &t.id == id),
            format!("uncertainty.tools.{id}"),
            format!("the cell has no tool `{id}`"),
        );
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Translation3, UnitQuaternion};

    use super::*;
    use crate::workcell::default_camera_params;

    /// A camera 55 mm beside the tool axis and 30 mm in front of the tool link, tilted by 9 deg
    /// towards the axis: 6 mm lens, 720 x 540 px.
    fn camera() -> CameraCalibration {
        let f_px = 6.0 / 0.0069;
        let mut params = default_camera_params(f_px, [720, 540]);
        (params.intrinsics.cx, params.intrinsics.cy) = (366.4, 265.9);
        let turn = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), -9_f64.to_radians());
        CameraCalibration {
            params,
            resolution: [720, 540],
            parent_se3_camera: Isometry3::from_parts(Translation3::new(0.0, -0.055, 0.03), turn),
        }
    }

    fn tool(tip_mm: [f64; 3], rotation: UnitQuaternion<f64>) -> ToolSpec {
        let tip = Translation3::from(tip_mm.map(vg_core::mm_to_m));
        ToolSpec {
            id: "torch".to_owned(),
            parent_se3_self: Isometry3::from_parts(tip, rotation),
        }
    }

    fn straight(tip_mm: [f64; 3]) -> ToolSpec {
        tool(tip_mm, UnitQuaternion::identity())
    }

    /// The pixels were worked out by a separate program from the numbers of the camera above.
    #[test]
    fn the_camera_sees_the_tip_where_a_separate_program_puts_it() {
        for (tip, pixel) in [
            ([0.0, 0.0, 390.0], [366.4, 261.1]),
            ([0.0, 0.0, 150.0], [366.4, 508.0]),
            ([30.0, 40.0, 300.0], [458.8, 424.8]),
        ] {
            let view = straight(tip).seen_by(&camera(), 0.0, 0.0, 0.0).unwrap();
            for (got, expected) in view.pixel.into_iter().zip(pixel) {
                assert!((got - expected).abs() < 0.06, "{tip:?}: {:?}", view.pixel);
            }
        }
        // The gap lies along the tool, so it is the same as a longer tool.
        let long = straight([0.0, 0.0, 390.0]).seen_by(&camera(), 0.0, 0.0, 0.0);
        let gap = straight([0.0, 0.0, 385.0]).seen_by(&camera(), 0.005, 0.0, 0.0);
        let (long, gap) = (long.unwrap(), gap.unwrap());
        assert!((long.pixel[1] - gap.pixel[1]).abs() < 1e-9);
        assert!((gap.camera_height_mm - 360.0).abs() < 1e-9, "{gap:?}");
        // 364.2 mm from the camera along its axis.
        assert!((gap.scale_px_per_mm - 2.388).abs() < 1e-3, "{gap:?}");
    }

    /// Worked out by hand: 100 mm along the axis of a tool that leans by 30 deg about `Y`.
    #[test]
    fn the_gap_follows_a_bent_tool() {
        let lean = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), 30_f64.to_radians());
        let bent = tool([30.0, 40.0, 300.0], lean);
        let (point, travel) = bent.goal_in(&Isometry3::identity(), 0.1);
        let cos = 30_f64.to_radians().cos();
        assert!((point - Point3::new(0.08, 0.04, 0.3 + 0.1 * cos)).norm() < 1e-12);
        assert!((travel - Vector3::new(cos, 0.0, -0.5)).norm() < 1e-12);
    }

    #[test]
    fn a_point_beside_the_image_or_near_its_edge_is_refused_with_the_pixel() {
        let short = straight([0.0, 0.0, 150.0]);
        assert!(short.seen_by(&camera(), 0.0, 0.0, 31.0).is_ok());
        let why = short.seen_by(&camera(), 0.0, 0.0, 32.0).unwrap_err();
        assert_eq!(
            why,
            "it is at (366, 508) px, outside 720 x 540 less 32 px on each side"
        );
        let why = straight([0.0, 0.0, 100.0]).seen_by(&camera(), 0.0, 0.0, 0.0);
        assert!(why.unwrap_err().contains("outside 720 x 540"));
    }

    /// The line is ahead of a tool of 390 mm and behind one of 410 mm.
    #[test]
    fn the_laser_line_has_a_side() {
        let plane = LaserPlaneCalibration {
            normal_cam: [-0.819_152_044_288_991_8, 0.0, -0.573_576_436_351_046],
            offset_m: 0.215_496_489_520_067_95,
        };
        for (length, ahead) in [(150.0, 174.0), (300.0, 70.0), (390.0, 8.1), (410.0, -5.8)] {
            let tool = straight([0.0, 0.0, length]);
            let got = tool.laser_ahead_mm(&camera(), &plane, 0.0).unwrap();
            assert!((got - ahead).abs() < 0.6, "{length}: {got}");
        }
        // Turned about its own axis by half a turn, the tool travels the other way.
        let half = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), std::f64::consts::PI);
        let back = tool([0.0, 0.0, 390.0], half).laser_ahead_mm(&camera(), &plane, 0.0);
        assert!((back.unwrap() + 8.1).abs() < 0.1, "{back:?}");
    }
}
