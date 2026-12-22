//! The rules a cell file must satisfy. Each problem is reported with the path of its field.

use etendue_kinematics::RobotModel;
use etendue_scene::{
    CameraSpec, FrameGraph, FrameRef, Issue, LaserSpec, UNIT_QUATERNION_TOLERANCE, ValidationError,
};
use nalgebra::{Isometry3, Vector3};
use serde_json::Value;
use vg_core::CalibrationBridge;

use crate::raster::{MAX_IMAGE_PIXELS, image_fits};

use super::{CELL_FORMAT, CellSpec, Checked, StereoRole, StereoUncertainty, anchored_pose};

/// Largest deviation of a laser plane normal's length from 1.
const UNIT_NORMAL_TOLERANCE: f64 = 1e-6;
/// Largest angle (deg) and distance (mm) between the calibrated light sheet and the laser that
/// is drawn. Below both, the two describe one laser written with fewer digits.
const SHEET_TOLERANCE_DEG: f64 = 0.05;
const SHEET_TOLERANCE_MM: f64 = 0.1;

/// Smallest and largest side of the tabletop (m). Its texture takes 16 MB per square metre.
const TABLE_SIDE_M: [f64; 2] = [0.01, 4.0];
/// Largest side of the robot pedestal and of the light panel (m).
const MAX_PEDESTAL_SIDE_M: f64 = 4.0;
const MAX_LIGHT_SIDE_M: f64 = 20.0;
/// Largest radius of an arm capsule (m).
const MAX_CAPSULE_RADIUS_M: f64 = 1.0;
/// Largest thickness of the part and length of a scratch (mm).
const MAX_THICKNESS_MM: f64 = 200.0;
const MAX_SCRATCH_LEN_MM: f64 = 200.0;
/// Limits of the work per pixel, per texture and per camera ray.
const MAX_LIGHT_SAMPLES: usize = 64;
const MAX_SCRATCHES: usize = 1000;
const MAX_UNDISTORT_ITERS: u64 = 100;
/// Most entries of any list in the file. Following the frames takes time with their square.
const MAX_LIST_LEN: usize = 256;

/// Collects problems, so that one reading of a file shows them all.
#[derive(Default)]
struct Issues(Vec<Issue>);

impl Issues {
    fn push(&mut self, path: impl Into<String>, message: impl Into<String>) {
        self.0.push(Issue {
            path: path.into(),
            message: message.into(),
        });
    }

    fn require(&mut self, ok: bool, path: impl Into<String>, message: impl Into<String>) {
        if !ok {
            self.push(path, message);
        }
    }

    /// `value > 0`. Values that are not finite are reported by [`check_values`].
    fn positive(&mut self, path: &str, value: f64) {
        self.require(value > 0.0, path, format!("must be > 0, got {value}"));
    }

    /// `0 < value <= max`, for a size that decides how much is computed or allocated.
    fn size(&mut self, path: &str, value: f64, max: f64, unit: &str) {
        self.positive(path, value);
        self.at_most(path, value, max, unit);
    }

    fn at_most(&mut self, path: &str, value: f64, max: f64, unit: &str) {
        let message = format!("must be at most {max} {unit}, got {value}");
        self.require(value <= max, path, message);
    }

    fn not_negative(&mut self, path: &str, value: f64) {
        self.require(value >= 0.0, path, format!("must be >= 0, got {value}"));
    }

    fn fraction(&mut self, path: &str, value: f64) {
        self.require(
            (0.0..=1.0).contains(&value),
            path,
            format!("must be between 0 and 1, got {value}"),
        );
    }

    fn finish(self) -> Checked<()> {
        if self.0.is_empty() {
            Ok(())
        } else {
            Err(ValidationError { issues: self.0 })
        }
    }
}

pub(super) fn check_format(format: Option<&Value>) -> Checked<()> {
    let mut issues = Issues::default();
    match format {
        Some(Value::String(f)) if f == CELL_FORMAT => {}
        Some(other) => issues.push(
            "format",
            format!("unknown version {other}; this program reads \"{CELL_FORMAT}\""),
        ),
        None => issues.push(
            "format",
            format!("missing; a cell file starts with \"format\": \"{CELL_FORMAT}\""),
        ),
    }
    issues.finish()
}

/// Fields of the document that no type read. Most types reject them while parsing; those from
/// `calibration-rs` and `vg-core` do not.
pub(super) fn check_unknown_fields(document: &Value, spec: &CellSpec) -> Checked<()> {
    fn walk(given: &Value, read: &Value, path: &str, issues: &mut Issues) {
        match (given, read) {
            (Value::Object(given), Value::Object(read)) => {
                for (key, value) in given {
                    let path = if path.is_empty() {
                        key.clone()
                    } else {
                        format!("{path}.{key}")
                    };
                    match read.get(key) {
                        Some(read) => walk(value, read, &path, issues),
                        // An optional field that says "none" is not written back.
                        None if value.is_null() || value.as_array().is_some_and(Vec::is_empty) => {}
                        None => issues.push(path, "unknown field"),
                    }
                }
            }
            (Value::Array(given), Value::Array(read)) => {
                for (i, (given, read)) in given.iter().zip(read).enumerate() {
                    walk(given, read, &format!("{path}[{i}]"), issues);
                }
            }
            _ => {}
        }
    }
    let mut issues = Issues::default();
    walk(document, &written(spec), "", &mut issues);
    issues.finish()
}

/// The document `spec` is written as.
fn written(spec: &CellSpec) -> Value {
    serde_json::to_value(spec).unwrap_or(Value::Null)
}

/// Every number must be finite, and no list too long. JSON writes a number that is not finite
/// as `null`.
fn check_values(value: &Value, path: &str, issues: &mut Issues) {
    match value {
        Value::Null => issues.push(path, "must be a finite number"),
        Value::Object(map) => {
            for (key, value) in map {
                let dot = if path.is_empty() { "" } else { "." };
                check_values(value, &format!("{path}{dot}{key}"), issues);
            }
        }
        Value::Array(items) if items.len() > MAX_LIST_LEN => {
            let n = items.len();
            issues.push(
                path,
                format!("must have at most {MAX_LIST_LEN} entries, got {n}"),
            );
        }
        Value::Array(items) => {
            for (i, value) in items.iter().enumerate() {
                check_values(value, &format!("{path}[{i}]"), issues);
            }
        }
        _ => {}
    }
}

pub(super) fn check_spec(spec: &CellSpec) -> Checked<()> {
    check_format(Some(&Value::String(spec.format.clone())))?;
    let mut issues = Issues::default();
    check_values(&written(spec), "", &mut issues);
    issues.finish()?;

    // The rules below follow frames, so the scene must be sound first.
    spec.scene.validate().map_err(|e| in_scene(&e))?;

    let mut issues = Issues::default();
    issues.require(
        !spec.calibration_version.is_empty(),
        "calibration_version",
        "must not be empty",
    );
    check_robot_placement(spec, &mut issues);
    check_table(spec, &mut issues);
    check_cameras(spec, &mut issues);
    check_laser(spec, &mut issues);
    check_numbers(spec, &mut issues);
    issues.finish()
}

fn in_scene(error: &ValidationError) -> ValidationError {
    let mut issues = Issues::default();
    for i in &error.issues {
        issues.push(format!("scene.{}", i.path), &i.message);
    }
    ValidationError { issues: issues.0 }
}

fn check_robot_placement(spec: &CellSpec, issues: &mut Issues) {
    let [robot] = spec.scene.robots.as_slice() else {
        let n = spec.scene.robots.len();
        issues.push("scene.robots", format!("a cell has one robot, found {n}"));
        return;
    };
    issues.require(
        robot.id == spec.roles.robot,
        "roles.robot",
        format!("no robot `{}` in scene.robots", spec.roles.robot),
    );
    // Controllers take the robot base as the world frame.
    issues.require(
        robot.parent == FrameRef::world() && robot.parent_se3_self == Isometry3::identity(),
        "scene.robots[0].parent_se3_self",
        "the robot base is the world frame: parent must be `world` and the pose identity",
    );
    issues.require(
        robot.initial_q.is_some(),
        "scene.robots[0].initial_q",
        "missing; it is the robot's home pose",
    );
    issues.require(
        std::path::Path::new(&robot.manifest).is_relative(),
        "scene.robots[0].manifest",
        "must be a path relative to the cell file",
    );
}

fn check_table(spec: &CellSpec, issues: &mut Issues) {
    let id = &spec.roles.table;
    if !spec.scene.frames.iter().any(|f| &f.id == id) {
        issues.push("roles.table", format!("no frame `{id}` in scene.frames"));
        return;
    }
    let Some((anchor, world_se3_table)) = anchored_pose(&spec.scene, id) else {
        return;
    };
    if anchor != FrameRef::world() {
        let message = format!("frame `{id}` must be fixed to the world, not to `{anchor}`");
        issues.push("roles.table", message);
        return;
    }
    // Planar tasks take the table's height as the height of the whole work plane.
    let tilt = (world_se3_table.rotation * Vector3::z()).angle(&Vector3::z());
    issues.require(
        tilt < 1e-6,
        "roles.table",
        format!(
            "frame `{id}` must be level, +Z up; it is tilted by {:.4} deg",
            tilt.to_degrees()
        ),
    );
    issues.require(
        spec.floor_z_m < world_se3_table.translation.z,
        "floor_z_m",
        format!(
            "the floor ({} m) must be below the table ({} m)",
            spec.floor_z_m, world_se3_table.translation.z
        ),
    );
}

fn check_cameras(spec: &CellSpec, issues: &mut Issues) {
    let roles = &spec.roles;
    let (tool, world) = (spec.tool_frame(), FrameRef::world());
    let mut used: Vec<&str> = Vec::new();
    let mut check = |path: &str, id: &'_ String, anchor: &FrameRef, issues: &mut Issues| {
        let cameras = &spec.scene.cameras;
        let Some((i, camera)) = cameras.iter().enumerate().find(|(_, c)| &c.id == id) else {
            issues.push(path, format!("no camera `{id}` in scene.cameras"));
            return;
        };
        // A deviation moves each role by itself, so a shared camera would get two true poses.
        issues.require(
            !used.contains(&camera.id.as_str()),
            path,
            format!("camera `{id}` already has another role"),
        );
        used.push(&camera.id);
        check_attached(spec, path, id, anchor, issues);
        check_camera_model(&format!("scene.cameras[{i}]"), camera, issues);
    };

    if let Some(id) = &roles.wrist_camera {
        check("roles.wrist_camera", id, &tool, issues);
    }
    if let Some(id) = &roles.external_camera {
        check("roles.external_camera", id, &world, issues);
    }
    let u = &spec.uncertainty;
    let pairs = [
        ("wrist_stereo", &roles.wrist_stereo, u.wrist_stereo, &tool),
        (
            "external_stereo",
            &roles.external_stereo,
            u.external_stereo,
            &world,
        ),
    ];
    for (name, role, sigma, anchor) in pairs {
        if let Some(StereoRole { left, right }) = role {
            check(&format!("roles.{name}.left"), left, anchor, issues);
            check(&format!("roles.{name}.right"), right, anchor, issues);
            check_stereo_order(spec, name, left, right, issues);
        }
        issues.require(
            role.is_some() == sigma.is_some(),
            format!("uncertainty.{name}"),
            if role.is_some() {
                format!("missing; roles.{name} names a stereo pair")
            } else {
                format!("the cell has no stereo pair: roles.{name} is missing")
            },
        );
    }
}

/// `id` must be fixed to `anchor`, directly or through rigs and frames.
fn check_attached(spec: &CellSpec, path: &str, id: &str, anchor: &FrameRef, issues: &mut Issues) {
    if let Some((found, _)) = anchored_pose(&spec.scene, id) {
        issues.require(
            &found == anchor,
            path,
            format!("`{id}` must be attached to `{anchor}`, but it is attached to `{found}`"),
        );
    }
}

fn check_camera_model(path: &str, camera: &CameraSpec, issues: &mut Issues) {
    let k = &camera.params.intrinsics;
    issues.positive(&format!("{path}.params.intrinsics.fx"), k.fx);
    issues.positive(&format!("{path}.params.intrinsics.fy"), k.fy);
    for (name, c, size) in [
        ("cx", k.cx, camera.resolution[0]),
        ("cy", k.cy, camera.resolution[1]),
    ] {
        issues.require(
            (0.0..=f64::from(size)).contains(&c),
            format!("{path}.params.intrinsics.{name}"),
            format!("the principal point must be in the image, 0 to {size} px, got {c}"),
        );
    }
    let [w, h] = camera.resolution;
    issues.require(
        image_fits(camera.resolution),
        format!("{path}.resolution"),
        format!("must have at most {MAX_IMAGE_PIXELS} pixels, got {w} x {h}"),
    );
    // Every model that solves for the undistorted ray names its steps `iters`.
    let params = serde_json::to_value(&camera.params).unwrap_or(Value::Null);
    let iters = params["distortion"]["iters"].as_u64().unwrap_or(0);
    issues.require(
        iters <= MAX_UNDISTORT_ITERS,
        format!("{path}.params.distortion.iters"),
        format!("must be at most {MAX_UNDISTORT_ITERS}, got {iters}"),
    );
    if let Err(e) = CalibrationBridge::to_vm_camera(&camera.params) {
        issues.push(format!("{path}.params"), e.to_string());
    }
    issues.require(
        camera.optics.is_none(),
        format!("{path}.optics"),
        "a camera with a role is given by its calibrated `params` alone; remove `optics`",
    );
}

/// The right camera must be on the `+X` side of the left one: disparities are positive then.
fn check_stereo_order(spec: &CellSpec, name: &str, left: &str, right: &str, issues: &mut Issues) {
    let (Some((_, l)), Some((_, r))) = (
        anchored_pose(&spec.scene, left),
        anchored_pose(&spec.scene, right),
    ) else {
        return;
    };
    let x_mm = (l.inverse() * r).translation.x * 1e3;
    issues.require(
        x_mm > 0.0,
        format!("roles.{name}"),
        format!(
            "`{right}` must be on the +X side of `{left}`, but its x is {x_mm:.3} mm; \
             are left and right swapped?"
        ),
    );
}

fn check_laser(spec: &CellSpec, issues: &mut Issues) {
    let role = spec.roles.laser.as_ref();
    let Some(plane) = &spec.laser_plane else {
        issues.require(
            role.is_none(),
            "laser_plane",
            "missing; roles.laser names a laser, and guidance needs its calibrated plane",
        );
        return;
    };
    issues.require(
        spec.roles.wrist_camera.is_some(),
        "laser_plane",
        "it is given in the wrist camera's frame, but roles.wrist_camera is missing",
    );
    issues.positive("laser_plane.offset_m", plane.offset_m);
    let normal = Vector3::from(plane.normal_cam);
    if (normal.norm() - 1.0).abs() > UNIT_NORMAL_TOLERANCE {
        let message = format!("must have length 1, got {}", normal.norm());
        issues.push("laser_plane.normal_cam", message);
        return;
    }

    let Some(id) = role else { return };
    let Some(LaserSpec { id, .. }) = spec.scene.lasers.iter().find(|l| &l.id == id) else {
        issues.push("roles.laser", format!("no laser `{id}` in scene.lasers"));
        return;
    };
    check_attached(spec, "roles.laser", id, &spec.tool_frame(), issues);
    let camera = spec.roles.wrist_camera.as_ref();
    let (Some((_, tool_se3_laser)), Some((_, tool_se3_camera))) = (
        anchored_pose(&spec.scene, id),
        camera.and_then(|c| anchored_pose(&spec.scene, c)),
    ) else {
        return;
    };
    // The fan lies in the laser's own `x = 0` plane.
    let camera_se3_laser = tool_se3_camera.inverse() * tool_se3_laser;
    let cos = (camera_se3_laser.rotation * Vector3::x()).dot(&normal);
    let angle_deg = cos.abs().min(1.0).acos().to_degrees();
    let distance_mm =
        (normal.dot(&camera_se3_laser.translation.vector) + plane.offset_m).abs() * 1e3;
    issues.require(
        angle_deg <= SHEET_TOLERANCE_DEG && distance_mm <= SHEET_TOLERANCE_MM,
        "roles.laser",
        format!(
            "laser `{id}` does not lie in laser_plane: {angle_deg:.3} deg and \
             {distance_mm:.3} mm apart"
        ),
    );
}

fn check_numbers(spec: &CellSpec, issues: &mut Issues) {
    let u = &spec.uncertainty;
    for (name, value) in [
        ("pixel_noise_floor_px", u.pixel_noise_floor_px),
        ("eih_pos_sigma_mm", u.eih_pos_sigma_mm),
        ("eih_rot_sigma_deg", u.eih_rot_sigma_deg),
        ("table_z_sigma_mm", u.table_z_sigma_mm),
        ("focal_sigma_px", u.focal_sigma_px),
        ("principal_sigma_px", u.principal_sigma_px),
    ] {
        issues.not_negative(&format!("uncertainty.{name}"), value);
    }
    for (name, pair) in [
        ("wrist_stereo", u.wrist_stereo),
        ("external_stereo", u.external_stereo),
    ] {
        if let Some(StereoUncertainty {
            baseline_sigma_mm,
            vergence_sigma_deg,
        }) = pair
        {
            let path = format!("uncertainty.{name}");
            issues.not_negative(&format!("{path}.baseline_sigma_mm"), baseline_sigma_mm);
            issues.not_negative(&format!("{path}.vergence_sigma_deg"), vergence_sigma_deg);
        }
    }

    for (i, c) in spec.arm_capsules.iter().enumerate() {
        let path = format!("arm_capsules[{i}].radius_m");
        issues.size(&path, c.radius_m, MAX_CAPSULE_RADIUS_M, "m");
    }
    for i in 0..2 {
        let (path, side) = (format!("table_size_m[{i}]"), spec.table_size_m[i]);
        let [min, max] = TABLE_SIDE_M;
        let too_small = format!("must be at least {min} m, got {side}");
        issues.require(side >= min, &path, too_small);
        issues.at_most(&path, side, max, "m");
        let path = format!("pedestal_size_m[{i}]");
        issues.size(&path, spec.pedestal_size_m[i], MAX_PEDESTAL_SIDE_M, "m");
    }

    let a = &spec.appearance;
    let norm = a.light.table_se3_light.rotation.quaternion().norm();
    issues.require(
        (norm - 1.0).abs() <= UNIT_QUATERNION_TOLERANCE,
        "appearance.light.table_se3_light",
        format!("rotation quaternion must have length 1, got {norm}"),
    );
    for i in 0..2 {
        let path = format!("appearance.light.size_m[{i}]");
        issues.size(&path, a.light.size_m[i], MAX_LIGHT_SIDE_M, "m");
        let (path, n) = (format!("appearance.light.samples[{i}]"), a.light.samples[i]);
        issues.require(n > 0, &path, "must be at least 1");
        let too_many = format!("must be at most {MAX_LIGHT_SAMPLES}, got {n}");
        issues.require(n <= MAX_LIGHT_SAMPLES, &path, too_many);
        issues.positive(
            &format!("appearance.part.roughness[{i}]"),
            a.part.roughness[i],
        );
    }
    issues.fraction("appearance.ambient_frac", a.ambient_frac);
    issues.fraction("appearance.floor_albedo", a.floor_albedo);
    issues.positive(
        "appearance.exposure_dn_per_albedo",
        a.exposure_dn_per_albedo,
    );
    issues.size(
        "appearance.part.thickness_mm",
        a.part.thickness_mm,
        MAX_THICKNESS_MM,
        "mm",
    );
    let (path, n) = ("appearance.table.scratches", a.table.scratches);
    let too_many = format!("must be at most {MAX_SCRATCHES}, got {n}");
    issues.require(n <= MAX_SCRATCHES, path, too_many);
    let path = "appearance.table.max_scratch_len_mm";
    issues.at_most(path, a.table.max_scratch_len_mm, MAX_SCRATCH_LEN_MM, "mm");
    for (name, value) in [
        ("table.grain_contrast", a.table.grain_contrast),
        ("table.max_scratch_len_mm", a.table.max_scratch_len_mm),
        ("table.scratch_contrast", a.table.scratch_contrast),
        ("part.brush_contrast", a.part.brush_contrast),
        ("part.specular_peak_dn", a.part.specular_peak_dn),
    ] {
        issues.not_negative(&format!("appearance.{name}"), value);
    }
}

/// The rules between a valid file and the robot model it names.
pub(super) fn check_robot(spec: &CellSpec, robot: &RobotModel) -> Checked<()> {
    let links = robot.links();
    FrameGraph::build(&spec.scene, &[links.to_vec()]).map_err(|e| in_scene(&e))?;

    let mut issues = Issues::default();
    // Kinematics and control move the manifest's tool link.
    let tool = &links[robot.tcp_link()];
    issues.require(
        &spec.roles.tool == tool,
        "roles.tool",
        format!(
            "`{}` is not the tool link of robot `{}`, which is `{tool}`",
            spec.roles.tool,
            robot.id()
        ),
    );
    if let Some(q) = &spec.scene.robots[0].initial_q
        && let Err(e) = robot.check_q(q, 0.0)
    {
        issues.push("scene.robots[0].initial_q", e.to_string());
    }
    for (i, c) in spec.arm_capsules.iter().enumerate() {
        for (field, link) in [("from_link", &c.from_link), ("to_link", &c.to_link)] {
            issues.require(
                robot.link_index(link).is_some(),
                format!("arm_capsules[{i}].{field}"),
                format!("robot `{}` has no link `{link}`", robot.id()),
            );
        }
    }
    issues.finish()
}
