//! The rules a cell file must satisfy. Each problem is reported with the path of its field.

use etendue_core::calibration::CameraParams;
use etendue_scene::{
    CameraSpec, FrameGraph, FrameRef, Issue, LaserSpec, ParsedFrameRef, SceneSpec,
    UNIT_QUATERNION_TOLERANCE, ValidationError,
};
use nalgebra::{Isometry3, Point3, Vector3};
use serde_json::Value;
use vg_core::CalibrationBridge;

use crate::raster::{MAX_CELL_PIXELS, pixels};

use super::{
    CELL_FORMAT, Cell, CellSpec, Checked, LightPanelSpec, MANIFEST_FIELD, StereoRole,
    anchored_pose, tool,
};

/// Largest deviation of a laser plane normal's length from 1.
const UNIT_NORMAL_TOLERANCE: f64 = 1e-6;
/// Largest angle (deg) and distance (mm) between the calibrated light sheet and the laser in the
/// scene. Below both, the two describe one laser written with fewer digits.
const SHEET_TOLERANCE_DEG: f64 = 0.05;
const SHEET_TOLERANCE_MM: f64 = 0.1;

// Limits. Together with `MAX_CELL_PIXELS` they bound the memory that a cell can ask for: the
// table's texture takes 16 MB per square metre, so at most 256 MB, and the camera rays at most
// 280 bytes per pixel, so at most 4 GB. With the usual 2 x 2 samples per pixel the rays take
// 1.1 GB at the limit (computed); a whole run took 1.0 GB with a 3200 x 2400 camera and 1.65 GB
// with a 4096 x 3072 one (measured).

/// Side of the tabletop (m).
const TABLE_SIDE_M: [f64; 2] = [0.05, 4.0];
/// Side of the robot pedestal and of the light panel (m).
const PEDESTAL_SIDE_M: [f64; 2] = [0.01, 4.0];
const LIGHT_SIDE_M: [f64; 2] = [0.01, 20.0];
/// Radius of an arm capsule (m).
const CAPSULE_RADIUS_M: [f64; 2] = [0.001, 1.0];
/// Coordinate of any position (m). A value in millimetres is outside.
pub(super) const COORDINATE_M: [f64; 2] = [-10.0, 10.0];
/// Focal length (px).
const FOCAL_PX: [f64; 2] = [10.0, 100_000.0];
/// Distortion coefficient.
const DISTORTION: [f64; 2] = [-100.0, 100.0];
/// One-sigma uncertainty, in the unit of its field.
const SIGMA: [f64; 2] = [0.0, 100.0];
/// Share of the light that comes from the room. The panel must give the rest.
const AMBIENT: [f64; 2] = [0.0, 0.95];
const FRACTION: [f64; 2] = [0.0, 1.0];
/// Largest length of a scratch (mm). The shortest scratch that is drawn has 4 mm.
const SCRATCH_LEN_MM: [f64; 2] = [4.0, 200.0];
/// Samples of the light panel per shaded point.
const MAX_LIGHT_SAMPLES: usize = 4096;
const MAX_SCRATCHES: usize = 1000;
const MAX_UNDISTORT_ITERS: u64 = 100;
/// Most entries of any list in the file. Following the frames takes time with their square.
const MAX_LIST_LEN: usize = 256;
/// Most elements of a URDF inside each other, most links, and most elements in all. `urdf-rs`
/// reads nested elements by recursion: without a limit a small file overflows the stack, which
/// ends the whole program. It keeps about 150 times the size of a short element in memory.
const MAX_URDF_DEPTH: usize = 64;
const MAX_URDF_LINKS: usize = 256;
const MAX_URDF_ELEMENTS: usize = 10_000;

const UNUSED: &str = "not used by vg-cell/1; remove it";
const NO_ROLE: &str = "it has no role, so it is not used by vg-cell/1; remove it";
const CARRIES_NOTHING: &str =
    "no camera, laser or table hangs on it, so it is not used by vg-cell/1; remove it";

/// Collects problems, so that one reading of a file shows them all.
#[derive(Default)]
pub(super) struct Issues(Vec<Issue>);

impl Issues {
    fn push(&mut self, path: impl Into<String>, message: impl Into<String>) {
        self.0.push(Issue {
            path: path.into(),
            message: message.into(),
        });
    }

    pub(super) fn require(
        &mut self,
        ok: bool,
        path: impl Into<String>,
        message: impl Into<String>,
    ) {
        if !ok {
            self.push(path, message);
        }
    }

    /// `min <= value <= max`; `unit` may be empty.
    pub(super) fn range(&mut self, path: &str, value: f64, [min, max]: [f64; 2], unit: &str) {
        let space = if unit.is_empty() { "" } else { " " };
        let message = format!("must be between {min} and {max}{space}{unit}, got {value}");
        self.require((min..=max).contains(&value), path, message);
    }

    pub(super) fn finish(self) -> Checked<()> {
        if self.0.is_empty() {
            Ok(())
        } else {
            Err(ValidationError { issues: self.0 })
        }
    }
}

/// Check what must be known before the URDF is parsed. This reads one element after the other with
/// the reader that `urdf-rs` uses, so both see the same elements.
pub(super) fn check_urdf(urdf: &str) -> Checked<()> {
    let mut parser = xml::Parser::new();
    parser.feed_str(urdf);
    let (mut depth, mut elements, mut links) = (0_usize, 0_usize, 0_usize);
    for event in parser {
        match event {
            Ok(xml::Event::ElementStart(tag)) => {
                depth += 1;
                elements += 1;
                // The links are the children of `<robot>`.
                links += usize::from(depth == 2 && tag.name == "link");
            }
            Ok(xml::Event::ElementEnd(_)) => depth = depth.saturating_sub(1),
            Ok(_) => {}
            // `urdf-rs` stops here as well, and says why.
            Err(_) => break,
        }
        for (number, limit, what) in [
            (depth, MAX_URDF_DEPTH, "elements inside each other"),
            (links, MAX_URDF_LINKS, "links"),
            (elements, MAX_URDF_ELEMENTS, "elements"),
        ] {
            if number > limit {
                let text = format!("the URDF has more than {limit} {what}");
                return Err(super::issue(MANIFEST_FIELD, text));
            }
        }
    }
    Ok(())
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

/// Fields of the document that no type read. Most types reject them while parsing. Camera
/// parameters (`calibration-rs`) and poses (`nalgebra`) do not, and they write back every field
/// that they have.
pub(super) fn check_unknown_fields(document: &Value, spec: &CellSpec) -> Checked<()> {
    fn walk(given: &Value, read: &Value, path: &str, issues: &mut Issues) {
        let (Value::Object(given), Value::Object(read)) = (given, read) else {
            return;
        };
        for (key, value) in given {
            let path = format!("{path}.{key}");
            match read.get(key) {
                Some(read) => walk(value, read, &path, issues),
                None => issues.push(path, "unknown field"),
            }
        }
    }
    let mut issues = Issues::default();
    let read = written(spec);
    let tools = |document: &Value| document["tools"].as_array().cloned();
    let (given, known) = (tools(document), tools(&read));
    let pairs = given.iter().flatten().zip(known.iter().flatten());
    for (i, (given, read)) in pairs.enumerate() {
        walk(given, read, &format!("tools[{i}]"), &mut issues);
    }
    for list in ["frames", "robots", "rigs", "cameras", "lasers"] {
        let items = |document: &Value| document["scene"][list].as_array().cloned();
        let (given, read) = (items(document), items(&read));
        let pairs = given.iter().flatten().zip(read.iter().flatten());
        for (i, (given, read)) in pairs.enumerate() {
            for key in ["params", "parent_se3_self"] {
                let path = format!("scene.{list}[{i}].{key}");
                walk(&given[key], &read[key], &path, &mut issues);
            }
        }
    }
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
        // A whole block may be `null`: its uncertainty is not known.
        Value::Null
            if path.starts_with("uncertainty.") && path.matches('.').count() == 1
                || path.starts_with("uncertainty.tools.") && path.matches('.').count() == 2 =>
        {
            let number = path == "uncertainty.pixel_noise_floor_px";
            issues.require(!number, path, "must be a finite number");
        }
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
    tool::check_ids(spec, &mut issues);
    check_values(&written(spec), "", &mut issues);
    check_unused_items(&spec.scene, &mut issues);
    issues.finish()?;

    // The rules below follow frames, so the scene must be sound first.
    spec.scene.validate().map_err(|e| in_scene(&e))?;

    let mut issues = Issues::default();
    issues.require(
        !spec.calibration_version.is_empty(),
        "calibration_version",
        "must not be empty",
    );
    check_parents(&spec.scene, &mut issues);
    check_robot_placement(spec, &mut issues);
    check_table(spec, &mut issues);
    check_cameras(spec, &mut issues);
    check_laser(spec, &mut issues);
    tool::check_tools(spec, &mut issues);
    check_uncertainty(spec, &mut issues);
    check_assumed_exact(spec, &mut issues);
    check_numbers(spec, &mut issues);
    issues.finish()?;

    // Last: a misspelt role would make the item it means look unused, and a camera with an
    // impossible model sees nothing.
    let mut issues = Issues::default();
    check_items_without_role(spec, &mut issues);
    let roles = &spec.roles;
    let fixed = ("external", &roles.external_camera, &roles.external_stereo);
    check_views(spec, fixed, &Isometry3::identity(), &mut issues);
    issues.finish()
}

/// Kinds of scene items and settings that this version has no use for.
fn check_unused_items(scene: &SceneSpec, issues: &mut Issues) {
    // Every field, so that one that `etendue` adds is decided here.
    let SceneSpec {
        lights,
        ambient,
        targets,
        parts,
        enclosures,
        robots,
        rigs,
        cameras,
        version: _,
        frames: _,
        lasers: _,
        description: _,
    } = scene;
    for (name, used) in [
        ("lights", !lights.is_empty()),
        ("ambient", ambient.is_some()),
        ("targets", !targets.is_empty()),
        ("parts", !parts.is_empty()),
        ("enclosures", !enclosures.is_empty()),
    ] {
        issues.require(!used, format!("scene.{name}"), UNUSED);
    }
    for (i, robot) in robots.iter().enumerate() {
        let path = format!("scene.robots[{i}].reflectance");
        issues.require(robot.reflectance.is_none(), path, UNUSED);
    }
    for (i, camera) in cameras.iter().enumerate() {
        let path = format!("scene.cameras[{i}].film");
        issues.require(camera.film.is_none(), path, UNUSED);
    }
    for (i, rig) in rigs.iter().enumerate() {
        let path = format!("scene.rigs[{i}].layout");
        issues.require(rig.layout.is_none(), path, UNUSED);
    }
}

/// A deviation moves cameras and lasers. An item below one would have two true poses: one that
/// follows, and the one that the calibration states.
fn check_parents(scene: &SceneSpec, issues: &mut Issues) {
    for item in scene.mounted() {
        let parent = scene.mounted().find(|m| m.id == item.parent.as_str());
        if let Some(parent) = parent {
            let path = format!("scene.{}[{}].parent", item.kind, item.index);
            let message = format!(
                "must be the world, a robot link, a frame or a rig, but `{}` is in scene.{}",
                parent.id, parent.kind
            );
            issues.require(matches!(parent.kind, "frames" | "rigs"), path, message);
        }
    }
}

fn check_items_without_role(spec: &CellSpec, issues: &mut Issues) {
    let roles = &spec.roles;
    let pairs = [&roles.wrist_stereo, &roles.external_stereo];
    let eyes = pairs
        .into_iter()
        .flatten()
        .flat_map(|p| [&p.left, &p.right]);
    let mono = [&roles.wrist_camera, &roles.external_camera, &roles.laser];
    let used: Vec<&String> = mono.into_iter().flatten().chain(eyes).collect();
    for (i, camera) in spec.scene.cameras.iter().enumerate() {
        let path = format!("scene.cameras[{i}]");
        issues.require(used.contains(&&camera.id), path, NO_ROLE);
    }
    for (i, laser) in spec.scene.lasers.iter().enumerate() {
        let path = format!("scene.lasers[{i}]");
        issues.require(used.contains(&&laser.id), path, NO_ROLE);
    }

    // The table and every parent of a sensor or of the table. A sensor without a role counts,
    // because it has its own problem above.
    let scene = &spec.scene;
    let mut carries: Vec<&str> = Vec::new();
    let sensors = scene
        .mounted()
        .filter(|m| !matches!(m.kind, "frames" | "rigs"));
    let ends = sensors
        .map(|m| m.parent.as_str())
        .chain([roles.table.as_str()]);
    for end in ends {
        let mut next = Some(end);
        while let Some(item) = scene.mounted().find(|m| Some(m.id) == next) {
            if carries.contains(&item.id) {
                break;
            }
            carries.push(item.id);
            next = Some(item.parent.as_str());
        }
    }
    for item in scene.mounted() {
        let path = format!("scene.{}[{}]", item.kind, item.index);
        let used = !matches!(item.kind, "frames" | "rigs") || carries.contains(&item.id);
        issues.require(used, path, CARRIES_NOTHING);
    }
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
    let mut used: Vec<&str> = Vec::new();
    let mut check = |path: &str, id: &'_ String, mount: Mount, issues: &mut Issues| {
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
        check_attached(spec, path, id, mount, issues);
        check_camera_model(&format!("scene.cameras[{i}]"), camera, issues);
    };

    if let Some(id) = &roles.wrist_camera {
        check("roles.wrist_camera", id, Mount::Robot, issues);
    }
    if let Some(id) = &roles.external_camera {
        check("roles.external_camera", id, Mount::World, issues);
    }
    let cameras = &spec.scene.cameras;
    let total: u64 = cameras
        .iter()
        .fold(0, |n, c| n.saturating_add(pixels(c.resolution)));
    issues.require(
        total <= MAX_CELL_PIXELS,
        "scene.cameras",
        format!("all cameras together must have at most {MAX_CELL_PIXELS} pixels, got {total}"),
    );
    let pairs = [
        ("wrist_stereo", &roles.wrist_stereo, Mount::Robot),
        ("external_stereo", &roles.external_stereo, Mount::World),
    ];
    for (name, role, mount) in pairs {
        if let Some(StereoRole { left, right }) = role {
            check(&format!("roles.{name}.left"), left, mount, issues);
            check(&format!("roles.{name}.right"), right, mount, issues);
            check_stereo_order(spec, name, left, right, issues);
        }
    }
}

/// Each calibrated item has its block in `uncertainty`, and no block is without its item. Every
/// number is in range.
fn check_uncertainty(spec: &CellSpec, issues: &mut Issues) {
    let (u, roles) = (&spec.uncertainty, &spec.roles);
    for (name, item, there, stated) in [
        (
            "wrist_camera",
            "roles.wrist_camera",
            roles.wrist_camera.is_some(),
            u.wrist_camera.is_some(),
        ),
        (
            "external_camera",
            "roles.external_camera",
            roles.external_camera.is_some(),
            u.external_camera.is_some(),
        ),
        (
            "wrist_stereo",
            "roles.wrist_stereo",
            roles.wrist_stereo.is_some(),
            u.wrist_stereo.is_some(),
        ),
        (
            "external_stereo",
            "roles.external_stereo",
            roles.external_stereo.is_some(),
            u.external_stereo.is_some(),
        ),
        (
            "laser_plane",
            "laser_plane",
            spec.laser_plane.is_some(),
            u.laser_plane.is_some(),
        ),
    ] {
        let message = if there {
            format!("missing; the cell has {item}. Write null if it is not known")
        } else {
            format!("the cell has no {item}")
        };
        issues.require(there == stated, format!("uncertainty.{name}"), message);
    }

    fn walk(value: &Value, path: &str, issues: &mut Issues) {
        for (name, value) in value.as_object().into_iter().flatten() {
            let path = format!("{path}.{name}");
            // Every number carries its unit at the end of its name.
            if let Some(number) = value.as_f64() {
                let unit = name.rsplit('_').next().unwrap_or_default();
                issues.range(&path, number, SIGMA, unit);
            }
            walk(value, &path, issues);
        }
    }
    let written = serde_json::to_value(u).unwrap_or(Value::Null);
    walk(&written, "uncertainty", issues);
}

/// Every name in `uncertainty.assumed_exact` is a camera parameter without a stated uncertainty.
fn check_assumed_exact(spec: &CellSpec, issues: &mut Issues) {
    let names = &spec.uncertainty.assumed_exact;
    // `check_camera_model` reports a camera model whose parameters have no names.
    let Ok(errors) = spec.camera_errors() else {
        return;
    };
    for (i, name) in names.iter().enumerate() {
        let problem = match errors.iter().find(|(known, _)| known == name) {
            None => "is not a parameter of a camera of this cell",
            Some((_, Some(_))) => "has an uncertainty in this file, so it is not exact",
            Some(_) if names[..i].contains(name) => "is listed twice",
            Some(_) => continue,
        };
        let path = format!("uncertainty.assumed_exact[{i}]");
        issues.push(path, format!("`{name}` {problem}"));
    }
}

/// What a sensor is fixed to.
#[derive(Clone, Copy)]
enum Mount {
    /// A link of the robot. [`check_robot`] checks that it is the tool link.
    Robot,
    World,
}

/// [`check_view`] for the camera and the stereo pair whose roles start with `place`.
fn check_views(
    spec: &CellSpec,
    (place, mono, pair): (&str, &Option<String>, &Option<StereoRole>),
    anchor: &Isometry3<f64>,
    issues: &mut Issues,
) {
    for (role, id) in [
        ("camera", mono.as_ref()),
        ("stereo.left", pair.as_ref().map(|p| &p.left)),
        ("stereo.right", pair.as_ref().map(|p| &p.right)),
    ] {
        if let Some(camera) = spec.scene.cameras.iter().find(|c| Some(&c.id) == id) {
            let path = format!("roles.{place}_{role}");
            check_view(spec, &path, camera, anchor, issues);
        }
    }
}

/// The pixel at which a camera sees `point`, given in its own frame. The pixel must be at least
/// `margin_px` from the edge of the image.
///
/// # Errors
/// Why the camera does not see the point there.
pub fn pixel_in_view(
    params: &CameraParams,
    [w, h]: [u32; 2],
    point: &Point3<f64>,
    margin_px: f64,
) -> Result<[f64; 2], String> {
    let model = params.build().map_err(|e| e.to_string())?;
    let px = model
        .project_point(point)
        .ok_or_else(|| "it is behind the camera".to_owned())?;
    let inside = |at: f64, size: u32| (margin_px..=f64::from(size - 1) - margin_px).contains(&at);
    if !inside(px.x, w) || !inside(px.y, h) {
        let mut text = format!("it is at ({:.0}, {:.0}) px, outside {w} x {h}", px.x, px.y);
        if margin_px > 0.0 {
            text += &format!(" less {margin_px:.0} px on each side");
        }
        return Err(text);
    }
    if model.backproject_pixel(&px).direction.angle(&point.coords) > 1e-3 {
        // Strong distortion folds points from outside the view into the image.
        let angle = point.coords.angle(&Vector3::z()).to_degrees();
        return Err(format!(
            "it is {angle:.0} deg off its axis, where the distortion model no longer holds"
        ));
    }
    Ok([px.x, px.y])
}

/// `camera` must see the centre of the table: in front of it and inside the image. `anchor` is
/// the pose in the world of the link that the camera hangs on.
fn check_view(
    spec: &CellSpec,
    path: &str,
    camera: &CameraSpec,
    anchor: &Isometry3<f64>,
    issues: &mut Issues,
) {
    let (Some((_, camera_pose)), Some((_, world_se3_table)), Ok(_)) = (
        anchored_pose(&spec.scene, &camera.id),
        anchored_pose(&spec.scene, &spec.roles.table),
        camera.params.build(),
    ) else {
        return;
    };
    let centre = Point3::from(world_se3_table.translation.vector);
    let p = (anchor * camera_pose).inverse() * centre;
    if let Err(why) = pixel_in_view(&camera.params, camera.resolution, &p, 0.0) {
        // `anchor` of a wrist camera depends on the home position.
        let home = if path.starts_with("roles.wrist") {
            ", the robot's initial_q"
        } else {
            ""
        };
        let message = format!(
            "`{}` must see the centre of the table, but {why}; the cause can be the pose of the \
             camera (is its rotation written as x, y, z, w?){home} or the pose of the table \
             frame `{}`",
            camera.id, spec.roles.table
        );
        issues.push(path, message);
    }
}

/// `id` must be fixed to its mount, directly or through rigs and frames.
fn check_attached(spec: &CellSpec, path: &str, id: &str, mount: Mount, issues: &mut Issues) {
    let Some((anchor, _)) = anchored_pose(&spec.scene, id) else {
        return;
    };
    let on_robot = matches!(anchor.parse(),
        Ok(ParsedFrameRef::RobotLink { robot, .. }) if robot == spec.roles.robot);
    let (ok, wanted) = match mount {
        Mount::Robot => (on_robot, "a link of the robot"),
        Mount::World => (anchor == FrameRef::world(), "the world"),
    };
    let message = format!("`{id}` must be fixed to {wanted}, but it is fixed to `{anchor}`");
    issues.require(ok, path, message);
}

fn check_camera_model(path: &str, camera: &CameraSpec, issues: &mut Issues) {
    let k = &camera.params.intrinsics;
    for (name, f) in [("fx", k.fx), ("fy", k.fy)] {
        let path = format!("{path}.params.intrinsics.{name}");
        issues.range(&path, f, FOCAL_PX, "px");
    }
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
    let params = serde_json::to_value(&camera.params).unwrap_or(Value::Null);
    for (name, value) in params["distortion"].as_object().into_iter().flatten() {
        let path = format!("{path}.params.distortion.{name}");
        // Every model that solves for the undistorted ray names its steps `iters`.
        if name == "iters" {
            let iters = value.as_u64().unwrap_or(0);
            issues.require(
                iters <= MAX_UNDISTORT_ITERS,
                path,
                format!("must be between 0 and {MAX_UNDISTORT_ITERS}, got {iters}"),
            );
        } else if let Some(value) = value.as_f64() {
            issues.range(&path, value, DISTORTION, "");
        }
    }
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
    let (path, max) = ("laser_plane.offset_m", COORDINATE_M[1]);
    issues.require(
        plane.offset_m > 0.0 && plane.offset_m <= max,
        path,
        format!("must be > 0 and at most {max} m, got {}", plane.offset_m),
    );
    let normal = Vector3::from(plane.normal);
    if (normal.norm() - 1.0).abs() > UNIT_NORMAL_TOLERANCE {
        let message = format!("must have length 1, got {}", normal.norm());
        issues.push("laser_plane.normal", message);
        return;
    }

    let Some(id) = role else { return };
    let Some(LaserSpec { id, .. }) = spec.scene.lasers.iter().find(|l| &l.id == id) else {
        issues.push("roles.laser", format!("no laser `{id}` in scene.lasers"));
        return;
    };
    check_attached(spec, "roles.laser", id, Mount::Robot, issues);
    let camera = spec.roles.wrist_camera.as_ref();
    let (Some((laser_link, tool_se3_laser)), Some((camera_link, tool_se3_camera))) = (
        anchored_pose(&spec.scene, id),
        camera.and_then(|c| anchored_pose(&spec.scene, c)),
    ) else {
        return;
    };
    if laser_link != camera_link {
        // One of the two is not on the tool link, which `check_robot` reports.
        return;
    }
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
    for m in spec.scene.mounted() {
        for (axis, value) in m.parent_se3_self.translation.vector.iter().enumerate() {
            let item = format!("scene.{}[{}]", m.kind, m.index);
            let path = format!("{item}.parent_se3_self.translation[{axis}]");
            issues.range(&path, *value, COORDINATE_M, "m");
        }
    }
    issues.range("floor_z_m", spec.floor_z_m, COORDINATE_M, "m");
    for (i, c) in spec.arm_capsules.iter().enumerate() {
        let path = format!("arm_capsules[{i}].radius_m");
        issues.range(&path, c.radius_m, CAPSULE_RADIUS_M, "m");
    }
    for i in 0..2 {
        let path = format!("table_size_m[{i}]");
        issues.range(&path, spec.table_size_m[i], TABLE_SIDE_M, "m");
        let path = format!("pedestal_size_m[{i}]");
        issues.range(&path, spec.pedestal_size_m[i], PEDESTAL_SIDE_M, "m");
    }

    let a = &spec.appearance;
    check_light(&a.light, issues);
    for (name, value, limits, unit) in [
        ("ambient_fraction", a.ambient_fraction, AMBIENT, ""),
        ("floor_albedo", a.floor_albedo, FRACTION, ""),
        ("table.grain_contrast", a.table.grain_contrast, FRACTION, ""),
        (
            "table.scratch_contrast",
            a.table.scratch_contrast,
            FRACTION,
            "",
        ),
        (
            "table.max_scratch_length_mm",
            a.table.max_scratch_length_mm,
            SCRATCH_LEN_MM,
            "mm",
        ),
    ] {
        issues.range(&format!("appearance.{name}"), value, limits, unit);
    }
    let n = a.table.scratches;
    issues.require(
        n <= MAX_SCRATCHES,
        "appearance.table.scratches",
        format!("must be between 0 and {MAX_SCRATCHES}, got {n}"),
    );
}

/// The light panel must hang above the table and shine on its centre. The renderer sets the
/// exposure by the light that arrives there.
fn check_light(light: &LightPanelSpec, issues: &mut Issues) {
    let pose = light.table_se3_light();
    let norm = pose.rotation.quaternion().norm();
    if (norm - 1.0).abs() > UNIT_QUATERNION_TOLERANCE {
        let message = format!("must have length 1, got {norm}");
        issues.push("appearance.light.rotation_xyzw", message);
        return;
    }
    for (axis, value) in light.position_m.iter().enumerate() {
        let path = format!("appearance.light.position_m[{axis}]");
        issues.range(&path, *value, COORDINATE_M, "m");
    }
    for (i, side) in light.size_m.iter().enumerate() {
        let path = format!("appearance.light.size_m[{i}]");
        issues.range(&path, *side, LIGHT_SIDE_M, "m");
    }
    let [nx, ny] = light.samples;
    let total = nx.checked_mul(ny);
    issues.require(
        total.is_some_and(|n| (1..=MAX_LIGHT_SAMPLES).contains(&n)),
        "appearance.light.samples",
        format!("must be 1 to {MAX_LIGHT_SAMPLES} in total, got {nx} x {ny}"),
    );

    let [hx, hy] = light.size_m.map(|side| 0.5 * side);
    let lowest = [[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]]
        .map(|[x, y]| (pose * Point3::new(x, y, 0.0)).z)
        .into_iter()
        .fold(f64::INFINITY, f64::min);
    let table_centre = pose.inverse() * Point3::origin();
    issues.require(
        lowest > 0.0 && table_centre.z < 0.0,
        "appearance.light",
        "the whole panel must be above the table and shine down on the table's centre along its \
         own -Z axis",
    );
}

/// The rules between a valid file and the robot model it names.
pub(super) fn check_robot(cell: &Cell) -> Checked<()> {
    let (spec, robot) = (cell.spec(), cell.robot());
    FrameGraph::build(&spec.scene, &[robot.links().to_vec()]).map_err(|e| in_scene(&e))?;

    let mut issues = Issues::default();
    let roles = &spec.roles;
    let pair = roles.wrist_stereo.as_ref();
    // Kinematics and control move the manifest's tool link.
    let tool = cell.tool_frame();
    for (path, id) in [
        ("roles.wrist_camera", roles.wrist_camera.as_ref()),
        ("roles.wrist_stereo.left", pair.map(|p| &p.left)),
        ("roles.wrist_stereo.right", pair.map(|p| &p.right)),
        ("roles.laser", roles.laser.as_ref()),
    ] {
        if let Some(id) = id
            && let Some((anchor, _)) = anchored_pose(&spec.scene, id)
        {
            let message = format!(
                "`{id}` must be fixed to the robot's tool link `{tool}`, but it is fixed to \
                 `{anchor}`"
            );
            issues.require(anchor == tool, path, message);
        }
    }
    if let Some(q) = &spec.scene.robots[0].initial_q
        && let Err(e) = robot.check_q(q, 0.0)
    {
        issues.push("scene.robots[0].initial_q", e.to_string());
        return issues.finish();
    }
    let home = spec.scene.robots[0].initial_q.as_deref();
    if let Some(world_se3_tool) = home.map(|q| robot.link_poses(q)[robot.tcp_link()]) {
        let wrist = ("wrist", &roles.wrist_camera, &roles.wrist_stereo);
        check_views(spec, wrist, &world_se3_tool, &mut issues);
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
    for visual in &cell.robot_manifest().visuals {
        issues.require(
            robot.link_index(&visual.link).is_some(),
            MANIFEST_FIELD,
            format!(
                "the manifest has a mesh for `{0}`, but no link `{0}` in the URDF",
                visual.link
            ),
        );
    }
    issues.finish()
}
