//! The cell file `vg-cell/1`: robot, cameras, laser and table as the system is told about them
//! (ADR 0020).
//!
//! A cell file holds **assumed** values only: nominal geometry and calibration results. The
//! simulator derives the true cell from it by applying a scenario's deviations
//! ([`Workcell::from_cell`](crate::Workcell::from_cell)), so nothing read from a cell file can
//! give the true calibration away.
//!
//! [`CellSpec::from_json`] reads and checks the document alone. [`Cell::load`] also reads the
//! robot it names and checks the two against each other.

mod validate;

use std::path::Path;
use std::sync::OnceLock;

use etendue_kinematics::RobotModel;
use etendue_scene::{FrameRef, Issue, RobotManifest, SceneSpec, ValidationError};
use nalgebra::Isometry3;
use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};
use vg_core::{
    CalibrationSet, CalibrationUncertainty, CameraCalibration, LaserPlaneCalibration,
    StereoRigCalibration,
};

use crate::appearance::CellAppearance;
use crate::error::{Result, SimError};
use crate::workcell::{ExternalCameraOverride, UR5E_MANIFEST_JSON};

/// The format this version reads and writes.
pub const CELL_FORMAT: &str = "vg-cell/1";

/// The built-in cell file, `assets/cells/ur5e-bench.json`.
pub const UR5E_BENCH_CELL_JSON: &str = include_str!("../../../../assets/cells/ur5e-bench.json");
const UR5E_URDF: &str = include_str!("../../../../assets/robots/ur5e/robot.urdf");

/// Result of reading or checking a cell: every problem found, each with its field.
type Checked<T> = std::result::Result<T, ValidationError>;

/// A cell file.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CellSpec {
    /// Format and version; must be [`CELL_FORMAT`].
    pub format: String,
    /// Label of the calibration in this file. Every run log repeats it.
    pub calibration_version: String,
    /// Frames, robot, rigs, cameras and lasers. The robot's base is the world frame.
    pub scene: SceneSpec,
    /// Which scene items guidance uses, and for what.
    pub roles: CellRoles,
    /// The calibrated light sheet of the wrist laser, in the wrist camera's frame. Absent when
    /// the cell has no calibrated laser.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub laser_plane: Option<LaserPlaneCalibration>,
    /// How well the calibration is known.
    pub uncertainty: CellUncertainty,
    /// The arm as capsules, for shadows and occlusion.
    pub arm_capsules: Vec<CapsuleSpec>,
    /// Light, tabletop and part material.
    pub appearance: CellAppearance,
    /// Size of the worktable top along the table frame's X and Y, centred on it (metres).
    pub table_size_m: [f64; 2],
    /// World height of the floor (metres).
    pub floor_z_m: f64,
    /// Footprint of the robot pedestal, centred under the robot base (metres).
    pub pedestal_size_m: [f64; 2],
}

/// Which scene items play which role. Robot, tool and table are required. An absent role means
/// that the cell does not have the item; nothing takes its place.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CellRoles {
    /// Robot id.
    pub robot: String,
    /// Link of the robot that carries the wrist sensors: the tool link of its manifest.
    pub tool: String,
    /// Frame at the centre of the worktable's work plane, `+Z` up.
    pub table: String,
    /// Camera on the tool.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wrist_camera: Option<String>,
    /// Camera fixed to the world.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub external_camera: Option<String>,
    /// Stereo pair on the tool.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wrist_stereo: Option<StereoRole>,
    /// Stereo pair fixed to the world.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub external_stereo: Option<StereoRole>,
    /// The laser that [`CellSpec::laser_plane`] describes. It is only drawn.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub laser: Option<String>,
}

/// The two cameras of a stereo pair.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StereoRole {
    /// Left camera id. The right camera lies on its `+X` side.
    pub left: String,
    /// Right camera id.
    pub right: String,
}

/// One-sigma uncertainty of the calibration. Every value is required: an uncertainty that is
/// not known must not read as a small one.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CellUncertainty {
    /// Smallest pixel localisation error (px).
    pub pixel_noise_floor_px: f64,
    /// Wrist camera position in the tool frame, per axis (mm).
    pub eih_pos_sigma_mm: f64,
    /// Wrist camera rotation (deg).
    pub eih_rot_sigma_deg: f64,
    /// Height of the table plane (mm).
    pub table_z_sigma_mm: f64,
    /// Focal length (px).
    pub focal_sigma_px: f64,
    /// Principal point (px).
    pub principal_sigma_px: f64,
    /// Wrist stereo pair; present exactly when the cell has that pair.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wrist_stereo: Option<StereoUncertainty>,
    /// External stereo pair; present exactly when the cell has that pair.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub external_stereo: Option<StereoUncertainty>,
}

/// One-sigma uncertainty of a stereo pair's relative pose.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StereoUncertainty {
    /// Baseline (mm).
    pub baseline_sigma_mm: f64,
    /// Angle between the two cameras (deg).
    pub vergence_sigma_deg: f64,
}

/// A capsule between the origins of two robot links.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CapsuleSpec {
    /// Name of the arm segment.
    pub name: String,
    /// Link at one end.
    pub from_link: String,
    /// Link at the other end.
    pub to_link: String,
    /// Radius (metres).
    pub radius_m: f64,
}

/// Parse a JSON document; an error names the field and the line.
fn parse_json<T: DeserializeOwned>(text: &str) -> Checked<T> {
    let mut de = serde_json::Deserializer::from_str(text);
    let value = serde_path_to_error::deserialize(&mut de).map_err(|e| {
        let path = e.path().to_string();
        issue(if path == "." { "document" } else { &path }, e.inner())
    })?;
    de.end().map_err(|e| issue("document", e))?;
    Ok(value)
}

/// A validation error with one problem.
fn issue(path: &str, message: impl ToString) -> ValidationError {
    ValidationError {
        issues: vec![Issue {
            path: path.to_owned(),
            message: message.to_string(),
        }],
    }
}

impl CellSpec {
    /// Read a cell file and check everything that needs no robot model.
    ///
    /// # Errors
    /// Every problem found, each with the path of its field.
    pub fn from_json(text: &str) -> Checked<Self> {
        // The version first: another version may have other fields.
        #[derive(Deserialize)]
        struct Header {
            format: Option<serde_json::Value>,
        }
        let header: Header = parse_json(text)?;
        validate::check_format(header.format.as_ref())?;

        let spec: Self = parse_json(text)?;
        validate::check_unknown_fields(&parse_json(text)?, &spec)?;
        spec.validate()?;
        Ok(spec)
    }

    /// Check everything that needs no robot model.
    ///
    /// # Errors
    /// Every problem found, each with the path of its field.
    pub fn validate(&self) -> Checked<()> {
        validate::check_spec(self)
    }

    /// The frame every wrist sensor is attached to, `"<robot>/<tool>"`.
    #[must_use]
    pub fn tool_frame(&self) -> FrameRef {
        FrameRef::robot_link(&self.roles.robot, &self.roles.tool)
    }

    /// Calibration of the scene camera `id`, with its pose in the tool link or the world.
    fn camera(&self, id: &str) -> Option<CameraCalibration> {
        let camera = self.scene.cameras.iter().find(|c| c.id == id)?;
        Some(CameraCalibration {
            params: camera.params.clone(),
            resolution: camera.resolution,
            parent_se3_camera: anchored_pose(&self.scene, id)?.1,
        })
    }

    fn stereo(
        &self,
        role: Option<&StereoRole>,
        sigma: Option<StereoUncertainty>,
    ) -> Option<StereoRigCalibration> {
        let (role, sigma) = (role?, sigma?);
        let (left, right) = (self.camera(&role.left)?, self.camera(&role.right)?);
        Some(StereoRigCalibration {
            left_se3_right: left.parent_se3_camera.inverse() * right.parent_se3_camera,
            left,
            right,
            baseline_sigma_mm: sigma.baseline_sigma_mm,
            vergence_sigma_deg: sigma.vergence_sigma_deg,
        })
    }
}

/// The world or robot link that `id` is attached to, through any number of rigs and frames, and
/// its pose there. `None` for an unknown id or a chain that does not end.
fn anchored_pose(scene: &SceneSpec, id: &str) -> Option<(FrameRef, Isometry3<f64>)> {
    let find = |id: &str| scene.mounted().find(|m| m.id == id);
    let mut item = find(id)?;
    let mut poses = vec![*item.parent_se3_self];
    while let Some(parent) = find(item.parent.as_str()) {
        if poses.len() > scene.mounted().count() {
            return None;
        }
        poses.push(*parent.parent_se3_self);
        item = parent;
    }
    let pose = poses.into_iter().rev().reduce(|a, b| a * b)?;
    Some((item.parent.clone(), pose))
}

/// Number of rigs, frames and sensors between `id` and the world or robot link.
fn depth(scene: &SceneSpec, id: &str) -> usize {
    let parent = |id: &str| scene.mounted().find(|m| m.id == id).map(|m| m.parent);
    std::iter::successors(parent(id), |p| parent(p.as_str())).count()
}

/// Move the scene item `id` to `anchor_se3_item` in the world or robot link it is attached to,
/// leaving its parents where they are.
fn place(scene: &mut SceneSpec, id: &str, anchor_se3_item: &Isometry3<f64>) {
    let parent = scene
        .mounted()
        .find(|m| m.id == id)
        .map(|m| m.parent.clone());
    let pose = match parent.and_then(|p| anchored_pose(scene, p.as_str())) {
        Some((_, anchor_se3_parent)) => anchor_se3_parent.inverse() * anchor_se3_item,
        None => *anchor_se3_item,
    };
    let rigs = scene
        .rigs
        .iter_mut()
        .map(|r| (&r.id, &mut r.parent_se3_self));
    let cameras = scene
        .cameras
        .iter_mut()
        .map(|c| (&c.id, &mut c.parent_se3_self));
    let lasers = scene
        .lasers
        .iter_mut()
        .map(|l| (&l.id, &mut l.parent_se3_self));
    for (item, parent_se3_self) in rigs.chain(cameras).chain(lasers) {
        if item == id {
            *parent_se3_self = pose;
        }
    }
}

/// The scene of `spec` with its sensors where the true calibration `truth` puts them.
///
/// The cameras with a role go to their true poses. A hand-eye error is an error of the sensor
/// head, so a rig that directly carries a wrist sensor moves with the wrist camera. The laser
/// follows its true light sheet. Everything else stays where the file puts it.
pub(crate) fn true_scene(
    spec: &CellSpec,
    assumed: &CalibrationSet,
    truth: &CalibrationSet,
) -> SceneSpec {
    let roles = &spec.roles;
    let (true_head, assumed_head) = (
        truth.eye_in_hand.parent_se3_camera,
        assumed.eye_in_hand.parent_se3_camera,
    );
    // Items that move, with their true pose in the world or the tool link.
    let mut moved: Vec<(&str, Isometry3<f64>)> = Vec::new();

    let wrist = roles
        .wrist_camera
        .iter()
        .chain(roles.wrist_stereo.iter().flat_map(|s| [&s.left, &s.right]))
        .chain(&roles.laser);
    let heads: Vec<&str> = wrist
        .filter_map(|id| spec.scene.mounted().find(|m| m.id == id))
        .map(|m| m.parent.as_str())
        .collect();
    for rig in &spec.scene.rigs {
        if heads.contains(&rig.id.as_str())
            && let Some((_, pose)) = anchored_pose(&spec.scene, &rig.id)
        {
            moved.push((&rig.id, true_head * (assumed_head.inverse() * pose)));
        }
    }

    let mono = [
        (&roles.wrist_camera, &truth.eye_in_hand),
        (&roles.external_camera, &truth.external),
    ];
    for (role, camera) in mono {
        if let Some(id) = role {
            moved.push((id, camera.parent_se3_camera));
        }
    }
    let pairs = [
        (&roles.wrist_stereo, &truth.stereo_eih),
        (&roles.external_stereo, &truth.stereo_ext),
    ];
    for (role, rig) in pairs {
        if let (Some(role), Some(rig)) = (role, rig) {
            moved.push((&role.left, rig.left.parent_se3_camera));
            moved.push((&role.right, rig.right.parent_se3_camera));
        }
    }
    if let Some(id) = &roles.laser
        && let Some((_, tool_se3_laser)) = anchored_pose(&spec.scene, id)
        && let (Some(from), Some(to)) = (&assumed.laser_plane, &truth.laser_plane)
    {
        let sheet = sheet_motion(from, to);
        moved.push((
            id,
            true_head * sheet * (assumed_head.inverse() * tool_se3_laser),
        ));
    }

    // Parents first: a sensor may be attached to another one.
    moved.sort_by_key(|(id, _)| depth(&spec.scene, id));
    let mut scene = spec.scene.clone();
    for (id, pose) in &moved {
        place(&mut scene, id, pose);
    }
    scene
}

/// The smallest rigid motion, in the camera frame, that carries the light sheet `from` onto
/// `to`.
fn sheet_motion(from: &LaserPlaneCalibration, to: &LaserPlaneCalibration) -> Isometry3<f64> {
    use nalgebra::{Translation3, UnitQuaternion, Vector3};
    let (a, b) = (Vector3::from(from.normal_cam), Vector3::from(to.normal_cam));
    let turn = UnitQuaternion::rotation_between(&a, &b).unwrap_or_else(UnitQuaternion::identity);
    Isometry3::from_parts(Translation3::from(b * (from.offset_m - to.offset_m)), turn)
}

/// A cell file together with the robot model it names, checked against each other.
#[derive(Clone)]
pub struct Cell {
    spec: CellSpec,
    robot: RobotModel,
}

impl Cell {
    /// Join a cell file with its robot model.
    ///
    /// # Errors
    /// Every problem of the file ([`CellSpec::validate`]) or of the two together: a tool link
    /// that is not the robot's, a home pose outside its limits, a link it does not have.
    pub fn new(spec: CellSpec, robot: RobotModel) -> Checked<Self> {
        spec.validate()?;
        validate::check_robot(&spec, &robot)?;
        Ok(Self { spec, robot })
    }

    /// Read a cell file and the robot it names. The robot's manifest is found relative to the
    /// cell file, and its URDF relative to the manifest.
    ///
    /// # Errors
    /// [`SimError::Cell`] with the file and every problem found in it.
    pub fn load(path: &Path) -> Result<Self> {
        let in_file = |error| SimError::Cell {
            file: path.display().to_string(),
            error,
        };
        let read = |path: &Path, field: &str| {
            std::fs::read_to_string(path)
                .map_err(|e| in_file(issue(field, format!("cannot read {}: {e}", path.display()))))
        };
        let spec = CellSpec::from_json(&read(path, "document")?).map_err(in_file)?;

        let field = "scene.robots[0].manifest";
        let folder = |p: &Path| p.parent().map(Path::to_path_buf).unwrap_or_default();
        let manifest_path = folder(path).join(&spec.scene.robots[0].manifest);
        let manifest: RobotManifest = parse_json(&read(&manifest_path, field)?).map_err(|e| {
            let text = format!("{}: {}", manifest_path.display(), e.issues[0]);
            in_file(issue(field, text))
        })?;
        let urdf = read(&folder(&manifest_path).join(&manifest.urdf), field)?;
        let robot =
            RobotModel::from_urdf_str(&urdf, &manifest).map_err(|e| in_file(issue(field, e)))?;
        Self::new(spec, robot).map_err(in_file)
    }

    /// The built-in UR5e cell ([`UR5E_BENCH_CELL_JSON`]). Its files are part of the program, so
    /// it needs no file system.
    ///
    /// # Panics
    /// If the embedded files are not valid, which a test excludes.
    #[must_use]
    pub fn ur5e_bench() -> &'static Self {
        static CELL: OnceLock<Cell> = OnceLock::new();
        CELL.get_or_init(|| {
            // Without the reader for a user's files, which would make the WebAssembly module
            // larger. A test reads the same file with it.
            let spec = serde_json::from_str(UR5E_BENCH_CELL_JSON).expect("built-in cell file");
            let manifest =
                serde_json::from_str(UR5E_MANIFEST_JSON).expect("built-in robot manifest");
            let robot = RobotModel::from_urdf_str(UR5E_URDF, &manifest).expect("built-in robot");
            Self::new(spec, robot).expect("built-in cell fits its robot")
        })
    }

    /// The cell file.
    #[must_use]
    pub const fn spec(&self) -> &CellSpec {
        &self.spec
    }

    /// The robot model.
    #[must_use]
    pub const fn robot(&self) -> &RobotModel {
        &self.robot
    }

    /// The calibration that perception and control are given.
    ///
    /// # Errors
    /// [`SimError::MissingRole`] when the cell has no wrist camera, external camera or laser
    /// plane: [`CalibrationSet`] cannot express their absence.
    pub fn assumed_calibration(&self) -> Result<CalibrationSet> {
        let spec = &self.spec;
        let camera = |role: &Option<String>, name| {
            role.as_deref()
                .and_then(|id| spec.camera(id))
                .ok_or(SimError::MissingRole(name))
        };
        let table = anchored_pose(&spec.scene, &spec.roles.table);
        let u = &spec.uncertainty;
        Ok(CalibrationSet {
            eye_in_hand: camera(&spec.roles.wrist_camera, "wrist_camera")?,
            external: camera(&spec.roles.external_camera, "external_camera")?,
            stereo_eih: spec.stereo(spec.roles.wrist_stereo.as_ref(), u.wrist_stereo),
            stereo_ext: spec.stereo(spec.roles.external_stereo.as_ref(), u.external_stereo),
            world_se3_table: table.ok_or(SimError::MissingRole("table"))?.1,
            uncertainty: CalibrationUncertainty {
                pixel_noise_floor_px: u.pixel_noise_floor_px,
                eih_pos_sigma_mm: u.eih_pos_sigma_mm,
                eih_rot_sigma_deg: u.eih_rot_sigma_deg,
                table_z_sigma_mm: u.table_z_sigma_mm,
                focal_sigma_px: u.focal_sigma_px,
                principal_sigma_px: u.principal_sigma_px,
            },
            laser_plane: Some(
                spec.laser_plane
                    .ok_or(SimError::MissingRole("laser_plane"))?,
            ),
            version: spec.calibration_version.clone(),
        })
    }

    /// This cell with another external camera, mounted at `external.table_se3_camera`. It is a
    /// different cell, not a deviation: the system is told about the new camera.
    ///
    /// # Errors
    /// [`SimError::MissingRole`] when the cell has no external camera to replace, and
    /// [`SimError::Scene`] when the camera is not valid.
    pub fn with_external_camera(&self, external: &ExternalCameraOverride) -> Result<Self> {
        let mut cell = self.clone();
        let world_se3_table = anchored_pose(&self.spec.scene, &self.spec.roles.table)
            .ok_or(SimError::MissingRole("table"))?
            .1;
        let camera = cell
            .spec
            .scene
            .cameras
            .iter_mut()
            .find(|c| Some(&c.id) == self.spec.roles.external_camera.as_ref())
            .ok_or(SimError::MissingRole("external_camera"))?;
        camera.parent = FrameRef::world();
        camera.parent_se3_self = world_se3_table * external.table_se3_camera;
        camera.params = external.params.clone();
        camera.resolution = external.resolution;
        cell.spec.validate()?;
        Ok(cell)
    }
}

#[cfg(test)]
mod tests;
