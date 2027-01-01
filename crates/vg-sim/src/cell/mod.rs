//! The cell file `vg-cell/1`: robot, cameras, laser and table as the system is told about them
//! (ADR 0020).
//!
//! A cell file holds **assumed** values only: nominal geometry and calibration results. The
//! simulator derives the true cell from it by applying a scenario's deviations
//! ([`Workcell::from_cell`](crate::Workcell::from_cell)), so nothing read from a cell file can
//! give the true calibration away.
//!
//! [`CellSpec::from_json`] reads and checks the document alone. [`Cell::load`] also reads the
//! robot it names and checks the two against each other. [`CellFolder`] does the same for a
//! server, which must not open a file outside one folder.

mod built_in;
mod folder;
mod support;
mod tool;
mod validate;

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use etendue_kinematics::RobotModel;
use etendue_scene::{
    FrameRef, Issue, RobotManifest, SceneSpec, UNIT_QUATERNION_TOLERANCE, ValidationError,
};
use nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion};
use serde::de::DeserializeOwned;
use serde::{Deserialize, Deserializer, Serialize};
use vg_core::{
    CalibrationCovariance, CalibrationSet, CalibrationUncertainty, CameraCalibration, CellId,
    LaserPlaneCalibration, Observer, StereoRigCalibration, camera_parameters, fnv1a64, mm_to_m,
};

use crate::appearance::{AreaLight, CellAppearance, TableMaterial};
use crate::error::{Result, SimError};
use crate::workcell::ExternalCameraOverride;

pub use built_in::{
    BUILT_IN_CELL_JSON, BUILT_IN_ROBOT_JSON, FIXED_CAMERA_CELL, GRAZING_LASER_CELL,
};
pub use folder::CellFolder;
pub use tool::{TipView, ToolSpec, ToolUncertainties, ToolUncertainty};
pub use validate::pixel_in_view;

/// The format this version reads and writes.
pub const CELL_FORMAT: &str = "vg-cell/1";

/// Field of a cell file that names the robot's files.
const MANIFEST_FIELD: &str = "scene.robots[0].manifest";
/// The same with the field of the manifest that names the meshes.
const MESHES_FIELD: &str = "scene.robots[0].manifest: visuals";

/// Largest deviation of a rotation quaternion's length from 1 in a file.
const QUATERNION_TOLERANCE: f64 = 1e-6;

/// Result of reading or checking a cell: every problem found, each with its field.
type Checked<T> = std::result::Result<T, ValidationError>;

/// A cell file. The book's page "The cell file" lists every field with its unit, frame and range.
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
    /// The calibrated light sheet of the wrist laser. Absent when the cell has no calibrated
    /// laser.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub laser_plane: Option<LaserPlaneSpec>,
    /// The tool at the robot's tool link, at most one. Without it the tool link stands for the
    /// tool.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tools: Vec<ToolSpec>,
    /// How well the calibration is known.
    pub uncertainty: CellUncertainty,
    /// The arm as capsules, for shadows and occlusion.
    pub arm_capsules: Vec<CapsuleSpec>,
    /// Light, tabletop and floor.
    pub appearance: AppearanceSpec,
    /// Size of the worktable top along the table frame's X and Y, centred on it (metres).
    pub table_size_m: [f64; 2],
    /// World height of the floor (metres).
    pub floor_z_m: f64,
    /// Footprint of the robot pedestal, centred under the robot base (metres).
    pub pedestal_size_m: [f64; 2],
}

/// Which scene items play which role. Robot and table are required. An absent role means that
/// the cell does not have the item; nothing takes its place. The wrist sensors are fixed to the
/// tool link of the robot's manifest.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CellRoles {
    /// Robot id.
    pub robot: String,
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
    /// The laser that [`CellSpec::laser_plane`] describes. Guidance uses the plane; nothing draws
    /// or reads this laser yet, so the simulator refuses a cell that has the role.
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

/// The calibrated light sheet of the wrist laser, in the wrist camera's frame: the points `X`
/// with `normal · X + offset_m = 0`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LaserPlaneSpec {
    /// Unit normal.
    pub normal: [f64; 3],
    /// Offset (metres), positive: the normal points from the sheet to the camera.
    pub offset_m: f64,
}

/// An uncertainty as the file states it. `None`: the block is absent, because the cell does not
/// have the item. `Some(None)`: the block is `null`, the uncertainty is not known. No number
/// ever replaces a `null`.
pub type Stated<T> = Option<Option<T>>;

/// Reads a block that is there; serde's default handles one that is not.
fn stated<'de, D: Deserializer<'de>, T: Deserialize<'de>>(
    de: D,
) -> std::result::Result<Stated<T>, D::Error> {
    Option::deserialize(de).map(Some)
}

/// One-sigma uncertainty of the calibration, one block for each calibrated item. A block is
/// required exactly when the cell has the item, and may be `null` ([`Stated`]).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CellUncertainty {
    /// Smallest error of an edge or feature position in the image (px).
    pub pixel_noise_floor_px: f64,
    /// The robot itself. Always required; `None` is `null`.
    #[serde(deserialize_with = "Option::deserialize")]
    pub robot: Option<RobotUncertainty>,
    /// The table frame. Always required; `None` is `null`.
    #[serde(deserialize_with = "Option::deserialize")]
    pub table: Option<TableUncertainty>,
    /// Wrist camera, in the tool link.
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        deserialize_with = "stated"
    )]
    pub wrist_camera: Stated<CameraUncertainty>,
    /// External camera, in the world.
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        deserialize_with = "stated"
    )]
    pub external_camera: Stated<CameraUncertainty>,
    /// Wrist stereo pair.
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        deserialize_with = "stated"
    )]
    pub wrist_stereo: Stated<StereoUncertainty>,
    /// External stereo pair.
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        deserialize_with = "stated"
    )]
    pub external_stereo: Stated<StereoUncertainty>,
    /// The laser plane, in the wrist camera's frame.
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        deserialize_with = "stated"
    )]
    pub laser_plane: Stated<LaserPlaneUncertainty>,
    /// The tip of each tool, in the tool link, by the id of the tool.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub tools: ToolUncertainties,
    /// Camera parameters taken as exact although their uncertainty is not known, by the names of
    /// [`camera_parameters`], such as `wrist_camera.k3`. A run with a true error in one of them
    /// is refused.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub assumed_exact: Vec<String>,
}

/// One-sigma error of the robot itself, apart from any sensor.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotUncertainty {
    /// Constant error of the flange position, from joint zeros and kinematics, for each axis
    /// (mm).
    pub position_sigma_mm: f64,
    /// Constant error of the flange rotation, about each axis (deg).
    pub rotation_sigma_deg: f64,
    /// Noise of each joint angle that is new in every image (deg). It is not the repeatability of
    /// a data sheet, which is a distance at the flange.
    pub joint_noise_sigma_deg: f64,
}

impl RobotUncertainty {
    fn for_guidance(self) -> vg_core::Result<vg_core::RobotUncertainty> {
        vg_core::RobotUncertainty::from_sigmas(
            self.position_sigma_mm,
            self.rotation_sigma_deg,
            self.joint_noise_sigma_deg,
        )
    }
}

/// One-sigma uncertainty of the table frame.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TableUncertainty {
    /// Height of the work plane (mm).
    pub height_sigma_mm: f64,
}

/// One-sigma uncertainty of a calibrated camera.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CameraUncertainty {
    /// Position, for each axis (mm).
    pub position_sigma_mm: f64,
    /// Rotation, about each axis (deg).
    pub rotation_sigma_deg: f64,
    /// Focal length (px).
    pub focal_sigma_px: f64,
    /// Principal point, for each axis (px).
    pub principal_sigma_px: f64,
}

impl CameraUncertainty {
    /// Sigmas (rad, m, px) of the first ten [`camera_parameters`]. The others are those of the
    /// distortion, which the file does not state.
    fn of_parameters(self) -> [f64; 10] {
        let rotation = self.rotation_sigma_deg.to_radians();
        let position = mm_to_m(self.position_sigma_mm);
        let (focal, principal) = (self.focal_sigma_px, self.principal_sigma_px);
        [
            rotation, rotation, rotation, position, position, position, focal, focal, principal,
            principal,
        ]
    }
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

/// One-sigma uncertainty of the laser plane.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LaserPlaneUncertainty {
    /// Offset along the normal (mm).
    pub offset_sigma_mm: f64,
    /// Direction of the normal (deg).
    pub normal_sigma_deg: f64,
}

/// Light, tabletop and floor of the cell. The part's material and the exposure belong to the
/// scenario and the renderer.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AppearanceSpec {
    /// Overhead light panel.
    pub light: LightPanelSpec,
    /// Share of the light at the table's centre that comes from the room and not from the panel.
    pub ambient_fraction: f64,
    /// Albedo of the floor.
    pub floor_albedo: f64,
    /// Surface of the tabletop.
    pub table: TableSurfaceSpec,
}

/// A rectangular light panel above the table. It shines along its own `-Z` axis.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LightPanelSpec {
    /// Centre of the panel in the table frame (metres).
    pub position_m: [f64; 3],
    /// Rotation of the panel in the table frame, as a unit quaternion `x, y, z, w`.
    pub rotation_xyzw: [f64; 4],
    /// Size along the panel's own X and Y (metres).
    pub size_m: [f64; 2],
    /// Samples along X and Y, for soft shadows.
    pub samples: [usize; 2],
}

/// Surface of the tabletop: fine grain and faint scratches.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TableSurfaceSpec {
    /// Seed of the texture.
    pub texture_seed: u64,
    /// Relative variation of the albedo by the grain.
    pub grain_contrast: f64,
    /// Number of scratches.
    pub scratches: usize,
    /// Largest length of a scratch (mm).
    pub max_scratch_length_mm: f64,
    /// Largest relative change of the albedo along a scratch.
    pub scratch_contrast: f64,
}

impl LightPanelSpec {
    /// Pose of the panel in the table frame.
    fn table_se3_light(&self) -> Isometry3<f64> {
        let [x, y, z, w] = self.rotation_xyzw;
        Isometry3::from_parts(
            Translation3::from(self.position_m),
            UnitQuaternion::new_unchecked(Quaternion::new(w, x, y, z)),
        )
    }
}

impl AppearanceSpec {
    /// What the renderer uses: this light, table and floor, with its own part and exposure.
    pub(crate) fn for_renderer(&self) -> CellAppearance {
        CellAppearance {
            light: AreaLight {
                table_se3_light: self.light.table_se3_light(),
                size_m: self.light.size_m,
                samples: self.light.samples,
            },
            ambient_frac: self.ambient_fraction,
            floor_albedo: self.floor_albedo,
            table: TableMaterial {
                texture_seed: self.table.texture_seed,
                grain_contrast: self.table.grain_contrast,
                scratches: self.table.scratches,
                max_scratch_len_mm: self.table.max_scratch_length_mm,
                scratch_contrast: self.table.scratch_contrast,
            },
            ..CellAppearance::default()
        }
    }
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
        // `?`: the text ends before the first field has a name.
        let whole = matches!(path.as_str(), "." | "?");
        issue(if whole { "document" } else { &path }, e.inner())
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

fn unsupported(path: &str, message: &str) -> SimError {
    SimError::UnsupportedCell(issue(path, message))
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

        let mut spec: Self = parse_json(text)?;
        validate::check_unknown_fields(&parse_json(text)?, &spec)?;
        spec.normalise_rotations();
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

    /// Give every rotation length 1 that was written with six digits or more. One that has
    /// length 1 to within [`UNIT_QUATERNION_TOLERANCE`] keeps its numbers, and one that is
    /// further off than [`QUATERNION_TOLERANCE`] stays as it is and fails the validation.
    fn normalise_rotations(&mut self) {
        let normalised = |norm: f64| {
            let off = (norm - 1.0).abs();
            off > UNIT_QUATERNION_TOLERANCE && off <= QUATERNION_TOLERANCE
        };
        let scene = &mut self.scene;
        let frames = scene.frames.iter_mut().map(|i| &mut i.parent_se3_self);
        let robots = scene.robots.iter_mut().map(|i| &mut i.parent_se3_self);
        let rigs = scene.rigs.iter_mut().map(|i| &mut i.parent_se3_self);
        let cameras = scene.cameras.iter_mut().map(|i| &mut i.parent_se3_self);
        let lasers = scene.lasers.iter_mut().map(|i| &mut i.parent_se3_self);
        let tools = self.tools.iter_mut().map(|i| &mut i.parent_se3_self);
        for pose in frames
            .chain(robots)
            .chain(rigs)
            .chain(cameras)
            .chain(lasers)
            .chain(tools)
        {
            let q = *pose.rotation.quaternion();
            if normalised(q.norm()) {
                pose.rotation = UnitQuaternion::new_normalize(q);
            }
        }
        let q = &mut self.appearance.light.rotation_xyzw;
        let norm = q.iter().map(|v| v * v).sum::<f64>().sqrt();
        if normalised(norm) {
            *q = q.map(|v| v / norm);
        }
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

    /// Names of the parameters of every camera with a role, each with the sigma that the file
    /// states for it. External stereo pairs have no names.
    fn camera_errors(&self) -> vg_core::Result<Vec<(String, Option<f64>)>> {
        let (roles, u) = (&self.roles, &self.uncertainty);
        let pair = roles.wrist_stereo.as_ref();
        let mut errors = Vec::new();
        for (observer, id, stated) in [
            (
                Observer::WristCamera,
                roles.wrist_camera.as_ref(),
                u.wrist_camera,
            ),
            (
                Observer::ExternalCamera,
                roles.external_camera.as_ref(),
                u.external_camera,
            ),
            (Observer::WristStereoLeft, pair.map(|p| &p.left), None),
            (Observer::WristStereoRight, pair.map(|p| &p.right), None),
        ] {
            let Some(camera) = self.scene.cameras.iter().find(|c| Some(&c.id) == id) else {
                continue;
            };
            let sigmas = stated.flatten().map(CameraUncertainty::of_parameters);
            let names = camera_parameters(observer, &camera.params)?.into_iter();
            errors.extend(
                names
                    .enumerate()
                    .map(|(i, name)| (name, sigmas.and_then(|s| s.get(i).copied()))),
            );
        }
        Ok(errors)
    }

    fn stereo(
        &self,
        role: Option<&StereoRole>,
        sigma: Stated<StereoUncertainty>,
    ) -> Option<StereoRigCalibration> {
        let (role, sigma) = (role?, sigma??);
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
) -> Result<SceneSpec> {
    let roles = &spec.roles;
    let (true_head, assumed_head) = (
        truth.wrist_camera()?.parent_se3_camera,
        assumed.wrist_camera()?.parent_se3_camera,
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
        (&roles.wrist_camera, &truth.wrist_camera),
        (&roles.external_camera, &truth.external_camera),
    ];
    for (role, camera) in mono {
        if let (Some(id), Some(camera)) = (role, camera) {
            moved.push((id, camera.parent_se3_camera));
        }
    }
    let pairs = [
        (&roles.wrist_stereo, &truth.wrist_stereo),
        (&roles.external_stereo, &truth.external_stereo),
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
    Ok(scene)
}

/// The smallest rigid motion, in the camera frame, that carries the light sheet `from` onto
/// `to`.
fn sheet_motion(from: &LaserPlaneCalibration, to: &LaserPlaneCalibration) -> Isometry3<f64> {
    use nalgebra::{Translation3, UnitQuaternion, Vector3};
    let (a, b) = (Vector3::from(from.normal_cam), Vector3::from(to.normal_cam));
    let turn = UnitQuaternion::rotation_between(&a, &b).unwrap_or_else(UnitQuaternion::identity);
    Isometry3::from_parts(Translation3::from(b * (from.offset_m - to.offset_m)), turn)
}

/// A cell file together with the robot it names, checked against each other.
#[derive(Clone)]
pub struct Cell {
    spec: CellSpec,
    robot: RobotModel,
    source: Arc<Source>,
}

/// What a cell was made from. It stays the same when a scenario replaces a camera.
struct Source {
    id: CellId,
    manifest: RobotManifest,
    /// Where the manifest lies. `None`: it is part of the program.
    robot_folder: Option<PathBuf>,
}

/// Why a file of a cell was not read.
struct Unread {
    text: String,
    /// There is no such file.
    missing: bool,
}

impl From<String> for Unread {
    fn from(text: String) -> Self {
        Self {
            text,
            missing: false,
        }
    }
}

/// A text file that a cell file or a manifest names.
struct FoundText {
    path: PathBuf,
    /// The path as a message shows it.
    shown: String,
    text: String,
}

/// Write every number as a decimal fraction, so that `1`, `1.0` and `1e0` are one text, and `-0.0`
/// is `0.0`. An integer that `f64` cannot hold stays as it is.
fn plain_numbers(value: &mut serde_json::Value) {
    use serde_json::Value;
    match value {
        Value::Number(n) => {
            if n.as_u64().is_none_or(|n| n <= 1 << f64::MANTISSA_DIGITS)
                && let Some(plain) = n
                    .as_f64()
                    .and_then(|n| serde_json::Number::from_f64(n + 0.0))
            {
                *n = plain;
            }
        }
        Value::Array(items) => items.iter_mut().for_each(plain_numbers),
        Value::Object(fields) => fields.values_mut().for_each(plain_numbers),
        _ => {}
    }
}

/// The words of a URDF without its comments and layout, each number in one form.
fn urdf_words(urdf: &str) -> String {
    let mut out = String::new();
    // Every part but the first begins inside a comment.
    for (i, part) in urdf.split("<!--").enumerate() {
        let text = match i {
            0 => part,
            _ => part.split_once("-->").map_or("", |(_, text)| text),
        };
        for piece in text.split_inclusive(['<', '>', '=', '"', '/']) {
            for word in piece.split_whitespace() {
                match word.trim_end_matches('"').parse::<f64>() {
                    Ok(number) => out.push_str(&(number + 0.0).to_string()),
                    Err(_) => out.push_str(word),
                }
                out.push(' ');
            }
        }
    }
    out
}

/// The id of a cell from the text of its three files; [`CellId::content_hash`] says what counts.
fn cell_id(name: &str, cell: &str, manifest: &str, urdf: &str) -> serde_json::Result<CellId> {
    use serde_json::Value;
    let mut cell: Value = serde_json::from_str(cell)?;
    let mut manifest: Value = serde_json::from_str(manifest)?;
    // Where a file lies does not change a run.
    if let Some(Value::Object(robot)) = cell.pointer_mut("/scene/robots/0") {
        robot.remove("manifest");
    }
    if let Value::Object(robot) = &mut manifest {
        robot.remove("urdf");
    }
    plain_numbers(&mut cell);
    plain_numbers(&mut manifest);
    let content = [cell.to_string(), manifest.to_string(), urdf_words(urdf)].join("\0");
    Ok(CellId {
        name: name.to_owned(),
        content_hash: format!("{:016x}", fnv1a64(content.as_bytes())),
    })
}

impl Cell {
    /// Join a cell file with its robot.
    ///
    /// # Errors
    /// Every problem of the file ([`CellSpec::validate`]), of the robot, or of the two together:
    /// a sensor on another link than the robot's tool link, a home pose outside its limits or
    /// from which a wrist camera does not see the table, a link the robot does not have.
    fn join(
        id: CellId,
        spec: CellSpec,
        manifest: RobotManifest,
        robot_folder: Option<PathBuf>,
        urdf: &str,
    ) -> Checked<Self> {
        spec.validate()?;
        validate::check_urdf(urdf)?;
        let robot =
            RobotModel::from_urdf_str(urdf, &manifest).map_err(|e| issue(MANIFEST_FIELD, e))?;
        let cell = Self {
            spec,
            robot,
            source: Arc::new(Source {
                id,
                manifest,
                robot_folder,
            }),
        };
        validate::check_robot(&cell)?;
        Ok(cell)
    }

    /// Read a cell file and the robot it names. The robot's manifest is found relative to the
    /// cell file, and its URDF relative to the manifest.
    ///
    /// # Errors
    /// [`SimError::Cell`] with the file and every problem found in it.
    pub fn load(path: &Path) -> Result<Self> {
        Self::from_files(path, |base, written| {
            let path = base.join(written);
            let shown = path.display().to_string();
            match std::fs::read_to_string(&path) {
                Ok(text) => Ok(FoundText { path, shown, text }),
                Err(e) => Err(Unread {
                    missing: e.kind() == std::io::ErrorKind::NotFound,
                    text: format!("cannot read {shown}: {e}"),
                }),
            }
        })
        .map_err(|error| SimError::Cell {
            file: path.display().to_string(),
            error,
        })
    }

    /// The cell of the cell file `path`. `read` opens each of its files: it gets the folder of the
    /// file that names the next one, and the name as it is written there.
    fn from_files(
        path: &Path,
        read: impl Fn(&Path, &str) -> std::result::Result<FoundText, Unread>,
    ) -> Checked<Self> {
        let folder = |p: &Path| p.parent().map(Path::to_path_buf).unwrap_or_default();
        let file_name = path.file_name().unwrap_or_default().to_string_lossy();
        let cell = read(&folder(path), &file_name).map_err(|e| issue("document", e.text))?;
        let spec = CellSpec::from_json(&cell.text)?;

        let unread = |e: Unread| {
            let mut text = e.text;
            if e.missing {
                text += ". The files of the robot belong there; in a source checkout, \
                         scripts/fetch_robot.py copies the robots of etendue";
            }
            issue(MANIFEST_FIELD, text)
        };
        let robot = read(&folder(path), &spec.scene.robots[0].manifest).map_err(unread)?;
        let manifest: RobotManifest = parse_json(&robot.text).map_err(|e| {
            let text = format!("{}: {}", robot.shown, e.issues[0]);
            issue(MANIFEST_FIELD, text)
        })?;
        let robot_folder = folder(&robot.path);
        let urdf = read(&robot_folder, &manifest.urdf).map_err(unread)?;
        let name = path.file_stem().unwrap_or_default().to_string_lossy();
        let id = cell_id(&name, &cell.text, &robot.text, &urdf.text)
            .map_err(|e| issue("document", e))?;
        Self::join(id, spec, manifest, Some(robot_folder), &urdf.text)
    }

    /// Name and content of the cell, for the run log. A camera or a laser put in for an older log
    /// ([`Self::with_external_camera`]) does not change it: that log has them in its scenario.
    #[must_use]
    pub fn id(&self) -> &CellId {
        &self.source.id
    }

    /// The cell file.
    #[must_use]
    pub const fn spec(&self) -> &CellSpec {
        &self.spec
    }

    /// The tool, if the cell states one.
    #[must_use]
    pub fn tool(&self) -> Option<&ToolSpec> {
        self.spec.tools.first()
    }

    /// The frame every wrist sensor is fixed to, `"<robot>/<tool link>"`.
    #[must_use]
    pub fn tool_frame(&self) -> FrameRef {
        FrameRef::robot_link(&self.spec.roles.robot, &self.source.manifest.tcp_link)
    }

    /// The robot model.
    #[must_use]
    pub const fn robot(&self) -> &RobotModel {
        &self.robot
    }

    /// The robot's manifest: its name, tool link and the links with a mesh.
    #[must_use]
    pub fn robot_manifest(&self) -> &RobotManifest {
        &self.source.manifest
    }

    /// Joint state at the start of a run (rad), `scene.robots[0].initial_q`.
    #[must_use]
    pub fn home_q(&self) -> &[f64] {
        // The validation requires it.
        let home = &self.spec.scene.robots[0].initial_q;
        home.as_deref().unwrap_or_default()
    }

    /// The calibration that perception and control are given.
    ///
    /// # Errors
    /// [`SimError::UnsupportedCell`] with every reason why the simulator cannot run this cell:
    /// - the cell has no wrist camera or no external camera, which the simulator renders in every
    ///   run;
    /// - an uncertainty that perception needs is `null`, or the two cameras differ in the
    ///   uncertainty of their lenses, for which there is one value;
    /// - the uncertainty of the robot or of the laser plane is stated: nothing reads these fields
    ///   yet;
    /// - the scene has a laser, which nothing draws or reads yet.
    pub fn assumed_calibration(&self) -> Result<CalibrationSet> {
        support::check_supported(self).map_err(SimError::UnsupportedCell)?;
        let spec = &self.spec;
        let u = &spec.uncertainty;
        let camera = |role: &Option<String>| role.as_deref().and_then(|id| spec.camera(id));
        let (
            Some(wrist_camera),
            Some(external_camera),
            Some((_, world_se3_table)),
            Some(table),
            Some(Some(wrist)),
        ) = (
            camera(&spec.roles.wrist_camera),
            camera(&spec.roles.external_camera),
            anchored_pose(&spec.scene, &spec.roles.table),
            u.table,
            u.wrist_camera,
        )
        else {
            return Err(unsupported("roles", "a needed item is missing"));
        };
        let errors = spec.camera_errors()?.into_iter();
        let stated = errors.filter_map(|(name, sigma)| Some((name, sigma?)));
        let mut set = CalibrationSet {
            wrist_camera: Some(wrist_camera),
            external_camera: Some(external_camera),
            wrist_stereo: spec.stereo(spec.roles.wrist_stereo.as_ref(), u.wrist_stereo),
            external_stereo: spec.stereo(spec.roles.external_stereo.as_ref(), u.external_stereo),
            world_se3_table: Some(world_se3_table),
            uncertainty: CalibrationUncertainty {
                pixel_noise_floor_px: u.pixel_noise_floor_px,
                eih_pos_sigma_mm: wrist.position_sigma_mm,
                eih_rot_sigma_deg: wrist.rotation_sigma_deg,
                table_z_sigma_mm: table.height_sigma_mm,
                focal_sigma_px: wrist.focal_sigma_px,
                principal_sigma_px: wrist.principal_sigma_px,
            },
            calibration_covariance: Some(CalibrationCovariance::independent(stated)?),
            robot_uncertainty: u.robot.map(RobotUncertainty::for_guidance).transpose()?,
            laser_plane: spec.laser_plane.map(|plane| LaserPlaneCalibration {
                normal_cam: plane.normal,
                offset_m: plane.offset_m,
            }),
            version: spec.calibration_version.clone(),
        };
        let exact: Vec<&str> = u.assumed_exact.iter().map(String::as_str).collect();
        set.assume_exact(&exact)?;
        Ok(set)
    }

    /// This cell with the laser light in another plane of the wrist camera. It is a different cell,
    /// not a deviation: the system is told about the new plane.
    ///
    /// # Errors
    /// [`SimError::UnsupportedCell`] when the cell has no laser, and [`SimError::Scene`] when the
    /// plane is not valid.
    pub fn with_laser_plane(&self, plane: LaserPlaneSpec) -> Result<Self> {
        let mut cell = self.clone();
        let laser_plane = &mut cell.spec.laser_plane;
        if laser_plane.replace(plane).is_none() {
            return Err(unsupported("laser_plane", "there is no laser to replace"));
        }
        cell.spec.validate()?;
        Ok(cell)
    }

    /// This cell with another external camera, mounted at `external.table_se3_camera`. It is a
    /// different cell, not a deviation: the system is told about the new camera.
    ///
    /// # Errors
    /// [`SimError::UnsupportedCell`] when the cell has no external camera to replace, and
    /// [`SimError::Scene`] when the camera is not valid.
    pub fn with_external_camera(&self, external: &ExternalCameraOverride) -> Result<Self> {
        let mut cell = self.clone();
        let missing = || unsupported("roles.external_camera", "there is no camera to replace");
        let table = &self.spec.roles.table;
        let (_, world_se3_table) = anchored_pose(&self.spec.scene, table).ok_or_else(missing)?;
        let scene = &mut cell.spec.scene;
        let camera = scene
            .cameras
            .iter_mut()
            .find(|c| Some(&c.id) == self.spec.roles.external_camera.as_ref())
            .ok_or_else(missing)?;
        camera.params = external.params.clone();
        camera.resolution = external.resolution;
        let id = camera.id.clone();
        // On the mount of the first camera, which would otherwise carry nothing.
        place(scene, &id, &(world_se3_table * external.table_se3_camera));
        cell.spec.validate()?;
        Ok(cell)
    }
}

#[cfg(test)]
mod tests;
