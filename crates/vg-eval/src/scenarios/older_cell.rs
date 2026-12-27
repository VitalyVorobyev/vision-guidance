//! What a configuration of an older version states about the cell. Until the static camera became the
//! external camera of the cell, its place, its lens and its uncertainty were settings of
//! `static_camera`, and a setting of `laser_mismatch` put the laser light almost parallel to the viewing
//! rays. They are read here, and [`OlderCell::name_the_cell`] puts the name of the cell in their place.

use std::mem::take;

use nalgebra::{Isometry3, Point3, Vector3};
use serde::de::value::MapAccessDeserializer;
use serde::de::{DeserializeSeed, Error, IntoDeserializer, MapAccess, Visitor};
use serde::{Deserialize, Deserializer, Serialize, Serializer};
use serde_json::{Map, Value, json};
use vg_core::mm_to_m;
use vg_sim::{
    CameraUncertainty, Cell, ExternalCameraOverride, FIXED_CAMERA_CELL, GRAZING_LASER_CELL,
    default_camera_params, look_at,
};

use super::{ScenarioConfig, TaskKind};
use crate::object_follow::ObjectFollowSpec;

/// The block that had them.
const CAMERA_BLOCK: &str = "static_camera";
/// The block that had the setting [`GRAZING`].
const LASER_BLOCK: &str = "laser_mismatch";
const GRAZING: &str = "force_grazing_incidence";
/// The setting of today that `aim_mm` was.
const CENTER: &str = "search_center_mm";

/// Calls the macro `$with` with the settings of the older `static_camera` that it has no more: each
/// with its name, its type and its default at that time, which is that of every preset.
macro_rules! older_camera {
    ($with:ident) => {
        $with! {
            aim_mm: [f64; 3] = [0.0, 0.0, 40.0],
            azimuth_deg: f64 = 180.0,
            elevation_deg: f64 = 70.0,
            range_m: f64 = 0.85,
            resolution: [u32; 2] = [1920, 1200],
            focal_px: f64 = 2730.0,
            ext_sigma_mm: f64 = 0.3,
            ext_sigma_deg: f64 = 0.02,
            ext_mismatch_mm: [f64; 3] = [0.0; 3],
            ext_mismatch_deg: [f64; 3] = [0.0; 3],
        }
    };
}

macro_rules! camera_type {
    ($($name:ident: $type:ty = $usual:expr,)*) => {
        /// The settings of the static camera that a file states.
        #[derive(Clone, Debug, Default, Serialize, Deserialize)]
        struct OlderCamera {
            $(
                #[serde(default, skip_serializing_if = "Option::is_none")]
                $name: Option<$type>,
            )*
        }

        const CAMERA_SETTINGS: &[&str] = &[$(stringify!($name)),*];

        impl OlderCamera {
            /// The settings, with the default for those that the file does not state.
            fn complete(&self) -> CompleteCamera {
                CompleteCamera { $($name: self.$name.unwrap_or($usual)),* }
            }
        }

        /// All these settings.
        #[derive(Clone, Copy, Debug, PartialEq)]
        struct CompleteCamera {
            $($name: $type,)*
        }
    };
}

older_camera!(camera_type);

/// What a file of an older version states about its cell.
#[derive(Clone, Debug, Default)]
pub(super) struct OlderCell {
    camera: Option<Box<OlderCamera>>,
    /// Whether the laser is that of the cell [`GRAZING_LASER_CELL`]. The error of the laser had no
    /// effect then.
    pub(super) grazing: Option<bool>,
}

/// The block of a task that had settings which belong to the cell today.
pub(super) const fn older_block(kind: TaskKind) -> Option<&'static str> {
    match kind {
        TaskKind::PartFollowing => Some(CAMERA_BLOCK),
        TaskKind::Seam => Some(LASER_BLOCK),
        TaskKind::PlanarContour | TaskKind::PoseReach | TaskKind::SetPoint => None,
    }
}

impl OlderCell {
    /// Whether the file states nothing about the cell.
    pub(super) const fn is_empty(&self) -> bool {
        self.camera.is_none() && self.grazing.is_none()
    }

    /// Takes them out of `block`, the setting `key` of a task.
    fn take_from(&mut self, key: &str, block: &mut Value) -> Result<(), InBlock> {
        let Some(fields) = block.as_object_mut() else {
            return Ok(());
        };
        if key == LASER_BLOCK {
            let grazing = fields.remove(GRAZING).map(bool::deserialize).transpose();
            self.grazing = grazing.map_err(|e| InBlock(GRAZING.to_owned(), e.to_string()))?;
            return Ok(());
        }
        let names = CAMERA_SETTINGS.iter();
        let taken = names.filter_map(|name| fields.remove_entry(*name));
        let taken: Map<String, Value> = taken.collect();
        if !taken.is_empty() {
            if taken.contains_key("aim_mm") && fields.contains_key(CENTER) {
                let text =
                    format!("leave this out, because aim_mm of {CAMERA_BLOCK} is its older name");
                return Err(InBlock(CENTER.to_owned(), text));
            }
            let camera = in_block(Value::Object(taken), |de| OlderCamera::deserialize(de))?;
            self.camera = Some(Box::new(camera));
        }
        Ok(())
    }

    /// Takes them out of the settings of a task.
    pub(super) fn take_from_task(
        &mut self,
        kind: TaskKind,
        task: &mut Map<String, Value>,
    ) -> Result<(), String> {
        let Some((key, block)) = older_block(kind).and_then(|key| Some((key, task.get_mut(key)?)))
        else {
            return Ok(());
        };
        self.take_from(key, block).map_err(|e| e.at(key))
    }

    /// Writes them back into the settings of a task, in place of the name of today.
    fn put_into(&self, task: &mut Value) {
        let block = task.get_mut(CAMERA_BLOCK).and_then(Value::as_object_mut);
        if let (Some(block), Ok(Value::Object(camera))) =
            (block, serde_json::to_value(&self.camera))
        {
            if camera.contains_key("aim_mm") {
                block.remove(CENTER);
            }
            block.extend(camera);
        }
        let block = task.get_mut(LASER_BLOCK).and_then(Value::as_object_mut);
        if let (Some(block), Some(grazing)) = (block, self.grazing) {
            block.insert(GRAZING.to_owned(), grazing.into());
        }
    }

    /// Names the cell in `config` that has what the file states, and moves the rest to where it
    /// belongs today. `had_no_cell`: the form of the file is from a time in which every static camera
    /// was the scenario's, also one without a word about it. The result is what the file states about
    /// the cell, which can be another one. The settings that had no effect are added to `left_out`.
    ///
    /// # Errors
    /// The file states two cameras or two errors of one, or two lasers.
    pub(super) fn name_the_cell(
        self,
        config: &mut ScenarioConfig,
        had_no_cell: bool,
        left_out: &mut Vec<String>,
    ) -> Result<Option<StatedCell>, String> {
        if self.grazing == Some(true) && config.seam().is_some() {
            let block = if had_no_cell { "" } else { "task." };
            if let Some(cell) = &config.cell {
                return Err(format!(
                    "{block}{LASER_BLOCK}.{GRAZING}: leave this out, because the laser is that of the \
                     cell {cell}"
                ));
            }
            let seam = config.seam_mut();
            let error = seam.map(|seam| take(&mut seam.laser_mismatch));
            let error = error.unwrap_or_default();
            for (setting, value) in [
                ("normal_tilt_deg", error.normal_tilt_deg),
                ("offset_mm", error.offset_mm),
            ] {
                if value != 0.0 {
                    left_out.push(format!("{block}{LASER_BLOCK}.{setting}"));
                }
            }
            config.cell = Some(GRAZING_LASER_CELL.to_owned());
            return Ok(Some(StatedCell::GrazingLaser));
        }
        let camera = match (self.camera, &config.cell) {
            (Some(camera), None) => *camera,
            (None, None) if had_no_cell => OlderCamera::default(),
            (None, _) => return Ok(None),
            (Some(camera), Some(cell)) => {
                return Err(format!(
                    "task.{CAMERA_BLOCK}.{}: leave this out, because the camera is that of the cell \
                     {cell}",
                    camera.stated()
                ));
            }
        };
        let follow = config.object_follow_mut();
        let Some(task) = follow.and_then(|follow| follow.static_camera.as_mut()) else {
            return Ok(None);
        };
        if let Some(aim_mm) = camera.aim_mm {
            task.search_center_mm = aim_mm;
        }
        let of_the_file = StatedCamera {
            block: if had_no_cell { "object_follow" } else { "task" },
            names: camera.stated(),
            camera: camera.complete(),
            center_mm: task.search_center_mm,
        };
        let mismatch = &mut config.calibration_mismatch;
        if camera.ext_mismatch_mm.is_some() || camera.ext_mismatch_deg.is_some() {
            // The older versions refused such a file, too.
            if mismatch.has_external() {
                return Err(
                    "calibration_mismatch.ext_d_mm and ext_drot_deg state the error of the camera \
                     that task.static_camera states already: leave ext_mismatch_mm and \
                     ext_mismatch_deg out there"
                        .to_owned(),
                );
            }
            mismatch.ext_d_mm = of_the_file.camera.ext_mismatch_mm;
            mismatch.ext_drot_deg = of_the_file.camera.ext_mismatch_deg;
        }
        config.cell = Some(FIXED_CAMERA_CELL.to_owned());
        Ok(Some(StatedCell::Camera(Box::new(of_the_file))))
    }
}

/// The part of its cell that a configuration of an older version stated itself. The run was made in
/// another cell, in which it took the place of what this cell has.
#[derive(Clone, Debug, PartialEq)]
pub enum StatedCell {
    /// The static camera, in the place of the external camera.
    Camera(Box<StatedCamera>),
    /// The laser of the built-in cell with a grazing laser.
    GrazingLaser,
}

impl StatedCell {
    /// `cell`, in which the run was made, with what the configuration stated. A camera that is not
    /// that of a built-in cell keeps the uncertainty of the one that it replaces.
    ///
    /// # Errors
    /// The camera is not valid, or the cell has no laser or no external camera.
    pub fn in_cell(&self, cell: &Cell) -> vg_sim::Result<Cell> {
        let is_bench = cell.id() == Cell::built_in().id();
        match self {
            Self::Camera(camera) => match Cell::built_in_with_name(FIXED_CAMERA_CELL) {
                Some(fixed) if is_bench && camera.is_built_in() => Ok(fixed.clone()),
                _ => camera.in_cell(cell),
            },
            Self::GrazingLaser => {
                let grazing = Cell::built_in_with_name(GRAZING_LASER_CELL);
                match grazing.and_then(|grazing| Some((grazing, grazing.spec().laser_plane?))) {
                    Some((grazing, _)) if is_bench => Ok(grazing.clone()),
                    Some((_, plane)) => cell.with_laser_plane(plane),
                    None => Ok(cell.clone()),
                }
            }
        }
    }

    /// Why this version cannot make the run as the configuration is, and how to write a cell and the
    /// configuration for it. `None` if it can, in the cell that the configuration names now.
    #[must_use]
    pub fn way_to_run(&self) -> Option<String> {
        match self {
            Self::Camera(camera) if !camera.is_built_in() => Some(camera.way_to_run()),
            Self::Camera(_) | Self::GrazingLaser => None,
        }
    }
}

/// The static camera of a configuration of an older version.
#[derive(Clone, Debug, PartialEq)]
pub struct StatedCamera {
    /// The block of the file that had the camera.
    block: &'static str,
    /// The settings of the camera that the file states.
    names: String,
    camera: CompleteCamera,
    /// `search_center_mm` of the configuration of today.
    center_mm: [f64; 3],
}

impl StatedCamera {
    /// Whether it is the one of the cell [`FIXED_CAMERA_CELL`].
    fn is_built_in(&self) -> bool {
        let usual = OlderCamera::default().complete();
        // Its error and the place of the part are settings of today.
        let camera = CompleteCamera {
            ext_mismatch_mm: usual.ext_mismatch_mm,
            ext_mismatch_deg: usual.ext_mismatch_deg,
            ..self.camera
        };
        camera == usual
    }

    /// `cell` with this camera in the place of its external one.
    fn in_cell(&self, cell: &Cell) -> vg_sim::Result<Cell> {
        cell.with_external_camera(&ExternalCameraOverride {
            params: default_camera_params(self.camera.focal_px, self.camera.resolution),
            resolution: self.camera.resolution,
            table_se3_camera: self.camera.table_se3_camera(),
        })
    }

    /// See [`StatedCell::way_to_run`].
    fn way_to_run(&self) -> String {
        let camera = &self.camera;
        let start = format!(
            "{}.{CAMERA_BLOCK}.{}: the static camera is the external camera of the cell now, and that of \
             the built-in cell `{FIXED_CAMERA_CELL}` is another one",
            self.block, self.names
        );
        let settings = match self.settings_of_the_cell() {
            Ok(settings) => settings,
            Err(e) => return format!("{start}. No cell can have this camera: {e}"),
        };
        let line = |(setting, value): (String, Value)| format!("\n  {setting} = {value}");
        let settings: String = settings.into_iter().map(line).collect();
        let contradictions = camera.contradictions();
        let purpose = if contradictions.is_empty() {
            "For the same run".to_owned()
        } else {
            let zeros: Vec<_> = contradictions
                .iter()
                .map(|[sigma, error, _]| {
                    format!("{sigma} is 0, so the camera counts as exact, but {error} is not 0")
                })
                .collect();
            let new: Vec<_> = contradictions.iter().map(|[.., new]| *new).collect();
            format!(
                "This run cannot be repeated as it was: {}. The cell below gets a {} as large as the \
                 largest error. The robot then moves as before, but the run states another \
                 uncertainty. To make it",
                zeros.join("; "),
                new.join(" and a ")
            )
        };
        let of_today = [
            ("cell", json!(FIXED_CAMERA_CELL)),
            (CENTER, json!(self.center_mm)),
            (
                "calibration_mismatch.ext_d_mm",
                json!(camera.ext_mismatch_mm),
            ),
            (
                "calibration_mismatch.ext_drot_deg",
                json!(camera.ext_mismatch_deg),
            ),
        ];
        let of_today = of_today.map(|(setting, value)| {
            let block = if setting == CENTER {
                format!("{}.{CAMERA_BLOCK}.", self.block)
            } else {
                String::new()
            };
            line((format!("{block}{setting}"), value))
        });
        format!(
            "{start}. {purpose}, copy the file assets/cells/{FIXED_CAMERA_CELL}.json to a new one \
             beside it and set there{settings}\nIn this configuration, leave the named settings out and \
             set{}\nThen run `vg-cli run --config <this configuration> --cell <the new cell file>`, or \
             choose the new cell in the Studio",
            of_today.concat()
        )
    }

    /// The settings of a cell file that differ from the cell with the fixed camera.
    fn settings_of_the_cell(&self) -> Result<Vec<(String, Value)>, String> {
        let fixed = Cell::built_in_with_name(FIXED_CAMERA_CELL).ok_or("there is no such cell")?;
        let cell = self.in_cell(fixed).map_err(|e| e.to_string())?;
        let spec = cell.spec();
        let role = spec.roles.external_camera.as_ref();
        let mut cameras = spec.scene.cameras.iter().enumerate();
        let external = cameras.find(|(_, camera)| Some(&camera.id) == role);
        let (i, camera) = external.ok_or("it has no external camera")?;
        let at = |field: &str| format!("scene.cameras[{i}].{field}");
        let uncertainty = CameraUncertainty {
            position_sigma_mm: possible_sigma(
                self.camera.ext_sigma_mm,
                self.camera.ext_mismatch_mm,
            ),
            rotation_sigma_deg: possible_sigma(
                self.camera.ext_sigma_deg,
                self.camera.ext_mismatch_deg,
            ),
            focal_sigma_px: 0.0,
            principal_sigma_px: 0.0,
        };
        Ok(vec![
            (at("params"), json!(camera.params)),
            (at("resolution"), json!(camera.resolution)),
            (at("parent_se3_self"), json!(camera.parent_se3_self)),
            ("uncertainty.external_camera".to_owned(), json!(uncertainty)),
        ])
    }
}

/// The uncertainty `sigma` of a camera with the simulated `error` for each axis. An older version
/// also ran a camera that it took as exact although it had an error. No cell can state that, and the
/// smallest sigma that fits is as large as the error.
fn possible_sigma(sigma: f64, error: [f64; 3]) -> f64 {
    if sigma == 0.0 {
        error.iter().fold(0.0, |most, axis| axis.abs().max(most))
    } else {
        sigma
    }
}

impl CompleteCamera {
    /// The settings that say that the camera is exact, each with the one that gives it an error and
    /// the one of a cell for the uncertainty.
    fn contradictions(&self) -> Vec<[&'static str; 3]> {
        let mut found = Vec::new();
        for (sigma, error, names) in [
            (
                self.ext_sigma_mm,
                self.ext_mismatch_mm,
                ["ext_sigma_mm", "ext_mismatch_mm", "position_sigma_mm"],
            ),
            (
                self.ext_sigma_deg,
                self.ext_mismatch_deg,
                ["ext_sigma_deg", "ext_mismatch_deg", "rotation_sigma_deg"],
            ),
        ] {
            if possible_sigma(sigma, error) != sigma {
                found.push(names);
            }
        }
        found
    }

    /// Pose of the camera in the table frame. At a zero azimuth the camera stands on the `+X` side,
    /// and the far side of the table is up in the image.
    fn table_se3_camera(&self) -> Isometry3<f64> {
        let target = Point3::from(self.aim_mm.map(mm_to_m));
        let (e, a) = (
            self.elevation_deg.to_radians(),
            self.azimuth_deg.to_radians(),
        );
        let dir = Vector3::new(e.cos() * a.cos(), e.cos() * a.sin(), e.sin());
        let right = Vector3::z()
            .cross(&dir)
            .try_normalize(1e-9)
            .unwrap_or_else(Vector3::y);
        look_at(&(target + dir * self.range_m), &target, &right)
    }
}

impl OlderCamera {
    /// The names of the settings that the file states.
    fn stated(&self) -> String {
        let fields = serde_json::to_value(self).unwrap_or_default();
        let names = fields.as_object().into_iter().flat_map(Map::keys);
        let names: Vec<_> = names.map(String::as_str).collect();
        names.join(", ")
    }
}

/// An error in a block, with the path in it.
struct InBlock(String, String);

impl InBlock {
    /// The error with the path of the block, `at`.
    fn at(self, at: &str) -> String {
        let Self(path, text) = self;
        let path = format!("{at}.{path}");
        // The path of the block itself is a dot.
        format!("{}: {text}", path.trim_end_matches('.'))
    }
}

/// Reads from `block` with the path of an error.
fn in_block<T>(
    block: Value,
    read: impl FnOnce(serde_path_to_error::Deserializer<'_, '_, Value>) -> serde_json::Result<T>,
) -> Result<T, InBlock> {
    let mut track = serde_path_to_error::Track::new();
    let de = serde_path_to_error::Deserializer::new(block, &mut track);
    read(de).map_err(|e| InBlock(track.path().to_string(), e.to_string()))
}

/// The settings of a task as they come, without those that belong to the cell today. These go into
/// `older`.
pub(super) struct WithoutCell<'a, A> {
    map: A,
    /// The path of the settings in the file.
    at: &'static str,
    kind: TaskKind,
    older: &'a mut OlderCell,
    key: String,
}

impl<'a, A> WithoutCell<'a, A> {
    pub(super) fn new(map: A, at: &'static str, kind: TaskKind, older: &'a mut OlderCell) -> Self {
        Self {
            map,
            at,
            kind,
            older,
            key: String::new(),
        }
    }
}

impl<'de, A: MapAccess<'de>> MapAccess<'de> for WithoutCell<'_, A> {
    type Error = A::Error;

    fn next_key_seed<K: DeserializeSeed<'de>>(
        &mut self,
        seed: K,
    ) -> Result<Option<K::Value>, A::Error> {
        let Some(key) = self.map.next_key::<String>()? else {
            return Ok(None);
        };
        self.key = key;
        seed.deserialize(self.key.as_str().into_deserializer())
            .map(Some)
    }

    fn next_value_seed<V: DeserializeSeed<'de>>(&mut self, seed: V) -> Result<V::Value, A::Error> {
        if older_block(self.kind) != Some(self.key.as_str()) {
            return self.map.next_value_seed(seed);
        }
        let mut block = self.map.next_value()?;
        let read = self
            .older
            .take_from(&self.key, &mut block)
            .and_then(|()| in_block(block, |de| seed.deserialize(de)));
        read.map_err(|e| A::Error::custom(e.at(&format!("{}.{}", self.at, self.key))))
    }
}

/// The block `laser_mismatch` of an older file.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub(super) struct OlderLaserError {
    pub(super) normal_tilt_deg: f64,
    pub(super) offset_mm: f64,
    #[serde(default)]
    pub(super) force_grazing_incidence: bool,
}

/// The block `object_follow` of an older file.
#[derive(Clone, Debug)]
pub(super) struct OlderFollow {
    pub(super) spec: ObjectFollowSpec,
    pub(super) older: OlderCell,
}

impl<'de> Deserialize<'de> for OlderFollow {
    fn deserialize<D: Deserializer<'de>>(de: D) -> Result<Self, D::Error> {
        struct Block;
        impl<'de> Visitor<'de> for Block {
            type Value = OlderFollow;

            fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                f.write_str("struct ObjectFollowSpec")
            }

            fn visit_map<A: MapAccess<'de>>(self, map: A) -> Result<OlderFollow, A::Error> {
                let mut older = OlderCell::default();
                let map =
                    WithoutCell::new(map, "object_follow", TaskKind::PartFollowing, &mut older);
                let spec = ObjectFollowSpec::deserialize(MapAccessDeserializer::new(map))?;
                Ok(OlderFollow { spec, older })
            }
        }
        de.deserialize_map(Block)
    }
}

impl Serialize for OlderFollow {
    fn serialize<S: Serializer>(&self, ser: S) -> Result<S::Ok, S::Error> {
        written(&self.spec, &self.older).serialize(ser)
    }
}

/// `task` as the file states it.
pub(super) fn written(task: &impl Serialize, older: &OlderCell) -> Value {
    let mut task = serde_json::to_value(task).unwrap_or_default();
    older.put_into(&mut task);
    task
}
