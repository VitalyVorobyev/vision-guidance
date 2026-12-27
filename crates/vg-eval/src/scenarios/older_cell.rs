//! What a configuration of an older version states about the cell. Until the static camera became the
//! external camera of the cell, its place, its lens and its uncertainty were settings of
//! `static_camera`. They are read here, and [`OlderCell::name_the_cell`] puts the name of the cell in
//! their place.

use serde::de::value::MapAccessDeserializer;
use serde::de::{DeserializeSeed, Error, IntoDeserializer, MapAccess, Visitor};
use serde::{Deserialize, Deserializer, Serialize, Serializer};
use serde_json::{Map, Value};
use vg_sim::FIXED_CAMERA_CELL;

use super::ScenarioConfig;
use crate::object_follow::ObjectFollowSpec;

/// The block that had them.
const CAMERA_BLOCK: &str = "static_camera";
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
}

impl OlderCell {
    /// Whether the file states nothing about the cell.
    pub(super) const fn is_empty(&self) -> bool {
        self.camera.is_none()
    }

    /// Takes the settings of the older camera out of `block`, the setting `key` of a task.
    fn take_from(&mut self, key: &str, block: &mut Value) -> Result<(), InBlock> {
        let Some(fields) = block.as_object_mut().filter(|_| key == CAMERA_BLOCK) else {
            return Ok(());
        };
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
    pub(super) fn take_from_task(&mut self, task: &mut Map<String, Value>) -> Result<(), String> {
        let Some(block) = task.get_mut(CAMERA_BLOCK) else {
            return Ok(());
        };
        self.take_from(CAMERA_BLOCK, block)
            .map_err(|e| e.at(CAMERA_BLOCK))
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
    }

    /// Names the cell in `config` that has what the file states, and moves the rest to where it
    /// belongs today. `had_no_cell`: the form of the file is from a time in which every static camera
    /// was the scenario's, also one without a word about it.
    ///
    /// # Errors
    /// No cell of the program has this camera.
    pub(super) fn name_the_cell(
        self,
        config: &mut ScenarioConfig,
        had_no_cell: bool,
    ) -> Result<(), String> {
        let camera = match (self.camera, &config.cell) {
            (Some(camera), None) => *camera,
            (None, None) if had_no_cell => OlderCamera::default(),
            (None, _) => return Ok(()),
            (Some(camera), Some(cell)) => {
                return Err(format!(
                    "{}: leave this out, because the camera is that of the cell {cell}",
                    camera.stated()
                ));
            }
        };
        let follow = config.object_follow_mut();
        let Some(task) = follow.and_then(|follow| follow.static_camera.as_mut()) else {
            return Ok(());
        };
        let stated = camera.complete();
        let error = CompleteCamera {
            ext_mismatch_mm: stated.ext_mismatch_mm,
            ext_mismatch_deg: stated.ext_mismatch_deg,
            ..OlderCamera::default().complete()
        };
        if stated != error {
            return Err(format!(
                "{}: the static camera is the external camera of the cell now, and the cell \
                 {FIXED_CAMERA_CELL} has another one",
                camera.stated()
            ));
        }
        if let Some(aim_mm) = camera.aim_mm {
            task.search_center_mm = aim_mm;
        }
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
            mismatch.ext_d_mm = stated.ext_mismatch_mm;
            mismatch.ext_drot_deg = stated.ext_mismatch_deg;
        }
        config.cell = Some(FIXED_CAMERA_CELL.to_owned());
        Ok(())
    }
}

impl OlderCamera {
    /// The names of the settings that the file states.
    fn stated(&self) -> String {
        let fields = serde_json::to_value(self).unwrap_or_default();
        let names = fields.as_object().into_iter().flat_map(Map::keys);
        let names: Vec<_> = names.map(String::as_str).collect();
        format!("task.{CAMERA_BLOCK}.{}", names.join(", "))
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
    older: &'a mut OlderCell,
    key: String,
}

impl<'a, A> WithoutCell<'a, A> {
    pub(super) fn new(map: A, at: &'static str, older: &'a mut OlderCell) -> Self {
        Self {
            map,
            at,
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
        if self.key != CAMERA_BLOCK {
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
                let map = WithoutCell::new(map, "object_follow", &mut older);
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
