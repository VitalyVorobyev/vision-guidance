//! The task of a run: a tagged block that holds the settings which only this task has.

use std::fmt;

use serde::de::value::MapAccessDeserializer;
use serde::de::{Error as _, IgnoredAny, MapAccess, Visitor};
use serde::{Deserialize, Deserializer, Serialize};
use serde_json::{Map, Value};

use super::config::{LaserSensorMode, ScenarioConfig, SeamSpec};
use crate::object_follow::ObjectFollowSpec;
use crate::pose_reach::PoseReachSpec;

/// What a run does, with the settings of this task. It decides, with
/// [`ScenarioConfig::fidelity`], which runner makes the run.
#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Task {
    /// Follow the contour of a flat part.
    PlanarContour,
    /// Follow a seam on a panel with the laser line. Needs `seam_kind` or `surface_3d`.
    Seam(Box<SeamSpec>),
    /// Reach a pose relative to a part that lies still.
    PoseReach(Box<PoseReachSpec>),
    /// Detect, track and follow a part that moves in 3D.
    PartFollowing(Box<ObjectFollowSpec>),
    /// Move the camera to a pose above four computed points. Needs `controller` `pbvs` or `ibvs`,
    /// and runs only without images.
    SetPoint,
}

/// The word for a [`Task`], without its settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TaskKind {
    /// [`Task::PlanarContour`]
    PlanarContour,
    /// [`Task::Seam`]
    Seam,
    /// [`Task::PoseReach`]
    PoseReach,
    /// [`Task::PartFollowing`]
    PartFollowing,
    /// [`Task::SetPoint`]
    SetPoint,
}

impl TaskKind {
    /// The word in a configuration.
    #[must_use]
    pub const fn slug(self) -> &'static str {
        match self {
            Self::PlanarContour => "planar_contour",
            Self::Seam => "seam",
            Self::PoseReach => "pose_reach",
            Self::PartFollowing => "part_following",
            Self::SetPoint => "set_point",
        }
    }
}

impl Task {
    /// Which task it is.
    #[must_use]
    pub const fn kind(&self) -> TaskKind {
        match self {
            Self::PlanarContour => TaskKind::PlanarContour,
            Self::Seam(_) => TaskKind::Seam,
            Self::PoseReach(_) => TaskKind::PoseReach,
            Self::PartFollowing(_) => TaskKind::PartFollowing,
            Self::SetPoint => TaskKind::SetPoint,
        }
    }

    /// The settings `block` of the task `kind`.
    fn read<'de, D: Deserializer<'de>>(kind: TaskKind, block: D) -> Result<Self, D::Error> {
        let without_settings = match kind {
            TaskKind::PlanarContour => Self::PlanarContour,
            TaskKind::Seam => return Box::deserialize(block).map(Self::Seam),
            TaskKind::PoseReach => return Box::deserialize(block).map(Self::PoseReach),
            TaskKind::PartFollowing => return Box::deserialize(block).map(Self::PartFollowing),
            TaskKind::SetPoint => Self::SetPoint,
        };
        IgnoredAny::deserialize(block).map(|_| without_settings)
    }
}

/// The settings that only one task has: `None` in a run of another task.
impl ScenarioConfig {
    /// Settings of task `seam`.
    #[must_use]
    pub fn seam(&self) -> Option<&SeamSpec> {
        match &self.task {
            Task::Seam(spec) => Some(spec),
            _ => None,
        }
    }

    /// [`Self::seam`], to change them.
    pub fn seam_mut(&mut self) -> Option<&mut SeamSpec> {
        match &mut self.task {
            Task::Seam(spec) => Some(spec),
            _ => None,
        }
    }

    /// Which sensors of a seam run find the seam.
    pub(crate) fn laser_sensor_mode(&self) -> Option<LaserSensorMode> {
        self.seam().map(|seam| seam.laser.sensor_mode)
    }

    /// Settings of task `part_following`.
    #[must_use]
    pub fn object_follow(&self) -> Option<&ObjectFollowSpec> {
        match &self.task {
            Task::PartFollowing(spec) => Some(spec),
            _ => None,
        }
    }

    /// [`Self::object_follow`], to change them.
    pub fn object_follow_mut(&mut self) -> Option<&mut ObjectFollowSpec> {
        match &mut self.task {
            Task::PartFollowing(spec) => Some(spec),
            _ => None,
        }
    }

    /// Settings of task `pose_reach`.
    #[must_use]
    pub fn pose_reach(&self) -> Option<&PoseReachSpec> {
        match &self.task {
            Task::PoseReach(spec) => Some(spec),
            _ => None,
        }
    }

    /// [`Self::pose_reach`], to change them.
    pub fn pose_reach_mut(&mut self) -> Option<&mut PoseReachSpec> {
        match &mut self.task {
            Task::PoseReach(spec) => Some(spec),
            _ => None,
        }
    }
}

/// The settings that two tasks have.
impl ScenarioConfig {
    /// Height (mm) and tilt (deg) of the plane under the part.
    #[must_use]
    pub fn part_plane(&self) -> (f64, [f64; 2]) {
        match &self.task {
            Task::PoseReach(spec) => (spec.part_elevation_mm, spec.part_tilt_deg),
            _ => (self.part_elevation_mm, self.part_tilt_deg),
        }
    }

    /// [`Self::part_plane`], to change it.
    pub fn part_plane_mut(&mut self) -> (&mut f64, &mut [f64; 2]) {
        match &mut self.task {
            Task::PoseReach(spec) => (&mut spec.part_elevation_mm, &mut spec.part_tilt_deg),
            _ => (&mut self.part_elevation_mm, &mut self.part_tilt_deg),
        }
    }
}

/// The field that says which task a block is of.
const KIND: &str = "kind";

/// The `task` of a file: a block, or the word of an older file, whose settings stand beside it.
#[derive(Clone, Debug, Serialize)]
#[serde(untagged)]
pub(super) enum WrittenTask {
    Word(TaskKind),
    Block(Task),
}

/// A tagged enum of `serde` copies the block before it reads it, and its errors then have neither
/// the line nor the setting. This reads the block as it comes if `kind` is its first field, as this
/// version writes it. Otherwise the line is lost, and the setting is kept.
impl<'de> Deserialize<'de> for WrittenTask {
    fn deserialize<D: Deserializer<'de>>(de: D) -> Result<Self, D::Error> {
        struct WordOrBlock;
        impl<'de> Visitor<'de> for WordOrBlock {
            type Value = WrittenTask;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("the block of a task with its kind")
            }

            fn visit_str<E: serde::de::Error>(self, word: &str) -> Result<WrittenTask, E> {
                TaskKind::deserialize(serde::de::value::StrDeserializer::new(word))
                    .map(WrittenTask::Word)
            }

            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<WrittenTask, A::Error> {
                let mut before = Map::new();
                while let Some(key) = map.next_key::<String>()? {
                    if key != KIND {
                        if before.contains_key(&key) {
                            return Err(A::Error::custom(format!("duplicate field `{key}`")));
                        }
                        before.insert(key, map.next_value()?);
                        continue;
                    }
                    let kind = map.next_value()?;
                    if before.is_empty() {
                        return Task::read(kind, MapAccessDeserializer::new(map))
                            .map(WrittenTask::Block);
                    }
                    while let Some(key) = map.next_key::<String>()? {
                        if key == KIND || before.contains_key(&key) {
                            return Err(A::Error::custom(format!("duplicate field `{key}`")));
                        }
                        before.insert(key, map.next_value()?);
                    }
                    let block = Value::Object(before);
                    let mut track = serde_path_to_error::Track::new();
                    let block = serde_path_to_error::Deserializer::new(block, &mut track);
                    return Task::read(kind, block)
                        .map(WrittenTask::Block)
                        .map_err(|e| A::Error::custom(format!("{}: {e}", track.path())));
                }
                Err(A::Error::missing_field(KIND))
            }
        }
        de.deserialize_any(WordOrBlock)
    }
}
