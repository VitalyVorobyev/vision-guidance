//! The task of a run: a tagged block that holds the settings which only this task has.

use std::fmt;

use serde::de::value::MapAccessDeserializer;
use serde::de::{Error as _, MapAccess, Visitor};
use serde::{Deserialize, Deserializer, Serialize, Serializer};
use serde_json::{Map, Value};

use super::config::{
    ControllerMode, LaserSensorMode, PlanarContourSpec, ScenarioConfig, SeamSpec, SetPointSpec,
};
use super::older_cell::{self, OlderCell, WithoutCell};
use crate::object_follow::ObjectFollowSpec;
use crate::pose_reach::PoseReachSpec;
use vg_control::GuidanceLawKind;
use vg_core::{FidelityTier, Pose2D};

/// What a run does, with the settings of this task. It decides, with
/// [`ScenarioConfig::fidelity`], which runner makes the run.
#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Task {
    /// Follow the contour of a flat part.
    PlanarContour(Box<PlanarContourSpec>),
    /// Follow a seam on a panel with the laser line. Needs `seam_kind` or `surface_3d`.
    Seam(Box<SeamSpec>),
    /// Reach a pose relative to a part that lies still.
    PoseReach(Box<PoseReachSpec>),
    /// Detect, track and follow a part that moves in 3D.
    PartFollowing(Box<ObjectFollowSpec>),
    /// Move the camera to a pose above four computed points, without images.
    SetPoint(Box<SetPointSpec>),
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
            Self::PlanarContour(_) => TaskKind::PlanarContour,
            Self::Seam(_) => TaskKind::Seam,
            Self::PoseReach(_) => TaskKind::PoseReach,
            Self::PartFollowing(_) => TaskKind::PartFollowing,
            Self::SetPoint(_) => TaskKind::SetPoint,
        }
    }

    /// The settings `block` of the task `kind`.
    fn read<'de, D: Deserializer<'de>>(kind: TaskKind, block: D) -> Result<Self, D::Error> {
        match kind {
            TaskKind::PlanarContour => Box::deserialize(block).map(Self::PlanarContour),
            TaskKind::Seam => Box::deserialize(block).map(Self::Seam),
            TaskKind::PoseReach => Box::deserialize(block).map(Self::PoseReach),
            TaskKind::PartFollowing => Box::deserialize(block).map(Self::PartFollowing),
            TaskKind::SetPoint => Box::deserialize(block).map(Self::SetPoint),
        }
    }
}

/// The settings that only one task has: `None` in a run of another task.
impl ScenarioConfig {
    /// Settings of task `planar_contour`.
    #[must_use]
    pub fn planar(&self) -> Option<&PlanarContourSpec> {
        match &self.task {
            Task::PlanarContour(spec) => Some(spec),
            _ => None,
        }
    }

    /// [`Self::planar`], to change them.
    pub fn planar_mut(&mut self) -> Option<&mut PlanarContourSpec> {
        match &mut self.task {
            Task::PlanarContour(spec) => Some(spec),
            _ => None,
        }
    }

    /// Settings of task `set_point`.
    #[must_use]
    pub fn set_point(&self) -> Option<&SetPointSpec> {
        match &self.task {
            Task::SetPoint(spec) => Some(spec),
            _ => None,
        }
    }

    /// [`Self::set_point`], to change them.
    pub fn set_point_mut(&mut self) -> Option<&mut SetPointSpec> {
        match &mut self.task {
            Task::SetPoint(spec) => Some(spec),
            _ => None,
        }
    }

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

/// What several tasks have, or what follows from the task.
impl ScenarioConfig {
    /// How the measurements of the run are made. Contour and pose-reach runs state it; the other
    /// tasks have one way.
    #[must_use]
    pub fn fidelity(&self) -> FidelityTier {
        match &self.task {
            Task::PlanarContour(spec) => spec.fidelity,
            Task::PoseReach(spec) => spec.fidelity,
            Task::SetPoint(_) => FidelityTier::Analytical,
            Task::Seam(_) | Task::PartFollowing(_) => FidelityTier::SyntheticImage,
        }
    }

    /// The controller of a contour or a set-point run. The other tasks have their own words.
    #[must_use]
    pub fn controller(&self) -> Option<ControllerMode> {
        match &self.task {
            Task::PlanarContour(spec) => Some(spec.controller),
            Task::SetPoint(spec) => Some(spec.controller.into()),
            Task::Seam(_) | Task::PoseReach(_) | Task::PartFollowing(_) => None,
        }
    }

    /// The guidance law of a run that moves the camera to a pose, with the laws of
    /// `vg_control::build_guidance_law`.
    #[must_use]
    pub fn guidance_law(&self) -> Option<GuidanceLawKind> {
        match &self.task {
            Task::SetPoint(spec) => Some(spec.controller.into()),
            Task::PoseReach(spec) => Some(spec.law),
            Task::PlanarContour(_) | Task::Seam(_) | Task::PartFollowing(_) => None,
        }
    }

    /// Pose of the part on the table at the start (m, rad), if the task states it.
    #[must_use]
    pub fn initial_object_pose(&self) -> Option<Pose2D> {
        match &self.task {
            Task::PlanarContour(spec) => Some(spec.initial_object_pose),
            Task::SetPoint(spec) => Some(spec.initial_object_pose),
            Task::PartFollowing(spec) => Some(spec.initial_object_pose),
            Task::Seam(_) | Task::PoseReach(_) => None,
        }
    }

    /// Height (mm) and tilt (deg) of the plane under the part. Zero for a task without them.
    #[must_use]
    pub fn part_plane(&self) -> (f64, [f64; 2]) {
        match &self.task {
            Task::PlanarContour(spec) => (spec.part_elevation_mm, spec.part_tilt_deg),
            Task::PoseReach(spec) => (spec.part_elevation_mm, spec.part_tilt_deg),
            Task::Seam(_) | Task::PartFollowing(_) | Task::SetPoint(_) => (0.0, [0.0; 2]),
        }
    }

    /// [`Self::part_plane`], to change it. `None` for a task without them.
    pub fn part_plane_mut(&mut self) -> Option<(&mut f64, &mut [f64; 2])> {
        match &mut self.task {
            Task::PlanarContour(spec) => {
                Some((&mut spec.part_elevation_mm, &mut spec.part_tilt_deg))
            }
            Task::PoseReach(spec) => Some((&mut spec.part_elevation_mm, &mut spec.part_tilt_deg)),
            Task::Seam(_) | Task::PartFollowing(_) | Task::SetPoint(_) => None,
        }
    }
}

impl<'de> Deserialize<'de> for Task {
    fn deserialize<D: Deserializer<'de>>(de: D) -> Result<Self, D::Error> {
        match WrittenTask::deserialize(de)? {
            WrittenTask::Block { task, older } if older.is_empty() => Ok(task),
            WrittenTask::Block { .. } => Err(D::Error::custom(
                "the settings of the camera belong to the cell, not to the task",
            )),
            WrittenTask::Word(_) => Err(D::Error::custom("the settings of the task are missing")),
        }
    }
}

/// The field that says which task a block is of.
const KIND: &str = "kind";

/// The `task` of a file: a block, or the word of an older file, whose settings stand beside it.
#[derive(Clone, Debug)]
pub(super) enum WrittenTask {
    Word(TaskKind),
    Block { task: Task, older: OlderCell },
}

impl Serialize for WrittenTask {
    fn serialize<S: Serializer>(&self, ser: S) -> Result<S::Ok, S::Error> {
        match self {
            Self::Word(kind) => kind.serialize(ser),
            Self::Block { task, older } => older_cell::written(task, older).serialize(ser),
        }
    }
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
                    let mut older = OlderCell::default();
                    if before.is_empty() {
                        let task = if kind == TaskKind::PartFollowing {
                            let map = WithoutCell::new(map, "task", &mut older);
                            Task::read(kind, MapAccessDeserializer::new(map))
                        } else {
                            Task::read(kind, MapAccessDeserializer::new(map))
                        };
                        return task.map(|task| WrittenTask::Block { task, older });
                    }
                    while let Some(key) = map.next_key::<String>()? {
                        if key == KIND || before.contains_key(&key) {
                            return Err(A::Error::custom(format!("duplicate field `{key}`")));
                        }
                        before.insert(key, map.next_value()?);
                    }
                    if kind == TaskKind::PartFollowing {
                        let taken = older.take_from_task(&mut before);
                        taken.map_err(|e| A::Error::custom(format!("task.{e}")))?;
                    }
                    let block = Value::Object(before);
                    let mut track = serde_path_to_error::Track::new();
                    let block = serde_path_to_error::Deserializer::new(block, &mut track);
                    return Task::read(kind, block)
                        .map(|task| WrittenTask::Block { task, older })
                        .map_err(|e| {
                            let at = format!("task.{}", track.path());
                            // The path of the block itself is a dot.
                            A::Error::custom(format!("{}: {e}", at.trim_end_matches('.')))
                        });
                }
                Err(A::Error::missing_field(KIND))
            }
        }
        de.deserialize_any(WordOrBlock)
    }
}
