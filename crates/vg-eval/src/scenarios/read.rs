//! Reading a configuration: the one place that every file, request and saved log goes through.
//!
//! Up to version 0.2.0 a configuration had no `task`. The run followed from the blocks that it had
//! and from the name of its scenario. Such a file is read as the configuration of today that gives
//! the same run, so writing it states everything. A `task` that is there is taken as it is.

use std::fmt;

use serde::de::value::MapAccessDeserializer;
use serde::de::{DeserializeSeed, IntoDeserializer, MapAccess, Visitor};
use serde::{Deserialize, Deserializer, Serialize, Serializer};
use vg_core::FidelityTier;

use super::{ExternalPriorMode, ScenarioConfig, ScenarioId, SeamKind, Task};

/// The field by which a file of today is known.
const TASK: &str = "task";

/// A configuration as it is read, and what was left out of it.
#[derive(Clone, Debug)]
pub struct ReadConfig {
    /// The configuration of today.
    pub config: ScenarioConfig,
    /// The blocks of an older file that its run never read, by the names of their fields. In a file
    /// with a `task` they are refused by [`ScenarioConfig::validate`].
    pub left_out: Vec<&'static str>,
    /// The `external_prior_mode` of an older file that `straight_line` replaces, because its scenario
    /// searched for a line in every mode.
    pub replaced_prior: Option<&'static str>,
}

impl ReadConfig {
    /// One sentence for each block that was left out, and for a mode that was replaced.
    #[must_use]
    pub fn notes(&self) -> Vec<String> {
        let task = self.config.task.slug();
        let note = |block: &&str| {
            format!(
                "{block} is left out: this configuration is from a version without the setting \
                 `task`, its run is of the task {task}, and such a run never used {block}."
            )
        };
        let blocks = self.left_out.iter().map(note);
        let prior = self.replaced_prior.map(|mode| {
            format!(
                "external_prior_mode {mode} is replaced by straight_line: this configuration is \
                 from a version without the setting `task`, in which this scenario searched for a \
                 straight line whatever the mode."
            )
        });
        blocks.chain(prior).collect()
    }
}

impl From<ScenarioConfig> for ReadConfig {
    fn from(config: ScenarioConfig) -> Self {
        Self {
            config,
            left_out: Vec::new(),
            replaced_prior: None,
        }
    }
}

impl<'de> Deserialize<'de> for ReadConfig {
    fn deserialize<D: Deserializer<'de>>(de: D) -> Result<Self, D::Error> {
        let AsWritten { config, has_task } = AsWritten::deserialize(de)?;
        Ok(if has_task {
            config.into()
        } else {
            from_older(config)
        })
    }
}

impl<'de> Deserialize<'de> for ScenarioConfig {
    fn deserialize<D: Deserializer<'de>>(de: D) -> Result<Self, D::Error> {
        ReadConfig::deserialize(de).map(|read| read.config)
    }
}

impl Serialize for ScenarioConfig {
    fn serialize<S: Serializer>(&self, ser: S) -> Result<S::Ok, S::Error> {
        // The derived function, which writes every field.
        Self::serialize(self, ser)
    }
}

/// The configuration of today that gives the run which a version without `task` made of `cfg`.
fn from_older(mut cfg: ScenarioConfig) -> ReadConfig {
    let laser_name = cfg.id.is_e5_laser();
    // Without images only, as with images there are no target points: such a run looked for a
    // contour, and stopped because it takes no picture for these controllers.
    let set_point =
        cfg.fidelity != FidelityTier::SyntheticImage && cfg.controller.guidance_law().is_some();
    cfg.task = if cfg.object_follow.is_some() {
        Task::PartFollowing
    } else if cfg.pose_reach.is_some() {
        Task::PoseReach
    } else if laser_name {
        Task::Seam
    } else if set_point {
        Task::SetPoint
    } else {
        Task::PlanarContour
    };
    if cfg.task == Task::Seam && cfg.surface_3d.is_none() && cfg.seam_kind.is_none() {
        cfg.seam_kind = Some(match cfg.id {
            ScenarioId::E5CurvedSurfaceSeam => SeamKind::CylindricalFilletSeam,
            ScenarioId::E5LapJointLaser => SeamKind::LapJointSeam,
            ScenarioId::E5FilletCornerLaser => SeamKind::FilletCornerSeam,
            ScenarioId::E5VariableGapAdaptiveSpeed => SeamKind::CurvedVariableGapSeam,
            _ => SeamKind::TiltedPlaneSeam,
        });
    }
    let mut replaced_prior = None;
    if cfg.task == Task::PlanarContour && cfg.id == ScenarioId::E1ExternalLineOpenLoop {
        // The scenario searched for a line in every mode. The mode only chose the look of the image.
        // `otsu` is that of the preset, so nobody has to hear of it. No older version wrote
        // `straight_line`: who has added it means it as it is.
        replaced_prior = match cfg.external_prior_mode {
            ExternalPriorMode::Otsu | ExternalPriorMode::StraightLine { .. } => None,
            ExternalPriorMode::CoarseMaskOnly => Some("coarse_mask_only"),
            ExternalPriorMode::HybridSubpixelFromPrior => Some("hybrid_subpixel_from_prior"),
            ExternalPriorMode::FrozenJsonPrior { .. } => Some("frozen_json_prior"),
            ExternalPriorMode::InlinePrior { .. } => Some("inline_prior"),
        };
        if !cfg.traces_a_line() {
            cfg.external_prior_mode = ExternalPriorMode::StraightLine {
                use_render: replaced_prior.is_some(),
            };
        }
    }
    let mut left_out = Vec::new();
    // Both blocks together were refused. They still are, and the message names one of them.
    let two_tasks = cfg.object_follow.is_some() && cfg.pose_reach.is_some();
    for block in cfg.foreign_blocks() {
        match block {
            "pose_reach" if two_tasks => continue,
            "pose_reach" => cfg.pose_reach = None,
            "object_follow" => cfg.object_follow = None,
            "seam_kind" => cfg.seam_kind = None,
            "surface_3d" => cfg.surface_3d = None,
            "custom_scene" => cfg.custom_scene = None,
            other => unreachable!("{other} is not a block"),
        }
        left_out.push(block);
    }
    ReadConfig {
        config: cfg,
        left_out,
        replaced_prior,
    }
}

impl ScenarioConfig {
    /// The blocks that belong to another task than the one of this configuration.
    pub(super) fn foreign_blocks(&self) -> Vec<&'static str> {
        let blocks = [
            ("pose_reach", self.pose_reach.is_some(), Task::PoseReach),
            (
                "object_follow",
                self.object_follow.is_some(),
                Task::PartFollowing,
            ),
            ("seam_kind", self.seam_kind.is_some(), Task::Seam),
            ("surface_3d", self.surface_3d.is_some(), Task::Seam),
            (
                "custom_scene",
                self.custom_scene.is_some(),
                Task::PlanarContour,
            ),
        ];
        let foreign = blocks.into_iter();
        let foreign = foreign.filter(|(_, is_given, task)| *is_given && *task != self.task);
        foreign.map(|(name, ..)| name).collect()
    }
}

/// A configuration with the settings that are written in it and no others. Without a `task` it has
/// [`Task::PlanarContour`], which then means nothing.
pub(super) struct AsWritten {
    pub(super) config: ScenarioConfig,
    pub(super) has_task: bool,
}

impl<'de> Deserialize<'de> for AsWritten {
    fn deserialize<D: Deserializer<'de>>(de: D) -> Result<Self, D::Error> {
        struct Fields;
        impl<'de> Visitor<'de> for Fields {
            type Value = AsWritten;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("a scenario configuration")
            }

            fn visit_map<A: MapAccess<'de>>(self, map: A) -> Result<Self::Value, A::Error> {
                let mut has_task = false;
                #[allow(clippy::disallowed_methods)] // `WithTask` adds what it needs.
                let config = ScenarioConfig::deserialize(MapAccessDeserializer::new(WithTask {
                    map,
                    has_task: &mut has_task,
                    adds_task: false,
                }))?;
                Ok(AsWritten { config, has_task })
            }
        }
        de.deserialize_map(Fields)
    }
}

/// The fields of `map`, with a `task` at the end if it has none. The values pass through as they
/// are: a detour over [`serde_json::Value`] would lose the lines of the errors and fields that are
/// given twice.
struct WithTask<'a, A> {
    map: A,
    has_task: &'a mut bool,
    adds_task: bool,
}

impl<'de, A: MapAccess<'de>> MapAccess<'de> for WithTask<'_, A> {
    type Error = A::Error;

    fn next_key_seed<K: DeserializeSeed<'de>>(
        &mut self,
        seed: K,
    ) -> Result<Option<K::Value>, A::Error> {
        if self.adds_task {
            return Ok(None);
        }
        match self.map.next_key::<String>()? {
            Some(key) => {
                *self.has_task |= key == TASK;
                seed.deserialize(key.into_deserializer()).map(Some)
            }
            None if *self.has_task => Ok(None),
            None => {
                self.adds_task = true;
                seed.deserialize(TASK.into_deserializer()).map(Some)
            }
        }
    }

    fn next_value_seed<V: DeserializeSeed<'de>>(&mut self, seed: V) -> Result<V::Value, A::Error> {
        if self.adds_task {
            return seed.deserialize(Task::PlanarContour.slug().into_deserializer());
        }
        self.map.next_value_seed(seed)
    }
}
