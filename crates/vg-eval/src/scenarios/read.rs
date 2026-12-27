//! Reading a configuration: the one place that every file, request and saved log goes through.
//!
//! A configuration of today holds the settings that only its task has in the block `task`. Two older
//! forms have them beside the others, for all tasks at once: up to version 0.2.0 without a `task`,
//! when the run followed from the blocks and from the name of its scenario, and later with the word
//! for it. Such a file is read as the configuration of today that gives the same run, so writing it
//! states everything. A block `task` is taken as it is.

use std::mem::{replace, take};

use serde::de::Error as _;
use serde::{Deserialize, Deserializer, Serialize};
use serde_json::Value;
use vg_control::{ContourControlConfig, DEFAULT_STANDOFF_M, IbvsConfig, PbvsConfig};
use vg_core::{FidelityTier, Pose2D, StereoRigMode};
use vg_sim::{
    ActuatorLimits, CalibrationMismatch, LaserCalibrationMismatch, ObjectMotion, RenderConfig,
    SceneShapeSpec, StereoCalibrationMismatch, Surface3D, TimingPerturbations,
};

use super::config::default_false_proposal_times_s;
use super::older_cell::{OlderCell, OlderFollow, OlderLaserError, StatedCell};
use super::task::{Task, TaskKind, WrittenTask};
use super::title::{replace_unfit, replaced_note};
use super::{
    AcceptanceGate, ControllerMode, ExternalPriorMode, LaserRunConfig, PlanarContourSpec,
    ScenarioConfig, ScenarioId, SeamKind, SeamSpec, SetPointSpec, ShapePreset,
};
use crate::object_follow::ObjectFollowSpec;
use crate::pose_reach::PoseReachSpec;

/// A configuration as it is read, and what was left out of it.
#[derive(Clone, Debug)]
pub struct ReadConfig {
    /// The configuration of today.
    pub config: ScenarioConfig,
    /// The settings of an older file that its run never read, by their dot paths. Those with a
    /// value that no user has chosen are not named.
    pub left_out: Vec<String>,
    /// The `external_prior_mode` of an older file that `straight_line` replaces, because its scenario
    /// searched for a line in every mode.
    pub replaced_prior: Option<&'static str>,
    /// What an older file stated about its cell. A configuration that can be run is in the cell that
    /// it names now.
    pub stated_cell: Option<StatedCell>,
    /// The `custom_title` as it is written, if `config` has another one because it cannot be a name.
    pub written_title: Option<String>,
}

/// The configuration in the log of a run. It is also read if its run cannot be made again as it is
/// written, because the cell that an older version stated in it is none of the built-in ones.
#[derive(Clone, Debug)]
pub struct LoggedConfig(pub ReadConfig);

/// Most settings that the note about [`ReadConfig::left_out`] names.
const MAX_NAMED: usize = 8;

/// `settings` in a sentence, without most of a long list.
pub(super) fn named(settings: &[String]) -> String {
    let Some((last, names)) = settings.split_last() else {
        return String::new();
    };
    let (names, last) = if names.len() <= MAX_NAMED {
        (names, last.clone())
    } else {
        let more = settings.len() - MAX_NAMED;
        (&names[..MAX_NAMED], format!("{more} other settings"))
    };
    if names.is_empty() {
        last
    } else {
        format!("{} and {last}", names.join(", "))
    }
}

impl ReadConfig {
    /// The configuration with the title as it is written, for `validate` to judge what a user has
    /// typed.
    #[must_use]
    pub fn as_written(mut self) -> ScenarioConfig {
        if self.written_title.is_some() {
            self.config.custom_title = self.written_title;
        }
        self.config
    }

    /// One sentence for the settings that were left out, one for a mode that was replaced and one for
    /// a title that was.
    #[must_use]
    pub fn notes(&self) -> Vec<String> {
        let mut notes = Vec::new();
        if !self.left_out.is_empty() {
            let names = named(&self.left_out);
            let (are, them) = if self.left_out.len() == 1 {
                ("is", "it")
            } else {
                ("are", "them")
            };
            let task = self.config.task.kind().slug();
            notes.push(format!(
                "{names} {are} left out: this configuration has the form of an older version, and \
                 as it is written its run is of the task {task}, which does not use {them}."
            ));
        }
        notes.extend(self.replaced_prior.map(|mode| {
            format!(
                "external_prior_mode {mode} is replaced by straight_line: this configuration is \
                 from a version without the setting `task`, in which this scenario searched for a \
                 straight line whatever the mode."
            )
        }));
        if self.written_title.is_some() {
            notes.push(replaced_note(self.config.custom_title.as_deref()));
        }
        notes
    }
}

impl From<ScenarioConfig> for ReadConfig {
    fn from(config: ScenarioConfig) -> Self {
        Self {
            config,
            left_out: Vec::new(),
            replaced_prior: None,
            stated_cell: None,
            written_title: None,
        }
    }
}

impl<'de> Deserialize<'de> for LoggedConfig {
    fn deserialize<D: Deserializer<'de>>(de: D) -> Result<Self, D::Error> {
        let read = Written::deserialize(de)?.current();
        read.map(Self).map_err(D::Error::custom)
    }
}

impl<'de> Deserialize<'de> for ReadConfig {
    fn deserialize<D: Deserializer<'de>>(de: D) -> Result<Self, D::Error> {
        let LoggedConfig(read) = LoggedConfig::deserialize(de)?;
        match read.stated_cell.as_ref().and_then(StatedCell::way_to_run) {
            Some(way) => Err(D::Error::custom(way)),
            None => Ok(read),
        }
    }
}

impl<'de> Deserialize<'de> for ScenarioConfig {
    fn deserialize<D: Deserializer<'de>>(de: D) -> Result<Self, D::Error> {
        ReadConfig::deserialize(de).map(|read| read.config)
    }
}

/// Calls the macro `$with` with the settings that stand beside the task in the older forms only.
/// Each has its name, its type, the tasks that have it now, and its place there.
macro_rules! older_settings {
    ($with:ident) => {
        $with! {
            fidelity: FidelityTier => [PlanarContour, PoseReach] "task.fidelity",
            controller: ControllerMode => [PlanarContour, SetPoint] "task.controller",
            initial_offset_mm_deg: [f64; 4] =>
                [PlanarContour, SetPoint] "task.initial_offset_mm_deg",
            initial_object_pose: Pose2D =>
                [PlanarContour, PartFollowing, SetPoint] "task.initial_object_pose",
            pbvs: PbvsConfig => [PoseReach, SetPoint] "task.pbvs",
            ibvs: IbvsConfig => [PoseReach, SetPoint] "task.ibvs",
            contour: ContourControlConfig => [PlanarContour] "task.contour",
            shape_preset: ShapePreset => [PlanarContour] "task.shape_preset",
            contour_offset_mm: f32 => [PlanarContour] "task.contour_offset_mm",
            global_reloc_fps: f64 => [PlanarContour] "task.global_reloc_fps",
            global_reloc_delay_s: f64 => [PlanarContour] "task.global_reloc_delay_s",
            inject_false_proposals: bool => [PlanarContour] "task.inject_false_proposals",
            false_proposal_times_s: Vec<f64> => [PlanarContour] "task.false_proposal_times_s",
            external_prior_mode: ExternalPriorMode => [PlanarContour] "task.external_prior_mode",
            part_elevation_mm: f64 => [PlanarContour, PoseReach] "task.part_elevation_mm",
            part_tilt_deg: [f64; 2] => [PlanarContour, PoseReach] "task.part_tilt_deg",
            reject_glare_stations: bool => [PlanarContour] "task.reject_glare_stations",
            custom_scene: SceneShapeSpec => [PlanarContour] "task.custom_scene",
            set_point_height_m: f64 => [SetPoint] "task.height_m",
            tool_gap_mm: f64 => [PlanarContour] "task.tool_gap_mm",
            tool_error_mm_deg: [f64; 6] => [PlanarContour] "task.tool_error_mm_deg",
            seam_kind: SeamKind => [Seam] "task.seam_kind",
            surface_3d: Surface3D => [Seam] "task.surface_3d",
            laser: LaserRunConfig => [Seam] "task.laser",
            laser_mismatch: OlderLaserError => [Seam] "task.laser_mismatch",
            pose_reach: PoseReachSpec => [PoseReach] "task",
            object_follow: OlderFollow => [PartFollowing] "task",
        }
    };
}

/// Makes the type of a written configuration from the list of [`older_settings`].
macro_rules! written {
    ($($name:ident: $type:ty => [$($task:ident),*] $at:literal,)*) => {
        /// A configuration with the settings that are written in it and no others, in any of its
        /// forms.
        #[derive(Serialize, Deserialize)]
        pub(super) struct Written {
            id: ScenarioId,
            #[serde(default, skip_serializing_if = "Option::is_none")]
            cell: Option<String>,
            #[serde(default, skip_serializing_if = "Option::is_none")]
            task: Option<WrittenTask>,
            seed: u64,
            dt_s: f64,
            duration_s: f64,
            object_motion: ObjectMotion,
            timing: TimingPerturbations,
            calibration_mismatch: CalibrationMismatch,
            actuator: ActuatorLimits,
            #[serde(default)]
            render_occlusion_window: Option<(f64, f64)>,
            #[serde(default)]
            render: RenderConfig,
            #[serde(default)]
            stereo_rig: StereoRigMode,
            #[serde(default)]
            stereo_mismatch: StereoCalibrationMismatch,
            #[serde(default, skip_serializing_if = "Option::is_none")]
            custom_title: Option<String>,
            gate: AcceptanceGate,
            $(
                #[serde(default, skip_serializing_if = "Option::is_none")]
                $name: Option<$type>,
            )*
        }

        /// The settings of the older forms: the tasks that have them now, and where.
        const MOVED: &[(&str, &[TaskKind], &str)] =
            &[$((stringify!($name), &[$(TaskKind::$task),*], $at)),*];

        impl Written {
            /// The settings of the older forms that are still here.
            fn beside(&self) -> [Option<(String, Value)>; MOVED.len()] {
                [$(unread(stringify!($name), self.$name.as_ref())),*]
            }
        }
    };
}

older_settings!(written);

/// A setting of an older file that a run does not read. `None` if the file does not have it.
fn unread<T: Serialize>(name: &str, setting: Option<T>) -> Option<(String, Value)> {
    let value = serde_json::to_value(setting?).unwrap_or_default();
    Some((name.to_owned(), value))
}

impl Written {
    fn current(mut self) -> Result<ReadConfig, String> {
        let written_title = replace_unfit(&mut self.custom_title);
        let read = match self.task.take() {
            Some(WrittenTask::Block { task, older }) => self.of_today(task, older),
            Some(WrittenTask::Word(word)) => self.of_an_older_version(Some(word)),
            None => self.of_an_older_version(None),
        }?;
        Ok(ReadConfig {
            written_title,
            ..read
        })
    }

    /// With a block `task`, a setting that belongs into it must not stand beside it.
    fn of_today(self, task: Task, older: OlderCell) -> Result<ReadConfig, String> {
        if let Some((name, _)) = self.beside().into_iter().flatten().next() {
            return Err(beside_the_task(&name, task.kind()));
        }
        let mut config = self.with_task(task);
        let mut left_out = Vec::new();
        let stated_cell = older.name_the_cell(&mut config, false, &mut left_out)?;
        Ok(ReadConfig {
            left_out,
            stated_cell,
            ..config.into()
        })
    }

    /// The configuration of today that gives the run which the version of this form made of it.
    fn of_an_older_version(mut self, word: Option<TaskKind>) -> Result<ReadConfig, String> {
        // Every older version wrote these two.
        if word.is_none() && self.fidelity.is_none() && self.controller.is_none() {
            return Err("missing field `task`".to_owned());
        }
        if self.object_follow.is_some() && self.pose_reach.is_some() {
            return Err(
                "pose_reach and object_follow are the settings of two tasks: leave out \
                        the one that the run does not have"
                    .to_owned(),
            );
        }
        let kind = word.unwrap_or_else(|| self.implied_task());
        let mut replaced_prior = None;
        if word.is_none() {
            replaced_prior = self.state_what_its_name_meant(kind);
        }
        let mut dropped = Vec::new();
        let mut older = OlderCell::default();
        let task = match kind {
            TaskKind::PlanarContour => Task::PlanarContour(Box::new(self.planar_contour()?)),
            TaskKind::Seam => {
                let error = self.laser_mismatch.take().unwrap_or_default();
                older.grazing = Some(error.force_grazing_incidence);
                Task::Seam(Box::new(self.seam(error, &mut dropped)?))
            }
            TaskKind::PoseReach => {
                let spec = needed("pose_reach", self.pose_reach.take(), kind)?;
                Task::PoseReach(Box::new(PoseReachSpec {
                    fidelity: needed("fidelity", self.fidelity.take(), kind)?,
                    pbvs: needed("pbvs", self.pbvs.take(), kind)?,
                    ibvs: needed("ibvs", self.ibvs.take(), kind)?,
                    part_elevation_mm: self.part_elevation_mm.take().unwrap_or_default(),
                    part_tilt_deg: self.part_tilt_deg.take().unwrap_or_default(),
                    ..spec
                }))
            }
            TaskKind::PartFollowing => {
                self.has_fidelity(FidelityTier::SyntheticImage, kind)?;
                let spec = needed("object_follow", self.object_follow.take(), kind)?;
                let start = self.initial_object_pose.take();
                older = spec.older;
                Task::PartFollowing(Box::new(ObjectFollowSpec {
                    initial_object_pose: needed("initial_object_pose", start, kind)?,
                    ..spec.spec
                }))
            }
            TaskKind::SetPoint => Task::SetPoint(Box::new(self.set_point()?)),
        };
        // What no task has taken.
        dropped.extend(self.beside());
        let mut left_out = Vec::new();
        for (name, value) in dropped.into_iter().flatten() {
            name_chosen(&name, &value, &usual_values(), &mut left_out);
        }
        let mut config = self.with_task(task);
        let stated_cell = older.name_the_cell(&mut config, true, &mut left_out)?;
        Ok(ReadConfig {
            config,
            left_out,
            replaced_prior,
            stated_cell,
            written_title: None,
        })
    }

    fn planar_contour(&mut self) -> Result<PlanarContourSpec, String> {
        let task = TaskKind::PlanarContour;
        let offset = self.initial_offset_mm_deg.take();
        let pose = self.initial_object_pose.take();
        Ok(PlanarContourSpec {
            fidelity: needed("fidelity", self.fidelity.take(), task)?,
            controller: needed("controller", self.controller.take(), task)?,
            initial_offset_mm_deg: needed("initial_offset_mm_deg", offset, task)?,
            initial_object_pose: needed("initial_object_pose", pose, task)?,
            contour: needed("contour", self.contour.take(), task)?,
            // The files of the first versions do not have all of the others.
            shape_preset: self.shape_preset.take().unwrap_or_default(),
            contour_offset_mm: self.contour_offset_mm.take().unwrap_or_default(),
            global_reloc_fps: self.global_reloc_fps.take().unwrap_or_default(),
            global_reloc_delay_s: self.global_reloc_delay_s.take().unwrap_or_default(),
            inject_false_proposals: self.inject_false_proposals.take().unwrap_or_default(),
            false_proposal_times_s: self
                .false_proposal_times_s
                .take()
                .unwrap_or_else(default_false_proposal_times_s),
            external_prior_mode: self.external_prior_mode.take().unwrap_or_default(),
            part_elevation_mm: self.part_elevation_mm.take().unwrap_or_default(),
            part_tilt_deg: self.part_tilt_deg.take().unwrap_or_default(),
            reject_glare_stations: self.reject_glare_stations.take().unwrap_or(true),
            custom_scene: self.custom_scene.take(),
            tool_gap_mm: self.tool_gap_mm.take(),
            tool_error_mm_deg: self.tool_error_mm_deg.take(),
        })
    }

    /// The run took its safety monitor and its solver from the contour follower. Those of its own
    /// block, which it never read, go into `dropped`.
    fn seam(
        &mut self,
        error: OlderLaserError,
        dropped: &mut Vec<Option<(String, Value)>>,
    ) -> Result<SeamSpec, String> {
        self.has_fidelity(FidelityTier::SyntheticImage, TaskKind::Seam)?;
        let mut laser = self.laser.take().unwrap_or_default();
        let control = &mut laser.control;
        let contour = needed("contour", self.contour.as_mut(), TaskKind::Seam)?;
        let safety = take(&mut contour.safety);
        if control.safety != safety {
            let own = replace(&mut control.safety, safety);
            dropped.push(unread("laser.control.safety", Some(own)));
        }
        let dls = take(&mut contour.dls);
        if control.dls != dls {
            let own = replace(&mut control.dls, dls);
            dropped.push(unread("laser.control.dls", Some(own)));
        }
        Ok(SeamSpec {
            seam_kind: self.seam_kind.take(),
            surface_3d: self.surface_3d.take(),
            laser,
            laser_mismatch: LaserCalibrationMismatch {
                normal_tilt_deg: error.normal_tilt_deg,
                offset_mm: error.offset_mm,
            },
        })
    }

    fn set_point(&mut self) -> Result<SetPointSpec, String> {
        let task = TaskKind::SetPoint;
        self.has_fidelity(FidelityTier::Analytical, task)?;
        let controller = needed("controller", self.controller.take(), task)?;
        let height_m = self.set_point_height_m.take().or_else(|| {
            // Then the height was the stand-off of the contour follower.
            self.contour.as_mut()?.desired_standoff_m.take()
        });
        let offset = self.initial_offset_mm_deg.take();
        let pose = self.initial_object_pose.take();
        Ok(SetPointSpec {
            controller: controller.to_set_point().ok_or(
                "controller must be pbvs or ibvs in task set_point; to follow a contour, set task \
                 to planar_contour",
            )?,
            initial_offset_mm_deg: needed("initial_offset_mm_deg", offset, task)?,
            initial_object_pose: needed("initial_object_pose", pose, task)?,
            height_m: height_m.unwrap_or(DEFAULT_STANDOFF_M),
            pbvs: needed("pbvs", self.pbvs.take(), task)?,
            ibvs: needed("ibvs", self.ibvs.take(), task)?,
        })
    }

    /// Runs of this `task` are made in one way only, so a file that states another one was never
    /// run.
    fn has_fidelity(&mut self, only: FidelityTier, task: TaskKind) -> Result<(), String> {
        match self.fidelity.take() {
            Some(other) if other != only => Err(format!(
                "fidelity must be {} in task {}, which has no other way to measure",
                word(only),
                task.slug()
            )),
            _ => Ok(()),
        }
    }

    /// The task of a file from a version without this setting.
    fn implied_task(&self) -> TaskKind {
        // Without images only, as with images there are no target points: such a run looked for a
        // contour, and stopped because it takes no picture for these controllers.
        let set_point = self.fidelity != Some(FidelityTier::SyntheticImage)
            && self
                .controller
                .and_then(ControllerMode::to_set_point)
                .is_some();
        if self.object_follow.is_some() {
            TaskKind::PartFollowing
        } else if self.pose_reach.is_some() {
            TaskKind::PoseReach
        } else if self.id.is_e5_laser() {
            TaskKind::Seam
        } else if set_point {
            TaskKind::SetPoint
        } else {
            TaskKind::PlanarContour
        }
    }

    /// In a file from a version without the setting `task`, the name of the scenario decided about
    /// the seam and about the search for the path. The mode of that search which it replaces, if a
    /// user can have chosen it.
    fn state_what_its_name_meant(&mut self, task: TaskKind) -> Option<&'static str> {
        if task == TaskKind::Seam && self.surface_3d.is_none() && self.seam_kind.is_none() {
            self.seam_kind = Some(match self.id {
                ScenarioId::E5CurvedSurfaceSeam => SeamKind::CylindricalFilletSeam,
                ScenarioId::E5LapJointLaser => SeamKind::LapJointSeam,
                ScenarioId::E5FilletCornerLaser => SeamKind::FilletCornerSeam,
                ScenarioId::E5VariableGapAdaptiveSpeed => SeamKind::CurvedVariableGapSeam,
                _ => SeamKind::TiltedPlaneSeam,
            });
        }
        if task != TaskKind::PlanarContour || self.id != ScenarioId::E1ExternalLineOpenLoop {
            return None;
        }
        // The scenario searched for a line in every mode. The mode only chose the look of the image.
        // `otsu` is that of the preset, so nobody has to hear of it. No older version wrote
        // `straight_line`: who has added it means it as it is.
        let replaced = match self.external_prior_mode {
            Some(ExternalPriorMode::StraightLine { .. }) => return None,
            None | Some(ExternalPriorMode::Otsu) => None,
            Some(ExternalPriorMode::CoarseMaskOnly) => Some("coarse_mask_only"),
            Some(ExternalPriorMode::HybridSubpixelFromPrior) => Some("hybrid_subpixel_from_prior"),
            Some(ExternalPriorMode::FrozenJsonPrior { .. }) => Some("frozen_json_prior"),
            Some(ExternalPriorMode::InlinePrior { .. }) => Some("inline_prior"),
        };
        self.external_prior_mode = Some(ExternalPriorMode::StraightLine {
            use_render: replaced.is_some(),
        });
        replaced
    }

    /// The settings that every task has, and this one.
    fn with_task(self, task: Task) -> ScenarioConfig {
        ScenarioConfig {
            id: self.id,
            cell: self.cell,
            task,
            seed: self.seed,
            dt_s: self.dt_s,
            duration_s: self.duration_s,
            object_motion: self.object_motion,
            timing: self.timing,
            calibration_mismatch: self.calibration_mismatch,
            actuator: self.actuator,
            render_occlusion_window: self.render_occlusion_window,
            render: self.render,
            stereo_rig: self.stereo_rig,
            stereo_mismatch: self.stereo_mismatch,
            custom_title: self.custom_title,
            gate: self.gate,
        }
    }
}

/// The word for `fidelity` in a file.
fn word(fidelity: FidelityTier) -> String {
    let word = serde_json::to_value(fidelity).unwrap_or_default();
    word.as_str().unwrap_or_default().to_owned()
}

/// The refusal of the setting `name` beside a block `task` of this kind.
fn beside_the_task(name: &str, task: TaskKind) -> String {
    let (_, tasks, at) = MOVED
        .iter()
        .find(|(moved, ..)| *moved == name)
        .expect("every setting of the older forms is in the list");
    if tasks.contains(&task) {
        return format!("{name} stands beside the block task: write it into the block, as {at}");
    }
    let tasks: Vec<_> = tasks.iter().map(|task| task.slug()).collect();
    format!(
        "{name} stands beside the block task, which is of the kind {}: leave it out. Only a run of \
         the task {} has it, as {at}",
        task.slug(),
        tasks.join(" or ")
    )
}

/// A setting without which the task of an older file cannot run.
fn needed<T>(name: &str, setting: Option<T>, task: TaskKind) -> Result<T, String> {
    setting.ok_or_else(|| format!("task {} needs {name}, which is missing", task.slug()))
}

/// Values that an older version wrote for a setting without a choice of the user: the default, and
/// what the presets of other tasks were derived from. They are written out in a file, because a
/// default of today can change and an old file cannot.
fn usual_values() -> Value {
    serde_json::from_str(include_str!("usual_values.json")).expect("a test reads this file")
}

/// The settings in the block `spec` of a task that a user has chosen: those with another value than
/// the usual one.
pub(super) fn chosen_settings(spec: &impl Serialize) -> Vec<String> {
    let mut chosen = Vec::new();
    if let Ok(Value::Object(settings)) = serde_json::to_value(spec) {
        for (name, value) in &settings {
            name_chosen(name, value, &usual_values(), &mut chosen);
        }
    }
    chosen
}

/// The settings of the block `name` of a task that a user has chosen, as dot paths.
pub(super) fn chosen_in(name: &str, block: &impl Serialize) -> Vec<String> {
    let mut chosen = Vec::new();
    let value = serde_json::to_value(block).unwrap_or_default();
    name_chosen(name, &value, &usual_values(), &mut chosen);
    chosen.iter().map(|at| format!("task.{at}")).collect()
}

/// The settings in `value` that have none of their [`usual_values`], as dot paths.
fn name_chosen(name: &str, value: &Value, usual: &Value, chosen: &mut Vec<String>) {
    let usual: Vec<&Value> = usual[name].as_array().into_iter().flatten().collect();
    if value.is_null() || usual.contains(&value) {
        return;
    }
    fn differing(at: &str, value: &Value, usual: &[&Value], out: &mut Vec<String>) {
        if usual.contains(&value) {
            return;
        }
        // Of a block with other settings for each kind, only those of the same kind.
        let kind = |v: &Value| ["kind", "mode", "type"].map(|tag| v.get(tag).cloned());
        let blocks: Vec<_> = usual
            .iter()
            .filter(|u| u.is_object() && kind(u) == kind(value))
            .collect();
        match value {
            Value::Object(fields) if !blocks.is_empty() => {
                for (key, value) in fields {
                    let usual: Vec<_> = blocks.iter().filter_map(|b| b.get(key)).collect();
                    if usual.is_empty() && value.is_null() {
                        continue;
                    }
                    differing(&format!("{at}.{key}"), value, &usual, out);
                }
            }
            _ => out.push(at.to_owned()),
        }
    }
    differing(name, value, &usual, chosen);
}
