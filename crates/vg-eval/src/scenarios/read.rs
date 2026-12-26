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
use vg_control::{ContourControlConfig, IbvsConfig, PbvsConfig};
use vg_core::{FidelityTier, Pose2D, StereoRigMode};
use vg_sim::{
    ActuatorLimits, CalibrationMismatch, LaserCalibrationMismatch, ObjectMotion, RenderConfig,
    SceneShapeSpec, StereoCalibrationMismatch, Surface3D, TimingPerturbations,
};

use super::config::{default_false_proposal_times_s, default_true};
use super::task::{Task, TaskKind, WrittenTask};
use super::{
    AcceptanceGate, ControllerMode, ExternalPriorMode, LaserRunConfig, ScenarioConfig, ScenarioId,
    SeamKind, SeamSpec, ShapePreset,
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
}

/// Most settings that the note about [`ReadConfig::left_out`] names.
const MAX_NAMED: usize = 8;

impl ReadConfig {
    /// One sentence for the settings that were left out, and one for a mode that was replaced.
    #[must_use]
    pub fn notes(&self) -> Vec<String> {
        let mut notes = Vec::new();
        if let [names @ .., last] = self.left_out.as_slice() {
            let (names, last) = if names.len() < MAX_NAMED {
                (names, last.clone())
            } else {
                let more = self.left_out.len() - MAX_NAMED;
                (&names[..MAX_NAMED], format!("{more} other settings"))
            };
            let (names, are, them) = if names.is_empty() {
                (last, "is", "it")
            } else {
                (format!("{} and {last}", names.join(", ")), "are", "them")
            };
            let task = self.config.task.kind().slug();
            notes.push(format!(
                "{names} {are} left out: this configuration has the form of an older version, its \
                 run is of the task {task}, and such a run never used {them}."
            ));
        }
        notes.extend(self.replaced_prior.map(|mode| {
            format!(
                "external_prior_mode {mode} is replaced by straight_line: this configuration is \
                 from a version without the setting `task`, in which this scenario searched for a \
                 straight line whatever the mode."
            )
        }));
        notes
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
        Written::deserialize(de)?
            .current()
            .map_err(D::Error::custom)
    }
}

impl<'de> Deserialize<'de> for ScenarioConfig {
    fn deserialize<D: Deserializer<'de>>(de: D) -> Result<Self, D::Error> {
        ReadConfig::deserialize(de).map(|read| read.config)
    }
}

/// A configuration with the settings that are written in it and no others, in any of its forms.
#[derive(Serialize, Deserialize)]
pub(super) struct Written {
    id: ScenarioId,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    task: Option<WrittenTask>,
    fidelity: FidelityTier,
    seed: u64,
    dt_s: f64,
    duration_s: f64,
    controller: ControllerMode,
    initial_offset_mm_deg: [f64; 4],
    initial_object_pose: Pose2D,
    object_motion: ObjectMotion,
    timing: TimingPerturbations,
    calibration_mismatch: CalibrationMismatch,
    actuator: ActuatorLimits,
    pbvs: PbvsConfig,
    ibvs: IbvsConfig,
    contour: ContourControlConfig,
    #[serde(default)]
    shape_preset: ShapePreset,
    #[serde(default)]
    contour_offset_mm: f32,
    #[serde(default)]
    render_occlusion_window: Option<(f64, f64)>,
    #[serde(default)]
    render: RenderConfig,
    #[serde(default)]
    global_reloc_fps: f64,
    #[serde(default)]
    global_reloc_delay_s: f64,
    #[serde(default)]
    inject_false_proposals: bool,
    #[serde(default = "default_false_proposal_times_s")]
    false_proposal_times_s: Vec<f64>,
    #[serde(default)]
    external_prior_mode: ExternalPriorMode,
    #[serde(default)]
    stereo_rig: StereoRigMode,
    #[serde(default)]
    stereo_mismatch: StereoCalibrationMismatch,
    #[serde(default)]
    part_elevation_mm: f64,
    #[serde(default)]
    part_tilt_deg: [f64; 2],
    #[serde(default = "default_true")]
    reject_glare_stations: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    custom_title: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    custom_scene: Option<SceneShapeSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    set_point_height_m: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    tool_gap_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    tool_error_mm_deg: Option<[f64; 6]>,
    gate: AcceptanceGate,
    // Only in the older forms.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    seam_kind: Option<SeamKind>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    surface_3d: Option<Surface3D>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    laser: Option<LaserRunConfig>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    laser_mismatch: Option<LaserCalibrationMismatch>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pose_reach: Option<PoseReachSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    object_follow: Option<ObjectFollowSpec>,
}

/// The settings that stood beside the task in the older forms: the tasks that have them now, and
/// where.
const MOVED: &[(&str, &[TaskKind], &str)] = &[
    ("seam_kind", &[TaskKind::Seam], "task.seam_kind"),
    ("surface_3d", &[TaskKind::Seam], "task.surface_3d"),
    ("laser", &[TaskKind::Seam], "task.laser"),
    ("laser_mismatch", &[TaskKind::Seam], "task.laser_mismatch"),
    ("pose_reach", &[TaskKind::PoseReach], "task"),
    ("object_follow", &[TaskKind::PartFollowing], "task"),
];

/// A setting of an older file that a run does not read. `None` if the file does not have it.
fn unread<T: Serialize>(name: &str, setting: Option<T>) -> Option<(String, Value)> {
    let value = serde_json::to_value(setting?).unwrap_or_default();
    Some((name.to_owned(), value))
}

impl Written {
    fn current(mut self) -> Result<ReadConfig, String> {
        let word = match self.task.take() {
            Some(WrittenTask::Block(task)) => return self.of_today(task),
            Some(WrittenTask::Word(word)) => Some(word),
            None => None,
        };
        self.of_an_older_version(word)
    }

    /// The settings of the older forms that are still here.
    fn beside(&self) -> [Option<(String, Value)>; MOVED.len()] {
        [
            unread("seam_kind", self.seam_kind.as_ref()),
            unread("surface_3d", self.surface_3d.as_ref()),
            unread("laser", self.laser.as_ref()),
            unread("laser_mismatch", self.laser_mismatch.as_ref()),
            unread("pose_reach", self.pose_reach.as_ref()),
            unread("object_follow", self.object_follow.as_ref()),
        ]
    }

    /// With a block `task`, a setting that belongs into it must not stand beside it.
    fn of_today(self, task: Task) -> Result<ReadConfig, String> {
        if let Some((name, _)) = self.beside().into_iter().flatten().next() {
            return Err(beside_the_task(&name, task.kind()));
        }
        Ok(self.with_task(task).into())
    }

    /// The configuration of today that gives the run which the version of this form made of it.
    fn of_an_older_version(mut self, word: Option<TaskKind>) -> Result<ReadConfig, String> {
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
        let is = |other| kind == other;
        if !is(TaskKind::PlanarContour) {
            dropped.push(unread("custom_scene", self.custom_scene.take()));
        }
        let task = match kind {
            TaskKind::PlanarContour => Task::PlanarContour,
            TaskKind::Seam => {
                let mut laser = self.laser.take().unwrap_or_default();
                // The run took these two from the contour follower and never read its own.
                let (control, contour) = (&mut laser.control, &self.contour);
                if control.safety != contour.safety {
                    let own = replace(&mut control.safety, contour.safety);
                    dropped.push(unread("laser.control.safety", Some(own)));
                }
                if control.dls != contour.dls {
                    let own = replace(&mut control.dls, contour.dls);
                    dropped.push(unread("laser.control.dls", Some(own)));
                }
                Task::Seam(Box::new(SeamSpec {
                    seam_kind: self.seam_kind.take(),
                    surface_3d: self.surface_3d.take(),
                    laser,
                    laser_mismatch: self.laser_mismatch.take().unwrap_or_default(),
                }))
            }
            TaskKind::PoseReach => {
                let spec = self.pose_reach.take();
                Task::PoseReach(Box::new(PoseReachSpec {
                    pbvs: take(&mut self.pbvs),
                    ibvs: take(&mut self.ibvs),
                    part_elevation_mm: take(&mut self.part_elevation_mm),
                    part_tilt_deg: take(&mut self.part_tilt_deg),
                    ..needed("pose_reach", spec, kind)?
                }))
            }
            TaskKind::PartFollowing => {
                let spec = self.object_follow.take();
                let start = replace(&mut self.initial_object_pose, Pose2D::identity());
                Task::PartFollowing(Box::new(ObjectFollowSpec {
                    initial_object_pose: start,
                    ..needed("object_follow", spec, kind)?
                }))
            }
            TaskKind::SetPoint => Task::SetPoint,
        };
        // What no task has taken.
        dropped.extend(self.beside());
        let mut left_out = Vec::new();
        for (name, value) in dropped.into_iter().flatten() {
            name_chosen(&name, &value, &usual_values(), &mut left_out);
        }
        Ok(ReadConfig {
            config: self.with_task(task),
            left_out,
            replaced_prior,
        })
    }

    /// The task of a file from a version without this setting.
    fn implied_task(&self) -> TaskKind {
        // Without images only, as with images there are no target points: such a run looked for a
        // contour, and stopped because it takes no picture for these controllers.
        let set_point = self.fidelity != FidelityTier::SyntheticImage
            && self.controller.guidance_law().is_some();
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
            ExternalPriorMode::StraightLine { .. } => return None,
            ExternalPriorMode::Otsu => None,
            ExternalPriorMode::CoarseMaskOnly => Some("coarse_mask_only"),
            ExternalPriorMode::HybridSubpixelFromPrior => Some("hybrid_subpixel_from_prior"),
            ExternalPriorMode::FrozenJsonPrior { .. } => Some("frozen_json_prior"),
            ExternalPriorMode::InlinePrior { .. } => Some("inline_prior"),
        };
        self.external_prior_mode = ExternalPriorMode::StraightLine {
            use_render: replaced.is_some(),
        };
        replaced
    }

    /// The settings that every task has, and this one. Those of the older forms are gone by now.
    fn with_task(self, task: Task) -> ScenarioConfig {
        let Self {
            id,
            task: _,
            fidelity,
            seed,
            dt_s,
            duration_s,
            controller,
            initial_offset_mm_deg,
            initial_object_pose,
            object_motion,
            timing,
            calibration_mismatch,
            actuator,
            pbvs,
            ibvs,
            contour,
            shape_preset,
            contour_offset_mm,
            render_occlusion_window,
            render,
            global_reloc_fps,
            global_reloc_delay_s,
            inject_false_proposals,
            false_proposal_times_s,
            external_prior_mode,
            stereo_rig,
            stereo_mismatch,
            part_elevation_mm,
            part_tilt_deg,
            reject_glare_stations,
            custom_title,
            custom_scene,
            set_point_height_m,
            tool_gap_mm,
            tool_error_mm_deg,
            gate,
            seam_kind: _,
            surface_3d: _,
            laser: _,
            laser_mismatch: _,
            pose_reach: _,
            object_follow: _,
        } = self;
        ScenarioConfig {
            id,
            task,
            fidelity,
            seed,
            dt_s,
            duration_s,
            controller,
            initial_offset_mm_deg,
            initial_object_pose,
            object_motion,
            timing,
            calibration_mismatch,
            actuator,
            pbvs,
            ibvs,
            contour,
            shape_preset,
            contour_offset_mm,
            render_occlusion_window,
            render,
            global_reloc_fps,
            global_reloc_delay_s,
            inject_false_proposals,
            false_proposal_times_s,
            external_prior_mode,
            stereo_rig,
            stereo_mismatch,
            part_elevation_mm,
            part_tilt_deg,
            reject_glare_stations,
            custom_title,
            custom_scene,
            set_point_height_m,
            tool_gap_mm,
            tool_error_mm_deg,
            gate,
        }
    }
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
        let blocks: Vec<_> = usual.iter().filter(|u| u.is_object()).collect();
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
