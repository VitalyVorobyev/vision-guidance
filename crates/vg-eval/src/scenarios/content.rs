//! The files that a configuration names but whose content it does not hold.

use vg_core::WorkpieceRef;

use super::{ExternalPriorMode, PlanarContourSpec, ScenarioConfig, Task};
use crate::object_follow::ObjectFollowSpec;
use crate::object_scene::{DistractorSpec, ProposalSource, SceneSpec};

/// A file that a run reads. Its content can change while the configuration stays the same.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContentRef<'a> {
    /// A workpiece of the local folder. A built-in one is part of the program.
    Workpiece(&'a WorkpieceRef),
    /// A JSON file, by the path in the configuration.
    File(&'a str),
}

impl<'a> ContentRef<'a> {
    /// The slug of the workpiece, or the path in the configuration.
    #[must_use]
    pub fn name(&self) -> &'a str {
        match self {
            Self::Workpiece(id) => id.slug(),
            Self::File(path) => path,
        }
    }
}

impl ScenarioConfig {
    /// Every file that a run of this configuration reads, each once.
    ///
    /// The types that can hold a reference are taken apart without `..`: a new field does not
    /// compile until somebody decides here whether it names a file.
    #[must_use]
    pub fn content_refs(&self) -> Vec<ContentRef<'_>> {
        let Self {
            task,
            id: _,
            // Part of the program. The log names the cell of the run with the hash of its content.
            cell: _,
            seed: _,
            dt_s: _,
            duration_s: _,
            object_motion: _,
            timing: _,
            calibration_mismatch: _,
            actuator: _,
            render_occlusion_window: _,
            render: _,
            stereo_rig: _,
            stereo_mismatch: _,
            custom_title: _,
            gate: _,
        } = self;
        let mut refs = Vec::new();
        match task {
            Task::PlanarContour(spec) => of_contour(spec, &mut refs),
            Task::PartFollowing(spec) => of_object(spec, &mut refs),
            Task::Seam(_) | Task::PoseReach(_) | Task::SetPoint(_) => {}
        }
        let mut once = Vec::new();
        for r in refs {
            if !once.contains(&r) {
                once.push(r);
            }
        }
        once
    }
}

fn of_contour<'a>(spec: &'a PlanarContourSpec, refs: &mut Vec<ContentRef<'a>>) {
    let PlanarContourSpec {
        external_prior_mode,
        fidelity: _,
        controller: _,
        initial_offset_mm_deg: _,
        initial_object_pose: _,
        contour: _,
        shape_preset: _,
        contour_offset_mm: _,
        global_reloc_fps: _,
        global_reloc_delay_s: _,
        inject_false_proposals: _,
        false_proposal_times_s: _,
        part_elevation_mm: _,
        part_tilt_deg: _,
        reject_glare_stations: _,
        custom_scene: _,
        tool_gap_mm: _,
        tool_error_mm_deg: _,
    } = spec;
    match external_prior_mode {
        ExternalPriorMode::FrozenJsonPrior { path } => refs.push(ContentRef::File(path)),
        ExternalPriorMode::Otsu
        | ExternalPriorMode::CoarseMaskOnly
        | ExternalPriorMode::HybridSubpixelFromPrior
        | ExternalPriorMode::InlinePrior { proposal: _ }
        | ExternalPriorMode::StraightLine { use_render: _ } => {}
    }
}

fn of_object<'a>(spec: &'a ObjectFollowSpec, refs: &mut Vec<ContentRef<'a>>) {
    let ObjectFollowSpec {
        asset,
        scene,
        platform: _,
        goal: _,
        start_offset_mm_deg: _,
        eih_scale: _,
        shadows: _,
        render_threads: _,
        detect_half_extent_mm: _,
        redetect_after_lost: _,
        tracker: _,
        follow: _,
        occluder: _,
        steady_after_lock_s: _,
        gates: _,
        initial_object_pose: _,
        station: _,
        static_camera: _,
    } = spec;
    of_workpiece(asset, refs);
    let Some(SceneSpec {
        distractors,
        proposals,
        target_region_half_mm: _,
        clutter_region_half_mm: _,
        min_gap_mm: _,
        survey_height_m: _,
        search_margin_mm: _,
        search_refine_top: _,
        proposal_centre_fraction: _,
        cost: _,
        survey_attempts: _,
        appearance: _,
    }) = scene
    else {
        return;
    };
    for distractor in distractors {
        let DistractorSpec {
            asset,
            count: _,
            scale: _,
            albedo_scale: _,
            region_half_mm: _,
            marking: _,
        } = distractor;
        of_workpiece(asset, refs);
    }
    match proposals {
        ProposalSource::Frozen { path, latency_s: _ } => refs.push(ContentRef::File(path)),
        ProposalSource::None | ProposalSource::Simulated(_) => {}
    }
}

fn of_workpiece<'a>(asset: &'a WorkpieceRef, refs: &mut Vec<ContentRef<'a>>) {
    match asset {
        WorkpieceRef::Builtin(_) => {}
        WorkpieceRef::Local(_) => refs.push(ContentRef::Workpiece(asset)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ScenarioId;

    #[test]
    fn a_distractor_and_a_frozen_file_are_named_once() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::G7ClutterProposals);
        assert_eq!(cfg.content_refs(), []);

        let [mypart, other] = ["mypart", "other"].map(|s| WorkpieceRef::parse(s).unwrap());
        let spec = cfg.object_follow_mut().unwrap();
        spec.asset = mypart.clone();
        let scene = spec.scene.as_mut().unwrap();
        scene.distractors[0].asset = mypart.clone();
        scene.distractors[1].asset = other.clone();
        scene.proposals = ProposalSource::Frozen {
            path: "assets/a.json".to_owned(),
            latency_s: None,
        };
        let expected = [
            ContentRef::Workpiece(&mypart),
            ContentRef::Workpiece(&other),
            ContentRef::File("assets/a.json"),
        ];
        assert_eq!(cfg.content_refs(), expected);

        let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
        cfg.planar_mut().unwrap().external_prior_mode = ExternalPriorMode::FrozenJsonPrior {
            path: "assets/a.json".to_owned(),
        };
        assert_eq!(cfg.content_refs(), [ContentRef::File("assets/a.json")]);
    }
}
