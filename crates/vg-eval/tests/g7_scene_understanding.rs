//! G7 scene understanding before metric tracking (ADR 0017): cluttered layout, survey frame,
//! proposal sources (simulated, frozen replay), the plug-point contract and a short run.

use std::cell::RefCell;

use vg_core::{ObjectProposal, UnderstandOutcome, WorkpieceLibrary};
use vg_eval::object_scene::{
    ProposalSource, SIMULATED_PROPOSAL_PROVIDER, SceneProposalFile, SceneScore, SimulatedProposals,
    object_scene_layout, render_survey_frame, resolve_proposal_path, scene_set_config,
    survey_frame_proposals, survey_hint, understand_survey_frame,
};
use vg_eval::{
    EihFrameSink, RunOptions, ScenarioConfig, ScenarioId, run_object_follow_with, scenario_workcell,
};
use vision_metrology::Image;

/// Frozen fixture written by `vg-cli g7-scene-export --scenes 3 --simulated-proposals …`
/// (simulated source, scenes from seed 9100 of `g7_clutter_classical`).
const FIXTURE: &str = "assets/proposals/g7_clutter_sim.json";
const FIXTURE_BASE_SEED: u64 = 9100;

fn scene_cfg(k: usize) -> ScenarioConfig {
    scene_set_config(
        &ScenarioConfig::preset(ScenarioId::G7ClutterClassical),
        FIXTURE_BASE_SEED,
        k,
    )
}

#[test]
fn presets_without_a_scene_serialize_as_before() {
    for id in [
        ScenarioId::G7DomeConveyorWobble,
        ScenarioId::G7SnowflakeTurntableTilt,
        ScenarioId::G7OcclusionReacquire,
        ScenarioId::G7DomeFastMotion,
    ] {
        let json = serde_json::to_value(ScenarioConfig::preset(id)).unwrap();
        assert!(json["object_follow"].get("scene").is_none(), "{id:?}");
        assert!(
            object_scene_layout(&ScenarioConfig::preset(id))
                .unwrap()
                .is_none()
        );
    }
}

#[test]
fn layout_is_seeded_and_keeps_plates_apart() {
    let cfg = scene_cfg(0);
    let a = object_scene_layout(&cfg).unwrap().unwrap();
    let b = object_scene_layout(&cfg).unwrap().unwrap();
    assert_eq!(a, b);
    assert_eq!(a.distractors.len(), 3);
    let other = object_scene_layout(&scene_cfg(1)).unwrap().unwrap();
    assert_ne!(a.target_start, other.target_start);
    // Plates are 128 mm squares: centres of non-overlapping plates are at least 128 mm apart.
    let mut centres = vec![[a.target_start.x_m, a.target_start.y_m]];
    centres.extend(
        a.distractors
            .iter()
            .map(|d| [d.table_pose.x_m, d.table_pose.y_m]),
    );
    for (i, p) in centres.iter().enumerate() {
        for q in &centres[i + 1..] {
            assert!((p[0] - q[0]).hypot(p[1] - q[1]) > 0.128, "{p:?} {q:?}");
        }
    }
    // The target start is inside its region around the station.
    let st = cfg.object_follow().unwrap().initial_object_pose;
    assert!((a.target_start.x_m - st.x_m).abs() <= 0.080);
    assert!((a.target_start.y_m - st.y_m).abs() <= 0.045);
}

struct FirstFrame(RefCell<Option<Image<u8>>>);

impl EihFrameSink for FirstFrame {
    fn on_eih_frame(&mut self, _step: usize, _t: f64, img: &Image<u8>) {
        if self.0.borrow().is_none() {
            *self.0.borrow_mut() = Some(img.clone());
        }
    }
}

#[test]
fn short_run_surveys_understands_then_tracks() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G7ClutterProposals);
    cfg.duration_s = 1.2;
    let mut sink = FirstFrame(RefCell::new(None));
    let out = run_object_follow_with(
        vg_sim::Cell::built_in(),
        &cfg,
        RunOptions {
            frame_sink: Some(&mut sink),
            ..RunOptions::default()
        },
    )
    .expect("run");
    // The survey frame is the run's first frame, reproducible without running.
    let survey = render_survey_frame(
        vg_sim::Cell::built_in(),
        &cfg,
        &WorkpieceLibrary::builtin_only(),
    )
    .unwrap();
    assert_eq!(sink.0.borrow().as_ref().unwrap(), &survey.image);

    // Exactly one step carries the scene record: the survey step.
    let records: Vec<_> = out
        .log
        .steps
        .iter()
        .filter_map(|s| s.object_pose.as_ref().and_then(|o| o.scene.as_ref()))
        .collect();
    assert_eq!(records.len(), 1);
    let rec = records[0];
    assert_eq!(rec.source, "simulated");
    assert_eq!(rec.outcome, UnderstandOutcome::Found);
    assert!(
        rec.proposals
            .iter()
            .all(|p| p.proposal.provider == SIMULATED_PROPOSAL_PROVIDER
                && p.proposal.model_version == "n/a"
                && p.proposal.license == "n/a")
    );
    // The result reaches the controller after the modelled latency, not before.
    let lock = out.report.lock_time_s.expect("locked");
    assert!(lock + 1e-9 >= rec.modelled_latency_s, "{lock} vs {rec:?}");
    assert!(rec.modelled_latency_s > 0.15);
    let scene = out.report.scene.as_ref().expect("scene report");
    assert_eq!(scene.score, Some(SceneScore::FoundCorrect));
    // After lock-on the tracker takes over from the survey estimate.
    let last = out.log.steps.last().unwrap().object_pose.as_ref().unwrap();
    assert!(last.est_pos_err_mm.unwrap() < 2.0, "{last:?}");
}

#[test]
fn frozen_replay_matches_the_simulated_source_it_was_written_from() {
    let lib = WorkpieceLibrary::builtin_only();
    let file = SceneProposalFile::load(&resolve_proposal_path(FIXTURE)).expect("fixture");
    assert_eq!(file.provider, SIMULATED_PROPOSAL_PROVIDER);
    assert_eq!(file.scenes.len(), 3);
    let frozen = ProposalSource::Frozen {
        path: FIXTURE.to_owned(),
        latency_s: None,
    };
    let sim = ProposalSource::Simulated(SimulatedProposals::default());
    for k in 0..2 {
        let cfg = scene_cfg(k);
        let frame = render_survey_frame(vg_sim::Cell::built_in(), &cfg, &lib).unwrap();
        let (a, lat) =
            survey_frame_proposals(vg_sim::Cell::built_in(), &cfg, &lib, &frame, &frozen, 0)
                .unwrap();
        let (b, _) =
            survey_frame_proposals(vg_sim::Cell::built_in(), &cfg, &lib, &frame, &sim, 0).unwrap();
        assert_eq!(a, b, "scene {k}");
        assert!((lat - SimulatedProposals::default().latency_s).abs() < 1e-9);
    }
    // A frame the file has no entry for gets no proposals (and so cannot be found).
    let cfg = scene_cfg(7);
    let frame = render_survey_frame(vg_sim::Cell::built_in(), &cfg, &lib).unwrap();
    let (none, _) =
        survey_frame_proposals(vg_sim::Cell::built_in(), &cfg, &lib, &frame, &frozen, 0).unwrap();
    assert_eq!(none, Some(Vec::new()));
}

#[test]
fn a_proposal_only_narrows_the_search_and_never_becomes_a_pose() {
    let lib = WorkpieceLibrary::builtin_only();
    let cfg = scene_cfg(0);
    let spec = cfg.object_follow().unwrap();
    let scene = spec.scene.as_ref().unwrap();
    let model = lib.model(&spec.asset).unwrap();
    let cell = scenario_workcell(vg_sim::Cell::built_in(), &cfg).unwrap();
    let frame = render_survey_frame(vg_sim::Cell::built_in(), &cfg, &lib).unwrap();
    let hint = survey_hint(&cfg, cell.assumed_calibration()).unwrap();
    let understand = |p: &[ObjectProposal]| {
        understand_survey_frame(
            &frame.image,
            cell.assumed_calibration(),
            &model,
            &frame.assumed_world_se3_cam,
            &hint,
            scene,
            Some(p),
            0.1,
            &spec.tracker,
            None,
        )
        .unwrap()
    };
    let proposal = |box_px: [f32; 4], label: &str| ObjectProposal {
        box_px,
        polygon_px: Vec::new(),
        label: Some(label.to_owned()),
        confidence: 0.9,
        provider: "test".to_owned(),
        model_version: "n/a".to_owned(),
        license: "n/a".to_owned(),
        wall_ms: 0.0,
    };
    // A confident proposal on bare table, labelled as the target: searched, not verified.
    let r = understand(&[proposal([2.0, 2.0, 40.0, 40.0], "dome_fixture")]);
    assert_ne!(r.understanding.outcome, UnderstandOutcome::Found);
    assert!(r.understanding.chosen_camera_se3_object().is_none());
    assert_eq!(
        r.understanding.proposals[0].verdict,
        vg_core::ProposalVerdict::RejectedVerification
    );
    // A proposal naming another part is skipped without a search.
    let r = understand(&[proposal([0.0, 0.0, 639.0, 479.0], "bead_snowflake")]);
    assert_eq!(r.understanding.outcome, UnderstandOutcome::NotFound);
    assert_eq!(r.understanding.hypotheses, 0);
    // No proposals at all: nothing is searched, nothing is found.
    let r = understand(&[]);
    assert_eq!(r.understanding.outcome, UnderstandOutcome::NotFound);
    // The latency includes the proposer's and grows with the work done.
    assert!(r.modelled_latency_s >= 0.1);
}

fn json_keys(v: &serde_json::Value, out: &mut Vec<String>) {
    match v {
        serde_json::Value::Object(m) => {
            for (k, c) in m {
                out.push(k.clone());
                json_keys(c, out);
            }
        }
        serde_json::Value::Array(a) => a.iter().for_each(|c| json_keys(c, out)),
        _ => {}
    }
}

/// ADR 0010 / 0017: the survey export carries no truth. The key set of a scene record is
/// pinned, and none of the forbidden keys appears anywhere in the index.
#[test]
fn survey_export_is_truth_free() {
    let dir = std::env::temp_dir().join(format!("vg_survey_export_{}", std::process::id()));
    let base = ScenarioConfig::preset(ScenarioId::G7ClutterClassical);
    let index = vg_eval::object_scene::write_survey_scenes(
        vg_sim::Cell::built_in(),
        &dir,
        "t",
        &base,
        FIXTURE_BASE_SEED,
        2,
        &WorkpieceLibrary::builtin_only(),
    )
    .unwrap();
    let text = std::fs::read_to_string(dir.join("scenes.json")).unwrap();
    let json: serde_json::Value = serde_json::from_str(&text).unwrap();
    let keys: Vec<&str> = json["scenes"][0]
        .as_object()
        .unwrap()
        .keys()
        .map(String::as_str)
        .collect();
    assert_eq!(
        keys,
        [
            "block_means",
            "height",
            "id",
            "image",
            "split",
            "target",
            "width"
        ]
    );
    let mut all = Vec::new();
    json_keys(&json, &mut all);
    for forbidden in [
        "pose",
        "table_pose_obj",
        "scene",
        "shape",
        "boundary",
        "truth",
        "distractors",
        "render",
        "seed",
    ] {
        assert!(!all.iter().any(|k| k == forbidden), "{forbidden}");
    }
    assert_eq!(index.scenes.len(), 2);
    assert_eq!(index.scenes[1].split, "heldout");
    assert!(dir.join(&index.scenes[0].image).is_file());
    std::fs::remove_dir_all(&dir).ok();
}

/// The learned showcase replays real model output: its frozen file matches the preset's
/// survey frame, carries the model's provenance and measured time, and labels the target and
/// the brighter twin (within the margin).
#[test]
fn learned_showcase_replays_real_model_proposals_for_its_survey_frame() {
    let lib = WorkpieceLibrary::builtin_only();
    let cfg = ScenarioConfig::preset(ScenarioId::G7ClutterLearned);
    let source = cfg
        .object_follow()
        .unwrap()
        .scene
        .as_ref()
        .unwrap()
        .proposals
        .clone();
    let ProposalSource::Frozen { path, .. } = &source else {
        panic!("{source:?}");
    };
    let file = SceneProposalFile::load(&resolve_proposal_path(path)).expect("showcase file");
    assert_eq!(file.scenes.len(), 1);
    assert!(file.provider.contains("dinov3"), "{}", file.provider);
    assert!(file.license.contains("DINOv3 License"), "{}", file.license);
    let frame = render_survey_frame(vg_sim::Cell::built_in(), &cfg, &lib).unwrap();
    let (proposals, latency_s) =
        survey_frame_proposals(vg_sim::Cell::built_in(), &cfg, &lib, &frame, &source, 0).unwrap();
    let proposals = proposals.expect("frozen proposals");
    assert!(latency_s > 0.5, "measured proposer time: {latency_s}");
    let targets = proposals
        .iter()
        .filter(|p| p.label.as_deref() == Some("dome_fixture"))
        .count();
    assert_eq!(targets, 2, "{proposals:?}");
    assert!(proposals.iter().all(|p| p.provider == file.provider));
}

/// The camera clock is 20 ms ahead of the robot clock. The result of the survey still ends the survey, and
/// the run goes on to the images after it.
#[test]
fn a_clock_error_of_the_camera_does_not_keep_the_run_in_the_survey() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G7ClutterProposals);
    cfg.duration_s = 0.8;
    cfg.timing.clock_offset_s = 0.02;
    let out =
        run_object_follow_with(vg_sim::Cell::built_in(), &cfg, RunOptions::default()).expect("run");
    let frames = &out.report.frames;
    assert!(frames.tracked > 5, "{frames:?}");
}
