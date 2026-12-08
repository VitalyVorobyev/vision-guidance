//! G7 scene-understanding study (ADR 0017): over seeded cluttered scenes, how often does the
//! understand stage find the right part, lock onto a distractor, give up as ambiguous or find
//! nothing, for each proposal source, and what does it cost?
//!
//! Every scene is one survey frame of a cluttered object-follow scenario
//! (`vg_eval::render_survey_frame`, the run's own first frame). Each source sees the same
//! frame (paired design): the classical region-wide search (`none`), simulated proposals at a
//! sweep of defect levels, and optionally a frozen proposal file. Truth only scores.

use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};
use vg_core::WorkpieceLibrary;
use vg_eval::object_scene::{
    ProposalSource, SCENE_RIGHT_DEG, SCENE_RIGHT_MM, SceneScore, SimulatedProposals,
    render_survey_frame, scene_set_config, score_understanding, survey_frame_proposals,
    survey_hint, understand_survey_frame,
};
use vg_eval::{
    ScenarioConfig, ScenarioId, object_follow_workcell, wilson_interval_95,
    wilson_lower_95_one_sided,
};

use crate::studies::{exact_sign_test_p_value, mean_ci_95};

/// One arm of the study: a proposal source with a name.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneStudyArm {
    /// Row label.
    pub label: String,
    /// Source.
    pub source: ProposalSource,
}

/// Configuration of [`run_scene_study`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneStudyConfig {
    /// Cluttered object-follow scenario whose scene, camera and tracker settings are used.
    pub scenario: ScenarioId,
    /// Number of scenes.
    pub scenes: usize,
    /// Seed of scene 0; scene `k` uses `base_seed + k`.
    pub base_seed: u64,
    /// Arms (the first should be the classical `none` arm: paired tests compare against it).
    pub arms: Vec<SceneStudyArm>,
    /// Worker threads (`1` keeps the measured wall times free of contention).
    pub threads: usize,
    /// Drop the distractors with the target's geometry (same asset and scale, any finish):
    /// the control condition that shows what the twin does.
    #[serde(default)]
    pub drop_twins: bool,
}

impl SceneStudyConfig {
    /// The default design: 200 scenes from seed 9100, the classical arm, a sweep of the
    /// simulated proposer's miss rate and identity-confusion rate at nominal box noise, and
    /// a box-noise sweep.
    #[must_use]
    pub fn new(scenario: ScenarioId) -> Self {
        Self {
            scenario,
            scenes: 200,
            base_seed: 9100,
            arms: default_arms(),
            threads: 1,
            drop_twins: false,
        }
    }
}

/// The default arms: classical, then the simulated proposer at increasing defect levels.
#[must_use]
pub fn default_arms() -> Vec<SceneStudyArm> {
    let nominal = SimulatedProposals::default();
    let mut arms = vec![SceneStudyArm {
        label: "classical (no proposals)".to_owned(),
        source: ProposalSource::None,
    }];
    let mut sim = |label: String, p: SimulatedProposals| {
        arms.push(SceneStudyArm {
            label,
            source: ProposalSource::Simulated(p),
        });
    };
    sim(
        "sim nominal (6 px, 0 % miss, 0 % confusion)".into(),
        nominal,
    );
    for miss in [0.1, 0.3] {
        sim(
            format!("sim miss {:.0} %", miss * 100.0),
            SimulatedProposals {
                miss_rate: miss,
                ..nominal
            },
        );
    }
    for conf in [0.1, 0.3] {
        sim(
            format!("sim confusion {:.0} %", conf * 100.0),
            SimulatedProposals {
                confusion_rate: conf,
                ..nominal
            },
        );
    }
    for noise in [20.0, 40.0] {
        sim(
            format!("sim centre noise {noise:.0} px"),
            SimulatedProposals {
                centre_noise_px: noise,
                ..nominal
            },
        );
    }
    arms
}

/// One (scene, arm) result.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneStudyTrial {
    /// Scene index.
    pub scene: usize,
    /// Arm index.
    pub arm: usize,
    /// Score.
    pub score: SceneScore,
    /// Error to the target `[mm, deg]` when found.
    pub error_mm_deg: Option<[f64; 2]>,
    /// Chamfer hypotheses searched.
    pub hypotheses: usize,
    /// Hypotheses refined.
    pub refined: usize,
    /// Modelled latency of the stage (s).
    pub modelled_latency_s: f64,
    /// Measured host wall time of the understand stage (ms).
    pub wall_time_ms: f64,
    /// A geometry-identical lookalike (same model and scale, other finish) is fully inside
    /// the searched area of the survey frame (truth; a property of the scene).
    pub twin_in_view: bool,
}

/// A rate with its Wilson intervals.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Rate {
    /// Count.
    pub k: usize,
    /// Denominator.
    pub n: usize,
    /// Two-sided Wilson 95 % interval (%).
    pub ci95_pct: [f64; 2],
}

impl Rate {
    fn of(k: usize, n: usize) -> Self {
        let ci = wilson_interval_95(k, n);
        Self {
            k,
            n,
            ci95_pct: [ci[0] * 100.0, ci[1] * 100.0],
        }
    }

    /// Rate (%).
    #[must_use]
    pub fn pct(&self) -> f64 {
        if self.n == 0 {
            0.0
        } else {
            #[allow(clippy::cast_precision_loss)]
            let r = 100.0 * self.k as f64 / self.n as f64;
            r
        }
    }
}

/// Summary of one arm.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneStudyArmSummary {
    /// Arm label.
    pub label: String,
    /// Source kind.
    pub source: String,
    /// Found and right.
    pub found_correct: Rate,
    /// Found on a distractor.
    pub wrong_object: Rate,
    /// Found on the target with a wrong pose.
    pub wrong_pose: Rate,
    /// Ambiguous.
    pub ambiguous: Rate,
    /// Not found.
    pub not_found: Rate,
    /// One-sided 95 % upper bound of the confidently-wrong rate (wrong object or pose, %).
    pub wrong_upper_95_pct: f64,
    /// Found-correct rate on the scenes with a geometry-identical twin in the searched area.
    pub correct_with_twin: Rate,
    /// Mean position error of correct detections (mm) and its Student-t 95 % CI.
    pub err_mm_mean_ci: (f64, [f64; 2]),
    /// Mean rotation error of correct detections (deg) and its Student-t 95 % CI.
    pub err_deg_mean_ci: (f64, [f64; 2]),
    /// Mean measured wall time of the stage (ms) and its 95 % CI.
    pub wall_ms_mean_ci: (f64, [f64; 2]),
    /// Mean modelled latency (s).
    pub latency_s_mean: f64,
    /// Mean chamfer hypotheses.
    pub hypotheses_mean: f64,
    /// Paired against the first arm on "found correct": scenes this arm got right and the
    /// first did not, the reverse, and the exact two-sided sign-test p-value.
    pub vs_first: (usize, usize, f64),
}

/// Report of [`run_scene_study`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneStudyReport {
    /// Configuration.
    pub config: SceneStudyConfig,
    /// Scenes with a geometry-identical twin in the searched area.
    pub scenes_with_twin: usize,
    /// One summary per arm.
    pub arms: Vec<SceneStudyArmSummary>,
    /// Every trial.
    pub trials: Vec<SceneStudyTrial>,
}

fn run_scene(
    base: &ScenarioConfig,
    cfg: &SceneStudyConfig,
    k: usize,
    workpieces: &WorkpieceLibrary,
) -> Result<Vec<SceneStudyTrial>> {
    let scfg = scene_set_config(base, cfg.base_seed, k);
    let spec = scfg.object_follow.as_ref().context("object-follow spec")?;
    let scene = spec.scene.as_ref().context("scene spec")?;
    let model = workpieces.model(&spec.asset)?;
    let cell = object_follow_workcell(&scfg)?;
    let frame = render_survey_frame(&scfg, workpieces)?;
    let assumed = cell.assumed_calibration();
    let hint = survey_hint(&scfg, assumed)?;
    // Truth: is a same-geometry twin (same model, same scale, other finish) inside the area?
    let twin_labels: Vec<String> = scene
        .distractors
        .iter()
        .filter(|d| d.asset == spec.asset && (d.scale - 1.0).abs() < 1e-9)
        .map(vg_eval::object_scene::DistractorSpec::label)
        .collect();
    let inside = |p: &nalgebra::Isometry3<f64>| {
        let t = p.translation.vector;
        (t.x - hint.search_center_m[0]).abs() <= hint.search_half_extent_m[0]
            && (t.y - hint.search_center_m[1]).abs() <= hint.search_half_extent_m[1]
    };
    let twin_in_view = frame
        .distractors
        .iter()
        .any(|(l, p)| twin_labels.contains(l) && inside(p));
    let distractor_poses: Vec<_> = frame.distractors.iter().map(|(_, p)| *p).collect();
    let mut out = Vec::with_capacity(cfg.arms.len());
    for (a, arm) in cfg.arms.iter().enumerate() {
        let (proposals, latency) =
            survey_frame_proposals(&scfg, workpieces, &frame, &arm.source, 0)?;
        let r = understand_survey_frame(
            &frame.image,
            assumed,
            &model,
            &frame.assumed_world_se3_cam,
            &hint,
            scene,
            proposals.as_deref(),
            latency,
            &spec.tracker,
        )?;
        let est = r
            .understanding
            .chosen_camera_se3_object()
            .map(|c| frame.assumed_world_se3_cam * c);
        let (score, error_mm_deg) = score_understanding(
            r.understanding.outcome,
            est.as_ref(),
            &model,
            &frame.true_world_se3_object,
            &distractor_poses,
        );
        out.push(SceneStudyTrial {
            scene: k,
            arm: a,
            score,
            error_mm_deg,
            hypotheses: r.understanding.hypotheses,
            refined: r.understanding.refined,
            modelled_latency_s: r.modelled_latency_s,
            wall_time_ms: r.wall_time_ms,
            twin_in_view,
        });
    }
    Ok(out)
}

/// Run the study, resolving workpieces through `workpieces`.
///
/// # Errors
/// `config.scenario` is not a cluttered object-follow scenario, no arm or scene is given, or
/// rendering / perception fails.
pub fn run_scene_study(
    config: &SceneStudyConfig,
    workpieces: &WorkpieceLibrary,
) -> Result<SceneStudyReport> {
    if config.scenes == 0 || config.arms.is_empty() {
        bail!("the scene study needs at least one scene and one arm");
    }
    let mut base = ScenarioConfig::preset(config.scenario);
    let spec = base
        .object_follow
        .as_mut()
        .with_context(|| format!("`{}` is not an object-follow scenario", base.id.slug()))?;
    let asset = spec.asset.clone();
    let Some(scene) = spec.scene.as_mut() else {
        bail!("`{}` has no scene specification", config.scenario.slug());
    };
    if config.drop_twins {
        scene
            .distractors
            .retain(|d| d.asset != asset || (d.scale - 1.0).abs() > 1e-9);
    }
    // Frames do not depend on the renderer's thread count; keep it off the workers' cores.
    spec.render_threads = if config.threads > 1 { 1 } else { 0 };
    let next = AtomicUsize::new(0);
    let results: Mutex<Vec<Result<Vec<SceneStudyTrial>>>> = Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for _ in 0..config.threads.clamp(1, config.scenes) {
            scope.spawn(|| {
                loop {
                    let k = next.fetch_add(1, Ordering::Relaxed);
                    if k >= config.scenes {
                        break;
                    }
                    let r = run_scene(&base, config, k, workpieces);
                    results.lock().expect("results lock").push(r);
                }
            });
        }
    });
    let mut trials = Vec::new();
    for r in results.into_inner().expect("results lock") {
        trials.extend(r?);
    }
    trials.sort_by_key(|t| (t.scene, t.arm));
    let scenes_with_twin = trials
        .iter()
        .filter(|t| t.arm == 0 && t.twin_in_view)
        .count();
    let n = config.scenes;
    let first_ok: Vec<bool> = (0..n)
        .map(|k| {
            trials
                .iter()
                .any(|t| t.scene == k && t.arm == 0 && t.score == SceneScore::FoundCorrect)
        })
        .collect();
    let arms = config
        .arms
        .iter()
        .enumerate()
        .map(|(a, arm)| {
            let ts: Vec<&SceneStudyTrial> = trials.iter().filter(|t| t.arm == a).collect();
            let count = |s: SceneScore| ts.iter().filter(|t| t.score == s).count();
            let wrong = count(SceneScore::WrongObject) + count(SceneScore::WrongPose);
            let correct: Vec<&&SceneStudyTrial> = ts
                .iter()
                .filter(|t| t.score == SceneScore::FoundCorrect)
                .collect();
            let errs = |i: usize| -> Vec<f64> {
                correct
                    .iter()
                    .filter_map(|t| t.error_mm_deg.map(|e| e[i]))
                    .collect()
            };
            let (mm, _, mm_ci) = mean_ci_95(&errs(0));
            let (deg, _, deg_ci) = mean_ci_95(&errs(1));
            let walls: Vec<f64> = ts.iter().map(|t| t.wall_time_ms).collect();
            let (wall, _, wall_ci) = mean_ci_95(&walls);
            #[allow(clippy::cast_precision_loss)]
            let mean = |f: &dyn Fn(&SceneStudyTrial) -> f64| {
                ts.iter().map(|t| f(t)).sum::<f64>() / ts.len().max(1) as f64
            };
            let twin: Vec<&&SceneStudyTrial> = ts.iter().filter(|t| t.twin_in_view).collect();
            let (mut wins, mut losses) = (0, 0);
            for t in &ts {
                let ok = t.score == SceneScore::FoundCorrect;
                match (ok, first_ok[t.scene]) {
                    (true, false) => wins += 1,
                    (false, true) => losses += 1,
                    _ => {}
                }
            }
            #[allow(clippy::cast_precision_loss)]
            SceneStudyArmSummary {
                label: arm.label.clone(),
                source: arm.source.kind().to_owned(),
                found_correct: Rate::of(correct.len(), ts.len()),
                wrong_object: Rate::of(count(SceneScore::WrongObject), ts.len()),
                wrong_pose: Rate::of(count(SceneScore::WrongPose), ts.len()),
                ambiguous: Rate::of(count(SceneScore::Ambiguous), ts.len()),
                not_found: Rate::of(count(SceneScore::NotFound), ts.len()),
                wrong_upper_95_pct: (1.0 - wilson_lower_95_one_sided(ts.len() - wrong, ts.len()))
                    * 100.0,
                correct_with_twin: Rate::of(
                    twin.iter()
                        .filter(|t| t.score == SceneScore::FoundCorrect)
                        .count(),
                    twin.len(),
                ),
                err_mm_mean_ci: (mm, mm_ci),
                err_deg_mean_ci: (deg, deg_ci),
                wall_ms_mean_ci: (wall, wall_ci),
                latency_s_mean: mean(&|t| t.modelled_latency_s),
                hypotheses_mean: mean(&|t| t.hypotheses as f64),
                vs_first: (wins, losses, exact_sign_test_p_value(wins, wins + losses)),
            }
        })
        .collect();
    Ok(SceneStudyReport {
        config: config.clone(),
        scenes_with_twin,
        arms,
        trials,
    })
}

/// Markdown table of a [`SceneStudyReport`].
#[must_use]
pub fn format_scene_study_markdown(r: &SceneStudyReport) -> String {
    let c = &r.config;
    let n = c.scenes;
    let mut out = format!(
        "Scene understanding: `{}`{} | tier B | N={n} scenes (seeds {}..{}), {} with a same-geometry twin in the searched area | correct = within {SCENE_RIGHT_MM} mm / {SCENE_RIGHT_DEG}° of the target\n\n",
        c.scenario.slug(),
        if c.drop_twins {
            " (same-geometry twins dropped)"
        } else {
            ""
        },
        c.base_seed,
        c.base_seed + n as u64 - 1,
        r.scenes_with_twin,
    );
    out.push_str("| Arm | Found correct (95 % CI) | Wrong object | Wrong pose | Ambiguous | Not found | Correct with twin | Pose error of correct, mm / ° (95 % CI) | Wall ms (95 % CI) | Modelled latency s | Hypotheses | vs classical (wins/losses, p) |\n");
    out.push_str("|---|---|---|---|---|---|---|---|---|---:|---:|---|\n");
    let rate = |x: &Rate| {
        format!(
            "{}/{} [{:.1}, {:.1}]",
            x.k, x.n, x.ci95_pct[0], x.ci95_pct[1]
        )
    };
    let short = |x: &Rate| format!("{}/{}", x.k, x.n);
    for a in &r.arms {
        out.push_str(&format!(
            "| {} | {} | {} | {} | {} | {} | {} | {:.2} [{:.2}, {:.2}] / {:.2} [{:.2}, {:.2}] | {:.0} [{:.0}, {:.0}] | {:.3} | {:.0} | {}/{}, p = {:.3} |\n",
            a.label,
            rate(&a.found_correct),
            short(&a.wrong_object),
            short(&a.wrong_pose),
            short(&a.ambiguous),
            short(&a.not_found),
            short(&a.correct_with_twin),
            a.err_mm_mean_ci.0,
            a.err_mm_mean_ci.1[0],
            a.err_mm_mean_ci.1[1],
            a.err_deg_mean_ci.0,
            a.err_deg_mean_ci.1[0],
            a.err_deg_mean_ci.1[1],
            a.wall_ms_mean_ci.0,
            a.wall_ms_mean_ci.1[0],
            a.wall_ms_mean_ci.1[1],
            a.latency_s_mean,
            a.hypotheses_mean,
            a.vs_first.0,
            a.vs_first.1,
            a.vs_first.2,
        ));
    }
    out
}
