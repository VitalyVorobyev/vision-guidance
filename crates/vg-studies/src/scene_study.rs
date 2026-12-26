//! G7 scene-understanding study (ADR 0017): over seeded cluttered scenes, how often does the
//! understand stage find the right part, lock onto a distractor, give up as ambiguous or find
//! nothing, for each proposal source, and what does it cost?
//!
//! Every scene is one survey frame of a cluttered object-follow scenario
//! (`vg_eval::render_survey_frame`, the run's own first frame). Each source sees the same
//! frame (paired design): the classical region-wide search (`none`), simulated proposals at a
//! sweep of defect levels, and optionally a frozen proposal file. Any arm can add the
//! appearance identity check (taught from the same teach image the sidecar gets). Truth only
//! scores.
//!
//! Conditions: the preset's twin (a same-geometry dome with a brighter finish), the control
//! without it (`drop_twins`), and a **marked twin** (`marked_twin`): the same geometry and
//! the same mean brightness as the target, with printed stripes on the dome.

use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};
use vg_core::WorkpieceLibrary;
use vg_eval::object_scene::{
    AppearanceCheckSpec, ProposalSource, SCENE_RIGHT_DEG, SCENE_RIGHT_MM, SceneScore,
    SimulatedProposals, render_survey_frame, scene_set_config, score_understanding,
    survey_frame_proposals, survey_hint, teach_appearance, understand_survey_frame,
};
use vg_eval::{
    ScenarioConfig, ScenarioId, scenario_workcell, wilson_interval_95, wilson_lower_95_one_sided,
};
use vg_perception::AppearanceGate;
use vg_sim::StripeMarking;

use crate::studies::{exact_sign_test_p_value, mean_ci_95};

/// One arm of the study: a proposal source with a name, optionally with the appearance check.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneStudyArm {
    /// Row label.
    pub label: String,
    /// Source.
    pub source: ProposalSource,
    /// Appearance identity check after the classical pose (`None` = off).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub appearance: Option<AppearanceCheckSpec>,
}

impl SceneStudyArm {
    /// An arm without the appearance check.
    #[must_use]
    pub fn new(label: impl Into<String>, source: ProposalSource) -> Self {
        Self {
            label: label.into(),
            source,
            appearance: None,
        }
    }

    /// The same arm with the appearance check on (label suffixed).
    #[must_use]
    pub fn with_appearance(&self, check: AppearanceCheckSpec) -> Self {
        Self {
            label: format!(
                "{} + appearance check ({})",
                self.label,
                check.check.mode.as_str()
            ),
            source: self.source.clone(),
            appearance: Some(check),
        }
    }
}

/// The stripe marking of the marked-twin condition: printed on the dome cap (material 1 of
/// `dome_fixture`), 12 mm period, albedo × (1 ± 0.4). The mean albedo of the cap is that of
/// the target.
pub const MARKED_TWIN_STRIPES: StripeMarking = StripeMarking {
    material: 1,
    period_m: 0.012,
    amplitude: 0.4,
};

/// Apply a study condition to a scene: drop the same-geometry twins of `target`, or give them
/// the target's finish plus [`MARKED_TWIN_STRIPES`]. `g7-scene-export` uses the same function,
/// so exported frames are the study's frames.
pub fn apply_twin_condition(
    scene: &mut vg_eval::object_scene::SceneSpec,
    target: &vg_core::WorkpieceRef,
    drop_twins: bool,
    marked_twin: bool,
) {
    if drop_twins {
        scene.distractors.retain(|d| !d.is_twin_of(target));
    }
    if marked_twin {
        for d in scene
            .distractors
            .iter_mut()
            .filter(|d| d.is_twin_of(target))
        {
            d.albedo_scale = 1.0;
            d.marking = Some(MARKED_TWIN_STRIPES);
        }
    }
}

/// A pre-registered comparison of two arms (ADR 0017 §6 gate; see the study doc).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneGateSpec {
    /// Index of the arm under test.
    pub arm: usize,
    /// Index of the comparator arm.
    pub comparator: usize,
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
    /// Give the twins the target's finish plus [`MARKED_TWIN_STRIPES`] instead of their own
    /// finish: the same mean brightness, a different appearance.
    #[serde(default)]
    pub marked_twin: bool,
    /// Run only the scenes of this split (`dev`: even index, `heldout`: odd index).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub split: Option<String>,
    /// Pre-registered gates evaluated on the result.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub gates: Vec<SceneGateSpec>,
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
            marked_twin: false,
            split: None,
            gates: Vec::new(),
        }
    }
}

/// The default arms: classical, then the simulated proposer at increasing defect levels.
#[must_use]
pub fn default_arms() -> Vec<SceneStudyArm> {
    let nominal = SimulatedProposals::default();
    let mut arms = vec![SceneStudyArm::new(
        "classical (no proposals)",
        ProposalSource::None,
    )];
    let mut sim = |label: String, p: SimulatedProposals| {
        arms.push(SceneStudyArm::new(label, ProposalSource::Simulated(p)));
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

/// The identity design (ADR 0017 addendum, study doc `g7-scene-identity-study.md`):
///
/// 0. classical survey-wide search;
/// 1. classical + appearance check, brightness only (pooled mean intensity);
/// 2. classical + appearance check, full (per material: brightness, spread, texture) — the
///    strongest classical arm with the same operator input as a one-shot learned matcher (one
///    teach image of the target);
/// 3. simulated oracle proposals (nominal: 6 px, no miss, no confusion) — the upper bound;
/// 4. … for each frozen file: learned proposals + classical refinement, then the same with
///    the full appearance check.
///
/// Gates: every frozen arm (with and without the check) against arm 2.
#[must_use]
pub fn identity_design(frozen: &[String]) -> (Vec<SceneStudyArm>, Vec<SceneGateSpec>) {
    let full = AppearanceCheckSpec::default();
    let brightness = AppearanceCheckSpec {
        check: vg_perception::AppearanceCheckConfig {
            mode: vg_perception::AppearanceMode::Brightness,
            ..full.check
        },
        ..full
    };
    let classical = SceneStudyArm::new("classical (no proposals)", ProposalSource::None);
    let mut arms = vec![
        classical.clone(),
        classical.with_appearance(brightness),
        classical.with_appearance(full),
        SceneStudyArm::new(
            "sim oracle (6 px, 0 % miss, 0 % confusion)",
            ProposalSource::Simulated(SimulatedProposals::default()),
        ),
    ];
    let mut gates = Vec::new();
    for path in frozen {
        let name = std::path::Path::new(path)
            .file_stem()
            .map_or_else(|| path.clone(), |s| s.to_string_lossy().into_owned());
        let arm = SceneStudyArm::new(
            format!("learned `{name}` + classical refinement"),
            ProposalSource::Frozen {
                path: path.clone(),
                latency_s: None,
            },
        );
        gates.push(SceneGateSpec {
            arm: arms.len(),
            comparator: 2,
        });
        gates.push(SceneGateSpec {
            arm: arms.len() + 1,
            comparator: 2,
        });
        arms.push(arm.clone());
        arms.push(arm.with_appearance(full));
    }
    (arms, gates)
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
    /// Refined poses the appearance check rejected (arms with the check).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub appearance_rejected: Option<usize>,
    /// Highest share of supported edges at a place beside the best pose
    /// ([`vg_perception::ObjectDetectOutcome::other_place_support`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub other_place_support: Option<f64>,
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
    /// Mean position error of correct detections (mm) and its Student-t 95 % CI. Absent without
    /// a correct detection.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub err_mm_mean_ci: Option<(f64, [f64; 2])>,
    /// Mean rotation error of correct detections (deg) and its Student-t 95 % CI. Absent as the
    /// position error.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub err_deg_mean_ci: Option<(f64, [f64; 2])>,
    /// Mean measured wall time of the stage (ms) and its 95 % CI. Absent without a scene.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wall_ms_mean_ci: Option<(f64, [f64; 2])>,
    /// Mean modelled latency (s).
    pub latency_s_mean: f64,
    /// Mean chamfer hypotheses.
    pub hypotheses_mean: f64,
    /// Paired against the first arm on "found correct": scenes this arm got right and the
    /// first did not, the reverse, and the exact two-sided sign-test p-value.
    pub vs_first: (usize, usize, f64),
    /// Mean measured proposer inference time (ms) recorded in the frozen file (frozen arms).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub proposer_ms_mean: Option<f64>,
}

/// Result of one pre-registered gate.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneGateResult {
    /// Arm under test.
    pub arm: String,
    /// Comparator arm.
    pub comparator: String,
    /// Failures (anything but found-correct) of the arm and of the comparator.
    pub failures: (usize, usize),
    /// Scenes the arm got right and the comparator did not, and the reverse.
    pub discordant: (usize, usize),
    /// One-sided exact sign-test p-value (the arm fails less often).
    pub p_one_sided: f64,
    /// (a) fewer failures, p < 0.05.
    pub fewer_failures: bool,
    /// Upper end of the arm's Student-t 95 % CI of the position error of correct finds and
    /// the comparator's mean (mm), each absent without a correct find.
    pub err_upper_vs_comparator_mean_mm: (Option<f64>, Option<f64>),
    /// (b) the upper end is at most 0.1 mm above the comparator's mean. False for an arm without
    /// a correct find; true for any other arm if the comparator has none.
    pub pose_not_worse: bool,
    /// Confidently wrong (wrong object or pose) of the arm, and the comparator's one-sided
    /// 95 % upper bound as a count.
    pub wrong_vs_comparator_upper: (usize, f64),
    /// (c) not more confidently wrong than that bound.
    pub not_more_wrong: bool,
    /// All three.
    pub pass: bool,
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
    /// Pre-registered gates.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub gates: Vec<SceneGateResult>,
    /// Every trial.
    pub trials: Vec<SceneStudyTrial>,
}

fn run_scene(
    base: &ScenarioConfig,
    cfg: &SceneStudyConfig,
    k: usize,
    workpieces: &WorkpieceLibrary,
    gates: &[Option<AppearanceGate>],
) -> Result<Vec<SceneStudyTrial>> {
    let scfg = scene_set_config(base, cfg.base_seed, k);
    let spec = scfg.object_follow().context("object-follow spec")?;
    let scene = spec.scene.as_ref().context("scene spec")?;
    let model = workpieces.model(&spec.asset)?;
    let cell = scenario_workcell(vg_sim::Cell::built_in(), &scfg)?;
    let frame = render_survey_frame(vg_sim::Cell::built_in(), &scfg, workpieces)?;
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
        hint.contains(t.x, t.y)
    };
    let twin_in_view = frame
        .distractors
        .iter()
        .any(|(l, p)| twin_labels.contains(l) && inside(p));
    let distractor_poses: Vec<_> = frame.distractors.iter().map(|(_, p)| *p).collect();
    let mut out = Vec::with_capacity(cfg.arms.len());
    for (a, arm) in cfg.arms.iter().enumerate() {
        let (proposals, latency) = survey_frame_proposals(
            vg_sim::Cell::built_in(),
            &scfg,
            workpieces,
            &frame,
            &arm.source,
            0,
        )?;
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
            gates[a].as_ref(),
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
            appearance_rejected: r.understanding.appearance.as_ref().map(|a| a.rejected),
            other_place_support: r
                .understanding
                .detection
                .as_ref()
                .and_then(|d| d.other_place_support),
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
    let spec = base.object_follow_mut().with_context(|| {
        format!(
            "`{}` is not an object-follow scenario",
            config.scenario.slug()
        )
    })?;
    let asset = spec.asset.clone();
    let Some(scene) = spec.scene.as_mut() else {
        bail!("`{}` has no scene specification", config.scenario.slug());
    };
    apply_twin_condition(scene, &asset, config.drop_twins, config.marked_twin);
    let indices: Vec<usize> = (0..config.scenes)
        .filter(|k| match config.split.as_deref() {
            Some("dev") => k % 2 == 0,
            Some("heldout") => k % 2 == 1,
            _ => true,
        })
        .collect();
    if indices.is_empty() {
        bail!("no scene in the selected split");
    }
    // Frames do not depend on the renderer's thread count; keep it off the workers' cores.
    spec.render_threads = if config.threads > 1 { 1 } else { 0 };
    // Teach every arm's appearance check once (the teach image does not depend on the scene).
    let model = workpieces.model(&asset)?;
    let cell = scenario_workcell(vg_sim::Cell::built_in(), &base)?;
    let gates: Vec<Option<AppearanceGate>> = config
        .arms
        .iter()
        .map(|a| {
            a.appearance
                .as_ref()
                .map(|t| teach_appearance(&base, &cell, &model, t))
                .transpose()
        })
        .collect::<Result<_>>()?;
    let next = AtomicUsize::new(0);
    let results: Mutex<Vec<Result<Vec<SceneStudyTrial>>>> = Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for _ in 0..config.threads.clamp(1, indices.len()) {
            scope.spawn(|| {
                loop {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    if i >= indices.len() {
                        break;
                    }
                    let r = run_scene(&base, config, indices[i], workpieces, &gates);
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
    let ok_of = |arm: usize| -> Vec<bool> {
        (0..config.scenes)
            .map(|k| {
                trials
                    .iter()
                    .any(|t| t.scene == k && t.arm == arm && t.score == SceneScore::FoundCorrect)
            })
            .collect()
    };
    let first_ok = ok_of(0);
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
            let walls: Vec<f64> = ts.iter().map(|t| t.wall_time_ms).collect();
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
                err_mm_mean_ci: mean_ci_95(&errs(0)),
                err_deg_mean_ci: mean_ci_95(&errs(1)),
                wall_ms_mean_ci: mean_ci_95(&walls),
                latency_s_mean: mean(&|t| t.modelled_latency_s),
                hypotheses_mean: mean(&|t| t.hypotheses as f64),
                vs_first: (wins, losses, exact_sign_test_p_value(wins, wins + losses)),
                proposer_ms_mean: frozen_wall_ms_mean(&arm.source),
            }
        })
        .collect::<Vec<SceneStudyArmSummary>>();
    let gates = config
        .gates
        .iter()
        .map(|g| {
            if g.arm >= arms.len() || g.comparator >= arms.len() {
                bail!("gate names an arm that does not exist");
            }
            Ok(evaluate_gate(
                &arms[g.arm],
                &arms[g.comparator],
                &ok_of(g.arm),
                &ok_of(g.comparator),
                &trials,
                g,
            ))
        })
        .collect::<Result<Vec<_>>>()?;
    Ok(SceneStudyReport {
        config: config.clone(),
        scenes_with_twin,
        arms,
        gates,
        trials,
    })
}

/// Mean `wall_ms` of the entries of a frozen proposal file (`None` for other sources and for a
/// file that is unreadable or has no entry).
fn frozen_wall_ms_mean(source: &ProposalSource) -> Option<f64> {
    let ProposalSource::Frozen { path, .. } = source else {
        return None;
    };
    let f = vg_eval::object_scene::SceneProposalFile::load(
        &vg_eval::object_scene::resolve_proposal_path(path),
    )
    .ok()?;
    let walls: Vec<f64> = f.scenes.iter().map(|e| e.wall_ms).collect();
    mean_ci_95(&walls).map(|(mean, _)| mean)
}

/// One-sided exact sign test: `P(X ≥ wins)` for `X ~ Binomial(non_ties, 1/2)`.
#[must_use]
pub fn sign_test_one_sided(wins: usize, non_ties: usize) -> f64 {
    if non_ties == 0 || wins == 0 {
        return 1.0;
    }
    // log C(n, k) by summing logs; fine for n in the hundreds.
    let ln_choose = |n: usize, k: usize| -> f64 {
        #[allow(clippy::cast_precision_loss)]
        (0..k)
            .map(|i| ((n - i) as f64).ln() - ((i + 1) as f64).ln())
            .sum()
    };
    #[allow(clippy::cast_precision_loss)]
    let ln_half_n = non_ties as f64 * 0.5_f64.ln();
    (wins..=non_ties)
        .map(|k| (ln_choose(non_ties, k) + ln_half_n).exp())
        .sum::<f64>()
        .min(1.0)
}

/// Condition (b) of the gate: the upper end of the arm's error against the comparator's mean (mm).
fn pose_not_worse(err_upper: Option<f64>, comp_mean: Option<f64>) -> bool {
    match (err_upper, comp_mean) {
        (Some(upper), Some(mean)) => upper <= mean + 0.1,
        // No correct finds in the comparator: nothing to degrade.
        (Some(_), None) => true,
        (None, _) => false,
    }
}

fn evaluate_gate(
    arm: &SceneStudyArmSummary,
    comp: &SceneStudyArmSummary,
    arm_ok: &[bool],
    comp_ok: &[bool],
    trials: &[SceneStudyTrial],
    g: &SceneGateSpec,
) -> SceneGateResult {
    let scenes: Vec<usize> = {
        let mut v: Vec<usize> = trials
            .iter()
            .filter(|t| t.arm == g.arm)
            .map(|t| t.scene)
            .collect();
        v.dedup();
        v
    };
    let (mut b, mut c) = (0, 0);
    for &k in &scenes {
        match (arm_ok[k], comp_ok[k]) {
            (true, false) => b += 1,
            (false, true) => c += 1,
            _ => {}
        }
    }
    let n = scenes.len();
    let failures = (n - arm.found_correct.k, n - comp.found_correct.k);
    let p = sign_test_one_sided(b, b + c);
    let fewer_failures = failures.0 < failures.1 && p < 0.05;
    let err_upper = arm.err_mm_mean_ci.map(|(_, ci)| ci[1]);
    let comp_mean = comp.err_mm_mean_ci.map(|(mean, _)| mean);
    let pose_not_worse = pose_not_worse(err_upper, comp_mean);
    let wrong = arm.wrong_object.k + arm.wrong_pose.k;
    #[allow(clippy::cast_precision_loss)]
    let comp_upper = comp.wrong_upper_95_pct / 100.0 * n as f64;
    #[allow(clippy::cast_precision_loss)]
    let not_more_wrong = wrong as f64 <= comp_upper;
    SceneGateResult {
        arm: arm.label.clone(),
        comparator: comp.label.clone(),
        failures,
        discordant: (b, c),
        p_one_sided: p,
        fewer_failures,
        err_upper_vs_comparator_mean_mm: (err_upper, comp_mean),
        pose_not_worse,
        wrong_vs_comparator_upper: (wrong, comp_upper),
        not_more_wrong,
        pass: fewer_failures && pose_not_worse && not_more_wrong,
    }
}

/// Markdown table of a [`SceneStudyReport`].
#[must_use]
pub fn format_scene_study_markdown(r: &SceneStudyReport) -> String {
    let c = &r.config;
    let n = r.trials.iter().filter(|t| t.arm == 0).count();
    let condition = if c.drop_twins {
        " (same-geometry twins dropped)"
    } else if c.marked_twin {
        " (twin: target finish + printed stripes)"
    } else {
        ""
    };
    let mut out = format!(
        "Scene understanding: `{}`{condition} | tier B | N={n} scenes (seeds {}..{}{}), {} with a same-geometry twin in the searched area | correct = within {SCENE_RIGHT_MM} mm / {SCENE_RIGHT_DEG}° of the target\n\n",
        c.scenario.slug(),
        c.base_seed,
        c.base_seed + c.scenes as u64 - 1,
        c.split
            .as_deref()
            .map_or(String::new(), |s| format!(", split `{s}`")),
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
    let mean_ci = |x: Option<(f64, [f64; 2])>, digits: usize| {
        x.map_or_else(
            || "—".to_owned(),
            |(mean, [lo, hi])| format!("{mean:.digits$} [{lo:.digits$}, {hi:.digits$}]"),
        )
    };
    let mm = |x: Option<f64>| x.map_or_else(|| "—".to_owned(), |v| format!("{v:.2}"));
    for a in &r.arms {
        out.push_str(&format!(
            "| {} | {} | {} | {} | {} | {} | {} | {} / {} | {} | {:.3} | {:.0} | {}/{}, p = {:.3} |\n",
            a.label,
            rate(&a.found_correct),
            short(&a.wrong_object),
            short(&a.wrong_pose),
            short(&a.ambiguous),
            short(&a.not_found),
            short(&a.correct_with_twin),
            mean_ci(a.err_mm_mean_ci, 2),
            mean_ci(a.err_deg_mean_ci, 2),
            mean_ci(a.wall_ms_mean_ci, 0),
            a.latency_s_mean,
            a.hypotheses_mean,
            a.vs_first.0,
            a.vs_first.1,
            a.vs_first.2,
        ));
    }
    let proposer: Vec<String> = r
        .arms
        .iter()
        .filter_map(|a| {
            a.proposer_ms_mean
                .map(|ms| format!("{}: {ms:.0} ms", a.label))
        })
        .collect();
    if !proposer.is_empty() {
        out.push_str(&format!(
            "\nMeasured proposer inference time per frame (mean, from the frozen file; part of the modelled latency): {}\n",
            proposer.join("; ")
        ));
    }
    if !r.gates.is_empty() {
        out.push_str("\n| Gate: arm vs comparator | Failures | Discordant (arm right / comparator right) | p (one-sided sign test) | (a) fewer failures | Error upper 95 % vs comparator mean, mm | (b) pose | Confidently wrong vs comparator upper 95 % | (c) wrong | Pass |\n|---|---|---|---:|---|---|---|---|---|---|\n");
        for g in &r.gates {
            out.push_str(&format!(
                "| {} vs {} | {} vs {} | {} / {} | {:.2e} | {} | {} vs {} | {} | {} vs {:.1} | {} | **{}** |\n",
                g.arm,
                g.comparator,
                g.failures.0,
                g.failures.1,
                g.discordant.0,
                g.discordant.1,
                g.p_one_sided,
                g.fewer_failures,
                mm(g.err_upper_vs_comparator_mean_mm.0),
                mm(g.err_upper_vs_comparator_mean_mm.1),
                g.pose_not_worse,
                g.wrong_vs_comparator_upper.0,
                g.wrong_vs_comparator_upper.1,
                g.not_more_wrong,
                if g.pass { "pass" } else { "fail" },
            ));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An arm that finds nothing has no error, so it does not keep the error of the comparator.
    #[test]
    fn an_arm_without_a_correct_find_does_not_keep_the_pose_error() {
        assert!(pose_not_worse(Some(0.55), Some(0.5)));
        assert!(!pose_not_worse(Some(0.65), Some(0.5)));
        assert!(pose_not_worse(Some(0.65), None));
        assert!(!pose_not_worse(None, Some(0.5)));
        assert!(!pose_not_worse(None, None));
    }

    #[test]
    fn one_sided_sign_test_matches_the_binomial_tail() {
        assert!((sign_test_one_sided(5, 5) - 1.0 / 32.0).abs() < 1e-12);
        assert!((sign_test_one_sided(4, 5) - 6.0 / 32.0).abs() < 1e-12);
        assert!((sign_test_one_sided(0, 5) - 1.0).abs() < 1e-12);
        assert!(sign_test_one_sided(150, 160) < 1e-30);
    }
}
