//! Headless CLI for running, comparing, sweeping, and replaying `vision-guidance` experiments.

use std::fs;
use std::path::PathBuf;

use anyhow::{Context, Result, bail};
use clap::{Parser, Subcommand};
use vg_core::{ExperimentLog, StereoRigMode};
use vg_eval::{
    BenchmarkTier, ControllerMode, GuidanceLawKind, L1StudyOptions, LawVariant, ParityTolerance,
    PoseReachReport, RegressionOptions, RegressionReport, RegressionTolerance, ScenarioCategory,
    ScenarioConfig, ScenarioId, Shading, StudyConfig, StudyKind, StudySplit,
    compare_desktop_vs_device, compare_logs, compare_regression, compare_replay_logs,
    editable_preset, export_blender_trajectory, format_benchmark_markdown, format_l1_gate_markdown,
    format_l1_markdown, format_monte_carlo_markdown, format_regression_markdown,
    format_study_markdown, generate_frozen_prior_assets, l1_gate, l1_gate_best_classical,
    list_scenarios, run_benchmark_suite, run_e2_contour_suite, run_e2_hybrid_ablation,
    run_l1_study_with_options, run_pose_reach, run_pose_reach_monte_carlo, run_regression,
    run_replay_dataset, run_scenario, run_study, run_sweep, write_l1_scenes_with_options,
    write_l4_variant_spec,
};
use vg_eval::{
    evaluate_l3_sequence, evaluate_l4_study, export_l3_occlusion_sequence, format_l3_markdown,
    format_l4_markdown,
};

#[derive(Parser)]
#[command(
    name = "vg-cli",
    about = "Headless runner for vision-guidance experiments"
)]
struct Cli {
    #[command(subcommand)]
    cmd: Command,
}

#[derive(Subcommand)]
enum Command {
    /// List available built-in experiment scenarios.
    List,
    /// Run a scenario or custom JSON config deterministically and optionally save its ExperimentLog JSON.
    Run {
        /// Scenario slug (required unless `--config` is given). Legacy slugs are accepted.
        #[arg(required_unless_present = "config")]
        scenario: Option<String>,
        /// Run an explicit ScenarioConfig JSON file exported from the Studio Editor or `export-config`.
        #[arg(long)]
        config: Option<PathBuf>,
        /// Override deterministic RNG seed.
        #[arg(long)]
        seed: Option<u64>,
        /// Override observation transport delay in milliseconds.
        #[arg(long)]
        delay_ms: Option<f64>,
        /// Override controller mode (pbvs, ibvs, contour_closed_loop, open_loop_baseline).
        #[arg(long)]
        controller: Option<String>,
        /// Guidance law for G1 pose-reach scenarios
        /// (look_then_move, pbvs, ibvs, hybrid_2_5d).
        #[arg(long)]
        law: Option<String>,
        /// Put the target pose filter (G1) or delay-compensating edge filter (contour) in the loop (`on` or `off`).
        #[arg(long, num_args = 0..=1, default_missing_value = "on")]
        estimator: Option<String>,
        /// Stereo camera configuration: `mono`, `wrist`, `ceiling`, or `dual`.
        #[arg(long)]
        stereo: Option<String>,
        /// Workpiece plane elevation above nominal table in millimetres.
        #[arg(long)]
        elevation_mm: Option<f64>,
        /// Workpiece plane roll,pitch tilt in degrees (`roll,pitch`, e.g. `6,-4`).
        #[arg(long)]
        tilt_deg: Option<String>,
        /// Output JSON path for ExperimentLog.
        #[arg(long)]
        out: Option<PathBuf>,
    },
    /// Export an editable ScenarioConfig JSON template for any built-in scenario.
    ExportConfig {
        /// Scenario slug.
        scenario: String,
        /// Optional output JSON file path (writes to stdout when omitted).
        #[arg(long)]
        out: Option<PathBuf>,
    },
    /// Performance-regression set: every preset gate (showcase and regression) plus fixed-seed
    /// pose-reach Monte Carlo summaries, optionally compared against the committed baseline.
    Regress {
        /// Compare against the baseline and exit non-zero on any difference.
        #[arg(long, conflicts_with = "bless")]
        check: bool,
        /// Overwrite the baseline with this run (full runs only, release build expected).
        #[arg(long)]
        bless: bool,
        /// Only run cases whose id contains this substring.
        #[arg(long)]
        filter: Option<String>,
        /// Skip the Monte Carlo cases.
        #[arg(long)]
        skip_mc: bool,
        /// Baseline file.
        #[arg(long, default_value = "crates/vg-eval/regression/baseline.json")]
        baseline: PathBuf,
        /// Relative metric tolerance.
        #[arg(long, default_value_t = 0.02)]
        rel_tol: f64,
        /// Absolute metric tolerance.
        #[arg(long, default_value_t = 0.005)]
        abs_tol: f64,
        /// Fail when a case's wall time exceeds `factor * baseline + 200 ms`.
        #[arg(long)]
        wall_factor: Option<f64>,
        /// Also write the full report as JSON.
        #[arg(long)]
        out: Option<PathBuf>,
    },
    /// Seeded Monte Carlo comparison of guidance laws on a G1 pose-reach scenario:
    /// prints a Markdown table and optionally writes the full report as JSON.
    PoseReachMc {
        /// G1 scenario slug (e.g. g1_pose_reach_nominal).
        scenario: String,
        /// Number of random (part pose, start pose) draws per law.
        #[arg(long, default_value_t = 50)]
        trials: usize,
        /// Seed of trial 0; trial k uses base_seed + k.
        #[arg(long, default_value_t = 1000)]
        base_seed: u64,
        /// Comma-separated laws (default: all four).
        #[arg(long)]
        laws: Option<String>,
        /// Estimator variants to run for the closed-loop laws: off, on or both.
        #[arg(long, default_value = "both")]
        estimator: String,
        /// Stereo camera configuration: `mono`, `wrist`, `ceiling`, or `dual`.
        #[arg(long)]
        stereo: Option<String>,
        /// Workpiece plane elevation above nominal table in millimetres.
        #[arg(long)]
        elevation_mm: Option<f64>,
        /// Workpiece plane roll,pitch tilt in degrees (`roll,pitch`, e.g. `6,-4`).
        #[arg(long)]
        tilt_deg: Option<String>,
        /// Optional JSON output path for the Monte Carlo report.
        #[arg(long)]
        out: Option<PathBuf>,
    },
    /// Compare closed-loop vs open-loop (or two scenarios) side-by-side.
    Compare {
        /// Baseline scenario slug.
        baseline: String,
        /// Candidate scenario slug.
        candidate: String,
        /// Override controller for baseline (optional).
        #[arg(long)]
        baseline_controller: Option<String>,
    },
    /// Run a latency sweep on a scenario.
    Sweep {
        /// Scenario slug.
        scenario: String,
        /// Comma-separated delays in ms (e.g. 0,20,40,80,120).
        #[arg(long, default_value = "0,20,40,80,120")]
        delays_ms: String,
    },
    /// Replay and summarize a saved ExperimentLog JSON file.
    Replay {
        /// Path to ExperimentLog JSON.
        log: PathBuf,
    },
    /// Run the E2 unknown-contour extraction benchmark suite across all shapes.
    E2Suite {
        /// Deterministic RNG seed.
        #[arg(long, default_value_t = 202)]
        seed: u64,
    },
    /// Run the E2 simulated-coarse-prior vs subpixel-refined ablation benchmark (no learned model).
    E2Hybrid {
        /// Deterministic RNG seed.
        #[arg(long, default_value_t = 203)]
        seed: u64,
        /// Optionally regenerate frozen JSON prior assets into directory.
        #[arg(long)]
        write_assets: Option<PathBuf>,
    },
    /// Write the L1 learned-prior study scenes (tier B PNG files, teach images and a
    /// truth-free `scenes.json`) for the Python sidecar to run real models on.
    LearnedScenes {
        /// Output directory (not committed; regenerate from seeds).
        #[arg(long, default_value = "runs/learned/l1_clutter")]
        out: PathBuf,
        /// Tier B shading model: `flat` (default L1 baseline), `lit` (ADR 0012 / C10), or `photometric`.
        #[arg(long, default_value = "flat")]
        shading: String,
        /// Append the M2 `overlap` family (16 touching/overlapping multi-part scenes, Q1b).
        #[arg(long, default_value_t = false)]
        include_overlap: bool,
    },
    /// Evaluate the L1 clutter/texture study: classical baselines, the simulated prior and,
    /// when `--priors` is given, frozen learned-model priors. No model runs here.
    LearnedEval {
        /// Frozen learned-prior directory containing `manifest.json`.
        #[arg(long)]
        priors: Option<PathBuf>,
        /// Scene subset: `dev`, `heldout` or `all`.
        #[arg(long, default_value = "all")]
        split: String,
        /// Tier B shading model: `flat` (default L1 baseline), `lit` (ADR 0012 / C10), or `photometric`.
        #[arg(long, default_value = "flat")]
        shading: String,
        /// Include the M2 `overlap` family (16 touching/overlapping multi-part scenes, Q1b).
        #[arg(long, default_value_t = false)]
        include_overlap: bool,
        /// Include the M2 `Q1a` classical glare-remedy baselines and compare against the
        /// strongest classical baseline per input kind.
        #[arg(long, default_value_t = false)]
        q1a: bool,
        /// Write the full report as JSON.
        #[arg(long)]
        json: Option<PathBuf>,
        /// Write the gate outcomes of this subset as JSON.
        #[arg(long)]
        gate_json: Option<PathBuf>,
    },
    /// Run a multi-seed Monte Carlo benchmark across perturbation tiers.
    Bench {
        /// Benchmark tier (`all`, `nominal`, `photometric`, `timing`).
        #[arg(long, default_value = "all")]
        tier: String,
        /// Number of deterministic seeds per scenario.
        #[arg(long, default_value_t = 3)]
        seeds: usize,
        /// Starting base RNG seed.
        #[arg(long, default_value_t = 500)]
        base_seed: u64,
        /// Optional JSON output path for the benchmark report.
        #[arg(long)]
        out: Option<PathBuf>,
    },
    /// Replay a PNG dataset manifest (ingestion format for tier B, C or R images).
    ReplayDataset {
        /// Path to `manifest.json`.
        #[arg(long)]
        manifest: PathBuf,
        /// Optional baseline `manifest.json` to compare perception error & coverage against (e.g., Tier B vs Tier C).
        #[arg(long)]
        compare: Option<PathBuf>,
        /// Optional JSON output path for the emitted ExperimentLog.
        #[arg(long)]
        out: Option<PathBuf>,
    },
    /// Export exact workcell geometry, UR5e link poses, camera intrinsics/distortion, and
    /// matched Tier B reference datasets (`Lit` & `Photometric`) for offline Blender Cycles rendering (`R2` / `T6`).
    ExportBlender {
        /// Scenario slug (e.g. `e4_eye_in_hand_contour_follow`).
        scenario: String,
        /// Number of evenly sampled frames to export.
        #[arg(long, default_value_t = 15)]
        frames: usize,
        /// Output directory for `blender_scene.json` and matched Tier B datasets.
        #[arg(long)]
        out: PathBuf,
    },
    /// Export L4 Tier C variant-transfer specification (`scenes.json`, `blender_spec.json`, `ground_truth.json`).
    L4ExportSpec {
        /// Output directory (e.g. `assets/datasets/l4_variant_tier_c`).
        #[arg(long)]
        out: PathBuf,
    },
    /// Evaluate L4 part-variant correspondence (`PE-Core`, `DINOv3`, `classical_similarity`) on a dataset split.
    L4Eval {
        /// Dataset directory containing `scenes.json`, `ground_truth.json`, and `frames/`.
        #[arg(long, default_value = "assets/datasets/l4_variant_tier_c")]
        dataset: PathBuf,
        /// Directory containing frozen L4 prior proposals (`manifest.json` + `<method>/<scene>.json`).
        #[arg(long, default_value = "assets/priors/learned/l4_variant_tier_c")]
        priors: PathBuf,
        /// Subset to score (`dev`, `heldout`, or `all`).
        #[arg(long, default_value = "heldout")]
        split: String,
        /// Optional JSON output path for the L4 report.
        #[arg(long)]
        out: Option<PathBuf>,
    },
    /// Export L3/Q3a sequence tracking dataset (`sequence.json`, `ground_truth.json`, PNG frames).
    L3ExportSeq {
        /// Output directory (e.g. `assets/datasets/l3_occlusion_seq`).
        #[arg(long)]
        out: PathBuf,
    },
    /// Evaluate classical & frozen sequence proposals on an L3/Q3a sequence.
    L3Eval {
        /// Dataset directory containing `sequence.json`, `ground_truth.json`, and `frames/`.
        #[arg(long, default_value = "assets/datasets/l3_occlusion_seq")]
        dataset: PathBuf,
        /// Optional directory of frozen L3 proposal JSON files (`vg-l3-proposals/1`).
        #[arg(long)]
        priors: Option<PathBuf>,
    },
    /// Run a reproducible multi-seed statistical study (T9 / C9).
    Study {
        /// Study kind: `dynamic-estimator`, `stereo-pose-reach`, `stereo-glare`, `photometric-polarization`, `bound-mpc`, or `fov-governor`.
        kind: String,
        /// Number of deterministic seeds (`N`).
        #[arg(long, default_value_t = 30)]
        seeds: usize,
        /// Base RNG seed (defaults to the study preset's seed when omitted).
        #[arg(long)]
        base_seed: Option<u64>,
        /// Tier B shading model: `lit` (default), `flat`, or `photometric`.
        #[arg(long, default_value = "lit")]
        shading: String,
        /// Optional JSON output path for the study report.
        #[arg(long)]
        out: Option<PathBuf>,
    },
    /// Compare two ExperimentLog files against the desktop-vs-embedded parity tolerances
    /// (linear twist, lateral observation, sigma, statuses). No device log exists yet.
    DiffEmbedded {
        /// Desktop reference ExperimentLog JSON path.
        #[arg(long)]
        desktop: PathBuf,
        /// Embedded device ExperimentLog JSON path.
        #[arg(long)]
        device: PathBuf,
    },
}

fn parse_scenario(slug: &str) -> Result<ScenarioId> {
    ScenarioId::from_slug(slug)
        .with_context(|| format!("unknown scenario `{slug}`; run `vg-cli list`"))
}

fn parse_controller(name: &str) -> Result<ControllerMode> {
    match name {
        "pbvs" => Ok(ControllerMode::Pbvs),
        "ibvs" => Ok(ControllerMode::Ibvs),
        "contour_closed_loop" => Ok(ControllerMode::ContourClosedLoop),
        "open_loop_baseline" => Ok(ControllerMode::OpenLoopBaseline),
        _ => bail!("unknown controller `{name}`"),
    }
}

fn parse_shading(s: &str) -> Result<Shading> {
    match s {
        "lit" => Ok(Shading::Lit),
        "flat" => Ok(Shading::Flat),
        "photometric" => Ok(Shading::Photometric),
        other => bail!("unknown shading `{other}` (expected lit, flat, or photometric)"),
    }
}

fn parse_law(name: &str) -> Result<GuidanceLawKind> {
    GuidanceLawKind::from_slug(name).with_context(|| {
        format!("unknown guidance law `{name}` (look_then_move, pbvs, ibvs, hybrid_2_5d)")
    })
}

fn print_pose_reach(r: &PoseReachReport) {
    let m = &r.metrics;
    println!(
        "  pose reach: law={} estimator={} start_offset={:.1}mm/{:.1}deg part_pose=[{:.1}, {:.1}]mm {:.1}deg",
        r.law.slug(),
        r.estimator_applied,
        r.draw.start_offset_pos_mm,
        r.draw.start_offset_rot_deg,
        r.draw.part_pose_mm_deg[0],
        r.draw.part_pose_mm_deg[1],
        r.draw.part_pose_mm_deg[2]
    );
    println!(
        "  final: pos={:.3}mm rot={:.3}deg (tolerance {}mm / {}deg) success={} converge={} path={:.1}mm peak={:.1}mm/s fov_exit={} lost_frames={}/{} saturated_steps={} singularity_steps={} stopped={}",
        m.final_pos_err_mm,
        m.final_rot_err_deg,
        r.tolerance.pos_mm,
        r.tolerance.rot_deg,
        m.success,
        m.time_to_converge_s
            .map_or_else(|| "did not converge".to_owned(), |t| format!("{t:.2}s")),
        m.path_length_mm,
        m.peak_speed_mm_s,
        m.fov_exit,
        m.lost_frames,
        m.total_frames,
        m.saturation_steps,
        m.singularity_guard_steps,
        m.stopped
    );
    if let Some(d) = &r.detection.first {
        println!(
            "  first part-pose measurement: err={:.3}mm / {:.3}deg (over the run: rms {:.3}mm / {:.3}deg, n={})",
            d.pos_err_mm,
            d.yaw_err_deg,
            r.detection.pos_err_rms_mm,
            r.detection.yaw_err_rms_deg,
            r.detection.count
        );
    }
}

fn print_summary(log: &ExperimentLog) {
    let s = &log.summary;
    println!(
        "scenario={} fidelity={:?} seed={} steps={} sim={:.2}s wall={:.2}ms success={}",
        log.scenario_id,
        log.fidelity,
        log.seed,
        s.total_steps,
        s.total_sim_time_s,
        s.total_wall_time_ms,
        s.success
    );
    println!(
        "  cross_track: rms={:.4}mm p95={:.4}mm max={:.4}mm | yaw: rms={:.4}deg max={:.4}deg | standoff_rms={:.4}mm",
        s.cross_track_rms_mm,
        s.cross_track_p95_mm,
        s.cross_track_max_mm,
        s.yaw_rms_deg,
        s.yaw_max_deg,
        s.standoff_rms_mm
    );
    println!(
        "  coverage={:.1}% lost_steps={} hold={:.3} progress={:.3} mean_lat={:.1}ms min_manip={:.5} sat={:.1}% final_pos={:.4}mm",
        s.tracking_coverage_pct,
        s.lost_steps,
        s.hold_fraction,
        s.final_progress_frac,
        s.mean_latency_ms,
        s.min_manipulability,
        s.saturation_fraction * 100.0,
        log.steps.last().map_or(0.0, |st| st.error.pose_pos_mm)
    );
    if s.uncertainty_frame_count > 0
        && let Some(nees) = s.nees_mean
    {
        println!(
            "  uncertainty: frames={} nees_mean={:.3} lat_cov95={:.1}% yaw_cov95={}",
            s.uncertainty_frame_count,
            nees,
            s.uncertainty_coverage_95_pct.unwrap_or(0.0),
            s.yaw_coverage_95_pct
                .map_or_else(|| "n/a".to_owned(), |v| format!("{v:.1}%")),
        );
    }
    if !s.failure_reasons.is_empty() {
        println!("  failures: {:?}", s.failure_reasons);
    }
}

fn parse_stereo_rig(s: &str) -> Result<StereoRigMode> {
    match s {
        "mono" => Ok(StereoRigMode::Mono),
        "wrist" | "wrist_stereo" => Ok(StereoRigMode::WristStereo),
        "ceiling" | "ceiling_stereo" => Ok(StereoRigMode::CeilingStereo),
        "dual" | "dual_stereo" => Ok(StereoRigMode::DualStereo),
        other => bail!("unknown stereo rig mode `{other}` (expected mono, wrist, ceiling, dual)"),
    }
}

fn parse_tilt_deg(s: &str) -> Result<[f64; 2]> {
    let parts: Vec<&str> = s.split(',').collect();
    if parts.len() != 2 {
        bail!("--tilt-deg must be `roll,pitch` (e.g. `6,-4`)");
    }
    let roll = parts[0]
        .trim()
        .parse::<f64>()
        .context("invalid roll angle in --tilt-deg")?;
    let pitch = parts[1]
        .trim()
        .parse::<f64>()
        .context("invalid pitch angle in --tilt-deg")?;
    Ok([roll, pitch])
}

fn apply_stereo_overrides(
    cfg: &mut ScenarioConfig,
    stereo: Option<&str>,
    elevation_mm: Option<f64>,
    tilt_deg: Option<&str>,
) -> Result<()> {
    if let Some(s) = stereo {
        cfg.stereo_rig = parse_stereo_rig(s)?;
    }
    if let Some(elev) = elevation_mm {
        cfg.part_elevation_mm = elev;
    }
    if let Some(tilt) = tilt_deg {
        cfg.part_tilt_deg = parse_tilt_deg(tilt)?;
    }
    if let Err(errs) = cfg.validate() {
        bail!("invalid ScenarioConfig: {}", errs.join("; "));
    }
    Ok(())
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    match cli.cmd {
        Command::List => {
            for d in list_scenarios() {
                let cat = match d.category {
                    ScenarioCategory::Showcase => "show",
                    ScenarioCategory::Regression => "regr",
                };
                println!(
                    "{:<36} [tier {} | {:<5}] {} — {}",
                    d.slug,
                    d.fidelity.code(),
                    cat,
                    d.title,
                    d.description
                );
            }
        }
        Command::Run {
            scenario,
            config,
            seed,
            delay_ms,
            controller,
            law,
            estimator,
            stereo,
            elevation_mm,
            tilt_deg,
            out,
        } => {
            let mut cfg = if let Some(path) = config {
                let raw = fs::read_to_string(&path)
                    .with_context(|| format!("failed to read config `{}`", path.display()))?;
                let parsed: ScenarioConfig = serde_json::from_str(&raw).with_context(|| {
                    format!("failed to parse ScenarioConfig in `{}`", path.display())
                })?;
                if let Err(errs) = parsed.validate() {
                    bail!("invalid ScenarioConfig: {}", errs.join("; "));
                }
                parsed
            } else {
                let slug = scenario.as_deref().context("missing scenario slug")?;
                ScenarioConfig::preset(parse_scenario(slug)?)
            };
            if let Some(s) = seed {
                cfg.seed = s;
            }
            if let Some(d) = delay_ms {
                cfg.timing.delay_s = d * 1e-3;
            }
            if let Some(c) = controller {
                cfg.controller = parse_controller(&c)?;
            }
            apply_stereo_overrides(
                &mut cfg,
                stereo.as_deref(),
                elevation_mm,
                tilt_deg.as_deref(),
            )?;
            let estimator_flag = match estimator.as_deref() {
                None => None,
                Some("on" | "true") => Some(true),
                Some("off" | "false") => Some(false),
                Some(other) => bail!("unknown --estimator value `{other}` (expected on or off)"),
            };
            let log = if let Some(pr) = cfg.pose_reach.as_mut() {
                if let Some(l) = law {
                    pr.law = parse_law(&l)?;
                }
                if let Some(on) = estimator_flag {
                    pr.use_estimator = on;
                }
                let outcome = run_pose_reach(&cfg)?;
                print_summary(&outcome.log);
                print_pose_reach(&outcome.report);
                outcome.log
            } else {
                if law.is_some() {
                    bail!("--law applies to G1 pose-reach scenarios only");
                }
                if let Some(on) = estimator_flag {
                    if cfg.controller != ControllerMode::ContourClosedLoop {
                        bail!(
                            "--estimator applies to G1 pose-reach or contour closed-loop scenarios only"
                        );
                    }
                    cfg.contour.use_delay_filter = on;
                }
                let log = run_scenario(&cfg)?;
                print_summary(&log);
                log
            };
            if let Some(path) = out {
                fs::write(&path, serde_json::to_string_pretty(&log)?)?;
                println!("wrote {}", path.display());
            }
        }
        Command::ExportConfig { scenario, out } => {
            let id = parse_scenario(&scenario)?;
            let cfg = editable_preset(id)?;
            let json = serde_json::to_string_pretty(&cfg)?;
            if let Some(path) = out {
                fs::write(&path, format!("{json}\n"))?;
                println!("wrote {}", path.display());
            } else {
                println!("{json}");
            }
        }
        Command::Regress {
            check,
            bless,
            filter,
            skip_mc,
            baseline,
            rel_tol,
            abs_tol,
            wall_factor,
            out,
        } => {
            if bless && (filter.is_some() || skip_mc) {
                bail!("--bless needs a full run (no --filter / --skip-mc)");
            }
            let report = run_regression(&RegressionOptions {
                filter: filter.clone(),
                skip_monte_carlo: skip_mc,
            })?;
            print!("{}", format_regression_markdown(&report));
            let json = serde_json::to_string_pretty(&report)?;
            if let Some(path) = out {
                fs::write(&path, format!("{json}\n"))?;
                println!("wrote {}", path.display());
            }
            if bless {
                if let Some(dir) = baseline.parent() {
                    fs::create_dir_all(dir)?;
                }
                fs::write(&baseline, format!("{json}\n"))?;
                println!("blessed {}", baseline.display());
            } else if check {
                let base: RegressionReport = serde_json::from_str(
                    &fs::read_to_string(&baseline)
                        .with_context(|| format!("read baseline {}", baseline.display()))?,
                )?;
                let tol = RegressionTolerance {
                    rel: rel_tol,
                    abs: abs_tol,
                    wall_factor,
                };
                let full = filter.is_none() && !skip_mc;
                let diffs = compare_regression(&base, &report, &tol, full);
                if diffs.is_empty() {
                    println!(
                        "\nregression check: {} cases match the baseline",
                        report.cases.len()
                    );
                } else {
                    println!("\n| Case | Field | Baseline | Current |\n|---|---|---:|---:|");
                    for d in &diffs {
                        println!(
                            "| {} | {} | {} | {} |",
                            d.id, d.field, d.baseline, d.current
                        );
                    }
                    bail!("regression check failed: {} difference(s)", diffs.len());
                }
            }
        }
        Command::PoseReachMc {
            scenario,
            trials,
            base_seed,
            laws,
            estimator,
            stereo,
            elevation_mm,
            tilt_deg,
            out,
        } => {
            let mut cfg = ScenarioConfig::preset(parse_scenario(&scenario)?);
            if cfg.pose_reach.is_none() {
                bail!("`{scenario}` is not a G1 pose-reach scenario");
            }
            apply_stereo_overrides(
                &mut cfg,
                stereo.as_deref(),
                elevation_mm,
                tilt_deg.as_deref(),
            )?;
            let laws: Vec<GuidanceLawKind> = match laws {
                Some(list) => list
                    .split(',')
                    .map(|s| parse_law(s.trim()))
                    .collect::<Result<_>>()?,
                None => GuidanceLawKind::ALL.to_vec(),
            };
            let (off, on) = match estimator.as_str() {
                "off" => (true, false),
                "on" => (false, true),
                "both" => (true, true),
                other => bail!("unknown estimator mode `{other}` (off, on, both)"),
            };
            let mut variants = Vec::new();
            for law in laws {
                if off || !law.supports_estimator() {
                    variants.push(LawVariant {
                        law,
                        use_estimator: false,
                    });
                }
                if on && law.supports_estimator() {
                    variants.push(LawVariant {
                        law,
                        use_estimator: true,
                    });
                }
            }
            let report = run_pose_reach_monte_carlo(&cfg, &variants, trials, base_seed)?;
            println!("{}", format_monte_carlo_markdown(&report));
            if let Some(path) = out {
                fs::write(&path, serde_json::to_string_pretty(&report)?)?;
                println!("wrote {}", path.display());
            }
        }
        Command::Compare {
            baseline,
            candidate,
            baseline_controller,
        } => {
            let mut base_cfg = ScenarioConfig::preset(parse_scenario(&baseline)?);
            if let Some(c) = baseline_controller {
                base_cfg.controller = parse_controller(&c)?;
            }
            let cand_cfg = ScenarioConfig::preset(parse_scenario(&candidate)?);
            let base_log = run_scenario(&base_cfg)?;
            let cand_log = run_scenario(&cand_cfg)?;
            let cmp = compare_logs(&base_log, &cand_log);
            println!("--- Baseline ---");
            print_summary(&base_log);
            println!("--- Candidate ---");
            print_summary(&cand_log);
            println!(
                "Delta: cross_track_rms={:+.4}mm ({:.2}x improvement), yaw_rms={:+.4}deg",
                cmp.delta_cross_track_rms_mm,
                cmp.cross_track_improvement_factor,
                cmp.delta_yaw_rms_deg
            );
        }
        Command::Sweep {
            scenario,
            delays_ms,
        } => {
            let cfg = ScenarioConfig::preset(parse_scenario(&scenario)?);
            let values: Vec<f64> = delays_ms
                .split(',')
                .map(|s| s.trim().parse::<f64>())
                .collect::<std::result::Result<Vec<_>, _>>()?;
            let pts = run_sweep(&cfg, &values)?;
            for p in pts {
                println!(
                    "delay_ms={:<6.1} rms={:.4}mm max={:.4}mm yaw_rms={:.4}deg wall={:.2}ms success={}",
                    p.param_value,
                    p.cross_track_rms_mm,
                    p.cross_track_max_mm,
                    p.yaw_rms_deg,
                    p.wall_time_ms,
                    p.success
                );
            }
        }
        Command::Replay { log } => {
            let raw = fs::read_to_string(&log)?;
            let parsed: ExperimentLog = serde_json::from_str(&raw)?;
            print_summary(&parsed);
        }
        Command::E2Suite { seed } => {
            let report = run_e2_contour_suite(seed)?;
            println!(
                "E2 Unknown Contour Suite (seed={}, success={})",
                report.seed, report.success
            );
            for c in &report.cases {
                println!(
                    "  {:<22} stair_rms={:.4}mm refined_rms={:.4}mm max={:.4}mm holes={} distractors_ignored={} offset_defect={}",
                    c.case_name,
                    c.staircase_rms_mm,
                    c.refined_rms_mm,
                    c.refined_max_mm,
                    c.diagnostics.holes_detected,
                    c.diagnostics.distractors_ignored,
                    c.offset_defect_detected_on_large_offset
                );
            }
        }
        Command::E2Hybrid { seed, write_assets } => {
            if let Some(dir) = write_assets {
                generate_frozen_prior_assets(&dir)?;
                println!(
                    "generated frozen simulated-prior JSON fixtures in {}",
                    dir.display()
                );
            }
            let report = run_e2_hybrid_ablation(seed)?;
            println!(
                "E2 Coarse-Prior-to-Subpixel Ablation, simulated prior (seed={}, improvement={:.2}x, success={})",
                report.seed, report.hybrid_vs_coarse_improvement_factor, report.success
            );
            for c in &report.cases {
                println!(
                    "  {:<24} acq_rms={:?} run_rms={:?} run_max={:?}",
                    c.strategy,
                    c.initial_acq_rms_mm,
                    c.run_cross_track_rms_mm,
                    c.run_cross_track_max_mm
                );
            }
        }
        Command::LearnedScenes {
            out,
            shading,
            include_overlap,
        } => {
            let opts = L1StudyOptions {
                shading: parse_shading(&shading)?,
                include_q1a: false,
                include_overlap,
            };
            let index = write_l1_scenes_with_options(&out, opts)?;
            println!(
                "wrote {} tier B scenes ({}) and {} teach images to {} (scenes.json carries no ground truth)",
                index.scenes.len(),
                shading,
                index.references.len(),
                out.display()
            );
        }
        Command::LearnedEval {
            priors,
            split,
            shading,
            include_overlap,
            q1a,
            json,
            gate_json,
        } => {
            let split = match split.as_str() {
                "all" => None,
                other => Some(
                    StudySplit::from_slug(other)
                        .with_context(|| format!("unknown split `{other}` (dev, heldout, all)"))?,
                ),
            };
            let opts = L1StudyOptions {
                shading: parse_shading(&shading)?,
                include_q1a: q1a,
                include_overlap,
            };
            let report = run_l1_study_with_options(priors.as_deref(), split, opts)?;
            println!("{}", format_l1_markdown(&report));
            let gate = if q1a {
                l1_gate_best_classical(&report)
            } else {
                l1_gate(&report)
            };
            if !gate.is_empty() {
                println!(
                    "L1 gate on this subset{}\n\n{}",
                    if q1a { " (vs strongest classical)" } else { "" },
                    format_l1_gate_markdown(&gate)
                );
            }
            if let Some(path) = json {
                fs::write(
                    &path,
                    format!("{}\n", serde_json::to_string_pretty(&report)?),
                )?;
                println!("saved report to {}", path.display());
            }
            if let Some(path) = gate_json {
                fs::write(&path, format!("{}\n", serde_json::to_string_pretty(&gate)?))?;
                println!("saved gate outcomes to {}", path.display());
            }
        }
        Command::Bench {
            tier,
            seeds,
            base_seed,
            out,
        } => {
            let parsed_tier = BenchmarkTier::parse(&tier)?;
            let report = run_benchmark_suite(parsed_tier, seeds, base_seed)?;
            println!("{}", format_benchmark_markdown(&report));
            if let Some(path) = out {
                fs::write(&path, serde_json::to_string_pretty(&report)?)?;
                println!("wrote {}", path.display());
            }
        }
        Command::ReplayDataset {
            manifest,
            compare,
            out,
        } => {
            let log = run_replay_dataset(&manifest)?;
            print_summary(&log);
            if let Some(ref base_manifest) = compare {
                let base_log = run_replay_dataset(base_manifest)?;
                println!("--- Baseline ({}) ---", base_manifest.display());
                print_summary(&base_log);
                let cmp = compare_replay_logs(&base_log, &log);
                let fmt_opt =
                    |o: Option<f64>| o.map_or_else(|| "n/a".to_owned(), |v| format!("{v:.3}"));
                let fmt_delta =
                    |o: Option<f64>| o.map_or_else(|| "n/a".to_owned(), |v| format!("{v:+.3}"));
                println!(
                    "Replay comparison ({:?} -> {:?}, N={}): coverage {:.1}% -> {:.1}% | mean_perc_err={} -> {} mm (delta={} mm) | ct_rms {:.3} -> {:.3} mm",
                    cmp.baseline_fidelity,
                    cmp.candidate_fidelity,
                    cmp.frames,
                    cmp.baseline_coverage_pct,
                    cmp.candidate_coverage_pct,
                    fmt_opt(cmp.baseline_mean_perc_err_mm),
                    fmt_opt(cmp.candidate_mean_perc_err_mm),
                    fmt_delta(cmp.perc_err_delta_mm),
                    cmp.baseline_ct_rms_mm,
                    cmp.candidate_ct_rms_mm,
                );
            }
            if let Some(path) = out {
                fs::write(&path, serde_json::to_string_pretty(&log)?)?;
                println!("wrote {}", path.display());
            }
        }
        Command::ExportBlender {
            scenario,
            frames,
            out,
        } => {
            let id = parse_scenario(&scenario)?;
            let cfg = ScenarioConfig::preset(id);
            let paths = export_blender_trajectory(&out, &cfg, frames)?;
            println!("wrote {}", paths.scene_json.display());
            println!("wrote {}", paths.tier_b_lit_manifest.display());
            println!("wrote {}", paths.tier_b_photometric_manifest.display());
        }
        Command::L4ExportSpec { out } => {
            write_l4_variant_spec(&out)?;
            println!(
                "wrote L4 spec to {} (scenes.json, blender_spec.json, ground_truth.json)",
                out.display()
            );
        }
        Command::L4Eval {
            dataset,
            priors,
            split,
            out,
        } => {
            let parsed_split = if split == "all" {
                None
            } else {
                Some(
                    StudySplit::from_slug(&split)
                        .with_context(|| format!("unknown split `{split}` (dev|heldout|all)"))?,
                )
            };
            let report = evaluate_l4_study(&dataset, &priors, parsed_split)?;
            println!("{}", format_l4_markdown(&report));
            if let Some(path) = out {
                fs::write(&path, serde_json::to_string_pretty(&report)?)?;
                println!("wrote {}", path.display());
            }
        }
        Command::L3ExportSeq { out } => {
            export_l3_occlusion_sequence(&out)?;
            println!(
                "wrote L3 sequence to {} (sequence.json, ground_truth.json, frames/)",
                out.display()
            );
        }
        Command::L3Eval { dataset, priors } => {
            let report = evaluate_l3_sequence(&dataset, priors.as_deref())?;
            println!("{}", format_l3_markdown(&report));
        }
        Command::Study {
            kind,
            seeds,
            base_seed,
            shading,
            out,
        } => {
            let parsed_kind = StudyKind::parse(&kind).with_context(|| {
                format!(
                    "unknown study kind `{kind}` (expected dynamic-estimator, stereo-pose-reach, stereo-glare, photometric-polarization, bound-mpc, or fov-governor)"
                )
            })?;
            let parsed_shading = parse_shading(&shading)?;
            let report = run_study(&StudyConfig {
                kind: parsed_kind,
                seeds,
                base_seed: base_seed.unwrap_or_else(|| StudyConfig::default_base_seed(parsed_kind)),
                seed_stride: 7919,
                shading: parsed_shading,
            })?;
            println!("{}", format_study_markdown(&report));
            if let Some(path) = out {
                fs::write(&path, serde_json::to_string_pretty(&report)?)?;
                println!("wrote {}", path.display());
            }
        }
        Command::DiffEmbedded { desktop, device } => {
            let desktop_log: ExperimentLog = serde_json::from_str(&fs::read_to_string(&desktop)?)?;
            let device_log: ExperimentLog = serde_json::from_str(&fs::read_to_string(&device)?)?;
            let report =
                compare_desktop_vs_device(&desktop_log, &device_log, &ParityTolerance::default());
            println!(
                "Log parity comparison (linear twist only): steps={} max_obs_lat_diff={:.4}mm max_sigma_diff={:.4}mm max_twist_diff={:.5}m/s status_mismatches={} mode_mismatches={} passed={}",
                report.steps_compared,
                report.max_obs_lat_diff_mm,
                report.max_sigma_diff_mm,
                report.max_twist_diff_mps,
                report.status_mismatches,
                report.mode_mismatches,
                report.passed
            );
            if !report.passed {
                bail!("Log parity comparison failed: {:?}", report.failure_reasons);
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cli_parses_estimator_switch_and_study_command() {
        let bare = Cli::try_parse_from(["vg-cli", "run", "e3_dynamic_sinusoidal", "--estimator"])
            .expect("bare --estimator");
        match bare.cmd {
            Command::Run { estimator, .. } => assert_eq!(estimator.as_deref(), Some("on")),
            _ => panic!("expected Run"),
        }

        let off = Cli::try_parse_from([
            "vg-cli",
            "run",
            "e3_dynamic_sinusoidal",
            "--estimator",
            "off",
        ])
        .expect("--estimator off");
        match off.cmd {
            Command::Run { estimator, .. } => assert_eq!(estimator.as_deref(), Some("off")),
            _ => panic!("expected Run"),
        }

        let st = Cli::try_parse_from([
            "vg-cli",
            "study",
            "bound-mpc",
            "--seeds",
            "10",
            "--shading",
            "lit",
        ])
        .expect("study command");
        match st.cmd {
            Command::Study {
                kind,
                seeds,
                shading,
                ..
            } => {
                assert_eq!(kind, "bound-mpc");
                assert_eq!(seeds, 10);
                assert_eq!(shading, "lit");
            }
            _ => panic!("expected Study"),
        }
    }

    #[test]
    fn cli_parses_stereo_flags_and_study_kinds() {
        let cmd = Cli::try_parse_from([
            "vg-cli",
            "run",
            "g1_pose_reach_nominal",
            "--stereo",
            "wrist",
            "--elevation-mm",
            "60.0",
            "--tilt-deg",
            "6,-4",
        ])
        .expect("run with stereo flags");
        match cmd.cmd {
            Command::Run {
                stereo,
                elevation_mm,
                tilt_deg,
                ..
            } => {
                assert_eq!(stereo.as_deref(), Some("wrist"));
                assert_eq!(elevation_mm, Some(60.0));
                assert_eq!(tilt_deg.as_deref(), Some("6,-4"));
            }
            _ => panic!("expected Run"),
        }
        assert_eq!(parse_stereo_rig("dual").unwrap(), StereoRigMode::DualStereo);
        assert_eq!(parse_tilt_deg("6,-4").unwrap(), [6.0, -4.0]);
        assert_eq!(
            StudyKind::parse("stereo-pose-reach"),
            Some(StudyKind::StereoPoseReach)
        );
        assert_eq!(
            StudyKind::parse("stereo-glare"),
            Some(StudyKind::StereoGlare)
        );
        assert_eq!(StudyKind::parse("adaptive-ibvs"), None);
        assert_eq!(StudyKind::parse("bound-mpc"), Some(StudyKind::BoundMpc));
        assert_eq!(
            StudyKind::parse("fov-governor"),
            Some(StudyKind::FovGovernor)
        );
    }
}
