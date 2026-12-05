//! Headless CLI for running, comparing, sweeping, and replaying `vision-guidance` experiments.

use std::fs;
use std::path::PathBuf;

use anyhow::{Context, Result, bail};
use clap::{Parser, Subcommand};
use vg_core::ExperimentLog;
use vg_eval::{
    BenchmarkTier, ControllerMode, ParityTolerance, ScenarioConfig, ScenarioId,
    compare_desktop_vs_device, compare_logs, format_benchmark_markdown,
    generate_frozen_prior_assets, list_scenarios, run_benchmark_suite, run_e2_contour_suite,
    run_e2_hybrid_ablation, run_replay_dataset, run_scenario, run_sweep,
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
    /// Run a scenario deterministically and optionally save its ExperimentLog JSON.
    Run {
        /// Scenario slug (e.g. e0_pbvs_converge, e0_line_follow_disturbance). Legacy slugs
        /// renamed in the roadmap clean-up are still accepted.
        scenario: String,
        /// Override deterministic RNG seed.
        #[arg(long)]
        seed: Option<u64>,
        /// Override observation transport delay in milliseconds.
        #[arg(long)]
        delay_ms: Option<f64>,
        /// Override controller mode (pbvs, ibvs, contour_closed_loop, open_loop_baseline).
        #[arg(long)]
        controller: Option<String>,
        /// Output JSON path for ExperimentLog.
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
        /// Optional JSON output path for the emitted ExperimentLog.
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
        "  coverage={:.1}% lost_steps={} mean_lat={:.1}ms min_manip={:.5} sat={:.1}% final_pos={:.4}mm",
        s.tracking_coverage_pct,
        s.lost_steps,
        s.mean_latency_ms,
        s.min_manipulability,
        s.saturation_fraction * 100.0,
        log.steps.last().map_or(0.0, |st| st.error.pose_pos_mm)
    );
    if !s.failure_reasons.is_empty() {
        println!("  failures: {:?}", s.failure_reasons);
    }
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    match cli.cmd {
        Command::List => {
            for d in list_scenarios() {
                println!(
                    "{:<36} [tier {}] {} — {}",
                    d.slug,
                    d.fidelity.code(),
                    d.title,
                    d.description
                );
            }
        }
        Command::Run {
            scenario,
            seed,
            delay_ms,
            controller,
            out,
        } => {
            let mut cfg = ScenarioConfig::preset(parse_scenario(&scenario)?);
            if let Some(s) = seed {
                cfg.seed = s;
            }
            if let Some(d) = delay_ms {
                cfg.timing.delay_s = d * 1e-3;
            }
            if let Some(c) = controller {
                cfg.controller = parse_controller(&c)?;
            }
            let log = run_scenario(&cfg)?;
            print_summary(&log);
            if let Some(path) = out {
                fs::write(&path, serde_json::to_string_pretty(&log)?)?;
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
                    "  {:<22} stair_rms={:.4}mm refined_rms={:.4}mm max={:.4}mm holes={} distractors_ignored={} fold_detected={}",
                    c.case_name,
                    c.staircase_rms_mm,
                    c.refined_rms_mm,
                    c.refined_max_mm,
                    c.diagnostics.holes_detected,
                    c.diagnostics.distractors_ignored,
                    c.fold_defect_detected_on_large_offset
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
        Command::ReplayDataset { manifest, out } => {
            let log = run_replay_dataset(&manifest)?;
            print_summary(&log);
            if let Some(path) = out {
                fs::write(&path, serde_json::to_string_pretty(&log)?)?;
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
