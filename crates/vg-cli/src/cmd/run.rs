//! `vg-cli run`: one scenario or ScenarioConfig file with optional overrides.

use std::fs;
use std::path::PathBuf;

use anyhow::{Context, Result, bail};
use clap::Args;
use vg_control::GuidanceLawKind;
use vg_core::{WorkpieceLibrary, WorkpieceRef};
use vg_eval::{
    ConfigError, ReadConfig, RunOptions, RunnerKind, ScenarioConfig, ScenarioId, ScenarioOverrides,
    cell_notes, fit_to_tool, refuse_unknown_fields, run_pose_reach_with, run_scenario_with,
    runner_kind,
};
use vg_program::PROGRAM;

use crate::args::{
    ControllerArg, StereoArg, Switch, load_cell, parse_law, parse_scenario, parse_tilt_deg,
    parse_workpiece,
};
use crate::print::{print_pose_reach, print_summary};

#[derive(Args, Debug)]
pub struct RunArgs {
    /// Scenario slug (required unless `--config` is given). Legacy slugs are accepted.
    #[arg(required_unless_present = "config", value_parser = parse_scenario)]
    pub scenario: Option<ScenarioId>,
    /// Run an explicit ScenarioConfig JSON file exported from the Studio Editor or `export-config`.
    #[arg(long)]
    pub config: Option<PathBuf>,
    /// Cell file (`vg-cell/1`) to run the scenario in (default: the cell that the scenario names,
    /// or the built-in bench).
    #[arg(long)]
    pub cell: Option<PathBuf>,
    /// Override deterministic RNG seed.
    #[arg(long)]
    pub seed: Option<u64>,
    /// Override observation transport delay in milliseconds.
    #[arg(long)]
    pub delay_ms: Option<f64>,
    /// Override controller mode.
    #[arg(long, value_enum)]
    pub controller: Option<ControllerArg>,
    /// Guidance law for G1 pose-reach scenarios
    /// (look_then_move, pbvs, ibvs, hybrid_2_5d).
    #[arg(long, value_parser = parse_law)]
    pub law: Option<GuidanceLawKind>,
    /// Put the target pose filter (G1) or delay-compensating edge filter (contour) in the loop.
    #[arg(long, value_enum, num_args = 0..=1, default_missing_value = "on")]
    pub estimator: Option<Switch>,
    /// Stereo camera configuration.
    #[arg(long, value_enum)]
    pub stereo: Option<StereoArg>,
    /// Workpiece plane elevation above nominal table in millimetres.
    #[arg(long)]
    pub elevation_mm: Option<f64>,
    /// Workpiece plane roll,pitch tilt in degrees (`roll,pitch`, e.g. `6,-4`).
    #[arg(long, value_parser = parse_tilt_deg, allow_hyphen_values = true)]
    pub tilt_deg: Option<[f64; 2]>,
    /// Workpiece of a G7 object-follow scenario: a built-in asset or a local slug.
    #[arg(long, value_parser = parse_workpiece)]
    pub asset: Option<WorkpieceRef>,
    /// Local workpiece directory holding `<slug>/model.json` (default:
    /// `$VG_LOCAL_WORKPIECES_DIR`, else built-ins only).
    #[arg(long)]
    pub workpiece_dir: Option<PathBuf>,
    /// Output JSON path for ExperimentLog.
    #[arg(long)]
    pub out: Option<PathBuf>,
}

pub fn run(args: RunArgs) -> Result<()> {
    let mut out_of_file = false;
    let mut cfg = if let Some(path) = &args.config {
        let raw = fs::read_to_string(path)
            .with_context(|| format!("failed to read config `{}`", path.display()))?;
        let failed = || format!("failed to parse ScenarioConfig in `{}`", path.display());
        let read: ReadConfig = serde_json::from_str(&raw).with_context(failed)?;
        // `Value` cannot hold everything that the type skips under a name it does not know.
        let checked = refuse_unknown_fields(&serde_json::from_str(&raw).with_context(failed)?);
        if let Err(errs) = checked.and_then(|()| read.config.validate()) {
            bail!("invalid ScenarioConfig: {}", ConfigError::join(&errs));
        }
        for note in read.notes() {
            eprintln!("note: {note}");
        }
        out_of_file = !read.left_out.is_empty();
        read.config
    } else {
        ScenarioConfig::preset(args.scenario.context("missing scenario slug")?)
    };
    // `--estimator` is the target pose filter on a pose-reach scenario and the
    // delay-compensating edge filter on a contour scenario.
    let pose_reach = runner_kind(&cfg) == RunnerKind::PoseReach;
    let estimator = args.estimator.map(bool::from);
    let task = cfg.task.kind();
    let left_out = ScenarioOverrides {
        seed: args.seed,
        delay_ms: args.delay_ms,
        controller: args.controller.map(Into::into),
        guidance_law: args.law,
        use_estimator: estimator.filter(|_| pose_reach),
        delay_filter: estimator.filter(|_| !pose_reach),
        stereo_rig: args.stereo.map(Into::into),
        part_elevation_mm: args.elevation_mm,
        part_tilt_deg: args.tilt_deg,
        asset: args.asset,
        ..ScenarioOverrides::default()
    }
    .apply(&mut cfg)?;
    let cell = load_cell(args.cell.as_deref(), &cfg)?;
    // A task that `--controller` has chosen starts with the values of a preset, too.
    if args.config.is_none() || cfg.task.kind() != task {
        cfg = fit_to_tool(&cell, cfg);
    }
    for note in left_out.into_iter().chain(cfg.notes()) {
        eprintln!("note: {note}");
    }
    if out_of_file && cfg.task.kind() != task {
        eprintln!(
            "note: what the file has for the task {} stays left out: the settings of that task are \
             those of a preset.",
            cfg.task.kind().slug()
        );
    }
    let notes = cell_notes(&cell, &cfg);
    for note in &notes.mismatch {
        eprintln!("note: {note}");
    }
    if args.cell.is_some() {
        for note in &notes.ignored {
            eprintln!("note: {note}");
        }
        eprintln!("note: this run does not use: {}", notes.unused.join(", "));
    }
    let workpieces = WorkpieceLibrary::from_dir_or_env(args.workpiece_dir);
    let opts = RunOptions::default();
    let (mut log, report) = if pose_reach {
        let outcome = run_pose_reach_with(&cell, &cfg, opts)?;
        (outcome.log, Some(outcome.report))
    } else {
        let opts = opts.with_workpieces(&workpieces);
        (run_scenario_with(&cell, &cfg, opts)?, None)
    };
    log.program = Some(PROGRAM.to_owned());
    print_summary(&log);
    if let Some(report) = report {
        print_pose_reach(&report);
    }
    if let Some(path) = args.out {
        fs::write(&path, serde_json::to_string_pretty(&log)?)?;
        println!("wrote {}", path.display());
    }
    Ok(())
}
