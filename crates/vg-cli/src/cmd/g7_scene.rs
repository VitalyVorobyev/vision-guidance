//! `vg-cli g7-scene-study` and `vg-cli g7-scene-export`: the G7 scene-understanding study and
//! the survey-frame export for the Python sidecar (ADR 0017).

use std::fs;
use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_core::WorkpieceLibrary;
use vg_eval::object_scene::{
    ProposalSource, SimulatedProposals, simulated_proposal_file, write_survey_scenes,
};
use vg_eval::{ScenarioConfig, ScenarioId};
use vg_studies::{
    SceneStudyArm, SceneStudyConfig, apply_twin_condition, format_scene_study_markdown,
    identity_design, run_scene_study,
};

use crate::args::parse_scenario;

#[derive(Args, Debug)]
pub struct G7SceneStudyArgs {
    /// Cluttered G7 scenario whose scene, survey camera and tracker are used.
    #[arg(value_parser = parse_scenario, default_value = "g7_clutter_classical")]
    pub scenario: ScenarioId,
    /// Number of seeded scenes.
    #[arg(long, default_value_t = 200)]
    pub scenes: usize,
    /// Seed of scene 0; scene k uses base_seed + k.
    #[arg(long, default_value_t = 9100)]
    pub base_seed: u64,
    /// Add an arm replaying this frozen scene-proposal file (`vg-scene-proposals/1`);
    /// repeatable.
    #[arg(long)]
    pub frozen: Vec<String>,
    /// Arm design: `default` (classical and the simulated sweep) or `identity` (classical,
    /// classical with the brightness and the full appearance check, the simulated oracle, and
    /// each frozen file with and without the full check, gated against the full check).
    #[arg(long, default_value = "default")]
    pub design: String,
    /// Run only the scenes of this split: `dev` (even index) or `heldout` (odd index).
    #[arg(long)]
    pub split: Option<String>,
    /// Worker threads (1 keeps the measured wall times free of contention).
    #[arg(long, default_value_t = 1)]
    pub threads: usize,
    /// Control condition: drop the distractors with the target's geometry (any finish).
    #[arg(long)]
    pub drop_twins: bool,
    /// Harder identity condition: the same-geometry twin gets the target's finish plus
    /// printed stripes on the dome (same mean brightness).
    #[arg(long)]
    pub marked_twin: bool,
    /// Local workpiece directory (default: `$VG_LOCAL_WORKPIECES_DIR`, else built-ins only).
    #[arg(long)]
    pub workpiece_dir: Option<PathBuf>,
    /// Optional JSON output path for the full report.
    #[arg(long)]
    pub out: Option<PathBuf>,
}

pub fn run_study(args: G7SceneStudyArgs) -> Result<()> {
    let workpieces = WorkpieceLibrary::from_dir_or_env(args.workpiece_dir);
    let mut cfg = SceneStudyConfig {
        scenes: args.scenes,
        base_seed: args.base_seed,
        threads: args.threads.max(1),
        drop_twins: args.drop_twins,
        marked_twin: args.marked_twin,
        split: args.split,
        ..SceneStudyConfig::new(args.scenario)
    };
    match args.design.as_str() {
        "default" => {
            for path in args.frozen {
                cfg.arms.push(SceneStudyArm::new(
                    format!("frozen `{path}`"),
                    ProposalSource::Frozen {
                        path,
                        latency_s: None,
                    },
                ));
            }
        }
        "identity" => {
            let (arms, gates) = identity_design(&args.frozen);
            cfg.arms = arms;
            cfg.gates = gates;
        }
        other => anyhow::bail!("unknown design `{other}` (default, identity)"),
    }
    let report = run_scene_study(&cfg, &workpieces)?;
    println!("{}", format_scene_study_markdown(&report));
    if let Some(path) = args.out {
        fs::write(&path, serde_json::to_string_pretty(&report)?)?;
        println!("wrote {}", path.display());
    }
    Ok(())
}

#[derive(Args, Debug)]
pub struct G7SceneExportArgs {
    /// Cluttered G7 scenario whose scene set is exported.
    #[arg(value_parser = parse_scenario, default_value = "g7_clutter_classical")]
    pub scenario: ScenarioId,
    /// Output directory (`scenes/*.png` and the truth-free `scenes.json`).
    #[arg(long)]
    pub out: PathBuf,
    /// Number of seeded scenes.
    #[arg(long, default_value_t = 20)]
    pub scenes: usize,
    /// Seed of scene 0; scene k uses base_seed + k.
    #[arg(long, default_value_t = 9100)]
    pub base_seed: u64,
    /// Scene-set identifier (scene ids are `<study>_<k>`).
    #[arg(long, default_value = "g7_clutter")]
    pub study: String,
    /// Also write the simulated source's proposals for the set as a frozen file here (a
    /// replay fixture; never model output).
    #[arg(long)]
    pub simulated_proposals: Option<PathBuf>,
    /// Export the control condition: drop the distractors with the target's geometry.
    #[arg(long)]
    pub drop_twins: bool,
    /// Export the marked-twin condition (target finish + printed stripes on the twin).
    #[arg(long)]
    pub marked_twin: bool,
    /// Local workpiece directory (default: `$VG_LOCAL_WORKPIECES_DIR`, else built-ins only).
    #[arg(long)]
    pub workpiece_dir: Option<PathBuf>,
}

pub fn run_export(args: G7SceneExportArgs) -> Result<()> {
    let workpieces = WorkpieceLibrary::from_dir_or_env(args.workpiece_dir);
    let mut base = ScenarioConfig::preset(args.scenario);
    if let Some(spec) = base.object_follow.as_mut() {
        let asset = spec.asset.clone();
        if let Some(scene) = spec.scene.as_mut() {
            apply_twin_condition(scene, &asset, args.drop_twins, args.marked_twin);
        }
    }
    let index = write_survey_scenes(
        vg_sim::Cell::built_in(),
        &args.out,
        &args.study,
        &base,
        args.base_seed,
        args.scenes,
        &workpieces,
    )?;
    println!(
        "wrote {} survey frames and scenes.json to {}",
        index.scenes.len(),
        args.out.display()
    );
    if let Some(path) = args.simulated_proposals {
        let sim = match base
            .object_follow
            .as_ref()
            .and_then(|s| s.scene.as_ref())
            .map(|s| &s.proposals)
        {
            Some(ProposalSource::Simulated(p)) => *p,
            _ => SimulatedProposals::default(),
        };
        let file = simulated_proposal_file(
            vg_sim::Cell::built_in(),
            &args.study,
            &base,
            args.base_seed,
            args.scenes,
            &sim,
            &workpieces,
        )?;
        fs::write(&path, format!("{}\n", serde_json::to_string_pretty(&file)?))?;
        println!("wrote simulated proposals to {}", path.display());
    }
    Ok(())
}
