//! Typed command-line values shared by several subcommands: `clap` value enums for the
//! fixed choices and value parsers for the scenario, guidance-law, tier, study, tilt and workpiece
//! arguments. An unknown value is a usage error reported by `clap` with the accepted values.

use clap::ValueEnum;
use vg_control::GuidanceLawKind;
use vg_core::{StereoRigMode, WorkpieceRef};
use vg_eval::{ControllerMode, ScenarioConfig, ScenarioId};
use vg_sim::{Cell, Shading};
use vg_studies::{BenchmarkTier, SeedSet, StudyKind, StudySplit};

/// Controller mode (`--controller`, `--baseline-controller`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
#[value(rename_all = "snake_case")]
pub enum ControllerArg {
    Pbvs,
    Ibvs,
    ContourClosedLoop,
    OpenLoopBaseline,
}

impl From<ControllerArg> for ControllerMode {
    fn from(c: ControllerArg) -> Self {
        match c {
            ControllerArg::Pbvs => Self::Pbvs,
            ControllerArg::Ibvs => Self::Ibvs,
            ControllerArg::ContourClosedLoop => Self::ContourClosedLoop,
            ControllerArg::OpenLoopBaseline => Self::OpenLoopBaseline,
        }
    }
}

/// Tier B shading model (`--shading`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
pub enum ShadingArg {
    Lit,
    Flat,
    Photometric,
}

impl ShadingArg {
    /// The spelling on the command line.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Lit => "lit",
            Self::Flat => "flat",
            Self::Photometric => "photometric",
        }
    }
}

impl From<ShadingArg> for Shading {
    fn from(s: ShadingArg) -> Self {
        match s {
            ShadingArg::Lit => Self::Lit,
            ShadingArg::Flat => Self::Flat,
            ShadingArg::Photometric => Self::Photometric,
        }
    }
}

/// Stereo camera rig (`--stereo`); the `*_stereo` wire names are accepted too.
#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
pub enum StereoArg {
    Mono,
    #[value(alias = "wrist_stereo")]
    Wrist,
    #[value(alias = "ceiling_stereo")]
    Ceiling,
    #[value(alias = "dual_stereo")]
    Dual,
}

impl From<StereoArg> for StereoRigMode {
    fn from(s: StereoArg) -> Self {
        match s {
            StereoArg::Mono => Self::Mono,
            StereoArg::Wrist => Self::WristStereo,
            StereoArg::Ceiling => Self::CeilingStereo,
            StereoArg::Dual => Self::DualStereo,
        }
    }
}

/// An on/off switch (`run --estimator`); `true` / `false` are accepted too.
#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
pub enum Switch {
    #[value(alias = "true")]
    On,
    #[value(alias = "false")]
    Off,
}

impl From<Switch> for bool {
    fn from(s: Switch) -> Self {
        s == Switch::On
    }
}

/// Estimator variants of the closed-loop laws in a Monte Carlo run (`pose-reach-mc --estimator`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
pub enum EstimatorVariants {
    Off,
    On,
    Both,
}

/// Scene subset of a learned-prior study (`--split`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
pub enum SplitArg {
    Dev,
    Heldout,
    All,
}

impl SplitArg {
    /// The study split, `None` for all scenes.
    pub const fn study_split(self) -> Option<StudySplit> {
        match self {
            Self::Dev => Some(StudySplit::Dev),
            Self::Heldout => Some(StudySplit::Heldout),
            Self::All => None,
        }
    }
}

/// Seeds of the NEES gate (`nees-gate`).
pub fn parse_seed_set(slug: &str) -> Result<SeedSet, String> {
    SeedSet::ALL
        .into_iter()
        .find(|s| s.slug() == slug)
        .ok_or_else(|| {
            let known = SeedSet::ALL.map(SeedSet::slug).join(", ");
            format!("unknown seed set `{slug}`; one of {known}")
        })
}

/// Scenario slug (legacy slugs accepted).
pub fn parse_scenario(slug: &str) -> Result<ScenarioId, String> {
    ScenarioId::from_slug(slug)
        .ok_or_else(|| format!("unknown scenario `{slug}`; run `vg-cli list`"))
}

/// Guidance law slug.
pub fn parse_law(name: &str) -> Result<GuidanceLawKind, String> {
    let name = name.trim();
    GuidanceLawKind::from_slug(name).ok_or_else(|| {
        format!("unknown guidance law `{name}` (look_then_move, pbvs, ibvs, hybrid_2_5d)")
    })
}

/// Benchmark perturbation tier.
pub fn parse_tier(s: &str) -> Result<BenchmarkTier, String> {
    BenchmarkTier::parse(s).map_err(|e| e.to_string())
}

/// Study kind (kebab or snake case).
pub fn parse_study_kind(s: &str) -> Result<StudyKind, String> {
    StudyKind::parse(s).ok_or_else(|| {
        format!(
            "unknown study kind `{s}` (expected dynamic-estimator, stereo-pose-reach, stereo-glare, photometric-polarization, bound-mpc, or fov-governor)"
        )
    })
}

/// Workpiece plane tilt `roll,pitch` in degrees (e.g. `6,-4`).
pub fn parse_tilt_deg(s: &str) -> Result<[f64; 2], String> {
    let parts: Vec<&str> = s.split(',').collect();
    if parts.len() != 2 {
        return Err("must be `roll,pitch` (e.g. `6,-4`)".to_owned());
    }
    let angle = |p: &str, name: &str| {
        p.trim()
            .parse::<f64>()
            .map_err(|e| format!("invalid {name} angle `{}`: {e}", p.trim()))
    };
    Ok([angle(parts[0], "roll")?, angle(parts[1], "pitch")?])
}

/// A range `least,most` of shares between 0 and 1 (e.g. `0.4,0.9`).
pub fn parse_share_range(s: &str) -> Result<[f64; 2], String> {
    s.split_once(',')
        .and_then(|(a, b)| Some([a.trim().parse().ok()?, b.trim().parse().ok()?]))
        .filter(|&[a, b]: &[f64; 2]| 0.0 <= a && a <= b && b <= 1.0)
        .ok_or_else(|| "must be `least,most` between 0 and 1 (e.g. `0.4,0.9`)".to_owned())
}

/// Workpiece slug (`--asset`): a built-in asset or a local slug (`[a-z0-9_-]+`).
pub fn parse_workpiece(s: &str) -> Result<WorkpieceRef, String> {
    WorkpieceRef::parse(s.trim()).map_err(|e| e.to_string())
}

/// The cell of `--cell`, or the one that the scenario names.
pub fn load_cell(file: Option<&std::path::Path>, cfg: &ScenarioConfig) -> anyhow::Result<Cell> {
    Ok(match file {
        Some(file) => Cell::load(file)?,
        None => cfg.own_cell()?.clone(),
    })
}
