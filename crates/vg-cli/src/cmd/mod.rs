//! One module per subcommand: its `clap` arguments (`<Name>Args`) and `run`.

pub mod bench;
pub mod cell;
pub mod compare;
pub mod e2_hybrid;
pub mod e2_suite;
pub mod export_blender;
pub mod export_config;
pub mod g7_cold_start;
pub mod g7_scene;
pub mod g8_study;
pub mod learned_eval;
pub mod learned_scenes;
pub mod list;
pub mod nees_gate;
pub mod pose_reach_mc;
pub mod real_eval;
pub mod regress;
pub mod replay;
pub mod replay_dataset;
pub mod run;
pub mod study;
pub mod sweep;
