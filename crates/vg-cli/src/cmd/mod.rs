//! One module per subcommand: its `clap` arguments (`<Name>Args`) and `run`.

pub mod bench;
pub mod cell;
pub mod compare;
pub mod diff_embedded;
pub mod e2_hybrid;
pub mod e2_suite;
pub mod export_blender;
pub mod export_config;
pub mod g7_cold_start;
pub mod g7_scene;
pub mod g8_study;
pub mod l3_eval;
pub mod l3_export_seq;
pub mod l4_eval;
pub mod l4_export_spec;
pub mod learned_eval;
pub mod learned_scenes;
pub mod list;
pub mod pose_reach_mc;
pub mod real_eval;
pub mod regress;
pub mod replay;
pub mod replay_dataset;
pub mod run;
pub mod study;
pub mod sweep;
