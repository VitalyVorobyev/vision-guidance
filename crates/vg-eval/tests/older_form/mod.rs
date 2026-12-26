//! Configurations in the two forms of older versions, for tests of what reads them.

#![allow(dead_code, reason = "a test uses only a part of it")]

use serde_json::{Map, Value, json};
use vg_eval::ScenarioConfig;

/// Every preset as version 0.2.0 wrote it, without the setting `task`.
pub const WITHOUT_TASK: &str = include_str!("../golden/preset_configs_v0.2.0.jsonl");
/// Every preset as the versions wrote it in which `task` was a word and the settings of every task
/// stood beside it.
pub const TASK_AS_WORD: &str = include_str!("../golden/preset_configs_task_word.jsonl");

/// `config` with the word for its task, and every setting beside it.
pub fn with_word(config: &ScenarioConfig) -> Value {
    let line = TASK_AS_WORD
        .lines()
        .find(|line| line.starts_with("{\"id\":\"e0_line_follow_disturbance\""));
    let mut old: Map<String, Value> = serde_json::from_str(line.unwrap()).unwrap();
    let Value::Object(mut fields) = serde_json::to_value(config).unwrap() else {
        unreachable!("a configuration is a block")
    };
    let task = fields.remove("task").unwrap();
    old.extend(fields);
    let Value::Object(mut settings) = task else {
        unreachable!("a task is a block")
    };
    let kind = settings.remove("kind").unwrap();
    if kind == "part_following" {
        let start = settings.remove("initial_object_pose").unwrap();
        old.insert("initial_object_pose".to_owned(), start);
        old.insert("object_follow".to_owned(), settings.into());
    } else if kind == "pose_reach" {
        for beside in ["pbvs", "ibvs", "part_elevation_mm", "part_tilt_deg"] {
            old.insert(beside.to_owned(), settings.remove(beside).unwrap());
        }
        old.insert("pose_reach".to_owned(), settings.into());
    } else if kind == "seam" {
        // The run took these two from the contour follower.
        for shared in ["safety", "dls"] {
            old["contour"][shared] = settings["laser"]["control"][shared].clone();
        }
        old.extend(settings);
    }
    old.insert("task".to_owned(), kind);
    old.into()
}

/// `config` as version 0.2.0 wrote it.
pub fn without_task(config: &ScenarioConfig) -> Value {
    let mut old = with_word(config);
    let fields = old.as_object_mut().unwrap();
    fields.remove("task");
    fields.remove("seam_kind");
    if fields["external_prior_mode"]["mode"] == "straight_line" {
        fields.insert("external_prior_mode".to_owned(), json!({ "mode": "otsu" }));
    }
    old
}
