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
    // The settings that the task does not have come from a preset of it.
    let kind = config.task.kind().slug();
    let word = format!("\"task\":\"{kind}\"");
    let line = TASK_AS_WORD.lines().find(|line| line.contains(&word));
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
        settings.remove("fidelity");
        old.insert("pose_reach".to_owned(), settings.into());
    } else if kind == "seam" {
        // The run took these two from the contour follower.
        for shared in ["safety", "dls"] {
            old["contour"][shared] = settings["laser"]["control"][shared].clone();
        }
        old.extend(settings);
    } else {
        if let Some(height) = settings.remove("height_m") {
            old.insert("set_point_height_m".to_owned(), height);
        }
        old.extend(settings);
    }
    let fidelity = serde_json::to_value(config.fidelity()).unwrap();
    old.insert("fidelity".to_owned(), fidelity);
    old.insert("task".to_owned(), kind);
    old.into()
}

/// `config` as version 0.2.0 wrote it.
pub fn without_task(config: &ScenarioConfig) -> Value {
    let mut old = with_word(config);
    let fields = old.as_object_mut().unwrap();
    fields.remove("task");
    fields.remove("seam_kind");
    if let Some(height) = fields.remove("set_point_height_m") {
        fields["contour"]["desired_standoff_m"] = height;
    }
    if fields["external_prior_mode"]["mode"] == "straight_line" {
        fields.insert("external_prior_mode".to_owned(), json!({ "mode": "otsu" }));
    }
    old
}
