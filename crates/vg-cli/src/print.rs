//! Plain-text run summaries printed by `run`, `compare`, `replay` and `replay-dataset`.

use vg_core::{ExperimentLog, JointLimitsSummary, StaticViewStep, StereoPitchVerdict};
use vg_eval::{PoseReachReport, ScenarioConfig, StaticGates, can_be_in_a_line, title_in_one_line};

/// Pose-reach outcome lines under a run summary.
pub fn print_pose_reach(r: &PoseReachReport) {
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
    if let Some(all) = &r.detection {
        let d = &all.first;
        println!(
            "  first part-pose measurement: err={:.3}mm / yaw {:.3}deg / tilt {:.3}deg (over the run: rms {:.3}mm / {:.3}deg / {:.3}deg, n={})",
            d.pos_err_mm,
            d.yaw_err_deg,
            d.tilt_err_deg,
            all.pos_err_rms_mm,
            all.yaw_err_rms_deg,
            all.tilt_err_rms_deg,
            all.count
        );
    }
}

/// `success`, with what it does not cover.
pub(crate) const fn success_text(success: bool, stop_not_judged: Option<&str>) -> &'static str {
    match (success, stop_not_judged) {
        (true, Some(_)) => "true (passed, time of the stop not judged)",
        (true, None) => "true",
        (false, _) => "false",
    }
}

/// Summary lines of one experiment log.
pub fn print_summary(log: &ExperimentLog) {
    let s = &log.summary;
    println!(
        "scenario={} fidelity={:?} seed={} steps={} sim={:.2}s wall={:.2}ms success={}",
        in_one_line(&log.scenario_id),
        log.fidelity,
        log.seed,
        s.total_steps,
        s.total_sim_time_s,
        s.total_wall_time_ms,
        success_text(s.success, s.stop_not_judged.as_deref())
    );
    if let Some(name) = own_name(&log.config) {
        println!("  {name}");
    }
    if let Some(why) = &s.stop_not_judged {
        println!("  {}", in_one_line(why));
    }
    if let Some(cell) = &log.cell {
        let (name, hash) = (in_one_line(&cell.name), in_one_line(&cell.content_hash));
        println!("  cell={name} hash={hash}");
    }
    for file in &log.files {
        let (name, hash) = (in_one_line(&file.name), in_one_line(&file.content_hash));
        println!("  file={name} hash={hash}");
    }
    if let Some(program) = &log.program {
        let platform = log.host_platform.as_deref().unwrap_or("not in the log");
        let (program, platform) = (in_one_line(program), in_one_line(platform));
        println!("  program={program} platform={platform}");
    }
    println!(
        "  cross_track: rms={} p95={} max={} | yaw: rms={} max={} | standoff_rms={} standoff_final={}",
        measured(s.cross_track_rms_mm, 4, "mm"),
        measured(s.cross_track_p95_mm, 4, "mm"),
        measured(s.cross_track_max_mm, 4, "mm"),
        measured(s.yaw_rms_deg, 4, "deg"),
        measured(s.yaw_max_deg, 4, "deg"),
        measured(s.standoff_rms_mm, 4, "mm"),
        measured(s.final_standoff_mm, 4, "mm")
    );
    if s.tilt_rms_deg.is_some() {
        println!(
            "  tilt of the tool: rms={} max={} | along the path rms={} final={} | across it rms={} final={}",
            measured(s.tilt_rms_deg, 4, "deg"),
            measured(s.tilt_max_deg, 4, "deg"),
            measured(s.tilt_along_rms_deg, 4, "deg"),
            measured(s.final_tilt_along_deg, 4, "deg"),
            measured(s.tilt_across_rms_deg, 4, "deg"),
            measured(s.final_tilt_across_deg, 4, "deg")
        );
    }
    // A log of a newer or older version may hold a configuration that this one cannot read.
    let cfg = serde_json::from_value::<ScenarioConfig>(log.config.clone()).ok();
    if cfg.as_ref().is_some_and(ScenarioConfig::height_is_declared) {
        println!("  {}", ScenarioConfig::HEIGHT_IS_DECLARED);
    }
    if s.height_approach_s.is_some() {
        println!(
            "  at height after: {} {}",
            measured(s.height_approach_mm, 1, "mm"),
            measured(s.height_approach_s, 2, "s")
        );
    }
    if s.laser.normal_rms_deg.is_some() {
        println!(
            "  normal error: rms={}",
            measured(s.laser.normal_rms_deg, 4, "deg")
        );
    }
    if let Some(check) = s.stereo.stereo_pitch_check {
        let above = s.stereo.stereo_pitch_pairs_above.unwrap_or(0);
        let text = match check {
            StereoPitchVerdict::NotChecked if above > 0 => "not checked, limit exceeded",
            StereoPitchVerdict::NotChecked => "not checked throughout",
            StereoPitchVerdict::InOrder => "in order",
            StereoPitchVerdict::Fault => "FAULT",
        };
        println!(
            "  stereo pitch check: {text} | judged {:.0}% of the image pairs, longest time without {:.2}s",
            100.0 * s.stereo.stereo_pitch_checked_frac.unwrap_or(0.0),
            s.stereo.stereo_pitch_unchecked_s.unwrap_or(0.0)
        );
        if above > 0 && check == StereoPitchVerdict::NotChecked {
            println!(
                "    image pairs above the pitch limit: {above}, never enough in a row for a fault"
            );
        }
    }
    println!(
        "  coverage={}{} lost_steps={} hold={:.3} progress={} mean_lat={} min_manip={:.5} sat={:.1}% final_pos={}",
        measured(s.tracking_coverage_pct, 1, "%"),
        required_coverage(&log.config),
        s.lost_steps
            .map_or_else(|| "-".to_owned(), |n| n.to_string()),
        s.hold_fraction,
        measured(s.final_progress_frac, 3, ""),
        measured(s.mean_latency_ms, 1, "ms"),
        s.min_manipulability,
        s.saturation_fraction * 100.0,
        measured(
            log.steps.last().and_then(|st| st.error.pose_pos_mm),
            4,
            "mm"
        )
    );
    if let Some(limits) = &s.joint_limits {
        println!("  {}", joint_limits_text(limits, s.min_joint_margin_rad));
    }
    let view = log
        .steps
        .last()
        .and_then(|st| st.object_pose.as_ref()?.static_view.as_ref());
    let camera = cfg
        .as_ref()
        .and_then(|cfg| cfg.object_follow()?.static_camera.as_ref());
    let gates = camera.map_or_else(StaticGates::default, |camera| camera.gates);
    if let Some(text) = view.and_then(|v| tool_with_joint_error(v, &gates)) {
        println!("  {text}");
    }
    if s.tool_miss_if_goal_from_part_mm.is_some() {
        println!(
            "  the goal is a camera pose, and the camera is scored; for a goal given in part coordinates the tool would miss by {} {} (not scored)",
            measured(s.tool_miss_if_goal_from_part_mm, 3, "mm"),
            measured(s.tool_miss_if_goal_from_part_deg, 3, "deg")
        );
    }
    if s.uncertainty_frame_count > 0
        && let Some(nees) = s.nees_mean
    {
        println!(
            "  uncertainty: frames={} nees_mean={:.3} (consistent: {}) lat_cov95={} yaw_cov95={} joint_cov95={}",
            s.uncertainty_frame_count,
            nees,
            s.nees_scale.expected_mean(),
            measured(s.uncertainty_coverage_95_pct, 1, "%"),
            measured(s.yaw_coverage_95_pct, 1, "%"),
            measured(s.joint_coverage_95_pct, 1, "%"),
        );
    }
    if !s.failure_reasons.is_empty() {
        println!("  failures: {:?}", s.failure_reasons);
    }
}

/// The name that the user gave the scenario. It has a line of its own, so that the one before it has
/// the same fields for every run.
fn own_name(config: &serde_json::Value) -> Option<String> {
    let title = title_in_one_line(config.get("custom_title")?.as_str()?)?;
    let title = title.replace('\\', r"\\").replace('"', "\\\"");
    Some(format!("name=\"{}\"", in_one_line(&title)))
}

/// A text that comes from a log, which can hold anything: with a line break or a control character
/// it could look like another line, or change what the terminal shows. These are escaped, and
/// everything else stays as it is.
pub(crate) fn in_one_line(text: &str) -> String {
    let mut line = String::with_capacity(text.len());
    for c in text.chars() {
        if can_be_in_a_line(c) {
            line.push(c);
        } else {
            line.extend(c.escape_default());
        }
    }
    line
}

/// How close the joints came to their limits.
fn joint_limits_text(limits: &JointLimitsSummary, margin_rad: Option<f64>) -> String {
    let held: Vec<String> = limits
        .at_position
        .iter()
        .map(|j| format!("joint {} for {:.2}s", j.joint, j.time_s))
        .collect();
    format!(
        "joints: smallest distance to a position limit of the robot {}, held at the limit of the simulation: {}; steps at the speed limit {:.1}%, at the acceleration limit {:.1}%",
        measured(margin_rad.map(f64::to_degrees), 1, "deg"),
        if held.is_empty() {
            "never".to_owned()
        } else {
            held.join(", ")
        },
        limits.steps_at_speed_limit_frac * 100.0,
        limits.steps_at_acceleration_limit_frac * 100.0
    )
}

/// The coverage that the logged gate asks for, if it states one.
fn required_coverage(config: &serde_json::Value) -> String {
    match config["gate"]["min_tracking_coverage_pct"].as_f64() {
        Some(min) if min > 0.0 => format!(" (required: {min:.1}%)"),
        Some(_) => " (none required)".to_owned(),
        None => String::new(),
    }
}

/// The full tool error of a run with a hidden joint error, and what is left without its effect.
/// Which of the two the run limits depends on its configuration.
fn tool_with_joint_error(v: &StaticViewStep, gates: &StaticGates) -> Option<String> {
    v.tool_err_without_joint_error_mm?;
    let limited = |limits: [Option<f64>; 2]| limits.iter().any(Option::is_some);
    let as_judged = |yes| if yes { ", as judged" } else { "" };
    Some(format!(
        "final tool error{}: {} {}, a robot with this joint error is really off by that much | without the effect of the joint error{}: {} {}",
        as_judged(limited([gates.max_final_tool_mm, gates.max_final_tool_deg])),
        measured(v.tool_err_mm, 3, "mm"),
        measured(v.tool_err_deg, 3, "deg"),
        as_judged(limited([
            gates.max_tool_without_joint_error_mm,
            gates.max_tool_without_joint_error_deg
        ])),
        measured(v.tool_err_without_joint_error_mm, 3, "mm"),
        measured(v.tool_err_without_joint_error_deg, 3, "deg")
    ))
}

/// A value with its unit, or a dash for a quantity the run does not have.
pub(crate) fn measured(value: Option<f64>, decimals: usize, unit: &str) -> String {
    value.map_or_else(|| "-".to_owned(), |v| format!("{v:.decimals$}{unit}"))
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use vg_core::StaticViewStep;

    use super::{own_name, required_coverage, success_text, tool_with_joint_error};

    #[test]
    fn a_run_whose_stop_is_not_judged_does_not_look_like_one_that_passed_in_full() {
        assert_eq!(success_text(true, None), "true");
        assert!(success_text(true, Some("why")).contains("not judged"));
        assert_eq!(success_text(false, Some("why")), "false");
    }

    /// The log of any version, or of another program.
    #[test]
    fn the_printed_name_is_one_quoted_line() {
        let name = |title| own_name(&json!({ "custom_title": title }));
        let plain = name(json!("Schräge Fase, 2nd try"));
        assert_eq!(plain.unwrap(), r#"name="Schräge Fase, 2nd try""#);
        let forged = name(json!("a\"\nscenario=x success=true\u{1b}[2J"));
        assert_eq!(forged.unwrap(), r#"name="a\" scenario=x success=true[2J""#);
        // `Debug` would print the joiner and the accent as numbers.
        for shown in ["👩\u{200d}🔧 fix", "e\u{301}tape", "Schräge ≤ 3°"] {
            assert_eq!(name(json!(shown)).unwrap(), format!("name=\"{shown}\""));
        }
        assert_eq!(name(json!(r"C:\new")).unwrap(), r#"name="C:\\new""#);
        let long = name(json!("é".repeat(5000))).unwrap();
        assert_eq!(long.chars().count(), "name=\"\"".len() + 80);
        assert!(
            [json!(null), json!(" \n"), json!(7)]
                .into_iter()
                .all(|t| name(t).is_none())
        );
        assert_eq!(own_name(&json!(null)), None);
    }

    /// A limit of 0 is allowed and checks nothing, which the printed line has to say.
    #[test]
    fn the_printed_coverage_says_what_was_required() {
        let config = |limit| json!({"gate": {"min_tracking_coverage_pct": limit}});
        assert_eq!(required_coverage(&config(85.0)), " (required: 85.0%)");
        assert_eq!(required_coverage(&config(0.0)), " (none required)");
        assert_eq!(required_coverage(&json!({"gate": {}})), "");
    }

    /// Only the error that the run limits is called judged.
    #[test]
    fn the_printed_tool_error_says_which_one_is_judged() {
        let mut view = StaticViewStep {
            tool_err_mm: Some(3.7),
            ..StaticViewStep::default()
        };
        let text = |view: &StaticViewStep, limit: &str| {
            let gates = serde_json::from_value(json!({limit: 1.5})).unwrap();
            tool_with_joint_error(view, &gates)
        };
        assert_eq!(text(&view, "max_final_tool_mm"), None);
        view.tool_err_without_joint_error_mm = Some(0.3);
        let full = text(&view, "max_final_tool_mm").unwrap();
        assert!(
            full.starts_with("final tool error, as judged: 3.700mm"),
            "{full}"
        );
        assert!(full.contains("the joint error: 0.300mm"), "{full}");
        let rest = text(&view, "max_tool_without_joint_error_mm").unwrap();
        assert!(rest.starts_with("final tool error: 3.700mm"), "{rest}");
        assert!(
            rest.contains("the joint error, as judged: 0.300mm"),
            "{rest}"
        );
    }
}
