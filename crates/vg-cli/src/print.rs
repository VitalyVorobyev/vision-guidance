//! Plain-text run summaries printed by `run`, `compare`, `replay` and `replay-dataset`.

use vg_core::ExperimentLog;
use vg_eval::PoseReachReport;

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
    if let Some(d) = &r.detection.first {
        println!(
            "  first part-pose measurement: err={:.3}mm / yaw {:.3}deg / tilt {:.3}deg (over the run: rms {:.3}mm / {:.3}deg / {:.3}deg, n={})",
            d.pos_err_mm,
            d.yaw_err_deg,
            d.tilt_err_deg,
            r.detection.pos_err_rms_mm,
            r.detection.yaw_err_rms_deg,
            r.detection.tilt_err_rms_deg,
            r.detection.count
        );
    }
}

/// Summary lines of one experiment log.
pub fn print_summary(log: &ExperimentLog) {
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
