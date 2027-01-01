//! G1 acceptance tests: pose reach relative to a detected part, one guidance law per run.
//!
//! Gates are frozen from measured values (see `docs/dev/status.md`, section G1) with
//! margins. Where a law misses the declared 1.0 mm / 0.5 deg tolerance under a condition,
//! the test asserts the miss: it is a result, not a defect to tune away.

use vg_control::GuidanceLawKind;
use vg_core::{CalibrationBridge, DeterministicRng, FidelityTier, Pose2D};
use vg_eval::{
    LawVariant, PoseReachOutcome, PoseReachReport, PoseReachSpec, ScenarioConfig, ScenarioId,
    run_pose_reach, run_pose_reach_monte_carlo, sample_draw,
};
use vg_perception::measure_part_pose;
use vg_sim::{
    Cell, RayCache, RenderConfig, SceneShapeSpec, Workcell, project_target_points_with_calib,
    render_planar_image,
};

fn run(id: ScenarioId, law: GuidanceLawKind, use_estimator: bool) -> PoseReachOutcome {
    let mut cfg = ScenarioConfig::preset(id);
    let spec = cfg.pose_reach_mut().expect("G1 preset");
    spec.law = law;
    spec.use_estimator = use_estimator;
    run_pose_reach(&cfg).expect("pose-reach run")
}

#[track_caller]
fn assert_reached(o: &PoseReachOutcome, max_pos_mm: f64, max_rot_deg: f64) {
    let m = &o.report.metrics;
    assert!(
        m.final_pos_err_mm <= max_pos_mm && m.final_rot_err_deg <= max_rot_deg,
        "{:?} (estimator {}): final {:.3} mm / {:.3} deg exceeds gate {max_pos_mm} mm / {max_rot_deg} deg",
        o.report.law,
        o.report.estimator_applied,
        m.final_pos_err_mm,
        m.final_rot_err_deg
    );
    assert!(m.success, "{:?}: {:?}", o.report.law, m.failure_reasons);
    assert!(o.log.summary.success);
    assert!(m.time_to_converge_s.is_some());
    assert!(!m.stopped && !m.fov_exit);
    assert_eq!(m.lost_frames, 0);
    assert_eq!(m.singularity_guard_steps, 0);
}

#[test]
fn g1_tier_a_reference_every_law_against_its_gate() {
    let id = ScenarioId::G1PoseReachReference;
    assert_eq!(
        ScenarioConfig::preset(id).fidelity(),
        FidelityTier::Analytical
    );

    // Measured (seed 701): look-then-move 0.061 mm, PBVS 0.002 mm.
    assert_reached(&run(id, GuidanceLawKind::LookThenMove, false), 0.25, 0.25);
    assert_reached(&run(id, GuidanceLawKind::Pbvs, false), 0.10, 0.10);
    // With the target pose filter every closed-loop law reaches 0.002 mm.
    for law in [
        GuidanceLawKind::Pbvs,
        GuidanceLawKind::Ibvs,
        GuidanceLawKind::Hybrid25d,
    ] {
        let o = run(id, law, true);
        assert!(o.report.estimator_applied);
        assert_reached(&o, 0.10, 0.10);
    }

    // Without the filter the image-space laws are noise-limited on independently noisy
    // points (0.15 px): measured 0.918 mm (IBVS) and 1.004 mm (hybrid) at this seed, i.e. at
    // the edge of the 1.0 mm tolerance. The gate bounds the noise floor; it does not claim
    // the tolerance is met.
    for (law, max_pos_mm) in [
        (GuidanceLawKind::Ibvs, 3.0),
        (GuidanceLawKind::Hybrid25d, 3.5),
    ] {
        let o = run(id, law, false);
        let m = &o.report.metrics;
        assert!(
            m.final_pos_err_mm <= max_pos_mm && m.final_rot_err_deg <= 0.8,
            "{law:?}: {:.3} mm / {:.3} deg",
            m.final_pos_err_mm,
            m.final_rot_err_deg
        );
        assert!(!m.stopped && !m.fov_exit);
    }
}

#[test]
fn g1_tier_b_nominal_every_law_reaches_the_pose_from_a_detected_part() {
    let id = ScenarioId::G1PoseReachNominal;
    assert_eq!(
        ScenarioConfig::preset(id).fidelity(),
        FidelityTier::SyntheticImage
    );
    // Measured (seed 702): look-then-move 0.018 mm, PBVS 0.025 mm, IBVS and hybrid 0.145 mm;
    // orientation <= 0.023 deg; time to converge 1.61-1.77 s.
    for (law, max_pos_mm) in [
        (GuidanceLawKind::LookThenMove, 0.15),
        (GuidanceLawKind::Pbvs, 0.10),
        (GuidanceLawKind::Ibvs, 0.40),
        (GuidanceLawKind::Hybrid25d, 0.40),
    ] {
        let o = run(id, law, false);
        assert_reached(&o, max_pos_mm, 0.10);
        let m = &o.report.metrics;
        assert!(m.time_to_converge_s.unwrap() <= 2.5);
        assert!(m.path_length_mm > 0.9 * m.start_distance_mm);
        // The part pose came from images: one measurement per frame, scored against truth.
        let d = o.report.detection.as_ref().unwrap();
        assert_eq!(d.count, m.total_frames);
        assert!(
            d.pos_err_max_mm <= 0.20 && d.yaw_err_max_deg <= 0.15,
            "part-pose measurement error max {:.3} mm / {:.3} deg",
            d.pos_err_max_mm,
            d.yaw_err_max_deg
        );
    }
}

#[test]
fn g1_hand_eye_mismatch_separates_image_space_laws_from_pose_based_ones() {
    let id = ScenarioId::G1PoseReachCalibMismatch;
    let m = ScenarioConfig::preset(id).calibration_mismatch;
    assert_eq!(
        (m.eih_dx_mm, m.eih_dy_mm, m.eih_dz_mm, m.eih_dyaw_deg),
        (2.0, -1.5, 3.0, 1.0)
    );

    // IBVS and the hybrid law servo the apparent size of the part and reach the pose:
    // measured 0.147 mm.
    assert_reached(&run(id, GuidanceLawKind::Ibvs, false), 0.40, 0.10);
    assert_reached(&run(id, GuidanceLawKind::Hybrid25d, false), 0.40, 0.10);

    // Laws that place the nominal-size part on the assumed table plane inherit the 3 mm
    // stand-off error of the hand-eye transform: measured 3.000 mm (PBVS), 3.077 mm
    // (look-then-move, which also keeps the lateral error of its single look), and
    // 3.000 mm for IBVS fed through the target pose filter, which re-projects that pose.
    for (law, est, lo, hi) in [
        (GuidanceLawKind::Pbvs, false, 2.7, 3.3),
        (GuidanceLawKind::LookThenMove, false, 2.7, 3.8),
        (GuidanceLawKind::Ibvs, true, 2.7, 3.3),
    ] {
        let o = run(id, law, est);
        let m = &o.report.metrics;
        assert!(
            (lo..=hi).contains(&m.final_pos_err_mm),
            "{law:?} est={est}: final {:.3} mm outside [{lo}, {hi}]",
            m.final_pos_err_mm
        );
        assert!(!m.success && m.time_to_converge_s.is_none());
        assert!(!o.log.summary.success);
        assert!(!m.stopped, "the miss is a bias, not a loss of the part");
    }
}

#[test]
fn g1_latency_is_tolerated_and_the_filter_removes_its_effect_on_the_transient() {
    let id = ScenarioId::G1PoseReachLatency;
    let raw = run(id, GuidanceLawKind::Hybrid25d, false);
    let filtered = run(id, GuidanceLawKind::Hybrid25d, true);
    let pbvs = run(id, GuidanceLawKind::Pbvs, false);
    assert_reached(&raw, 0.40, 0.10);
    assert_reached(&filtered, 0.10, 0.10);
    assert_reached(&pbvs, 0.10, 0.10);

    // Measurements are ~118 ms old. Acting on stale image features raises the peak speed
    // (measured 140.8 mm/s raw vs 121.9 mm/s filtered; PBVS, which associates each
    // measurement with the camera pose at exposure, 112.9 mm/s).
    let (r, f, p) = (
        raw.report.metrics.peak_speed_mm_s,
        filtered.report.metrics.peak_speed_mm_s,
        pbvs.report.metrics.peak_speed_mm_s,
    );
    assert!(r > f + 5.0, "raw peak {r:.1} vs filtered {f:.1} mm/s");
    assert!(f < p + 20.0, "filtered peak {f:.1} vs PBVS {p:.1} mm/s");
    let mean_age = raw.log.summary.mean_latency_ms.unwrap();
    assert!(mean_age > 100.0, "mean observation age {mean_age:.1} ms");
}

#[test]
fn g1_same_seed_reproduces_exactly_and_all_laws_share_the_draw() {
    for id in [
        ScenarioId::G1PoseReachReference,
        ScenarioId::G1PoseReachNominal,
    ] {
        let a = run(id, GuidanceLawKind::Ibvs, false);
        let b = run(id, GuidanceLawKind::Ibvs, false);
        assert_eq!(a.report.draw, b.report.draw);
        assert_eq!(a.report.metrics, b.report.metrics);
        assert_eq!(a.report.detection, b.report.detection);
        assert_eq!(a.log.steps.len(), b.log.steps.len());
        for (sa, sb) in a.log.steps.iter().zip(&b.log.steps) {
            for (qa, qb) in sa.q.iter().zip(&sb.q) {
                assert_eq!(qa.to_bits(), qb.to_bits());
            }
            assert_eq!(
                sa.error.pose_pos_mm.unwrap().to_bits(),
                sb.error.pose_pos_mm.unwrap().to_bits()
            );
        }

        // A different law at the same seed starts from the identical conditions.
        let c = run(id, GuidanceLawKind::LookThenMove, false);
        assert_eq!(a.report.draw, c.report.draw);
        assert_eq!(
            a.log.steps[0].error.pose_pos_mm.unwrap().to_bits(),
            c.log.steps[0].error.pose_pos_mm.unwrap().to_bits()
        );
        let first = |r: &PoseReachReport| r.detection.as_ref().unwrap().first.clone();
        assert_eq!(first(&a.report), first(&c.report));

        // Another seed gives another draw.
        let mut cfg = ScenarioConfig::preset(id);
        cfg.seed += 1;
        let d = run_pose_reach(&cfg).unwrap();
        assert_ne!(
            a.report.draw.part_pose_mm_deg,
            d.report.draw.part_pose_mm_deg
        );
    }
}

/// Tier B part-pose measurement against truth over the declared part-pose and start-pose
/// boxes (first image of 24 seeded draws; no calibration error).
///
/// Stated tolerance: 0.15 mm position, 0.15 deg yaw, 0.3 px on the model-point features.
#[test]
fn g1_tier_b_part_pose_measurement_is_within_tolerance_across_the_pose_box() {
    let spec = PoseReachSpec::default();
    let cell = Workcell::nominal(Cell::built_in()).unwrap();
    let eih = cell.true_calibration().inner().wrist_camera().unwrap();
    let cache = RayCache::build(&eih.params, eih.resolution).unwrap();
    let cam_model = CalibrationBridge::to_calib_camera(&eih.params).unwrap();
    let scene = SceneShapeSpec::single(spec.part.shape());
    let model = spec.part.model();
    let world_se3_table = cell.true_calibration().inner().world_se3_table().unwrap();

    let (mut max_pos, mut max_yaw, mut max_px) = (0.0_f64, 0.0_f64, 0.0_f64);
    let (mut min_x, mut max_x, mut min_yaw, mut max_yaw_true) =
        (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for seed in 0..24_u64 {
        let draw = sample_draw(&spec, 9000 + seed, &cell).unwrap();
        let [x, y, yaw] = draw.part_pose_mm_deg;
        min_x = min_x.min(x);
        max_x = max_x.max(x);
        min_yaw = min_yaw.min(yaw);
        max_yaw_true = max_yaw_true.max(yaw);
        let world_se3_part = world_se3_table * Pose2D::from_mm_deg(x, y, yaw).to_isometry();
        let poses = cell.resolve_true_poses(&draw.initial_q);
        let mut rng = DeterministicRng::new(seed);
        let image = render_planar_image(
            &cache,
            cell.render_context(),
            &poses.world_se3_cam_eih,
            &world_se3_part,
            &scene,
            &RenderConfig::default(),
            &mut rng,
        );
        let assumed_cam = cell.assumed_world_se3_cam_eih(&draw.initial_q);
        let m = measure_part_pose(
            &image,
            &model,
            cell.assumed_calibration(),
            &assumed_cam,
            &spec.perception,
        )
        .unwrap_or_else(|e| panic!("seed {seed}: {e}"));

        let pos_err = (m.table_pose_mm_deg[0] - x).hypot(m.table_pose_mm_deg[1] - y);
        let yaw_err = (m.table_pose_mm_deg[2] - yaw).abs();
        max_pos = max_pos.max(pos_err);
        max_yaw = max_yaw.max(yaw_err);
        assert!(
            (m.scale - 1.0).abs() < 0.003,
            "seed {seed}: scale {}",
            m.scale
        );
        assert!(m.runner_up_rms_mm > 5.0 * m.residual_rms_mm);

        let truth_px = project_target_points_with_calib(
            &cam_model,
            eih.resolution,
            &poses.world_se3_cam_eih,
            &world_se3_part,
            &model.feature_points_m,
            0.0,
        )
        .expect("part in view at the drawn start pose");
        for (a, b) in m.feature_pixels.iter().zip(&truth_px) {
            max_px = max_px.max((a[0] - b[0]).hypot(a[1] - b[1]));
        }
    }
    println!(
        "part-pose measurement over 24 draws: max {max_pos:.4} mm, {max_yaw:.4} deg, {max_px:.4} px"
    );
    assert!(max_pos <= 0.15, "max position error {max_pos:.4} mm");
    assert!(max_yaw <= 0.15, "max yaw error {max_yaw:.4} deg");
    assert!(max_px <= 0.30, "max feature error {max_px:.4} px");
    // The draws actually cover the box.
    assert!(max_x - min_x > 40.0 && max_yaw_true - min_yaw > 40.0);
}

#[test]
fn g1_monte_carlo_is_deterministic_and_reports_rates_with_denominators() {
    let cfg = ScenarioConfig::preset(ScenarioId::G1PoseReachReference);
    let variants = LawVariant::all();
    assert_eq!(variants.len(), 7);
    let trials = 20;
    let mut a = run_pose_reach_monte_carlo(&cfg, &variants, trials, 1000).unwrap();
    let mut b = run_pose_reach_monte_carlo(&cfg, &variants, trials, 1000).unwrap();
    assert!(a.wall_time_ms > 0.0);
    a.wall_time_ms = 0.0;
    b.wall_time_ms = 0.0;
    assert_eq!(a, b, "same base seed must give an identical report");

    assert_eq!(a.summary.len(), variants.len());
    assert_eq!(a.records.len(), variants.len() * trials);
    for (row, v) in a.summary.iter().zip(&variants) {
        assert_eq!((row.law, row.use_estimator), (v.law, v.use_estimator));
        assert_eq!(row.trials, trials);
        let recs: Vec<_> = a
            .records
            .iter()
            .filter(|r| r.law == v.law && r.use_estimator == v.use_estimator)
            .collect();
        assert_eq!(recs.len(), trials);
        assert_eq!(row.successes, recs.iter().filter(|r| r.success).count());
        assert!((row.success_rate - row.successes as f64 / trials as f64).abs() < 1e-12);
        assert!(row.final_pos_err_mm.p50 <= row.final_pos_err_mm.p95);
        assert_eq!(
            row.converged,
            recs.iter()
                .filter(|r| r.time_to_converge_s.is_some())
                .count()
        );
    }
    // Trial k has the same conditions for every law.
    for k in 0..trials {
        let recs: Vec<_> = a.records.iter().filter(|r| r.trial == k).collect();
        assert_eq!(recs.len(), variants.len());
        assert!(recs.iter().all(|r| r.seed == 1000 + k as u64
            && r.start_offset_pos_mm == recs[0].start_offset_pos_mm
            && r.part_pose_mm_deg == recs[0].part_pose_mm_deg));
    }

    // Results (tier A, 0.15 px noise): pose-based laws and filtered laws always succeed;
    // unfiltered image-space laws do not reliably meet 1.0 mm (measured 58 % and 28 % over
    // 50 trials).
    let row = |law, est| {
        a.summary
            .iter()
            .find(|r| r.law == law && r.use_estimator == est)
            .unwrap()
    };
    assert_eq!(row(GuidanceLawKind::Pbvs, false).successes, trials);
    assert_eq!(row(GuidanceLawKind::LookThenMove, false).successes, trials);
    assert_eq!(row(GuidanceLawKind::Ibvs, true).successes, trials);
    assert_eq!(row(GuidanceLawKind::Hybrid25d, true).successes, trials);
    assert!(row(GuidanceLawKind::Hybrid25d, false).successes < trials);
    assert!(row(GuidanceLawKind::Ibvs, false).successes < trials);
    assert!(row(GuidanceLawKind::Pbvs, false).final_pos_err_mm.p95 < 0.1);

    // A different base seed gives different trials.
    let c = run_pose_reach_monte_carlo(&cfg, &variants[..1], 3, 2000).unwrap();
    assert_ne!(c.records[0].part_pose_mm_deg, a.records[0].part_pose_mm_deg);
}

#[test]
fn g1_losing_the_part_is_reported_and_stops_closed_loop_laws() {
    // Full-frame dropout from 0.3 s: closed-loop laws hold and then latch a stop; the run
    // is a failure with an explicit reason, never a silent continuation.
    let mut cfg = ScenarioConfig::preset(ScenarioId::G1PoseReachReference);
    cfg.timing.dropout_windows = vec![(0.3, 5.0)];
    cfg.pose_reach_mut().unwrap().law = GuidanceLawKind::Pbvs;
    let o = run_pose_reach(&cfg).unwrap();
    let m = &o.report.metrics;
    assert!(m.stopped && !m.success);
    assert!(m.lost_frames > 100);
    assert!(m.failure_reasons.iter().any(|r| r.contains("safe stop")));

    // Look-then-move already has its single measurement and completes the move.
    cfg.pose_reach_mut().unwrap().law = GuidanceLawKind::LookThenMove;
    let o = run_pose_reach(&cfg).unwrap();
    assert!(o.report.metrics.success && !o.report.metrics.stopped);
    assert!(o.report.metrics.lost_frames > 100);
}

#[test]
fn g1_wide_start_box_exposes_the_basin_of_each_law() {
    // Tier A, 40 trials, base seed 1000 (a prefix of the 200-trial table in status.md).
    let cfg = ScenarioConfig::preset(ScenarioId::G1PoseReachWideStart);
    let report = run_pose_reach_monte_carlo(&cfg, &LawVariant::all(), 40, 1000).unwrap();
    let row = |law, est| {
        report
            .summary
            .iter()
            .find(|r| r.law == law && r.use_estimator == est)
            .unwrap()
    };
    // One look is enough for look-then-move, wherever the start is.
    assert_eq!(row(GuidanceLawKind::LookThenMove, false).successes, 40);
    // The hybrid law neither loses the part nor runs into the singularity guard; with the
    // filter it also meets the tolerance on every trial.
    let hybrid = row(GuidanceLawKind::Hybrid25d, true);
    assert_eq!(hybrid.successes, 40);
    assert_eq!(hybrid.singularity_guard_trials, 0);
    // IBVS from large rotations about the optical axis retreats along it: the part leaves
    // the image, the arm reaches the singularity guard and the law latches a stop.
    let ibvs = row(GuidanceLawKind::Ibvs, false);
    assert!(ibvs.stopped_trials > 0 && ibvs.fov_exit_trials > 0);
    assert!(ibvs.singularity_guard_trials > 0);
    assert!(ibvs.successes < 30);
    // PBVS moves on a straight Cartesian path and can lose the part on the way.
    let pbvs = row(GuidanceLawKind::Pbvs, false);
    assert!(pbvs.successes < 40 && pbvs.successes >= 30);
    assert_eq!(pbvs.stopped_trials, 40 - pbvs.successes);
    // Every failed trial carries a reason.
    assert!(
        report
            .records
            .iter()
            .all(|r| r.success == r.failure.is_none())
    );
}

/// The goal of a pose reach is a camera pose. An image-based law brings the camera there in spite
/// of this hand-eye error, a shift and a yaw; it does not for a tilt. For a goal given in part
/// coordinates the tool would miss by the calibration error, 3.9 mm and 1°, less the 0.33 mm by
/// which the camera itself ends too close to the part. The summary says so and does not score it.
#[test]
fn g1_the_tool_misses_a_goal_in_part_coordinates_by_the_hand_eye_error() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G1PoseReachCalibMismatch);
    for law in GuidanceLawKind::ALL {
        cfg.pose_reach_mut().unwrap().law = law;
        let out = run_pose_reach(&cfg).expect("pose reach");
        let (m, s) = (&out.report.metrics, &out.log.summary);
        let miss_mm = s.tool_miss_if_goal_from_part_mm.unwrap();
        let miss_deg = s.tool_miss_if_goal_from_part_deg.unwrap();
        println!(
            "{law:?}: camera {:.3} mm {:.3} deg, tool {miss_mm:.3} mm {miss_deg:.3} deg",
            m.final_pos_err_mm, m.final_rot_err_deg
        );
        if law == GuidanceLawKind::Ibvs {
            assert!(m.success, "{:?}", m.failure_reasons);
            assert!((miss_mm - 3.67).abs() < 0.05, "{miss_mm}");
            assert!((miss_deg - 1.0).abs() < 0.05, "{miss_deg}");
        }
    }
}
