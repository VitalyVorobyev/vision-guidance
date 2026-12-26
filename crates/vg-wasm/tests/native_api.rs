//! The demo API must be a faithful window onto the native runner, not a second model.

use vg_control::{DlsConfig, GuidanceLawKind};
use vg_core::FidelityTier;
use vg_eval::golden::ScenarioRun;
use vg_eval::{ScenarioConfig, ScenarioId, run_pose_reach, run_pose_reach_analytical};
use vg_wasm::api::{
    DlsSweepOptions, PoseReachOptions, dls_sweep, guidance_laws, pose_reach_run, pose_reach_trial,
};

#[test]
fn default_options_are_the_reference_preset() {
    let preset = ScenarioConfig::preset(ScenarioId::G1PoseReachReference);
    let cfg = PoseReachOptions::default().to_config().unwrap();
    assert_eq!(
        serde_json::to_value(&cfg).unwrap(),
        serde_json::to_value(&preset).unwrap()
    );
}

#[test]
fn run_matches_run_pose_reach_exactly() {
    for law in GuidanceLawKind::ALL {
        let mut cfg = ScenarioConfig::preset(ScenarioId::G1PoseReachReference);
        cfg.pose_reach_mut().unwrap().law = law;
        let native = run_pose_reach(&cfg).unwrap();
        let demo = pose_reach_run(&PoseReachOptions {
            law,
            ..PoseReachOptions::default()
        })
        .unwrap();
        assert_eq!(demo.pos_err_mm, native.report.pos_err_mm);
        assert_eq!(demo.rot_err_deg, native.report.rot_err_deg);
        assert_eq!(demo.metrics, native.report.metrics);
        assert_eq!(demo.draw, native.report.draw);
        assert_eq!(demo.goal_pixels, native.report.goal_pixels);
        assert_eq!(demo.fidelity, "A");
        // 25 Hz camera over 5 s, every frame usable in this scenario.
        assert_eq!(demo.frames.len(), native.report.metrics.total_frames);
        assert_eq!(demo.frames[0].pixels.len(), demo.goal_pixels.len());

        let trial = pose_reach_trial(&PoseReachOptions {
            law,
            ..PoseReachOptions::default()
        })
        .unwrap();
        assert_eq!(
            trial.final_pos_err_mm,
            native.report.metrics.final_pos_err_mm
        );
        assert_eq!(trial.success, native.report.metrics.success);
    }
}

#[test]
fn the_analytical_runner_gives_the_same_run_or_refuses_the_tier() {
    let hash = |run| {
        ScenarioRun::PoseReach(Box::new(run))
            .golden_hashes()
            .unwrap()
    };
    let refusal = |cfg: &ScenarioConfig| {
        format!(
            "scenario `{}` is tier {}; this runner has only analytical observations (tier A)",
            cfg.id.slug(),
            cfg.fidelity().code()
        )
    };
    let (mut same, mut refused) = (0, 0);
    for id in ScenarioId::all() {
        let mut cfg = ScenarioConfig::preset(id);
        if cfg.pose_reach().is_none() {
            continue;
        }
        let run = run_pose_reach_analytical(&cfg);
        if cfg.fidelity() == FidelityTier::Analytical {
            // The hash covers the whole log and the report, without the wall-clock times.
            assert_eq!(hash(run.unwrap()), hash(run_pose_reach(&cfg).unwrap()));
            same += 1;
        } else {
            assert_eq!(run.unwrap_err().to_string(), refusal(&cfg));
            refused += 1;
        }
        // No preset has these tiers, and a run must not be reported as one of them.
        for tier in [
            FidelityTier::PhysicallyRendered,
            FidelityTier::ReplayedReal,
            FidelityTier::LivePhysical,
        ] {
            cfg.pose_reach_mut().unwrap().fidelity = tier;
            let error = run_pose_reach_analytical(&cfg).unwrap_err().to_string();
            assert_eq!(error, refusal(&cfg));
        }
    }
    assert!(same > 0 && refused > 0, "{same} {refused}");
}

#[test]
fn standoff_error_reproduces_the_calibration_result() {
    // Chapter 5, result 3: with the camera 3 mm closer to the table than believed, the
    // pose-based laws end 3 mm from the goal and the unfiltered image-based laws reach it.
    let run = |law| {
        pose_reach_run(&PoseReachOptions {
            law,
            handeye_error_mm: [0.0, 0.0, 3.0],
            ..PoseReachOptions::default()
        })
        .unwrap()
        .metrics
    };
    let pbvs = run(GuidanceLawKind::Pbvs);
    let ltm = run(GuidanceLawKind::LookThenMove);
    let ibvs = run(GuidanceLawKind::Ibvs);
    let hybrid = run(GuidanceLawKind::Hybrid25d);
    assert!((pbvs.final_pos_err_mm - 3.0).abs() < 0.2, "{pbvs:?}");
    assert!((ltm.final_pos_err_mm - 3.0).abs() < 0.6, "{ltm:?}");
    assert!(!pbvs.success && !ltm.success);
    assert!(ibvs.success, "{ibvs:?}");
    assert!(hybrid.success, "{hybrid:?}");
}

#[test]
fn dls_sweep_uses_the_project_schedule() {
    let opts = DlsSweepOptions::default();
    let sweep = dls_sweep(&opts).unwrap();
    assert_eq!(sweep.manipulability.len(), opts.samples);
    let cfg = DlsConfig::default();
    for (w, l) in sweep.manipulability.iter().zip(&sweep.lambda) {
        assert_eq!(*l, cfg.damping(*w));
    }
    // The sweep ends at the stretched-elbow singularity.
    let first = sweep.manipulability[0];
    let last = *sweep.manipulability.last().unwrap();
    assert!(first > 0.05 && last < 1e-6, "{first} {last}");
    // Away from the singularity the request is met; at it, damping gives it up and keeps
    // the joint rates bounded while the undamped inverse does not.
    let speed = |t: &[f64; 6]| t[2];
    assert!((speed(&sweep.achieved_twist[0]) - opts.twist[2]).abs() < 1e-4);
    let n = opts.samples;
    let near = n - 2;
    assert!(speed(&sweep.achieved_twist[near]) < 0.5 * opts.twist[2]);
    let peak = |r: &[[f64; 6]]| {
        r.iter()
            .flat_map(|v| v.iter())
            .fold(0.0_f64, |a, b| a.max(b.abs()))
    };
    assert!(peak(&sweep.joint_rates) <= sweep.joint_speed_limit[0] + 1e-9);
    assert!(peak(&sweep.undamped_joint_rates) > 10.0 * peak(&sweep.joint_rates));
}

#[test]
fn bad_options_are_rejected() {
    assert!(
        pose_reach_run(&PoseReachOptions {
            duration_s: 1e6,
            ..PoseReachOptions::default()
        })
        .is_err()
    );
    assert!(
        dls_sweep(&DlsSweepOptions {
            samples: 1,
            ..DlsSweepOptions::default()
        })
        .is_err()
    );
    assert_eq!(guidance_laws().len(), 4);
}
