//! `LIT-009` BoundMPC corridor speed governor on the eye-in-hand contour follower.

use vg_control::BoundMpcConfig;
use vg_eval::{ScenarioConfig, ScenarioId, ShapePreset, run_scenario};

#[test]
fn bound_mpc_improves_corner_tracking_and_passes_gate() {
    let mut nom = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    nom.object_motion = vg_sim::ObjectMotion::Static;
    nom.planar_mut().unwrap().contour.nominal_speed_m_s = 0.065;
    let mut mpc = nom.clone();
    mpc.planar_mut().unwrap().contour.bound_mpc = BoundMpcConfig {
        enabled: true,
        ..BoundMpcConfig::default()
    };

    let nom_log = run_scenario(&nom).unwrap();
    let mpc_log = run_scenario(&mpc).unwrap();
    eprintln!(
        "LIT-009 BoundMPC HighSpeed-Kidney: nom_ct={:.3}mm yaw={:.2}deg vs mpc_ct={:.3}mm yaw={:.2}deg",
        nom_log.summary.cross_track_rms_mm.unwrap(),
        nom_log.summary.yaw_rms_deg.unwrap(),
        mpc_log.summary.cross_track_rms_mm.unwrap(),
        mpc_log.summary.yaw_rms_deg.unwrap(),
    );
    assert!(
        mpc_log.summary.success,
        "BoundMPC E4 failed: {:?}",
        mpc_log.summary.failure_reasons
    );
    assert!(
        mpc_log.summary.cross_track_rms_mm.unwrap() < nom_log.summary.cross_track_rms_mm.unwrap(),
        "BoundMPC should reduce high-speed Kidney CT RMS ({:.3} vs {:.3})",
        mpc_log.summary.cross_track_rms_mm.unwrap(),
        nom_log.summary.cross_track_rms_mm.unwrap()
    );
    assert!(
        mpc_log.summary.yaw_rms_deg.unwrap() < nom_log.summary.yaw_rms_deg.unwrap(),
        "BoundMPC should reduce high-speed Kidney yaw RMS ({:.2} vs {:.2})",
        mpc_log.summary.yaw_rms_deg.unwrap(),
        nom_log.summary.yaw_rms_deg.unwrap()
    );

    let mut bracket_nom = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    bracket_nom.planar_mut().unwrap().shape_preset = ShapePreset::BracketL;
    let mut bracket_mpc = bracket_nom.clone();
    bracket_mpc.planar_mut().unwrap().contour.bound_mpc = BoundMpcConfig {
        enabled: true,
        ..BoundMpcConfig::default()
    };
    let b_nom = run_scenario(&bracket_nom).unwrap();
    let b_mpc = run_scenario(&bracket_mpc).unwrap();
    eprintln!(
        "LIT-009 BoundMPC BracketL: nom_yaw={:.2}deg vs mpc_yaw={:.2}deg",
        b_nom.summary.yaw_rms_deg.unwrap(),
        b_mpc.summary.yaw_rms_deg.unwrap(),
    );
    assert!(
        b_mpc.summary.yaw_rms_deg.unwrap() < 0.75 * b_nom.summary.yaw_rms_deg.unwrap(),
        "BoundMPC should cut BracketL sharp-corner yaw RMS ({:.2} vs {:.2})",
        b_mpc.summary.yaw_rms_deg.unwrap(),
        b_nom.summary.yaw_rms_deg.unwrap()
    );
}
