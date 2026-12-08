//! G7: closed-loop following of a moving 3D workpiece on Tier B mesh renders.

use vg_core::{FidelityTier, WorkpieceAssetId};
use vg_eval::object_follow::{ObjectFollowSpec, run_object_follow};
use vg_eval::scenarios::{AcceptanceGate, ScenarioConfig, ScenarioId};
use vg_sim::{Motion6Dof, ObjectMotion};

fn config(motion: Motion6Dof, duration_s: f64) -> ScenarioConfig {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G1PoseReachNominal);
    cfg.pose_reach = None;
    cfg.fidelity = FidelityTier::SyntheticImage;
    cfg.duration_s = duration_s;
    cfg.object_motion = ObjectMotion::Rigid6Dof(motion);
    cfg.timing.camera_fps = 30.0;
    cfg.gate = AcceptanceGate {
        max_cross_track_rms_mm: None,
        max_final_pos_mm: None,
        max_yaw_rms_deg: None,
        max_standoff_rms_mm: None,
        expect_stopped: false,
    };
    cfg
}

#[test]
#[ignore = "probe"]
fn probe_follow() {
    let asset = match std::env::var("VG_ASSET").as_deref() {
        Ok("snow") => WorkpieceAssetId::BeadSnowflake,
        _ => WorkpieceAssetId::DomeFixture,
    };
    let case = std::env::var("VG_CASE").unwrap_or_default();
    let mut motion = Motion6Dof {
        conveyor_vx_mm_s: 15.0,
        turntable_deg_s: 6.0,
        wobble_roll_deg: 4.0,
        wobble_pitch_deg: 4.0,
        heave_amp_mm: 3.0,
        ..Motion6Dof::default()
    };
    let mut occluder = None;
    match case.as_str() {
        "fast" => {
            motion.conveyor_vx_mm_s = 60.0;
            motion.turntable_deg_s = 30.0;
        }
        "turn" => {
            motion.conveyor_vx_mm_s = 0.0;
            motion.turntable_deg_s = 20.0;
            motion.wobble_roll_deg = 8.0;
            motion.wobble_pitch_deg = 8.0;
            motion.heave_amp_mm = 0.0;
        }
        "occl" => {
            occluder = Some(vg_eval::object_follow::FollowOccluder {
                start_s: 3.0,
                end_s: 3.6,
                rect_frac: [0.0, 0.0, 0.6, 1.0],
                dn: 20,
            });
        }
        _ => {}
    }
    let dur: f64 = std::env::var("VG_DUR")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(6.0);
    let cfg = config(motion, dur);
    let spec = ObjectFollowSpec {
        asset,
        occluder,
        follow: vg_control::ObjectFollowConfig {
            feedforward: std::env::var_os("VG_NO_FF").is_none(),
            ..Default::default()
        },
        ..ObjectFollowSpec::default()
    };
    let t = std::time::Instant::now();
    let out = run_object_follow(&cfg, &spec, None).unwrap();
    let r = &out.report;
    eprintln!("wall {:.1} s", t.elapsed().as_secs_f64());
    eprintln!(
        "lock {:?} follow {:?}\nestimate {:?}\nnees {:?} cov {:?} frames {:?} flips {} coast {:.3} fov {} stopped {} fail {:?}",
        r.lock_time_s,
        r.follow,
        r.estimate,
        r.nees_mean,
        r.coverage_95_pct,
        r.frames,
        r.symmetry_flips,
        r.max_coast_s,
        r.fov_exit_steps,
        r.stopped,
        r.failure_reasons
    );
    let every: usize = std::env::var("VG_EVERY")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(25);
    for (i, st) in out.log.steps.iter().enumerate().step_by(every) {
        let op = st.object_pose.as_ref().unwrap();
        eprintln!(
            "t {:.2} {:?} {:?} follow {:.2} mm {:.2} deg est {:?} {:?} upd {:?} cmd {:?}",
            st.sim_time_s,
            st.observation.status,
            op.track_state,
            st.error.pose_pos_mm,
            st.error.pose_rot_deg,
            op.est_pos_err_mm.map(|x| (x * 100.0).round() / 100.0),
            op.est_rot_err_deg.map(|x| (x * 100.0).round() / 100.0),
            op.update,
            st.command.status
        );
        let _ = i;
        if std::env::var_os("VG_CTRL").is_some()
            && let (Some(g), Some(a)) = (op.goal_world_se3_cam, st.assumed_world_se3_cam)
        {
            let e = g.inverse() * a;
            eprintln!(
                "    ctrl view: goal->cam {:?} mm, rot {:.2} deg; cmd joint vel {:?}",
                (e.translation.vector * 1e3)
                    .map(|x| (x * 10.0).round() / 10.0)
                    .as_slice(),
                e.rotation.angle().to_degrees(),
                st.command
                    .joint_vel_rad_s
                    .iter()
                    .map(|x| (x * 1000.0).round() / 1000.0)
                    .collect::<Vec<_>>()
            );
        }
    }
}
