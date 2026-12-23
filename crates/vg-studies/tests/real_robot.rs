//! Tier R on the committed DS8 subset: the numbers in `docs/dev/results/real-robot.md` must
//! reproduce, including the gates that fail.

use std::path::Path;

use vg_studies::run_real_robot_eval;

#[track_caller]
fn close(what: &str, got: f64, want: f64, rel: f64) {
    assert!(
        (got - want).abs() <= rel * want,
        "{what}: {got} instead of {want}"
    );
}

#[test]
fn the_ds8_subset_reproduces_its_documented_result() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/real/ds8");
    let r = run_real_robot_eval(&dir).unwrap();
    assert_eq!(r.images.len(), 15);
    let n = r.images.len() as f64;
    let mean = |f: fn(&vg_studies::real_robot::RealImageResult) -> f64| {
        r.images.iter().map(f).sum::<f64>() / n
    };
    close("A", mean(|i| i.perception_rms_px), 0.1544, 0.02);
    close("B", mean(|i| i.robot_chain_rms_px), 1.3301, 0.001);
    let stereo = r.stereo.as_ref().unwrap();
    close("grid", stereo.grid_rms_mm, 2.4961, 0.001);
    close("epipolar", stereo.epipolar_median_px, 0.1624, 0.001);
    close("D1", r.nees_marginal, 0.002788, 0.02);
    close("D2", r.nees_joint, 0.09852, 0.02);
    // The robot's error as the second moment of its corrections, beside the gate's value.
    close(
        "D2 with the robot's corrections",
        r.nees_robot_corrections.unwrap(),
        0.11588,
        0.02,
    );
    close(
        "D2 with the size of the robot's corrections",
        r.nees_robot_corrections_size.unwrap(),
        0.10182,
        0.02,
    );
    // Everything is stated under the assumption that k3 is exact.
    assert_eq!(r.taken_as_exact, ["wrist_camera.k3"]);
    let verdicts: Vec<(&str, bool)> = r.gates.iter().map(|g| (g.id.as_str(), g.pass)).collect();
    assert_eq!(
        verdicts,
        [
            ("R1", true),
            ("R2", true),
            ("R3", true),
            ("R4", false),
            ("R5", false)
        ]
    );
}
