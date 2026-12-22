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
