//! The memory that a run can need is known before it starts.

use vg_core::StereoRigMode;
use vg_eval::{
    CapturedEihFrame, RunOptions, ScenarioConfig, ScenarioId, run_memory, run_object_follow_with,
    run_scenario_with, scenario_workcell,
};
use vg_sim::RayCache;

/// Rays of all cameras that a run or a view of it can use (bytes).
fn rays_of_all_cameras(cfg: &ScenarioConfig) -> usize {
    let cell = scenario_workcell(cfg.own_cell().unwrap(), cfg).unwrap();
    let set = cell.true_calibration().inner();
    let pairs = [&set.wrist_stereo, &set.external_stereo].map(|rig| rig.as_ref().unwrap());
    let cameras = [set.wrist_camera().unwrap(), set.external_camera().unwrap()]
        .into_iter()
        .chain(pairs.into_iter().flat_map(|rig| [&rig.left, &rig.right]));
    let held = cameras.map(|camera| {
        let rays = RayCache::build(&camera.params, camera.resolution).unwrap();
        if cfg.object_follow().is_some() {
            let _ = rays.subpixel_rays(2);
        }
        rays.heap_bytes()
    });
    held.sum()
}

#[test]
fn no_run_keeps_more_images_and_rays_than_the_bound() {
    use ScenarioId as Id;
    for (id, rig) in [
        (Id::E4EyeInHandContourFollow, StereoRigMode::Mono),
        (Id::E4EyeInHandContourFollow, StereoRigMode::WristStereo),
        (Id::E4EyeInHandContourFollow, StereoRigMode::CeilingStereo),
        (Id::G1PoseReachNominal, StereoRigMode::Mono),
        (Id::G1PoseReachNominal, StereoRigMode::WristStereo),
        (Id::G1PoseReachNominal, StereoRigMode::CeilingStereo),
        (Id::E5TiltedPlaneLaser, StereoRigMode::Mono),
        (Id::E0PbvsConverge, StereoRigMode::Mono),
        (Id::G7DomeConveyorWobble, StereoRigMode::Mono),
        (Id::G8StaticGuide, StereoRigMode::Mono),
    ] {
        let mut cfg = ScenarioConfig::preset(id);
        cfg.stereo_rig = rig;
        cfg.duration_s = 0.5;
        let bound = run_memory(cfg.own_cell().unwrap(), &cfg).unwrap();

        let mut kept: Vec<CapturedEihFrame> = Vec::new();
        let opts = RunOptions::with_frame_sink(&mut kept);
        if cfg.object_follow().is_some() {
            run_object_follow_with(cfg.own_cell().unwrap(), &cfg, opts).unwrap();
        } else {
            run_scenario_with(cfg.own_cell().unwrap(), &cfg, opts).unwrap();
        }
        let images: usize = kept.iter().map(|f| f.image.data().len()).sum();
        assert!(
            images as u64 <= bound.images,
            "{id:?} {rig:?}: {images} {bound:?}"
        );
        let one = kept.first().map_or(0, |f| f.image.data().len()) as u64;
        assert!(
            bound.images <= images as u64 + one,
            "{id:?} {rig:?}: {images} {bound:?}"
        );
        assert_eq!(
            rays_of_all_cameras(&cfg) as u64,
            bound.rays,
            "{id:?} {rig:?}"
        );
    }
}
