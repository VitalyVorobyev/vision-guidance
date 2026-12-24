def sub(p,*prs):
    s=open(p).read()
    for a,b in prs:
        assert s.count(a)==1,(p,s.count(a),a[:90]); s=s.replace(a,b)
    open(p,'w').write(s)
V='crates/vg-perception/src/object_pose/verify.rs'
sub(V,("/// Dense check of a solved pose.\nstruct CheckedEdges","""/// DIAGNOSIS ONLY
pub static NP_TRUTH: std::sync::Mutex<Option<(u64, Isometry3<f64>, Vec<Isometry3<f64>>, Isometry3<f64>)>> = std::sync::Mutex::new(None);

fn np_hist(img: &Image<u8>, cam: &Cam, model: &ObjectModel, pose: &Isometry3<f64>, cfg: &ObjectTrackerConfig) -> (usize, [usize; 17]) {
    let dense = ObjectTrackerConfig { sample_spacing_px: cfg.verify_spacing_px, max_samples: 4000, ..*cfg };
    let (samples, _, _) = visible_samples_masked(model, cam, pose, &dense, None);
    let mut h = [0usize; 17];
    let mut n = 0;
    for smp in &samples {
        let xc = pose.transform_vector(&smp.x_obj) + pose.translation.vector;
        let tc = pose.transform_vector(&smp.tangent_obj);
        let Some((u, normal)) = image_normal(cam, &xc, &tc) else { continue };
        if !cam.inside(u, 3.0) { continue; }
        n += 1;
        let bright_c = smp.bright_obj.map(|b| pose.transform_vector(&b));
        let polarity = expected_polarity(cam, &xc, bright_c, u, normal);
        let c = with_polarity(search_normal(img, u, normal, 4.0, cfg.min_gradient), polarity);
        let d = c.iter().map(|c| c.0.abs()).fold(f64::INFINITY, f64::min);
        h[if d < 4.0 { (d * 4.0) as usize } else { 16 }] += 1;
    }
    (n, h)
}

/// Dense check of a solved pose.
struct CheckedEdges"""),
("        (0..by_height.len())\n            .filter(|&k| cost(k) <=","""        match std::env::var("NP_STARTS").as_deref() {
            Ok("each") => return by_height.iter().map(|h| h.1).collect(),
            Ok("third") => return (0..by_height.len()).filter(|&k| k % 3 == 0 || (cost(k) <= cost(k.wrapping_sub(1)) && cost(k) <= cost(k + 1))).map(|k| by_height[k].1).collect(),
            _ => {}
        }
        (0..by_height.len())
            .filter(|&k| cost(k) <="""),
("    let Some((mut best, best_misses)) = refined.first().cloned() else {","""    if std::env::var_os("NP_DUMP").is_some() && let Some((seed, t, sy, wc)) = NP_TRUTH.lock().unwrap().as_ref() {
        let off = |a: &Isometry3<f64>, p: &Isometry3<f64>| sy.iter().map(|s| { let d = (a * s).inverse() * p; (d.translation.vector.norm() * 1e3, d.rotation.angle().to_degrees()) }).min_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
        for (k, (o, m)) in refined.iter().enumerate() {
            let p = &o.camera_se3_object;
            let (mm, deg) = off(t, p);
            let (amm, adeg) = off(p, &refined[0].0.camera_se3_object);
            let dz = (wc.rotation * (p.translation.vector - t.translation.vector)).z * 1e3;
            let (n, h) = np_hist(img, cam, model, p, cfg);
            println!("NP {seed} {k} {mm:.3} {deg:.3} {dz:.3} {amm:.3} {adeg:.3} {m} {n} {:.3} {:.3} {:.3} {:?} H {}", o.inlier_ratio, o.residual_px, o.in_view_ratio, o.state, h.map(|x| x.to_string()).join(","));
        }
        let (n, h) = np_hist(img, cam, model, t, cfg);
        println!("NPT {seed} {n} H {}", h.map(|x| x.to_string()).join(","));
    }
    let Some((mut best, best_misses)) = refined.first().cloned() else {"""))
sub('crates/vg-perception/src/object_pose/mod.rs',("pub use verify::{","pub use verify::{NP_TRUTH, "))
sub('crates/vg-perception/src/lib.rs',("pub use object_pose::{","pub use object_pose::{NP_TRUTH, "))
sub('crates/vg-studies/src/object_follow_study.rs',("        let det = detect_object_pose(","        *vg_perception::NP_TRUTH.lock().unwrap() = Some((seed, cam.inverse() * truth, model.symmetry_transforms().to_vec(), cam));\n        let det = detect_object_pose("))
