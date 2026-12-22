//! Robot occluders in mesh frames: frames without them are unchanged, the arm and a held
//! plate occlude and shadow the overhead view, independently of the thread count.

use super::*;

fn fnv1a64(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |h, &b| {
        (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
    })
}

/// The external overhead camera of the default workcell (640 × 480) and its true pose.
fn external_camera(wc: &Workcell) -> (CameraParams, Isometry3<f64>) {
    let ext = &wc.true_calibration().inner().external;
    let q = crate::workcell::DEFAULT_INITIAL_Q;
    (
        ext.params.clone(),
        wc.resolve_true_poses(&q).world_se3_cam_ext,
    )
}

/// Frames without robot occluders, hashed on the code before robot occluders existed:
/// the occluders change nothing (primitive order, RNG draws, bytes) when absent. Like the
/// golden log hashes, values are per platform (system `libm`); others are skipped.
#[test]
fn frames_without_robot_occluders_are_unchanged() {
    let wc = cell();
    let wrist = RayCache::build(&g7_camera(), [640, 480]).unwrap();
    let (ext_params, ext_cam) = external_camera(&wc);
    let ext = RayCache::build(&ext_params, [640, 480]).unwrap();
    let dome = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
    let housing = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing);
    let dome_pose = object_pose(&wc, 10.0, 20.0);
    let housing_pose = object_pose(&wc, 0.0, 30.0);
    let centre_pose = *wc.render_context().world_se3_table()
        * Isometry3::from_parts(
            Translation3::new(0.02, -0.03, 0.040),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 0.3),
        );
    let cases = [
        (
            &wrist,
            camera_over(&(dome_pose * dome.center_obj_m()), 0.30),
            scene_for(dome, dome_pose, true),
            11,
        ),
        (
            &wrist,
            camera_over(&(housing_pose * housing.center_obj_m()), 0.45),
            scene_for(housing, housing_pose, true),
            12,
        ),
        (&ext, ext_cam, scene_for(dome, centre_pose, true), 13),
        (&ext, ext_cam, scene_for(dome, centre_pose, false), 14),
    ];
    let hashes: Vec<u64> = cases
        .iter()
        .map(|(cache, cam, scene, seed)| {
            let mut rng = DeterministicRng::new(*seed);
            let img = render_mesh_scene(
                cache,
                wc.render_context(),
                cam,
                scene,
                &MeshRenderConfig::default(),
                &mut rng,
            );
            fnv1a64(img.data())
        })
        .collect();
    println!("frame hashes: {hashes:#018x?}");
    let platform = format!("{}-{}", std::env::consts::ARCH, std::env::consts::OS);
    let expected: &[u64] = match platform.as_str() {
        "aarch64-macos" | "x86_64-linux" => &[
            0x6bf1_7698_e1c1_3a3f,
            0xa007_df42_1fab_49d1,
            0x68b6_0c25_9703_50ac,
            0x5887_3e50_fc40_4f1a,
        ],
        _ => {
            println!("no recorded frame hashes for {platform}; skipped");
            return;
        }
    };
    assert_eq!(hashes, expected);
}

/// A 120 × 90 × 6 mm plate held flat on the flange.
fn held_plate() -> HeldPlateSpec {
    HeldPlateSpec {
        half_extents_m: [0.06, 0.045, 0.003],
        tool0_se3_plate: Isometry3::translation(0.0, 0.0, 0.003),
        surface: OccluderSurface::TARGET_PLATE,
    }
}

/// The external overhead camera of the default workcell with the arm in its default
/// posture (wrist straight down, 0.39 m over the table centre) holding [`held_plate`]; a
/// dome on its platform under the plate and a snowflake further out.
pub(super) struct ArmView {
    pub(super) wc: Workcell,
    pub(super) cache: RayCache,
    pub(super) camera: CameraModel,
    pub(super) cam: Isometry3<f64>,
    pub(super) objects: [(&'static ObjectModel, Isometry3<f64>); 2],
    pub(super) robot: RobotOccluders,
}

pub(super) fn arm_view() -> ArmView {
    let wc = cell();
    let (params, cam) = external_camera(&wc);
    let table = *wc.render_context().world_se3_table();
    let at = |x: f64, y: f64, yaw: f64| {
        table
            * Isometry3::from_parts(
                Translation3::new(x, y, 0.040),
                UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw),
            )
    };
    let robot = robot_occluders(
        &wc,
        &crate::workcell::DEFAULT_INITIAL_Q,
        Some(&held_plate()),
    );
    ArmView {
        cache: RayCache::build(&params, [640, 480]).unwrap(),
        camera: CalibrationBridge::to_calib_camera(&params).unwrap(),
        cam,
        objects: [
            (
                ObjectModel::builtin(WorkpieceAssetId::DomeFixture),
                at(0.02, -0.03, 0.3),
            ),
            (
                ObjectModel::builtin(WorkpieceAssetId::BeadSnowflake),
                at(0.12, 0.10, 0.5),
            ),
        ],
        wc,
        robot,
    }
}

impl ArmView {
    pub(super) fn scene(&self, arm: bool, shadows: bool) -> MeshScene<'static> {
        MeshScene {
            objects: self
                .objects
                .iter()
                .map(|(m, p)| MeshInstance::new(m, *p))
                .collect(),
            platforms: self
                .objects
                .iter()
                .map(|(_, p)| (PlatformSpec::default(), *p))
                .collect(),
            shadows,
            robot: if arm {
                self.robot.clone()
            } else {
                RobotOccluders::default()
            },
        }
    }

    /// Noise-free grey levels and sub-sample owners of the whole image, and the frame.
    pub(super) fn render(&self, scene: &MeshScene<'_>) -> (Vec<f64>, Vec<u32>, Frame<'_>) {
        let r = Renderer::new(&self.cache, &noise_free());
        let frame = r.build_frame(self.wc.render_context(), &self.cam, scene);
        let mut out = vec![0.0; 640 * 480];
        let mut scratch = BandScratch::default();
        r.render_band(&frame, 0, &mut out, &mut scratch);
        (out, scratch.ids, frame)
    }

    /// Owner of the first sub-sample of the pixel nearest a world point, if in view.
    pub(super) fn pixel(&self, p_world: &Point3<f64>) -> Option<usize> {
        let px = self.camera.project_point(&(self.cam.inverse() * p_world))?;
        let (u, v) = (px.x.round(), px.y.round());
        (u >= 0.0 && v >= 0.0 && u < 640.0 && v < 480.0).then(|| v as usize * 640 + u as usize)
    }
}

/// Whether every sub-sample of pixel `i` has the same owner, and that owner.
pub(super) fn sole_owner(ids: &[u32], i: usize) -> Option<u32> {
    let o = &ids[i * 4..i * 4 + 4];
    o.iter().all(|&x| x == o[0]).then_some(o[0])
}

/// Whether every sub-sample of pixel `i` is owned by a primitive with `pred`.
pub(super) fn all_owned(ids: &[u32], i: usize, pred: impl Fn(u32) -> bool) -> bool {
    ids[i * 4..i * 4 + 4].iter().all(|&x| pred(x))
}

#[test]
fn arm_and_plate_occlude_and_shadow_the_overhead_view() {
    let view = arm_view();
    let (off, off_ids, off_frame) = view.render(&view.scene(false, true));
    let (on, on_ids, on_frame) = view.render(&view.scene(true, true));
    assert!(off_frame.robot_prims.is_empty());
    let robot = on_frame.robot_prims.clone();
    let is_robot = |id: u32| robot.contains(&(id as usize));
    let n_materials: usize = view.objects.iter().map(|(m, _)| m.materials.len()).sum();
    let is_object =
        |f: &Frame<'_>, id: u32| id != NO_HIT && f.prims[id as usize].surface < n_materials;

    // (a) The arm is drawn where its capsules project: samples along every capsule axis
    // in view are owned by robot primitives.
    let (mut in_view, mut on_arm, mut capsules_seen) = (0, 0, 0);
    for cap in &view.robot.capsules {
        let mut seen = false;
        for k in 1..20 {
            let p = cap.a_world + (cap.b_world - cap.a_world) * (f64::from(k) / 20.0);
            if let Some(i) = view.pixel(&p) {
                seen = true;
                in_view += 1;
                on_arm += usize::from(all_owned(&on_ids, i, is_robot));
            }
        }
        capsules_seen += usize::from(seen);
    }
    println!("arm: {on_arm}/{in_view} axis samples of {capsules_seen} capsules on the arm");
    assert!(
        capsules_seen >= 2 && in_view >= 20,
        "{capsules_seen} {in_view}"
    );
    assert_eq!(on_arm, in_view);
    // The plate's corners show beside the wrist (its upward face is plate −Z: the flange
    // points down).
    let held = view.robot.held_box.unwrap();
    let plate_surface = on_frame.surfaces.len() - 1;
    let corners_on_plate = [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)]
        .iter()
        .filter(|(sx, sy)| {
            let p = held.world_se3_box * Point3::new(sx * 0.055, sy * 0.04, -0.003);
            let i = view.pixel(&p).expect("plate in view");
            all_owned(&on_ids, i, |id| {
                id != NO_HIT && on_frame.prims[id as usize].surface == plate_surface
            })
        })
        .count();
    assert!(
        corners_on_plate >= 2,
        "{corners_on_plate} plate corners seen"
    );

    // (b) Workpiece pixels behind the arm and plate are replaced by them.
    let n = 640 * 480;
    let hidden: Vec<usize> = (0..n)
        .filter(|&i| {
            sole_owner(&off_ids, i).is_some_and(|id| is_object(&off_frame, id))
                && all_owned(&on_ids, i, is_robot)
        })
        .collect();
    let dome_centre = view.objects[0].1 * view.objects[0].0.center_obj_m();
    let dome_px = view.pixel(&dome_centre).unwrap();
    println!("{} workpiece pixels hidden by the robot", hidden.len());
    assert!(hidden.len() > 2_000, "{}", hidden.len());
    assert!(
        hidden.contains(&dome_px),
        "the dome centre is behind the plate"
    );
    let changed = hidden
        .iter()
        .filter(|&&i| (on[i] - off[i]).abs() > 1.0)
        .count();
    assert!(
        changed * 10 > hidden.len() * 9,
        "{changed} of {}",
        hidden.len()
    );

    // (c) The robot shadows the table: background pixels (table) in both frames get
    // darker. Only the shadow mask's texel grid moves elsewhere (it now covers the arm's
    // shadow too), which shifts the bilinear edges of the workpieces' own shadows by a
    // fraction of a 2 mm texel.
    let table_px: Vec<usize> = (0..n)
        .filter(|&i| {
            sole_owner(&off_ids, i) == Some(NO_HIT) && sole_owner(&on_ids, i) == Some(NO_HIT)
        })
        .collect();
    let darker = table_px.iter().filter(|&&i| on[i] < off[i] - 2.0).count();
    let brighter = table_px.iter().filter(|&&i| on[i] > off[i] + 1.0).count();
    let mean_drop = table_px
        .iter()
        .filter(|&&i| on[i] < off[i] - 2.0)
        .map(|&i| off[i] - on[i])
        .sum::<f64>()
        / darker.max(1) as f64;
    println!(
        "table: {darker} px darker (mean {mean_drop:.1} DN), {brighter} brighter by > 1 DN, of {}",
        table_px.len()
    );
    assert!(
        darker > 5_000,
        "{darker} table pixels in the robot's shadow"
    );
    assert!(brighter * 100 < darker, "{brighter} brighter");

    // Without shadows the arm only occludes: the visible table is unchanged.
    let (off_ns, off_ns_ids, _) = view.render(&view.scene(false, false));
    let (on_ns, on_ns_ids, _) = view.render(&view.scene(true, false));
    for i in 0..n {
        if sole_owner(&off_ns_ids, i) == Some(NO_HIT) && sole_owner(&on_ns_ids, i) == Some(NO_HIT) {
            assert_eq!(off_ns[i].to_bits(), on_ns[i].to_bits(), "pixel {i}");
        }
    }

    // Workpieces in the robot's shadow get darker, and none get brighter.
    let obj_px: Vec<usize> = (0..n)
        .filter(|&i| {
            sole_owner(&off_ids, i).is_some_and(|id| is_object(&off_frame, id))
                && sole_owner(&on_ids, i) == sole_owner(&off_ids, i)
        })
        .collect();
    let obj_darker = obj_px.iter().filter(|&&i| on[i] < off[i] - 2.0).count();
    let obj_brighter = obj_px.iter().filter(|&&i| on[i] > off[i] + 1e-9).count();
    println!(
        "workpieces: {obj_darker} px darker of {} visible",
        obj_px.len()
    );
    assert_eq!(obj_brighter, 0);
    assert!(obj_darker > 200, "{obj_darker}");
}

#[test]
fn arm_frames_are_independent_of_the_thread_count() {
    let view = arm_view();
    let scene = view.scene(true, true);
    let render = |threads: usize| {
        let mut rng = DeterministicRng::new(21);
        let img = render_mesh_scene(
            &view.cache,
            view.wc.render_context(),
            &view.cam,
            &scene,
            &MeshRenderConfig {
                threads,
                ..MeshRenderConfig::default()
            },
            &mut rng,
        );
        (img, rng.uniform_range(0.0, 1.0).to_bits())
    };
    let (one, after) = render(1);
    for threads in [2, 5, 0] {
        let (many, after_many) = render(threads);
        assert_eq!(one.data(), many.data(), "threads = {threads}");
        assert_eq!(after, after_many, "threads = {threads}");
    }
}

/// An empty `RobotOccluders` (whatever its surface) is no robot: same bytes and RNG state.
#[test]
fn empty_robot_renders_as_no_robot() {
    let view = arm_view();
    let render = |scene: &MeshScene<'_>| {
        let mut rng = DeterministicRng::new(5);
        let img = render_mesh_scene(
            &view.cache,
            view.wc.render_context(),
            &view.cam,
            scene,
            &MeshRenderConfig::default(),
            &mut rng,
        );
        (img, rng.uniform_range(0.0, 1.0).to_bits())
    };
    let plain = view.scene(false, true);
    let mut empty = view.scene(false, true);
    empty.robot = RobotOccluders {
        capsules: Vec::new(),
        arm_surface: OccluderSurface::TARGET_PLATE,
        held_box: None,
    };
    let (a, ra) = render(&plain);
    let (b, rb) = render(&empty);
    assert_eq!(a.data(), b.data());
    assert_eq!(ra, rb);
    let (c, _) = render(&view.scene(true, true));
    assert_ne!(a.data(), c.data());
}
