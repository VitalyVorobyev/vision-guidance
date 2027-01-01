use std::collections::BTreeSet;

use approx::assert_relative_eq;
use etendue_scene::{FrameSpec, LaserSpec};
use nalgebra::{Point3, Translation3, UnitQuaternion, Vector3};
use serde_json::{Value, json};

use super::*;
use crate::disturbance::{
    CalibrationMismatch, LaserCalibrationMismatch, StereoCalibrationMismatch,
};
use crate::mesh_occluders::{HeldPlateSpec, OccluderSurface, robot_occluders};
use crate::workcell::{CellDeviations, ExternalCameraOverride, Workcell};

/// A joint state away from the home pose.
const Q: [f64; 6] = [0.31, -1.42, 1.23, -1.71, -1.48, 0.27];

/// Every field of every deviation set.
fn every_deviation() -> CellDeviations {
    CellDeviations {
        cameras: CalibrationMismatch {
            eih_dx_mm: 1.1,
            eih_dy_mm: -2.3,
            eih_dz_mm: 0.7,
            eih_dyaw_deg: 0.9,
            eih_dtilt_deg: [0.4, -0.3],
            ext_d_mm: [3.1, -1.7, 2.2],
            ext_drot_deg: [0.2, 0.5, -0.6],
        },
        laser: LaserCalibrationMismatch {
            normal_tilt_deg: 1.3,
            offset_mm: 2.1,
        },
        stereo: StereoCalibrationMismatch {
            eih_baseline_mm: 0.8,
            eih_vergence_deg: 0.3,
            eih_pitch_deg: -0.2,
            eih_roll_deg: 0.1,
            ext_baseline_mm: -1.1,
            ext_vergence_deg: 0.2,
            ext_pitch_deg: 0.3,
            ext_roll_deg: -0.4,
        },
    }
}

/// The document of the built-in cell.
fn bench() -> Value {
    serde_json::from_str(BUILT_IN_CELL_JSON).unwrap()
}

/// A laser on the wrist rig that lies in the built-in cell's laser plane.
fn laser_in_plane() -> LaserSpec {
    let plane = Cell::built_in().spec().laser_plane.unwrap();
    let normal = Vector3::from(plane.normal);
    LaserSpec {
        id: "laser".to_owned(),
        parent: FrameRef::from("rig_eih"),
        parent_se3_self: Isometry3::from_parts(
            Translation3::from(-normal * plane.offset_m),
            UnitQuaternion::rotation_between(&Vector3::x(), &normal).unwrap(),
        ),
        fan_half_angle: 0.4,
        fan_length: 0.6,
        wavelength_nm: 660.0,
        beam_waist_m: 1e-4,
        waist_distance_m: None,
        power_w: None,
        camera: None,
    }
}

impl Cell {
    /// A cell that is not in a file.
    fn test(spec: CellSpec, manifest: RobotManifest) -> Checked<Self> {
        let id = CellId {
            name: "test".to_owned(),
            content_hash: String::new(),
        };
        Self::join(id, spec, manifest, None, built_in::ROBOT_URDF)
    }

    /// Another cell with the robot of this one.
    fn with_spec(&self, spec: CellSpec) -> Checked<Self> {
        Self::test(spec, self.robot_manifest().clone())
    }
}

/// The built-in cell with that laser in its scene.
fn bench_with_laser() -> Cell {
    let mut spec = Cell::built_in().spec().clone();
    spec.scene.lasers.push(laser_in_plane());
    spec.roles.laser = Some("laser".to_owned());
    Cell::built_in().with_spec(spec).unwrap()
}

/// The built-in cell after `edit`, without the cameras and rigs that it no longer uses.
fn bench_after(edit: impl FnOnce(&mut CellSpec)) -> Cell {
    let mut spec = Cell::built_in().spec().clone();
    edit(&mut spec);
    let roles = &spec.roles;
    let pairs = [&roles.wrist_stereo, &roles.external_stereo];
    let mut used: Vec<_> = pairs
        .into_iter()
        .flatten()
        .flat_map(|p| [p.left.clone(), p.right.clone()])
        .collect();
    used.extend(roles.wrist_camera.clone());
    used.extend(roles.external_camera.clone());
    let scene = &mut spec.scene;
    scene.cameras.retain(|c| used.contains(&c.id));
    let cameras = &scene.cameras;
    scene
        .rigs
        .retain(|r| cameras.iter().any(|c| c.parent.as_str() == r.id));
    Cell::built_in().with_spec(spec).unwrap()
}

fn no_wrist_pair(spec: &mut CellSpec) {
    (spec.roles.wrist_stereo, spec.uncertainty.wrist_stereo) = (None, None);
}

fn no_external_pair(spec: &mut CellSpec) {
    (spec.roles.external_stereo, spec.uncertainty.external_stereo) = (None, None);
}

#[test]
fn deviations_change_the_true_scene_and_nothing_the_controller_may_know() {
    let cell = Cell::built_in();
    let before = serde_json::to_string(cell.spec()).unwrap();
    let nominal = Workcell::from_cell(cell, &CellDeviations::default()).unwrap();
    let deviated = Workcell::from_cell(cell, &every_deviation()).unwrap();

    let text = |set: &CalibrationSet| serde_json::to_string(set).unwrap();
    assert_eq!(before, serde_json::to_string(cell.spec()).unwrap());
    assert_eq!(
        before,
        serde_json::to_string(deviated.cell().spec()).unwrap()
    );
    assert_eq!(
        text(nominal.assumed_calibration().inner()),
        text(deviated.assumed_calibration().inner())
    );

    // The deviations did act: every sensor has another true pose, and nothing else has.
    let (a, b) = (nominal.scene(), deviated.scene());
    for (a, b) in a.cameras.iter().zip(&b.cameras) {
        let world = |cell: &Workcell, id: &str| {
            let links = cell.robot().link_poses(&Q);
            let names = [cell.robot().links().to_vec()];
            let graph = etendue_scene::FrameGraph::build(cell.scene(), &names).unwrap();
            graph.resolve(|_, l| links[l])[graph.index_of(id).unwrap()]
        };
        let moved = world(&nominal, &a.id).inverse() * world(&deviated, &b.id);
        // The left eye of the external pair is the pair's reference and has no error of its own.
        let expected = a.id != "rig_ext_cam0";
        assert_eq!(moved.translation.vector.norm() > 1e-4, expected, "{}", a.id);
    }
    let plane = |cell: &Workcell| cell.true_calibration().inner().laser_plane;
    assert_ne!(plane(&nominal), plane(&deviated));
    assert_eq!(
        serde_json::to_string(&a.frames).unwrap(),
        serde_json::to_string(&b.frames).unwrap()
    );
    assert_eq!(
        serde_json::to_string(&a.robots).unwrap(),
        serde_json::to_string(&b.robots).unwrap()
    );
}

/// The true scene and the true calibration are two descriptions of one cell, however the
/// sensors are attached to each other.
#[test]
fn the_true_scene_agrees_with_the_true_calibration() {
    check_true_scene(&bench_with_laser());

    // The wrist camera hangs on a rig of its own, below the rig that carries the eyes, and the
    // laser on a frame below that.
    let cell = bench_with_laser();
    let mut spec = cell.spec().clone();
    let pose = |id: &str| anchored_pose(&cell.spec().scene, id).unwrap().1;
    let (head, camera, laser) = (pose("rig_eih"), pose("cam_eih"), pose("laser"));
    let head_se3_inner = Isometry3::from_parts(
        Translation3::new(0.02, -0.01, 0.03),
        UnitQuaternion::from_euler_angles(0.1, -0.2, 0.3),
    );
    let mut inner = spec.scene.rigs[0].clone();
    inner.id = "inner".to_owned();
    inner.parent = FrameRef::from("rig_eih");
    inner.parent_se3_self = head_se3_inner;
    // Before its parent, so that the order in the file does not matter.
    spec.scene.rigs.insert(0, inner);
    spec.scene.frames.push(FrameSpec {
        id: "bracket".to_owned(),
        parent: FrameRef::from("inner"),
        parent_se3_self: Isometry3::translation(0.0, 0.05, 0.0),
    });
    let wrist = &mut spec.scene.cameras[0];
    assert_eq!(wrist.id, "cam_eih");
    wrist.parent = FrameRef::from("inner");
    wrist.parent_se3_self = (head * head_se3_inner).inverse() * camera;
    let drawn = &mut spec.scene.lasers[0];
    drawn.parent = FrameRef::from("bracket");
    drawn.parent_se3_self =
        (head * head_se3_inner * Isometry3::translation(0.0, 0.05, 0.0)).inverse() * laser;
    check_true_scene(&cell.with_spec(spec).unwrap());
}

fn check_true_scene(with_laser: &Cell) {
    // The simulator does not run a cell with a laser in the scene, so the laser is checked in
    // the scene alone.
    let mut spec = with_laser.spec().clone();
    spec.scene.lasers.clear();
    spec.scene.frames.retain(|f| f.id != "bracket");
    spec.roles.laser = None;
    let cell = with_laser.with_spec(spec).unwrap();
    let cell = Workcell::from_cell(&cell, &every_deviation()).unwrap();
    let truth = cell.true_calibration().inner();
    let poses = cell.resolve_true_poses(&Q);
    let tcp = poses.world_se3_tcp;
    let (eih_l, eih_r) = poses.world_se3_cam_eih_stereo.unwrap();
    let (ext_l, ext_r) = poses.world_se3_cam_ext_stereo.unwrap();
    let (eih, ext) = (
        truth.wrist_stereo.as_ref().unwrap(),
        truth.external_stereo.as_ref().unwrap(),
    );
    for (name, scene, calibration) in [
        (
            "wrist",
            poses.world_se3_cam_eih,
            tcp * truth.wrist_camera().unwrap().parent_se3_camera,
        ),
        ("wrist left", eih_l, tcp * eih.left.parent_se3_camera),
        ("wrist right", eih_r, tcp * eih.right.parent_se3_camera),
        (
            "external",
            poses.world_se3_cam_ext,
            truth.external_camera().unwrap().parent_se3_camera,
        ),
        ("external left", ext_l, ext.left.parent_se3_camera),
        ("external right", ext_r, ext.right.parent_se3_camera),
        (
            "table",
            poses.world_se3_table,
            *truth.world_se3_table().unwrap(),
        ),
    ] {
        let d = scene.inverse() * calibration;
        assert!(d.translation.vector.norm() < 1e-14, "{name}: {d}");
        assert!(d.rotation.angle() < 1e-7, "{name}: {d}");
    }

    // The laser lies in the true light sheet and no longer in the assumed one.
    let scene = true_scene(with_laser.spec(), cell.assumed_calibration().inner(), truth).unwrap();
    let (_, tool_se3_laser) = anchored_pose(&scene, "laser").unwrap();
    let camera_se3_laser =
        truth.wrist_camera().unwrap().parent_se3_camera.inverse() * tool_se3_laser;
    let distance_mm = |plane: &LaserPlaneCalibration| {
        let normal = Vector3::from(plane.normal_cam);
        [[0.0, 0.0], [0.0, 0.3], [0.1, 0.3]]
            .map(|[y, z]| {
                let p = camera_se3_laser * Point3::new(0.0, y, z);
                (normal.dot(&p.coords) + plane.offset_m).abs() * 1e3
            })
            .into_iter()
            .fold(0.0, f64::max)
    };
    let assumed = cell.assumed_calibration().inner();
    assert!(distance_mm(&truth.laser_plane.unwrap()) < 1e-9);
    assert!(distance_mm(&assumed.laser_plane.unwrap()) > 1.0);
}

/// A hand-eye error is an error of the sensor head: the rig that carries the wrist sensors moves
/// with the wrist camera. The rig of the external pair stays, and so do the frames.
#[test]
fn the_wrist_rig_moves_with_the_wrist_camera() {
    let cell = Workcell::from_cell(Cell::built_in(), &every_deviation()).unwrap();
    let nominal = &Cell::built_in().spec().scene;
    let pose = |scene: &SceneSpec, id: &str| anchored_pose(scene, id).unwrap().1;
    let in_camera = |scene: &SceneSpec| pose(scene, "cam_eih").inverse() * pose(scene, "rig_eih");
    let kept = in_camera(nominal).inverse() * in_camera(cell.scene());
    assert!(kept.translation.vector.norm() < 1e-14, "{kept}");
    assert!(kept.rotation.angle() < 1e-7, "{kept}");
    let moved = pose(nominal, "rig_eih").inverse() * pose(cell.scene(), "rig_eih");
    assert!(moved.translation.vector.norm() > 1e-3, "{moved}");
    assert_eq!(pose(nominal, "rig_ext"), pose(cell.scene(), "rig_ext"));
}

/// A laser close to the camera is where the file says, too.
#[test]
fn no_deviation_leaves_a_close_laser_plane_where_it_is() {
    let mut spec = Cell::built_in().spec().clone();
    spec.laser_plane.as_mut().unwrap().offset_m = 0.012;
    let cell = Cell::built_in().with_spec(spec).unwrap();
    let cell = Workcell::from_cell(&cell, &CellDeviations::default()).unwrap();
    let truth = cell.true_calibration().inner().laser_plane.unwrap();
    assert!((truth.offset_m - 0.012).abs() < 1e-15, "{truth:?}");
}

/// Each has the hash of its files, so that a run in one and a run in its file have the same cell.
#[test]
fn the_built_in_cells_load_from_disk_like_the_embedded_ones() {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/cells");
    for embedded in Cell::all_built_in() {
        let name = &embedded.id().name;
        let loaded = Cell::load(&folder.join(format!("{name}.json"))).unwrap();
        let text = |cell: &Cell| serde_json::to_string(cell.spec()).unwrap();
        assert_eq!(text(&loaded), text(embedded));
        assert_eq!(
            loaded.id(),
            embedded.id(),
            "write this hash into `built_in.rs`"
        );
        assert_eq!(
            loaded.robot().link_poses(&Q),
            embedded.robot().link_poses(&Q)
        );
        let named = Cell::built_in_with_name(name).unwrap();
        assert!(std::ptr::eq(named, embedded));
    }
    assert!(Cell::built_in_with_name("ur5e").is_none());
}

/// A change of the bench must reach the cells that are made from it.
#[test]
fn the_other_built_in_cells_are_the_bench_but_for_one_item() {
    let differing = |name: &str| {
        let list = |spec: &CellSpec| {
            let mut out = Vec::new();
            leaves(&serde_json::to_value(spec).unwrap(), "", &mut out);
            out
        };
        let bench = list(Cell::built_in().spec());
        let other = list(Cell::built_in_with_name(name).unwrap().spec());
        let only = |a: &[(String, Value)], b: &[(String, Value)]| -> BTreeSet<String> {
            let only = a.iter().filter(|leaf| !b.contains(leaf));
            only.map(|(path, _)| path.clone()).collect()
        };
        Vec::from_iter(&only(&bench, &other) | &only(&other, &bench))
    };
    let camera = &Cell::built_in().spec().scene.cameras[1];
    assert_eq!(camera.id, "cam_ext");
    assert_eq!(
        differing(FIXED_CAMERA_CELL),
        [
            "scene.cameras[1].params.intrinsics.cx",
            "scene.cameras[1].params.intrinsics.cy",
            "scene.cameras[1].params.intrinsics.fx",
            "scene.cameras[1].params.intrinsics.fy",
            "scene.cameras[1].parent_se3_self.rotation",
            "scene.cameras[1].parent_se3_self.translation[0]",
            "scene.cameras[1].parent_se3_self.translation[1]",
            "scene.cameras[1].parent_se3_self.translation[2]",
            "scene.cameras[1].resolution[0]",
            "scene.cameras[1].resolution[1]",
            "scene.description",
            "uncertainty.assumed_exact[0]",
            "uncertainty.assumed_exact[1]",
            "uncertainty.assumed_exact[2]",
            "uncertainty.assumed_exact[3]",
            "uncertainty.assumed_exact[4]",
        ]
    );
    assert_eq!(
        differing(GRAZING_LASER_CELL),
        [
            "laser_plane.normal[0]",
            "laser_plane.normal[2]",
            "laser_plane.offset_m",
            "scene.description",
        ]
    );
}

/// The hash follows the content of all three files and nothing else.
#[test]
fn the_id_of_a_cell_changes_with_its_content_and_not_with_its_layout() {
    let (cell, robot, urdf) = (
        BUILT_IN_CELL_JSON,
        BUILT_IN_ROBOT_JSON,
        built_in::ROBOT_URDF,
    );
    let built_in = Cell::built_in();
    let before = built_in.id();
    let computed = cell_id("ur5e-bench", cell, robot, urdf).unwrap();
    assert_eq!(*before, computed, "write this hash into `built_in.rs`");

    // The same content: in one line, with other paths, with `1` for `1.0` and `-0.0` for `0`, and
    // a URDF with a comment, other line ends and other spaces.
    let copy = cell_id("a-copy", &bench().to_string(), robot, urdf).unwrap();
    assert_eq!(copy.name, "a-copy");
    let mut moved = bench();
    moved["scene"]["robots"][0]["manifest"] = json!("arm.json");
    let mut moved_robot: Value = serde_json::from_str(robot).unwrap();
    moved_robot["urdf"] = json!("arm.urdf");
    let digits = cell
        .replace(" 0.0,", " -0.0,")
        .replace(" 1.0]", " 1]")
        .replace("950.0", "9.5e2");
    assert_ne!(digits, cell);
    let spaced = format!("{urdf}<!-- a comment -->\n").replace('\n', "\r\n  ");
    for (name, same) in [
        ("one line", copy),
        (
            "moved cell",
            cell_id("x", &moved.to_string(), robot, urdf).unwrap(),
        ),
        (
            "moved robot",
            cell_id("x", cell, &moved_robot.to_string(), urdf).unwrap(),
        ),
        ("numbers", cell_id("x", &digits, robot, urdf).unwrap()),
        (
            "numbers of the URDF",
            cell_id("x", cell, robot, &urdf.replace("150.0", "1.5e2")).unwrap(),
        ),
        (
            "layout of the URDF",
            cell_id("x", cell, robot, &spaced).unwrap(),
        ),
    ] {
        assert_eq!(same.content_hash, before.content_hash, "{name}");
    }

    let mut other_cell = bench();
    other_cell["floor_z_m"] = json!(built_in.spec().floor_z_m - 1e-12);
    let mut other_robot: Value = serde_json::from_str(robot).unwrap();
    other_robot["joints"][3]["max_velocity"] = json!(3.0);
    for changed in [
        cell_id("x", &other_cell.to_string(), robot, urdf),
        cell_id("x", cell, &other_robot.to_string(), urdf),
        cell_id("x", cell, robot, &urdf.replacen("0.425", "0.4250001", 1)),
        cell_id(
            "x",
            cell,
            robot,
            &urdf.replacen("<link name=", "<link  id=", 1),
        ),
    ] {
        assert_ne!(changed.unwrap().content_hash, before.content_hash);
    }

    let camera = built_in.spec().camera("cam_ext").unwrap();
    let external = ExternalCameraOverride {
        params: camera.params,
        resolution: camera.resolution,
        table_se3_camera: Isometry3::from_parts(
            Translation3::new(0.0, 0.0, 0.8),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        ),
    };
    let replaced = built_in.with_external_camera(&external).unwrap();
    assert_eq!(replaced.id(), before);
}

/// A mesh for a link that the URDF does not have would be drawn nowhere.
#[test]
fn a_mesh_of_an_unknown_link_is_rejected() {
    let mut manifest = Cell::built_in().robot_manifest().clone();
    manifest.visuals[2].link = "third_arm".to_owned();
    let spec = Cell::built_in().spec().clone();
    let error = Cell::test(spec, manifest);
    let issues = error.err().unwrap().issues;
    assert_eq!(issues.len(), 1, "{issues:?}");
    assert_eq!(issues[0].path, "scene.robots[0].manifest");
    assert!(issues[0].message.contains("third_arm"), "{issues:?}");
}

/// Written and read again, a cell file is the same document: no number loses a digit.
#[test]
fn a_cell_file_survives_a_round_trip() {
    let spec = Cell::built_in().spec();
    let text = serde_json::to_string(spec).unwrap();
    let again = CellSpec::from_json(&text).unwrap();
    assert_eq!(serde_json::to_string(&again).unwrap(), text);
}

/// The renderer's own defaults are used where no cell is at hand.
#[test]
fn the_built_in_cell_looks_like_the_defaults_of_the_renderer() {
    let spec = Cell::built_in().spec();
    assert_eq!(spec.appearance.for_renderer(), CellAppearance::default());
}

/// Apply `edit` to the built-in cell's document and return the problems found in it.
fn problems(edit: impl FnOnce(&mut Value)) -> Vec<Issue> {
    let mut document = bench();
    edit(&mut document);
    let cell = CellSpec::from_json(&document.to_string());
    match cell.and_then(|spec| Cell::built_in().with_spec(spec)) {
        Ok(_) => Vec::new(),
        Err(e) => e.issues,
    }
}

/// `edit` must give exactly one problem, at `path`, whose message contains `message`.
#[track_caller]
fn rejects(path: &str, message: &str, edit: impl FnOnce(&mut Value)) {
    let found = problems(edit);
    assert_eq!(found.len(), 1, "expected one problem at {path}: {found:?}");
    assert_eq!(found[0].path, path, "{}", found[0]);
    assert!(found[0].message.contains(message), "{}", found[0]);
}

/// Set the value at the JSON pointer `at`.
fn set(at: &'static str, value: Value) -> impl FnOnce(&mut Value) {
    move |d| *d.pointer_mut(at).unwrap_or_else(|| panic!("no {at}")) = value
}

/// Remove the key `key` of the object at the JSON pointer `at`.
fn remove(at: &'static str, key: &'static str) -> impl FnOnce(&mut Value) {
    move |d| {
        let object = d.pointer_mut(at).unwrap().as_object_mut().unwrap();
        object.remove(key).unwrap_or_else(|| panic!("no {key}"));
    }
}

#[test]
fn the_unedited_document_has_no_problem() {
    assert!(problems(|_| {}).is_empty());
}

#[test]
fn unknown_versions_are_rejected() {
    rejects(
        "format",
        "unknown version",
        set("/format", json!("vg-cell/2")),
    );
    rejects("format", "unknown version 1", set("/format", json!(1)));
    rejects("format", "missing", remove("", "format"));
    rejects(
        "scene.version",
        "unsupported",
        set("/scene/version", json!(2)),
    );
    // The version is reported before anything that only another version explains.
    rejects("format", "unknown version", |d| {
        d["format"] = json!("vg-cell/2");
        d["something_new"] = json!(1);
    });
}

#[test]
fn unknown_fields_are_rejected_at_every_depth() {
    for (at, path) in [
        ("", "lazer_plane"),
        ("/roles", "roles.lazer_plane"),
        ("/uncertainty", "uncertainty.lazer_plane"),
        ("/uncertainty/table", "uncertainty.table.lazer_plane"),
        (
            "/uncertainty/wrist_camera",
            "uncertainty.wrist_camera.lazer_plane",
        ),
        ("/laser_plane", "laser_plane.lazer_plane"),
        ("/appearance", "appearance.lazer_plane"),
        ("/appearance/light", "appearance.light.lazer_plane"),
        ("/arm_capsules/0", "arm_capsules[0].lazer_plane"),
        ("/scene", "scene.lazer_plane"),
        ("/scene/cameras/1", "scene.cameras[1].lazer_plane"),
        (
            "/scene/cameras/1/params",
            "scene.cameras[1].params.lazer_plane",
        ),
        (
            "/scene/cameras/1/params/distortion",
            "scene.cameras[1].params.distortion.lazer_plane",
        ),
        (
            "/scene/cameras/1/params/intrinsics",
            "scene.cameras[1].params.intrinsics.lazer_plane",
        ),
    ] {
        let found = problems(|d| d.pointer_mut(at).unwrap()["lazer_plane"] = json!(1.0));
        assert_eq!(found.len(), 1, "{path}: {found:?}");
        assert!(found[0].path.starts_with(path), "{}", found[0]);
        assert!(found[0].message.contains("unknown field"), "{}", found[0]);
    }
}

#[test]
fn required_roles_must_be_there() {
    for role in ["robot", "table"] {
        rejects(
            "roles",
            &format!("missing field `{role}`"),
            remove("/roles", role),
        );
    }
    let found = problems(set("/roles/robot", json!("r2")));
    assert_eq!(found[0].path, "roles.robot");
    assert!(found[0].message.contains("no robot `r2`"), "{}", found[0]);
}

#[test]
fn a_role_must_name_an_item_of_the_scene() {
    rejects(
        "roles.table",
        "no frame `bench`",
        set("/roles/table", json!("bench")),
    );
    rejects(
        "roles.wrist_camera",
        "no camera `cam`",
        set("/roles/wrist_camera", json!("cam")),
    );
    rejects(
        "roles.external_camera",
        "no camera `cam`",
        set("/roles/external_camera", json!("cam")),
    );
    rejects(
        "roles.external_stereo.right",
        "no camera `cam`",
        set("/roles/external_stereo/right", json!("cam")),
    );
    rejects("roles.laser", "no laser `beam`", |d| {
        d["roles"]["laser"] = json!("beam");
    });
}

#[test]
fn wrist_sensors_are_on_the_tool_link_of_the_robot() {
    let found = problems(|d| {
        *d = serde_json::from_str(&d.to_string().replace("ur5e/tool0", "ur5e/flange")).unwrap();
    });
    let paths: Vec<_> = found.iter().map(|i| i.path.as_str()).collect();
    assert_eq!(
        paths[..3],
        [
            "roles.wrist_camera",
            "roles.wrist_stereo.left",
            "roles.wrist_stereo.right"
        ]
    );
    assert!(
        found[0].message.contains("tool link `ur5e/tool0`"),
        "{found:?}"
    );
}

#[test]
fn a_camera_has_one_role() {
    // The left eye of the same pair, so that the order of the eyes stays right.
    rejects(
        "roles.wrist_stereo.left",
        "already has another role",
        set("/roles/wrist_camera", json!("rig_eih_cam0")),
    );
}

#[test]
fn sensors_are_attached_where_their_role_says() {
    rejects(
        "roles.wrist_camera",
        "a link of the robot, but it is fixed to `world`",
        set("/scene/cameras/0/parent", json!("world")),
    );
    let found = problems(set("/scene/cameras/0/parent", json!("ur5e/forearm_link")));
    assert_eq!(found[0].path, "roles.wrist_camera");
    assert!(
        found[0].message.contains("fixed to `ur5e/forearm_link`"),
        "{found:?}"
    );
    rejects(
        "roles.external_camera",
        "the world, but it is fixed to `ur5e/tool0`",
        set("/scene/cameras/1/parent", json!("ur5e/tool0")),
    );
    rejects(
        "roles.table",
        "must be fixed to the world",
        set("/scene/frames/0/parent", json!("ur5e/tool0")),
    );
}

#[test]
fn stereo_pairs_are_complete_and_in_order() {
    rejects("roles.wrist_stereo", "swapped", |d| {
        d["roles"]["wrist_stereo"] = json!({"left": "rig_eih_cam1", "right": "rig_eih_cam0"});
    });
    rejects(
        "uncertainty.external_stereo",
        "the cell has no roles.external_stereo",
        remove("/roles", "external_stereo"),
    );
}

#[test]
fn numbers_that_are_not_finite_are_rejected() {
    // JSON has no such number, but one that is too large for an `f64` would become infinite.
    let text = BUILT_IN_CELL_JSON.replacen("\"fx\": 520.0", "\"fx\": 1e999", 1);
    let error = CellSpec::from_json(&text).err().unwrap();
    assert_eq!(
        error.issues[0].path,
        "scene.cameras[0].params.intrinsics.fx"
    );
    assert!(error.issues[0].message.contains("out of range"), "{error}");
    rejects(
        "scene.cameras[0].params.intrinsics.fx",
        "null",
        set("/scene/cameras/0/params/intrinsics/fx", Value::Null),
    );

    // A cell that a program builds can hold one.
    let mut spec = Cell::built_in().spec().clone();
    spec.scene.cameras[1].params.intrinsics.cy = f64::NAN;
    spec.floor_z_m = f64::INFINITY;
    let paths: Vec<_> = spec
        .validate()
        .unwrap_err()
        .issues
        .into_iter()
        .map(|i| i.path)
        .collect();
    assert_eq!(
        paths,
        ["floor_z_m", "scene.cameras[1].params.intrinsics.cy"]
    );
}

#[test]
fn rotations_must_be_unit_quaternions() {
    rejects(
        "scene.cameras[0].parent_se3_self",
        "unit length",
        set(
            "/scene/cameras/0/parent_se3_self/rotation",
            json!([0.0, 0.0, 0.6, 0.79]),
        ),
    );
    rejects(
        "appearance.light.rotation_xyzw",
        "length 1",
        set(
            "/appearance/light/rotation_xyzw",
            json!([0.0, 0.0, 0.0, 0.9]),
        ),
    );
}

#[test]
fn impossible_intrinsics_are_rejected() {
    for (field, value, message) in [
        ("fx", 0.0, "between 10 and 100000 px"),
        ("fy", -950.0, "between 10 and 100000 px"),
        ("cx", 640.5, "must be in the image, 0 to 640 px"),
        ("cy", -1.0, "must be in the image, 0 to 480 px"),
    ] {
        rejects(
            &format!("scene.cameras[1].params.intrinsics.{field}"),
            message,
            |d| {
                d["scene"]["cameras"][1]["params"]["intrinsics"][field] = json!(value);
            },
        );
    }
    let found = problems(set("/scene/cameras/1/resolution", json!([0, 480])));
    assert_eq!(found[0].path, "scene.cameras[1].resolution");
    // Physical optics would be a second description of the same camera. A value of them that
    // equals its default is still a known field.
    rejects(
        "scene.cameras[1].optics",
        "calibrated `params` alone",
        |d| {
            d["scene"]["cameras"][1]["optics"] = json!({
                "sensor": {"pixel_pitch_m": 3.45e-6},
                "lens": {"focal_length_m": 0.012, "f_number": 4.0},
                "focus_distance_m": 0.7,
                "tilt_rad": [0.0, 0.0],
            });
        },
    );
    rejects(
        "scene.cameras[1].params",
        "Scheimpflug",
        set(
            "/scene/cameras/1/params/sensor",
            json!({"type": "scheimpflug", "tilt_x": 0.05, "tilt_y": 0.0}),
        ),
    );
    rejects(
        "scene.cameras[1].params",
        "distortion model",
        set(
            "/scene/cameras/1/params/distortion",
            json!({"type": "division", "lambda": -0.1}),
        ),
    );
}

#[test]
fn the_laser_plane_must_be_usable() {
    rejects(
        "laser_plane.normal",
        "length 1",
        set("/laser_plane/normal", json!([-0.8, 0.0, -0.5])),
    );
    rejects(
        "laser_plane.offset_m",
        "must be > 0",
        set("/laser_plane/offset_m", json!(-0.2)),
    );
    rejects("laser_plane", "roles.wrist_camera is missing", |d| {
        remove("/roles", "wrist_camera")(d);
        remove("/uncertainty", "wrist_camera")(d);
    });
}

#[test]
fn a_laser_in_the_scene_must_agree_with_the_laser_plane() {
    let with = |change: fn(&mut LaserSpec)| {
        move |d: &mut Value| {
            let mut laser = laser_in_plane();
            change(&mut laser);
            d["scene"]["lasers"] = json!([laser]);
            d["roles"]["laser"] = json!("laser");
        }
    };
    assert!(problems(with(|_| {})).is_empty());
    // Half a turn about the fan's axis gives the same sheet with the opposite normal.
    let turned = with(|l| {
        l.parent_se3_self.rotation *=
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), std::f64::consts::PI);
    });
    assert!(problems(turned).is_empty());

    rejects(
        "roles.laser",
        "does not lie in laser_plane",
        with(|l| {
            l.parent_se3_self.translation.x += 0.5e-3;
        }),
    );
    rejects(
        "roles.laser",
        "does not lie in laser_plane",
        with(|l| {
            l.parent_se3_self.rotation *= UnitQuaternion::from_axis_angle(&Vector3::y_axis(), 2e-3);
        }),
    );
    let on_the_ceiling = with(|l| l.parent = FrameRef::world());
    let found = problems(on_the_ceiling);
    assert!(
        found[0].message.contains("a link of the robot"),
        "{found:?}"
    );
    rejects("laser_plane", "missing", |d| {
        with(|_| {})(d);
        remove("", "laser_plane")(d);
        remove("/uncertainty", "laser_plane")(d);
    });
}

#[test]
fn the_robot_stands_at_the_world_origin() {
    rejects(
        "scene.robots[0].parent_se3_self",
        "robot base is the world frame",
        set(
            "/scene/robots/0/parent_se3_self/translation",
            json!([0.0, 0.0, 0.1]),
        ),
    );
    rejects(
        "scene.robots[0].parent_se3_self",
        "robot base is the world frame",
        set("/scene/robots/0/parent", json!("table")),
    );
    let two = problems(|d| {
        let mut second = d["scene"]["robots"][0].clone();
        second["id"] = json!("second");
        d["scene"]["robots"].as_array_mut().unwrap().push(second);
    });
    assert!(two[0].message.contains("one robot, found 2"), "{two:?}");
    rejects(
        "scene.robots[0].manifest",
        "relative to the cell file",
        set("/scene/robots/0/manifest", json!("/robots/ur5e/robot.json")),
    );
}

#[test]
fn the_home_pose_must_suit_the_robot() {
    let at = "scene.robots[0].initial_q";
    rejects(at, "missing", remove("/scene/robots/0", "initial_q"));
    rejects(
        at,
        "6 joints, got 2",
        set("/scene/robots/0/initial_q", json!([0.0, 1.0])),
    );
    rejects(
        at,
        "`elbow_joint` = 4 is outside",
        set("/scene/robots/0/initial_q/2", json!(4.0)),
    );
}

#[test]
fn the_table_is_level_and_above_the_floor() {
    let tilted = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 0.01);
    rejects(
        "roles.table",
        "level",
        set("/scene/frames/0/parent_se3_self/rotation", json!(tilted)),
    );
    rejects(
        "floor_z_m",
        "below the table",
        set("/floor_z_m", json!(0.2)),
    );
}

#[test]
fn links_must_exist() {
    rejects(
        "arm_capsules[1].to_link",
        "no link `wrist_9_link`",
        set("/arm_capsules/1/to_link", json!("wrist_9_link")),
    );
    rejects(
        "scene.rigs[0]",
        "no link `hand`",
        set("/scene/rigs/0/parent", json!("ur5e/hand")),
    );
}

#[test]
fn sizes_and_uncertainties_must_be_possible() {
    for (at, path, value, message) in [
        (
            "/calibration_version",
            "calibration_version",
            json!(""),
            "empty",
        ),
        (
            "/uncertainty/wrist_camera/position_sigma_mm",
            "uncertainty.wrist_camera.position_sigma_mm",
            json!(-0.1),
            "between 0 and 100 mm",
        ),
        (
            "/uncertainty/wrist_stereo/baseline_sigma_mm",
            "uncertainty.wrist_stereo.baseline_sigma_mm",
            json!(-0.1),
            "between 0 and 100 mm",
        ),
        (
            "/arm_capsules/0/radius_m",
            "arm_capsules[0].radius_m",
            json!(0.0),
            "between 0.001 and 1 m",
        ),
        (
            "/table_size_m/1",
            "table_size_m[1]",
            json!(0.0),
            "between 0.05 and 4 m",
        ),
        (
            "/pedestal_size_m/0",
            "pedestal_size_m[0]",
            json!(-1.0),
            "between 0.01 and 4 m",
        ),
        (
            "/appearance/light/size_m/0",
            "appearance.light.size_m[0]",
            json!(0.0),
            "between 0.01 and 20 m",
        ),
        (
            "/appearance/light/samples/0",
            "appearance.light.samples",
            json!(0),
            "1 to 4096 in total",
        ),
        (
            "/appearance/ambient_fraction",
            "appearance.ambient_fraction",
            json!(1.5),
            "between 0 and 0.95",
        ),
        (
            "/appearance/floor_albedo",
            "appearance.floor_albedo",
            json!(1.2),
            "between 0 and 1",
        ),
    ] {
        rejects(path, message, set(at, value));
    }
}

/// Each of these numbers decides how much the simulator allocates or computes, so a slip such as
/// millimetres for metres must be found before anything is built. Only the check runs here.
#[test]
fn sizes_that_would_exhaust_the_computer_are_rejected() {
    for (at, path, value, message) in [
        (
            "/table_size_m/0",
            "table_size_m[0]",
            json!(4.1),
            "between 0.05 and 4 m, got 4.1",
        ),
        (
            "/table_size_m",
            "table_size_m[0]",
            json!([600.0, 0.5]),
            "between 0.05 and 4 m, got 600",
        ),
        (
            "/pedestal_size_m/0",
            "pedestal_size_m[0]",
            json!(250.0),
            "between 0.01 and 4 m",
        ),
        (
            "/arm_capsules/0/radius_m",
            "arm_capsules[0].radius_m",
            json!(60.0),
            "between 0.001 and 1 m",
        ),
        (
            "/appearance/light/size_m/0",
            "appearance.light.size_m[0]",
            json!(800.0),
            "between 0.01 and 20 m",
        ),
        (
            "/appearance/light/samples/1",
            "appearance.light.samples",
            json!(1025),
            "1 to 4096 in total",
        ),
        (
            "/appearance/table/scratches",
            "appearance.table.scratches",
            json!(1001),
            "between 0 and 1000",
        ),
        (
            "/appearance/table/max_scratch_length_mm",
            "appearance.table.max_scratch_length_mm",
            json!(201.0),
            "between 4 and 200 mm",
        ),
        (
            "/scene/cameras/1/resolution",
            "scene.cameras",
            json!([4096, 3272]),
            "at most 14000000 pixels, got 14",
        ),
        (
            "/scene/cameras/1/resolution",
            "scene.cameras",
            json!([4294967295_u32, 4294967295_u32]),
            "at most 14000000 pixels",
        ),
        (
            "/scene/cameras/0/params/distortion/iters",
            "scene.cameras[0].params.distortion.iters",
            json!(101),
            "between 0 and 100",
        ),
    ] {
        rejects(path, message, set(at, value));
    }

    // The largest values that are allowed.
    for (at, value) in [
        ("/table_size_m", json!([4.0, 4.0])),
        ("/appearance/light/samples", json!([64, 64])),
        ("/appearance/table/scratches", json!(1000)),
        ("/scene/cameras/1/resolution", json!([4096, 3072])),
    ] {
        assert!(problems(set(at, value)).is_empty(), "{at}");
    }
}

#[test]
fn long_lists_are_rejected() {
    let capsules = |n: usize| {
        move |d: &mut Value| {
            let one = d["arm_capsules"][0].clone();
            d["arm_capsules"] = vec![one; n].into();
        }
    };
    assert!(problems(capsules(256)).is_empty());
    rejects(
        "arm_capsules",
        "at most 256 entries, got 257",
        capsules(257),
    );
    rejects("scene.frames", "at most 256 entries", |d| {
        let one = d["scene"]["frames"][0].clone();
        d["scene"]["frames"] = vec![one; 300].into();
    });
}

/// A scenario may enlarge the wrist camera, so the limit holds there as well.
#[test]
fn an_enlarged_wrist_camera_keeps_the_image_limit() {
    let mut spec = Cell::built_in().spec().clone();
    let wrist = &mut spec.scene.cameras[0];
    (wrist.resolution, wrist.params.intrinsics.cx) = ([4096, 3072], 2048.0);
    let cell = Cell::built_in().with_spec(spec).unwrap();
    let cell = Workcell::from_cell(&cell, &CellDeviations::default()).unwrap();
    let error = cell.with_eye_in_hand_scale(4.0).err().unwrap().to_string();
    assert!(error.contains("14000000 pixels"), "{error}");
}

/// Every calibrated item with its uncertainty block, and the block's fields.
const BLOCKS: [(&str, &[&str]); 5] = [
    (
        "wrist_camera",
        &[
            "position_sigma_mm",
            "rotation_sigma_deg",
            "focal_sigma_px",
            "principal_sigma_px",
        ],
    ),
    (
        "external_camera",
        &[
            "position_sigma_mm",
            "rotation_sigma_deg",
            "focal_sigma_px",
            "principal_sigma_px",
        ],
    ),
    ("wrist_stereo", &["baseline_sigma_mm", "vergence_sigma_deg"]),
    (
        "external_stereo",
        &["baseline_sigma_mm", "vergence_sigma_deg"],
    ),
    ("table", &["height_sigma_mm"]),
];

/// A file that ends too early has no field to name; the message is about the file itself.
#[test]
fn a_truncated_file_is_named_as_a_whole() {
    for text in ["", "{", "{ \"format\": \"vg-cell/1\", "] {
        let error = CellSpec::from_json(text).unwrap_err();
        assert_eq!(error.issues.len(), 1, "{text:?}");
        assert_eq!(error.issues[0].path, "document", "{text:?}");
    }
}

/// Nobody measured a value that the file leaves out, so none is filled in.
#[test]
fn a_missing_uncertainty_is_rejected() {
    rejects(
        "document",
        "missing field `uncertainty`",
        remove("", "uncertainty"),
    );
    for field in ["pixel_noise_floor_px", "robot", "table"] {
        rejects(
            "uncertainty",
            &format!("missing field `{field}`"),
            remove("/uncertainty", field),
        );
    }
    for block in [
        "wrist_camera",
        "external_camera",
        "wrist_stereo",
        "external_stereo",
        "laser_plane",
    ] {
        let path = format!("uncertainty.{block}");
        rejects(
            &path,
            "Write null if it is not known",
            remove("/uncertainty", block),
        );
    }
    for (block, fields) in BLOCKS {
        for field in fields {
            let path = format!("uncertainty.{block}");
            rejects(&path, &format!("missing field `{field}`"), |d| {
                let block = d["uncertainty"][block].as_object_mut().unwrap();
                block.remove(*field).unwrap();
            });
        }
    }
    let one = json!({"offset_sigma_mm": 0.1});
    rejects(
        "uncertainty.laser_plane",
        "missing field `normal_sigma_deg`",
        set("/uncertainty/laser_plane", one),
    );
}

/// The error of the robot itself: valid numbers for its block.
fn robot_sigma() -> Value {
    json!({
        "position_sigma_mm": 0.2,
        "rotation_sigma_deg": 0.03,
        "joint_noise_sigma_deg": 0.004,
    })
}

/// The block may hold three numbers or be `null`. Each number is required and has its range,
/// and what the file says is what the type holds.
#[test]
fn the_robots_own_error_is_stated_completely_or_not_known() {
    let with = |value: Value| {
        let mut document = bench();
        document["uncertainty"]["robot"] = value;
        CellSpec::from_json(&document.to_string())
            .unwrap()
            .uncertainty
            .robot
    };
    assert_eq!(with(Value::Null), None);
    let expected = RobotUncertainty {
        position_sigma_mm: 0.2,
        rotation_sigma_deg: 0.03,
        joint_noise_sigma_deg: 0.004,
    };
    assert_eq!(with(robot_sigma()), Some(expected));
    assert_eq!(
        expected.for_guidance().unwrap(),
        vg_core::RobotUncertainty::from_sigmas(0.2, 0.03, 0.004).unwrap()
    );
    for (field, unit) in [
        ("position_sigma_mm", "mm"),
        ("rotation_sigma_deg", "deg"),
        ("joint_noise_sigma_deg", "deg"),
    ] {
        let path = format!("uncertainty.robot.{field}");
        let edited = |value: Option<Value>| {
            let mut block = robot_sigma();
            let map = block.as_object_mut().unwrap();
            map.remove(field).unwrap();
            if let Some(value) = value {
                map.insert(field.to_owned(), value);
            }
            move |d: &mut Value| d["uncertainty"]["robot"] = block
        };
        rejects(
            "uncertainty.robot",
            &format!("missing field `{field}`"),
            edited(None),
        );
        let range = format!("between 0 and 100 {unit}");
        rejects(&path, &range, edited(Some(json!(-0.1))));
        rejects(&path, &range, edited(Some(json!(100.5))));
        rejects(&path, "null", edited(Some(Value::Null)));
        assert!(problems(edited(Some(json!(0.0)))).is_empty(), "{path}");
    }
}

/// `null` says "not known". The file may say it, and it stays `null` when it is written again.
#[test]
fn an_uncertainty_may_be_unknown_but_not_a_number_in_it() {
    for (block, fields) in BLOCKS {
        let mut document = bench();
        document["uncertainty"][block] = Value::Null;
        let spec = CellSpec::from_json(&document.to_string()).unwrap();
        let written = serde_json::to_value(&spec).unwrap();
        assert_eq!(written["uncertainty"].get(block), Some(&Value::Null));
        for field in fields {
            let found = problems(|d| d["uncertainty"][block][field] = Value::Null);
            assert_eq!(found.len(), 1, "{block}.{field}: {found:?}");
        }
    }
    rejects(
        "uncertainty.pixel_noise_floor_px",
        "null",
        set("/uncertainty/pixel_noise_floor_px", Value::Null),
    );
}

/// A parameter can be taken as exact only when it is one, and when the file does not state its
/// uncertainty.
#[test]
fn a_name_that_may_not_count_as_exact_is_rejected() {
    let found = |names: Value, null: &[&str]| {
        let mut document = other_cell().0;
        document["uncertainty"]["assumed_exact"] = names;
        for block in null {
            document["uncertainty"][block] = Value::Null;
        }
        CellSpec::from_json(&document.to_string()).map_err(|e| e.issues)
    };
    assert!(found(json!(["wrist_camera.k3", "wrist_stereo.left.pose.rx"]), &[]).is_ok());
    // `null` is "not known", which is what the list is for.
    let stated = json!(["wrist_camera.pose.tz"]);
    assert!(found(stated.clone(), &["wrist_camera"]).is_ok());
    for (names, at, message) in [
        (stated, 0, "has an uncertainty in this file"),
        (json!(["external_camera.cy"]), 0, "has an uncertainty"),
        (
            json!(["wrist_camera.k3", "wrist_camera.k4"]),
            1,
            "not a parameter",
        ),
        (json!(["external_stereo.left.k1"]), 0, "not a parameter"),
        (json!(["robot"]), 0, "not a parameter"),
        (
            json!(["wrist_camera.k3", "wrist_camera.k3"]),
            1,
            "listed twice",
        ),
    ] {
        let issues = found(names, &[]).unwrap_err();
        assert_eq!(issues.len(), 1, "{issues:?}");
        assert_eq!(issues[0].path, format!("uncertainty.assumed_exact[{at}]"));
        assert!(issues[0].message.contains(message), "{issues:?}");
    }
    // A camera model without distortion has no `k3`.
    rejects(
        "uncertainty.assumed_exact[0]",
        "`wrist_camera.k3` is not a parameter",
        |d| {
            d["uncertainty"]["assumed_exact"] = json!(["wrist_camera.k3"]);
            d["scene"]["cameras"][0]["params"]["distortion"] = json!({"type": "none"});
        },
    );
}

/// The simulator knows the truth, so it refuses a cell that calls a wrong value exact.
#[test]
fn a_parameter_taken_as_exact_may_not_deviate() {
    let run = |names: &[&str]| {
        let cell = bench_after(|spec| {
            spec.uncertainty.assumed_exact = names.iter().map(|&n| n.to_owned()).collect();
        });
        Workcell::from_cell(&cell, &every_deviation()).map(|_| ())
    };
    run(&["wrist_stereo.right.fx"]).unwrap();
    let error = run(&["wrist_stereo.right.pose.tx"]).unwrap_err();
    assert!(
        error.to_string().contains("wrist_stereo.right.pose.tx"),
        "{error}"
    );
}

/// A block for something that the cell does not have describes nothing.
#[test]
fn an_uncertainty_without_its_item_is_rejected() {
    rejects(
        "uncertainty.laser_plane",
        "the cell has no laser_plane",
        |d| {
            d.as_object_mut().unwrap().remove("laser_plane");
        },
    );
    rejects(
        "uncertainty.external_stereo",
        "the cell has no roles.external_stereo",
        remove("/roles", "external_stereo"),
    );
}

/// The built-in cell states its uncertainties, equal to the values used so far. The external
/// camera has the values of the fixed camera of part following. Nobody has measured or modelled the
/// uncertainty of the laser plane.
#[test]
fn the_built_in_cell_states_its_uncertainties() {
    let camera = |position_sigma_mm, rotation_sigma_deg| {
        Some(Some(CameraUncertainty {
            position_sigma_mm,
            rotation_sigma_deg,
            focal_sigma_px: 0.0,
            principal_sigma_px: 0.0,
        }))
    };
    let pair = Some(Some(StereoUncertainty {
        baseline_sigma_mm: 0.05,
        vergence_sigma_deg: 0.02,
    }));
    let expected = CellUncertainty {
        pixel_noise_floor_px: 0.15,
        robot: None,
        table: Some(TableUncertainty {
            height_sigma_mm: 0.20,
        }),
        wrist_camera: camera(0.15, 0.05),
        external_camera: camera(0.3, 0.02),
        wrist_stereo: pair,
        external_stereo: pair,
        laser_plane: Some(None),
        tools: ToolUncertainties::new(),
        assumed_exact: Vec::new(),
    };
    assert_eq!(Cell::built_in().spec().uncertainty, expected);
}

/// The problems that keep the simulator from running a valid cell.
fn unsupported_by_the_simulator(edit: impl FnOnce(&mut Value)) -> Vec<Issue> {
    let mut document = bench();
    edit(&mut document);
    let spec = CellSpec::from_json(&document.to_string()).unwrap();
    let cell = Cell::built_in().with_spec(spec).unwrap();
    match Workcell::from_cell(&cell, &CellDeviations::default()) {
        Ok(_) => Vec::new(),
        Err(SimError::UnsupportedCell(e)) => e.issues,
        Err(other) => panic!("{other}"),
    }
}

/// These fields are valid, but no run uses them.
#[test]
fn a_value_that_nothing_reads_yet_is_refused_by_name() {
    assert!(unsupported_by_the_simulator(|_| {}).is_empty());
    let sigma = "/uncertainty/external_camera/position_sigma_mm";
    assert!(unsupported_by_the_simulator(set(sigma, json!(0.31))).is_empty());
    let laser_sigma = json!({"offset_sigma_mm": 0.1, "normal_sigma_deg": 0.05});
    for (at, path, value) in [
        ("/uncertainty/robot", "uncertainty.robot", robot_sigma()),
        (
            "/uncertainty/laser_plane",
            "uncertainty.laser_plane",
            laser_sigma,
        ),
    ] {
        let found = unsupported_by_the_simulator(set(at, value));
        assert_eq!(found.len(), 1, "{path}: {found:?}");
        assert_eq!(found[0].path, path);
        assert!(
            found[0].message.contains("does not read this field yet"),
            "{found:?}"
        );
    }
}

/// Nothing draws or reads a laser in the scene, so its values must not be accepted in silence.
#[test]
fn a_laser_in_the_scene_is_refused_until_something_uses_it() {
    let found = unsupported_by_the_simulator(|d| {
        let mut laser = laser_in_plane();
        laser.camera = Some("cam_ext".to_owned());
        laser.power_w = Some(5.0);
        d["scene"]["lasers"] = json!([laser]);
        d["roles"]["laser"] = json!("laser");
    });
    assert_eq!(found.len(), 1, "{found:?}");
    assert_eq!(found[0].path, "roles.laser");
    assert!(found[0].message.contains("nothing draws"), "{found:?}");
}

/// What belongs to the robot may have any valid value: its names, its home pose, its capsules
/// and its pedestal.
#[test]
fn nothing_about_the_robot_must_be_as_in_the_built_in_cell() {
    let manifest = BUILT_IN_ROBOT_JSON.replacen("\"id\": \"ur5e\"", "\"id\": \"other\"", 1);
    assert_ne!(manifest, BUILT_IN_ROBOT_JSON);
    let manifest: RobotManifest = serde_json::from_str(&manifest).unwrap();
    let mut document: Value =
        serde_json::from_str(&bench().to_string().replace("\"ur5e", "\"arm")).unwrap();
    document["scene"]["robots"][0]["initial_q"][0] = json!(0.01);
    document["arm_capsules"] = json!([]);
    document["pedestal_size_m"] = json!([0.3, 0.3]);
    let spec = CellSpec::from_json(&document.to_string()).unwrap();
    let cell = Cell::test(spec, manifest).unwrap();
    let workcell = Workcell::nominal(&cell).unwrap();
    assert_eq!(workcell.home_q()[0], 0.01);
    assert!(crate::arm_capsules(&workcell, workcell.home_q()).is_empty());
}

/// No number takes the place of a `null`: the simulator says which one it needs.
#[test]
fn an_unknown_uncertainty_that_perception_needs_is_refused_by_name() {
    for (block, _) in BLOCKS {
        let path = format!("uncertainty.{block}");
        let found = unsupported_by_the_simulator(|d| d["uncertainty"][block] = Value::Null);
        assert_eq!(found.len(), 1, "{block}: {found:?}");
        assert_eq!(found[0].path, path);
        assert!(found[0].message.contains("null"), "{found:?}");
    }
}

/// The simulator has one focal and one principal point uncertainty for both cameras.
#[test]
fn cameras_with_different_lens_uncertainties_are_refused() {
    for field in ["focal_sigma_px", "principal_sigma_px"] {
        for camera in ["wrist_camera", "external_camera"] {
            let found = unsupported_by_the_simulator(|d| {
                d["uncertainty"][camera][field] = json!(0.5);
            });
            assert_eq!(found.len(), 1, "{field}: {found:?}");
            assert_eq!(found[0].path, "uncertainty.external_camera");
        }
        let both = unsupported_by_the_simulator(|d| {
            d["uncertainty"]["wrist_camera"][field] = json!(0.5);
            d["uncertainty"]["external_camera"][field] = json!(0.5);
        });
        assert!(both.is_empty(), "{both:?}");
    }
}

/// A quaternion written with six digits or more is made exact, and one with full precision
/// keeps every bit.
#[test]
fn a_rotation_with_few_digits_is_normalised() {
    let angle = 0.7_f64;
    let exact = [0.0, (0.5 * angle).sin(), 0.0, (0.5 * angle).cos()];
    let read = |rotation: [f64; 4]| {
        let mut document = bench();
        document["scene"]["rigs"][0]["parent_se3_self"]["rotation"] = json!(rotation);
        document["appearance"]["light"]["rotation_xyzw"] = json!([0.0, 0.0, 0.0, 1.0 + 5e-7]);
        with_tool(&mut document);
        document["tools"][0]["parent_se3_self"]["rotation"] = json!(rotation);
        let text = document.to_string();
        let parsed = parse_json::<CellSpec>(&text).map(|mut spec| {
            spec.normalise_rotations();
            spec
        });
        let spec = parsed.unwrap();
        let light = spec.appearance.light.rotation_xyzw;
        let q = spec.scene.rigs[0].parent_se3_self.rotation;
        let tool = spec.tools[0].parent_se3_self.rotation;
        assert_eq!(tool, q);
        ([q.i, q.j, q.k, q.w], light)
    };
    assert_eq!(read(exact).0, exact);
    let short = exact.map(|v| (v * 1e7).round() / 1e7);
    let (q, light) = read(short);
    let norm = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    assert!((norm - 1.0).abs() < 1e-15, "{norm}");
    assert!(q.iter().zip(short).all(|(a, b)| (a - b).abs() < 1e-6));
    assert_eq!(light, [0.0, 0.0, 0.0, 1.0]);

    // From end to end: 5e-7 off is accepted, 2e-6 off is not.
    let scaled = |by: f64| {
        set(
            "/scene/cameras/1/parent_se3_self/rotation",
            json!([by, 0.0, 0.0, 0.0]),
        )
    };
    assert!(problems(scaled(1.0 + 5e-7)).is_empty());
    rejects(
        "scene.cameras[1].parent_se3_self",
        "unit length",
        scaled(1.0 + 2e-6),
    );
}

/// Syntax errors and trailing text are problems of the whole document.
#[test]
fn a_broken_document_is_rejected_with_its_line() {
    let cut = &BUILT_IN_CELL_JSON[..BUILT_IN_CELL_JSON.len() / 2];
    let error = CellSpec::from_json(cut).err().unwrap().to_string();
    assert!(error.contains("line"), "{error}");
    let error = CellSpec::from_json(&format!("{BUILT_IN_CELL_JSON} {{}}"))
        .err()
        .unwrap();
    assert!(error.to_string().contains("trailing"), "{error}");
}

#[test]
fn a_problem_in_a_file_is_reported_with_the_file() {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/cells");
    let error = Cell::load(&folder.join("no-such-cell.json")).err().unwrap();
    assert!(error.to_string().contains("no-such-cell.json"), "{error}");

    // The robot of a cell file is looked up next to that file.
    let path = std::env::temp_dir().join(format!("vg-cell-{}.json", std::process::id()));
    std::fs::write(&path, BUILT_IN_CELL_JSON).unwrap();
    let error = Cell::load(&path).err().unwrap().to_string();
    std::fs::remove_file(&path).unwrap();
    assert!(
        error.contains("scene.robots[0].manifest: cannot read"),
        "{error}"
    );
    assert!(error.contains("scripts/fetch_robot.py"), "{error}");
}

/// A cell without an item has none: the simulation refuses it by name and invents nothing.
#[test]
fn a_missing_role_is_reported_and_not_filled_in() {
    let refused = |cell: &Cell, path: &str| {
        let error = Workcell::from_cell(cell, &CellDeviations::default())
            .err()
            .unwrap()
            .to_string();
        assert!(error.contains(&format!("{path}: missing")), "{error}");
    };
    let no_external = bench_after(|s| {
        s.roles.external_camera = None;
        s.uncertainty.external_camera = None;
    });
    refused(&no_external, "roles.external_camera");
    let no_wrist = bench_after(|s| {
        s.roles.wrist_camera = None;
        s.uncertainty.wrist_camera = None;
        s.laser_plane = None;
        s.uncertainty.laser_plane = None;
    });
    refused(&no_wrist, "roles.wrist_camera");
    // A cell without a laser plane runs, and nobody is told of one. A deviation of it would be
    // ignored, so it is refused.
    let no_laser = bench_after(|s| {
        s.laser_plane = None;
        s.uncertainty.laser_plane = None;
    });
    let cell = Workcell::from_cell(&no_laser, &CellDeviations::default()).unwrap();
    assert!(cell.assumed_calibration().inner().laser_plane.is_none());
    assert!(cell.true_calibration().inner().laser_plane.is_none());
    let error = Workcell::from_cell(&no_laser, &every_deviation()).err();
    let error = error.unwrap().to_string();
    assert!(error.contains("laser_mismatch"), "{error}");

    let no_stereo = bench_after(|s| {
        no_wrist_pair(s);
        no_external_pair(s);
    });
    let mut deviations = every_deviation();
    deviations.stereo = StereoCalibrationMismatch::default();
    let cell = Workcell::from_cell(&no_stereo, &deviations).unwrap();
    let poses = cell.resolve_true_poses(&Q);
    assert!(poses.world_se3_cam_eih_stereo.is_none());
    assert!(poses.world_se3_cam_ext_stereo.is_none());
    assert!(cell.assumed_world_se3_cam_eih_stereo(&Q).is_none());
    assert!(cell.assumed_world_se3_cam_ext_stereo().is_none());
    assert!(cell.assumed_calibration().inner().wrist_stereo.is_none());
    assert!(cell.true_calibration().inner().external_stereo.is_none());
}

/// The external camera moves with its deviation. A table or stereo pair that hangs on it would
/// be in one place for the scene and in another for the calibration.
#[test]
fn nothing_hangs_on_an_item_that_a_deviation_moves() {
    let camera = Cell::built_in().spec().scene.cameras[1]
        .parent_se3_self
        .inverse();
    // `item` stays where it is, but hangs on the external camera.
    let hang = move |item: &mut Value| {
        let pose = item["parent_se3_self"].clone();
        let pose = camera * serde_json::from_value::<Isometry3<f64>>(pose).unwrap();
        item["parent_se3_self"] = json!(pose);
        item["parent"] = json!("cam_ext");
    };
    let message = "`cam_ext` is in scene.cameras";
    rejects("scene.frames[0].parent", message, |d| {
        hang(&mut d["scene"]["frames"][0]);
    });
    rejects("scene.rigs[1].parent", message, |d| {
        hang(&mut d["scene"]["rigs"][1]);
    });
    // The table through a frame, and a sensor through two.
    let mounts = |d: &mut Value| {
        let mut mount = d["scene"]["frames"][0].clone();
        mount["id"] = json!("mount");
        hang(&mut mount);
        d["scene"]["frames"].as_array_mut().unwrap().push(mount);
    };
    rejects("scene.frames[1].parent", message, |d| {
        mounts(d);
        d["scene"]["frames"][0]["parent"] = json!("mount");
        d["scene"]["frames"][0]["parent_se3_self"] = json!(Isometry3::<f64>::identity());
    });
    rejects("scene.frames[1].parent", message, |d| {
        let table = d["scene"]["frames"][0]["parent_se3_self"].clone();
        mounts(d);
        let table: Isometry3<f64> = serde_json::from_value(table).unwrap();
        for i in [4, 5] {
            let rig = &d["scene"]["rigs"][1]["parent_se3_self"];
            let rig: Isometry3<f64> = serde_json::from_value(rig.clone()).unwrap();
            let camera = &mut d["scene"]["cameras"][i];
            let pose = camera["parent_se3_self"].clone();
            let pose = serde_json::from_value::<Isometry3<f64>>(pose).unwrap();
            let pose = table.inverse() * rig * pose;
            camera["parent_se3_self"] = json!(pose);
            camera["parent"] = json!("mount");
        }
    });
    let laser = problems(|d| {
        let mut laser = laser_in_plane();
        laser.parent = FrameRef::from("cam_eih");
        d["scene"]["lasers"] = json!([laser]);
        d["roles"]["laser"] = json!("laser");
    });
    assert_eq!(laser[0].path, "scene.lasers[0].parent", "{laser:?}");
}

/// Catches most rotations whose four numbers are in another order.
#[test]
fn every_camera_sees_the_centre_of_the_table() {
    let upwards = json!([0.0, 0.0, 0.0, 1.0]);
    rejects(
        "roles.external_camera",
        "behind",
        set("/scene/cameras/1/parent_se3_self/rotation", upwards),
    );
    rejects(
        "roles.wrist_camera",
        "behind",
        set(
            "/scene/cameras/0/parent_se3_self/rotation",
            json!([1.0, 0.0, 0.0, 0.0]),
        ),
    );
    let aside = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), 0.6);
    rejects(
        "roles.external_stereo.right",
        "320 x 240",
        |d: &mut Value| {
            d["scene"]["cameras"][5]["parent_se3_self"]["rotation"] = json!(aside);
            d["scene"]["cameras"][5]["resolution"] = json!([320, 240]);
            d["scene"]["cameras"][5]["params"]["intrinsics"]["cx"] = json!(160.0);
            d["scene"]["cameras"][5]["params"]["intrinsics"]["cy"] = json!(120.0);
        },
    );
}

/// The camera's own pose is only one of the causes, so the message names the others too.
#[test]
fn an_unseen_table_names_every_possible_cause() {
    let table = "`table`";
    let found = problems(set(
        "/scene/frames/0/parent_se3_self/translation/0",
        json!(3.0),
    ));
    let of = |path: &str| {
        let issue = found.iter().find(|i| i.path == path);
        &issue.unwrap_or_else(|| panic!("{path}: {found:?}")).message
    };
    let fixed = of("roles.external_camera");
    assert!(
        fixed.contains(table) && !fixed.contains("initial_q"),
        "{fixed}"
    );
    let turned = problems(set("/scene/robots/0/initial_q/0", json!(2.0)));
    let wrist = turned.iter().find(|i| i.path == "roles.wrist_camera");
    let wrist = &wrist.expect("refused").message;
    for cause in ["x, y, z, w", table, "initial_q"] {
        assert!(wrist.contains(cause), "{wrist}");
    }
}

#[test]
fn a_misspelt_field_is_found_even_when_it_is_null() {
    for (at, path) in [
        (
            "/scene/cameras/0/params/intrinsics",
            "scene.cameras[0].params.intrinsics.skwe",
        ),
        (
            "/scene/cameras/0/params/distortion",
            "scene.cameras[0].params.distortion.skwe",
        ),
        (
            "/scene/cameras/0/parent_se3_self",
            "scene.cameras[0].parent_se3_self.skwe",
        ),
        ("/laser_plane", "laser_plane.skwe"),
        ("/uncertainty", "uncertainty.skwe"),
        ("/appearance/table", "appearance.table.skwe"),
    ] {
        let found = problems(|d| d.pointer_mut(at).unwrap()["skwe"] = Value::Null);
        assert_eq!(found.len(), 1, "{path}: {found:?}");
        assert!(found[0].path.starts_with(path), "{}", found[0]);
        assert!(found[0].message.contains("unknown field"), "{}", found[0]);
    }
    // An optional field of the scene may say that it is empty.
    let empty = problems(|d| {
        d["scene"]["lights"] = json!([]);
        d["scene"]["enclosures"] = json!([]);
        d["scene"]["ambient"] = Value::Null;
        d["scene"]["cameras"][0]["optics"] = Value::Null;
        d["scene"]["cameras"][0]["film"] = Value::Null;
        d["scene"]["rigs"][0]["layout"] = Value::Null;
    });
    assert!(empty.is_empty(), "{empty:?}");
}

/// What the program does not use is refused instead of ignored.
#[test]
fn items_that_nothing_uses_are_rejected() {
    let pose = json!({"rotation": [0.0, 0.0, 0.0, 1.0], "translation": [0.0, 0.0, 2.0]});
    let light = json!({"id": "lamp", "parent": "world", "parent_se3_self": pose,
        "power_w": 5.0, "color": [1.0, 1.0, 1.0], "shape": {"type": "point", "radius_m": 0.01}});
    let unused = "not used by vg-cell/1";
    rejects("scene.lights", unused, |d| {
        d["scene"]["lights"] = json!([light]);
    });
    rejects("scene.ambient", unused, |d| {
        d["scene"]["ambient"] = json!({"radiance": 0.1});
    });
    rejects("scene.cameras[1].film", unused, |d| {
        d["scene"]["cameras"][1]["film"] = json!({"axis_rad": 0.0});
    });
    rejects("scene.cameras[6]", unused, |d| {
        let mut extra = d["scene"]["cameras"][0].clone();
        extra["id"] = json!("spare");
        d["scene"]["cameras"].as_array_mut().unwrap().push(extra);
    });
    rejects("scene.lasers[0]", unused, |d| {
        d["scene"]["lasers"] = json!([laser_in_plane()]);
    });
    rejects("scene.frames[1]", unused, |d| {
        let frame = json!({"id": "spare", "parent": "world", "parent_se3_self": pose});
        d["scene"]["frames"].as_array_mut().unwrap().push(frame);
    });
    rejects("scene.rigs[2]", unused, |d| {
        let rig = json!({"id": "spare", "parent": "table", "parent_se3_self": pose});
        d["scene"]["rigs"].as_array_mut().unwrap().push(rig);
    });
    rejects("scene.robots[0].reflectance", unused, |d| {
        d["scene"]["robots"][0]["reflectance"] = json!(0.4);
    });
}

/// A frame that only carries another frame is used when a sensor or the table is at the end.
#[test]
fn a_chain_of_frames_is_used_as_a_whole() {
    let identity = json!(Isometry3::<f64>::identity());
    let chain = |d: &mut Value| {
        for (id, parent) in [("post", "world"), ("arm", "post")] {
            let frame = json!({"id": id, "parent": parent, "parent_se3_self": identity});
            d["scene"]["frames"].as_array_mut().unwrap().push(frame);
        }
    };
    let used = problems(|d| {
        chain(d);
        d["scene"]["cameras"][1]["parent"] = json!("arm");
    });
    assert!(used.is_empty(), "{used:?}");
    let unused = problems(chain);
    let paths: Vec<_> = unused.iter().map(|i| i.path.as_str()).collect();
    assert_eq!(paths, ["scene.frames[1]", "scene.frames[2]"]);
}

/// The renderer would replace each of these values by another one.
#[test]
fn values_that_the_renderer_would_change_are_rejected() {
    rejects(
        "appearance.ambient_fraction",
        "between 0 and 0.95",
        set("/appearance/ambient_fraction", json!(0.96)),
    );
    rejects(
        "appearance.table.max_scratch_length_mm",
        "between 4 and 200 mm",
        set("/appearance/table/max_scratch_length_mm", json!(3.9)),
    );
    let up = json!([1.0, 0.0, 0.0, 0.0]);
    rejects(
        "appearance.light",
        "shine down on the table",
        set("/appearance/light/rotation_xyzw", up),
    );
    rejects(
        "appearance.light",
        "shine down on the table",
        set("/appearance/light/position_m/2", json!(-0.5)),
    );
}

#[test]
fn a_laser_deviation_is_applied_in_full_or_refused() {
    let mut spec = Cell::built_in().spec().clone();
    spec.laser_plane.as_mut().unwrap().offset_m = 0.012;
    let cell = Cell::built_in().with_spec(spec).unwrap();
    let with = |offset_mm: f64| {
        let mut deviations = CellDeviations::default();
        deviations.laser.offset_mm = offset_mm;
        Workcell::from_cell(&cell, &deviations)
    };
    let truth = with(-5.0)
        .unwrap()
        .true_calibration()
        .inner()
        .laser_plane
        .unwrap();
    assert!((truth.offset_m - 0.007).abs() < 1e-15, "{truth:?}");
    for (offset_mm, message) in [
        (-13.0, "behind the camera"),
        (f64::NAN, "laser_mismatch.offset_mm"),
        (f64::INFINITY, "laser_mismatch.offset_mm"),
    ] {
        let error = with(offset_mm).err().expect("refused").to_string();
        assert!(error.contains(message), "{error}");
    }
    let mut deviations = CellDeviations::default();
    deviations.cameras.ext_d_mm[1] = f64::NAN;
    let error = Workcell::from_cell(&cell, &deviations).err().unwrap();
    assert!(error.to_string().contains("ext_d_mm[1]"), "{error}");
}

#[test]
fn a_stereo_deviation_is_applied_in_full_or_refused() {
    let with = |cell: &Cell, field: &str, value: f64| {
        let mut stereo = json!(StereoCalibrationMismatch::default());
        stereo[field] = json!(value);
        let deviations = CellDeviations {
            stereo: serde_json::from_value(stereo).unwrap(),
            ..CellDeviations::default()
        };
        Workcell::from_cell(cell, &deviations)
    };
    // Without the pair there is nothing to deviate. The other pair is not affected.
    let (no_wrist, no_external) = (bench_after(no_wrist_pair), bench_after(no_external_pair));
    let fields = json!(StereoCalibrationMismatch::default());
    let fields: Vec<&String> = fields.as_object().unwrap().keys().collect();
    assert_eq!(fields.len(), 8);
    for field in fields {
        let (lacks, has, role) = if field.starts_with("eih_") {
            (&no_wrist, &no_external, "roles.wrist_stereo")
        } else {
            (&no_external, &no_wrist, "roles.external_stereo")
        };
        let error = with(lacks, field, 0.5).err().expect(field).to_string();
        assert!(
            error.contains(&format!("stereo_mismatch.{field}")),
            "{error}"
        );
        assert!(error.contains(role), "{error}");
        assert!(with(has, field, 0.5).is_ok(), "{field}");
    }

    // The pairs of the built-in cell are 80 mm and 240 mm wide.
    let bench = Cell::built_in();
    for (field, width_mm) in [("eih_baseline_mm", 80.0), ("ext_baseline_mm", 240.0)] {
        assert!(with(bench, field, 1.0 - width_mm).is_ok(), "{field}");
        for value in [-width_mm, -1.0 - width_mm, -1000.0] {
            let error = with(bench, field, value).err().expect(field).to_string();
            assert!(
                error.contains(&format!("stereo_mismatch.{field}")),
                "{error}"
            );
            assert!(error.contains("+X side"), "{error}");
        }
    }
}

/// Another external camera takes the place of the first one on its mount.
#[test]
fn an_external_camera_on_a_rig_can_be_replaced() {
    let mount = Isometry3::translation(0.2, -0.1, 0.4);
    let cell = bench_after(|spec| {
        let mut rig = spec.scene.rigs[1].clone();
        (rig.id, rig.parent_se3_self) = ("mast".to_owned(), mount);
        rig.parent = FrameRef::world();
        spec.scene.rigs.push(rig);
        let camera = &mut spec.scene.cameras[1];
        assert_eq!(camera.id, "cam_ext");
        camera.parent = FrameRef::from("mast");
        camera.parent_se3_self = mount.inverse() * camera.parent_se3_self;
    });
    let camera = Cell::built_in().spec().camera("cam_ext").unwrap();
    let table = anchored_pose(&cell.spec().scene, "table").unwrap().1;
    let table_se3_camera =
        table.inverse() * Isometry3::translation(0.03, 0.02, 0.1) * camera.parent_se3_camera;
    let external = ExternalCameraOverride {
        table_se3_camera,
        params: camera.params,
        resolution: camera.resolution,
    };
    let replaced = cell.with_external_camera(&external).unwrap();
    let (_, pose) = anchored_pose(&replaced.spec().scene, "cam_ext").unwrap();
    let d = pose.inverse() * table * table_se3_camera;
    assert!(d.translation.vector.norm() < 1e-14, "{d}");
    assert!(d.rotation.angle() < 1e-7, "{d}");
}

/// Only the check runs here: no value is large enough to be built.
#[test]
fn values_out_of_range_are_rejected_with_the_range() {
    for (at, path, value, message) in [
        (
            "/appearance/light/samples",
            "appearance.light.samples",
            json!([1_000_000_000_u64, 10_000_000_000_u64]),
            "1 to 4096 in total, got 1000000000 x 10000000000",
        ),
        (
            "/appearance/light/samples",
            "appearance.light.samples",
            json!([4097, 1]),
            "1 to 4096 in total",
        ),
        (
            "/table_size_m/0",
            "table_size_m[0]",
            json!(0.049),
            "between 0.05 and 4 m, got 0.049",
        ),
        (
            "/scene/cameras/1/params/intrinsics/fx",
            "scene.cameras[1].params.intrinsics.fx",
            json!(9.0),
            "between 10 and 100000 px, got 9",
        ),
        (
            "/scene/cameras/1/params/intrinsics/fy",
            "scene.cameras[1].params.intrinsics.fy",
            json!(1e9),
            "between 10 and 100000 px",
        ),
        (
            "/scene/cameras/1/params/distortion/k3",
            "scene.cameras[1].params.distortion.k3",
            json!(-1e6),
            "between -100 and 100, got -1000000",
        ),
        (
            "/scene/cameras/1/parent_se3_self/translation/0",
            "scene.cameras[1].parent_se3_self.translation[0]",
            json!(-491.9),
            "between -10 and 10 m, got -491.9",
        ),
        (
            "/floor_z_m",
            "floor_z_m",
            json!(-750.0),
            "between -10 and 10 m",
        ),
        (
            "/laser_plane/offset_m",
            "laser_plane.offset_m",
            json!(215.0),
            "at most 10 m",
        ),
        (
            "/uncertainty/table/height_sigma_mm",
            "uncertainty.table.height_sigma_mm",
            json!(1e300),
            "between 0 and 100 mm",
        ),
        (
            "/appearance/table/grain_contrast",
            "appearance.table.grain_contrast",
            json!(1.1),
            "between 0 and 1",
        ),
    ] {
        rejects(path, message, set(at, value));
    }
    // Two large images are too many together.
    rejects("scene.cameras", "14000000 pixels, got", |d| {
        for i in [1, 4] {
            d["scene"]["cameras"][i]["resolution"] = json!([3000, 3000]);
        }
    });
}

/// A cell in which every value that the simulator reads differs from the built-in cell.
const OTHER_CELL: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/other-cell.json");

fn other_cell() -> (Value, Cell) {
    let document = serde_json::from_str(&std::fs::read_to_string(OTHER_CELL).unwrap()).unwrap();
    (document, Cell::load(Path::new(OTHER_CELL)).unwrap())
}

/// The numbers and names of a document with their paths. A rotation is one value.
fn leaves(value: &Value, path: &str, out: &mut Vec<(String, Value)>) {
    match value {
        Value::Object(map) if !map.is_empty() => {
            for (key, value) in map {
                let dot = if path.is_empty() { "" } else { "." };
                leaves(value, &format!("{path}{dot}{key}"), out);
            }
        }
        Value::Array(items) if !path.contains("rotation") => {
            for (i, value) in items.iter().enumerate() {
                leaves(value, &format!("{path}[{i}]"), out);
            }
        }
        _ => out.push((path.to_owned(), value.clone())),
    }
}

/// Keeps the test cell useful: a new field must differ in it, or be listed here with the reason.
#[test]
fn every_value_of_the_other_cell_differs_from_the_built_in_cell() {
    let equal_by_rule = [
        "format",
        "scene.version",
        // The robot stands at the origin of the world. Another robot has its own test.
        "scene.robots[0].parent_se3_self",
        "scene.robots[0].manifest",
        // What nothing reads yet: another value is refused.
        "uncertainty.external_camera.position_sigma_mm",
        "uncertainty.external_camera.rotation_sigma_deg",
        "uncertainty.laser_plane",
        "uncertainty.robot",
    ];
    let list = |document: &Value| {
        let mut out = Vec::new();
        leaves(document, "", &mut out);
        out
    };
    let (built_in, other) = (list(&bench()), list(&other_cell().0));
    let mut same = Vec::new();
    for (path, value) in &built_in {
        let exempt = equal_by_rule.iter().any(|p| path.starts_with(p))
            || path.ends_with(".type")
            // Two items on the same link or in the world.
            || path.ends_with(".parent");
        let other = other.iter().find(|(p, _)| p == path);
        let (_, other) = other.unwrap_or_else(|| panic!("the other cell has no {path}"));
        if value == other && !exempt {
            same.push(path);
        }
    }
    assert!(same.is_empty(), "equal in both cells: {same:?}");
}

/// Every value of a user's cell arrives where the simulator, perception or the renderer uses it.
/// The expected values come from the document and not from the types under test.
#[test]
fn every_value_of_a_cell_reaches_its_place_of_use() {
    let (d, cell) = other_cell();
    let workcell = Workcell::from_cell(&cell, &CellDeviations::default()).unwrap();
    let assumed = workcell.assumed_calibration().inner();
    let truth = workcell.true_calibration().inner();
    let number = |at: &str| d.pointer(at).and_then(Value::as_f64).unwrap();
    let pose = |list: &str, i: usize| -> Isometry3<f64> {
        serde_json::from_value(d["scene"][list][i]["parent_se3_self"].clone()).unwrap()
    };
    let near = |a: &Isometry3<f64>, b: &Isometry3<f64>, name: &str| {
        let d = a.inverse() * b;
        let error = d.translation.vector.norm() + d.rotation.angle();
        assert!(error < 1e-7, "{name}: {a} {b}");
    };

    // Poses, composed by hand along the chain of each item.
    let room = pose("frames", 1);
    let table = room * pose("frames", 0);
    let (head, gantry) = (pose("rigs", 0), room * pose("rigs", 1));
    let home: Vec<f64> =
        serde_json::from_value(d["scene"]["robots"][0]["initial_q"].clone()).unwrap();
    let poses = workcell.resolve_true_poses(&home);
    let tcp = poses.world_se3_tcp;
    let (wrist_l, wrist_r) = poses.world_se3_cam_eih_stereo.unwrap();
    let (ceiling_l, ceiling_r) = poses.world_se3_cam_ext_stereo.unwrap();
    near(&poses.world_se3_table, &table, "table");
    near(assumed.world_se3_table().unwrap(), &table, "assumed table");
    let (wrist_pair, ceiling_pair) = (
        assumed.wrist_stereo.as_ref().unwrap(),
        assumed.external_stereo.as_ref().unwrap(),
    );
    for (i, world_se3_camera, anchor, chain, assumed, truth) in [
        (
            0,
            poses.world_se3_cam_eih,
            tcp,
            head,
            assumed.wrist_camera().unwrap(),
            truth.wrist_camera().unwrap(),
        ),
        (
            1,
            poses.world_se3_cam_ext,
            Isometry3::identity(),
            room,
            assumed.external_camera().unwrap(),
            truth.external_camera().unwrap(),
        ),
        (
            2,
            wrist_l,
            tcp,
            head,
            &wrist_pair.left,
            &truth.wrist_stereo.as_ref().unwrap().left,
        ),
        (
            3,
            wrist_r,
            tcp,
            head,
            &wrist_pair.right,
            &truth.wrist_stereo.as_ref().unwrap().right,
        ),
        (
            4,
            ceiling_l,
            Isometry3::identity(),
            gantry,
            &ceiling_pair.left,
            &truth.external_stereo.as_ref().unwrap().left,
        ),
        (
            5,
            ceiling_r,
            Isometry3::identity(),
            gantry,
            &ceiling_pair.right,
            &truth.external_stereo.as_ref().unwrap().right,
        ),
    ] {
        let expected = chain * pose("cameras", i);
        let name = d["scene"]["cameras"][i]["id"].to_string();
        near(&world_se3_camera, &(anchor * expected), &name);
        for calibration in [assumed, truth] {
            near(&calibration.parent_se3_camera, &expected, &name);
            let camera = &d["scene"]["cameras"][i];
            assert_eq!(json!(calibration.params), camera["params"], "{name}");
            assert_eq!(
                json!(calibration.resolution),
                camera["resolution"],
                "{name}"
            );
        }
    }

    // Calibration results.
    assert_eq!(assumed.version, d["calibration_version"].as_str().unwrap());
    let (told, real) = (assumed.laser_plane.unwrap(), truth.laser_plane.unwrap());
    let plane = &d["laser_plane"];
    assert_eq!(json!(told.normal_cam), plane["normal"]);
    assert_eq!(json!(told.offset_m), plane["offset_m"]);
    // The simulator gives the true normal length 1 again, which can change its last digit.
    let turned = Vector3::from(told.normal_cam) - Vector3::from(real.normal_cam);
    assert!(turned.norm() < 1e-15, "{turned}");
    assert_eq!(real.offset_m, told.offset_m);
    let sigma = |at: &str| number(&format!("/uncertainty/{at}"));
    let u = &assumed.uncertainty;
    for (used, at) in [
        (u.pixel_noise_floor_px, "pixel_noise_floor_px"),
        (u.eih_pos_sigma_mm, "wrist_camera/position_sigma_mm"),
        (u.eih_rot_sigma_deg, "wrist_camera/rotation_sigma_deg"),
        (u.focal_sigma_px, "wrist_camera/focal_sigma_px"),
        (u.principal_sigma_px, "wrist_camera/principal_sigma_px"),
        (u.table_z_sigma_mm, "table/height_sigma_mm"),
        (
            wrist_pair.baseline_sigma_mm,
            "wrist_stereo/baseline_sigma_mm",
        ),
        (
            wrist_pair.vergence_sigma_deg,
            "wrist_stereo/vergence_sigma_deg",
        ),
        (
            ceiling_pair.baseline_sigma_mm,
            "external_stereo/baseline_sigma_mm",
        ),
        (
            ceiling_pair.vergence_sigma_deg,
            "external_stereo/vergence_sigma_deg",
        ),
    ] {
        assert_eq!(used, sigma(at), "{at}");
    }

    // The same sigmas by the name of each parameter, in rad, m and px.
    let errors = assumed.calibration_covariance.as_ref().unwrap();
    assert_eq!(errors.labels().len(), 2 * 10);
    for (i, label) in errors.labels().iter().enumerate() {
        let (camera, parameter) = label.split_once('.').unwrap();
        let (field, unit) = match parameter {
            "pose.rx" | "pose.ry" | "pose.rz" => {
                ("rotation_sigma_deg", std::f64::consts::PI / 180.0)
            }
            "pose.tx" | "pose.ty" | "pose.tz" => ("position_sigma_mm", 1e-3),
            "fx" | "fy" => ("focal_sigma_px", 1.0),
            "cx" | "cy" => ("principal_sigma_px", 1.0),
            other => panic!("no sigma for {other}"),
        };
        let expected = sigma(&format!("{camera}/{field}")) * unit;
        assert_relative_eq!(errors.matrix()[i][i].sqrt(), expected, max_relative = 1e-12);
    }
    assert_eq!(
        json!(errors.assumed_exact()),
        d["uncertainty"]["assumed_exact"]
    );
    assert_eq!(assumed.robot_uncertainty, None);
    // The arm: home pose, capsules and the tool link that a plate hangs on.
    assert_eq!(workcell.home_q(), home);
    let links = workcell.link_poses_world(&home);
    let origin = |name: &Value| {
        let link = links.iter().find(|l| name == &json!(l.name)).unwrap();
        link.world_se3_link.translation.vector
    };
    let plate = HeldPlateSpec {
        half_extents_m: [0.05, 0.04, 0.002],
        tool0_se3_plate: Isometry3::translation(0.0, 0.01, 0.002),
        surface: OccluderSurface::TARGET_PLATE,
    };
    let occluders = robot_occluders(&workcell, &home, Some(&plate));
    let capsules = d["arm_capsules"].as_array().unwrap();
    assert_eq!(occluders.capsules.len(), capsules.len());
    for (used, given) in occluders.capsules.iter().zip(capsules) {
        assert_eq!(json!(used.name), given["name"]);
        assert_eq!(json!(used.radius_m), given["radius_m"]);
        let (from, to) = (origin(&given["from_link"]), origin(&given["to_link"]));
        // The capsule on the tool link ends at the flange, so it lacks one radius there.
        let on_tool = given["from_link"] == "tool0";
        let cut = f64::from(u8::from(on_tool)) * used.radius_m;
        let start = from + (to - from).normalize() * cut;
        let (a, b) = (used.a_world.coords, used.b_world.coords);
        assert!((a - start).norm() < 1e-12, "{used:?}");
        assert!((b - to).norm() < 1e-12, "{used:?}");
    }
    let held = occluders.held_box.unwrap().world_se3_box;
    near(&held, &(tcp * plate.tool0_se3_plate), "plate");

    // What the renderer draws.
    let context = workcell.render_context();
    assert_eq!(json!(context.table_size_m()), d["table_size_m"]);
    let floor = table.translation.z + context.floor_z_table_m();
    assert!((floor - number("/floor_z_m")).abs() < 1e-12, "{floor}");
    let light = &d["appearance"]["light"];
    assert_eq!(json!(context.light_centre()), light["position_m"]);
    let rotation: [f64; 4] = serde_json::from_value(light["rotation_xyzw"].clone()).unwrap();
    let panel = Isometry3::from_parts(
        Translation3::from(context.light_centre().coords),
        UnitQuaternion::new_normalize(nalgebra::Quaternion::from(rotation)),
    );
    let samples = context.light_samples();
    assert_eq!(samples.len(), 3 * 5);
    // The first of 3 x 5 samples on a panel of 0.7 m x 0.5 m.
    let first = panel * Point3::new(-0.35 + 0.7 / 6.0, -0.25 + 0.5 / 10.0, 0.0);
    assert!(
        (samples[0] - first).norm() < 1e-12,
        "{:?} {first:?}",
        samples[0]
    );
    let used = context.appearance();
    let appearance = |at: &str| number(&format!("/appearance/{at}"));
    for (used, at) in [
        (used.ambient_frac, "ambient_fraction"),
        (used.floor_albedo, "floor_albedo"),
        (used.table.texture_seed as f64, "table/texture_seed"),
        (used.table.grain_contrast, "table/grain_contrast"),
        (used.table.scratches as f64, "table/scratches"),
        (used.table.max_scratch_len_mm, "table/max_scratch_length_mm"),
        (used.table.scratch_contrast, "table/scratch_contrast"),
    ] {
        assert_eq!(used, appearance(at), "{at}");
    }
}

/// The reference page for users lists exactly the fields that a file can have.
#[test]
fn the_book_lists_every_field_of_the_format() {
    fn fields(value: &Value, path: &str, out: &mut BTreeSet<String>) {
        match value {
            Value::Object(map) if !path.ends_with("parent_se3_self") => {
                for (key, value) in map {
                    let dot = if path.is_empty() { "" } else { "." };
                    fields(value, &format!("{path}{dot}{key}"), out);
                }
            }
            Value::Array(items) if items.first().is_some_and(Value::is_object) => {
                for item in items {
                    fields(item, &format!("{path}[]"), out);
                }
            }
            // A kind of scene item that is refused.
            Value::Array(items) if items.is_empty() => {}
            _ => {
                out.insert(path.to_owned());
            }
        }
    }
    // A cell with every optional field that is allowed.
    let mut document = other_cell().0;
    document["uncertainty"]["laser_plane"] =
        json!({"offset_sigma_mm": 0.1, "normal_sigma_deg": 0.05});
    document["uncertainty"]["robot"] = robot_sigma();
    document["scene"]["lasers"] = json!([{
        "id": "beam",
        "parent": "head",
        "parent_se3_self": {
            "rotation": [0.0004740395040406347, 0.9527530360505537, 0.031600263369635055, 0.3020974196148829],
            "translation": [0.17549476973943118, -0.009999200239920028, 0.11912370157917701],
        },
        "fan_half_angle": 0.3,
        "fan_length": 0.5,
        "wavelength_nm": 450.0,
        "beam_waist_m": 0.0002,
        "waist_distance_m": 0.3,
        "power_w": 0.01,
        "camera": "wrist",
    }]);
    document["roles"]["laser"] = json!("beam");
    with_tool(&mut document);
    let spec = CellSpec::from_json(&document.to_string()).unwrap();
    let debug = format!("{spec:#?}");
    let absent: BTreeSet<&str> = debug
        .lines()
        .filter_map(|line| line.trim().strip_suffix(": None,"))
        .collect();
    assert_eq!(
        absent.into_iter().collect::<Vec<_>>(),
        ["ambient", "film", "layout", "optics", "reflectance"],
        "add a new optional field to this test"
    );
    let mut expected = BTreeSet::new();
    fields(&serde_json::to_value(&spec).unwrap(), "", &mut expected);
    // The key is the name of the tool.
    let expected: BTreeSet<String> = expected
        .iter()
        .map(|path| path.replace(".tools.torch.", ".tools.<id>."))
        .collect();

    let page = include_str!("../../../../book/src/cell-file.md");
    let rows = page.lines().filter_map(|l| l.strip_prefix("| `"));
    let listed: Vec<String> = rows
        .map(|l| l.split('`').next().unwrap().to_owned())
        .collect();
    let unique: BTreeSet<String> = listed.iter().cloned().collect();
    assert_eq!(listed.len(), unique.len(), "a field is listed twice");
    let missing: Vec<_> = expected.difference(&unique).collect();
    let unknown: Vec<_> = unique.difference(&expected).collect();
    assert!(
        missing.is_empty() && unknown.is_empty(),
        "book/src/cell-file.md: missing {missing:?}, unknown {unknown:?}"
    );
}

/// Strong distortion maps some points far outside the view into the image. That is no view of
/// the table.
#[test]
fn a_table_that_only_the_distortion_puts_in_the_image_is_not_seen() {
    let down = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI);
    let aside = down * UnitQuaternion::from_axis_angle(&Vector3::y_axis(), 1.28_f64.atan());
    rejects("roles.external_camera", "52 deg off its axis", |d| {
        let camera = &mut d["scene"]["cameras"][1];
        camera["parent_se3_self"]["rotation"] = json!(aside);
        camera["params"]["distortion"]["k1"] = json!(-0.6);
        camera["params"]["distortion"]["k2"] = json!(0.0);
    });
}

/// Each call scales the camera as it is now, and the limit counts the cameras as they are now.
#[test]
fn the_wrist_camera_can_be_scaled_again() {
    let cell = Workcell::from_cell(Cell::built_in(), &CellDeviations::default()).unwrap();
    // 320 x 240 to 1280 x 960, to 640 x 480, to 2560 x 1920.
    let cell = cell.with_eye_in_hand_scale(4.0).unwrap();
    let cell = cell.with_eye_in_hand_scale(0.5).unwrap();
    let cell = cell.with_eye_in_hand_scale(4.0).unwrap();
    let wrist = cell.assumed_calibration().inner().wrist_camera().unwrap();
    assert_eq!(wrist.resolution, [2560, 1920]);
    assert!(cell.with_eye_in_hand_scale(2.0).is_err());
}

/// Add a tool of 120 mm.
fn with_tool(d: &mut Value) {
    d["tools"] = json!([{
        "id": "torch",
        "parent_se3_self": {"rotation": [0.0, 0.0, 0.0, 1.0], "translation": [0.0, 0.0, 0.12]},
    }]);
    d["uncertainty"]["tools"] =
        json!({"torch": {"position_sigma_mm": 0.3, "rotation_sigma_deg": 0.2}});
}

/// The tool is read as it is written, and a cell without one is written as before.
#[test]
fn a_cell_may_state_one_tool() {
    let mut document = bench();
    with_tool(&mut document);
    let spec = CellSpec::from_json(&document.to_string()).unwrap();
    let cell = Cell::built_in().with_spec(spec.clone()).unwrap();
    let tool = cell.tool().unwrap();
    assert_eq!(tool.id, "torch");
    assert_eq!(tool.parent_se3_self, Isometry3::translation(0.0, 0.0, 0.12));
    let written = serde_json::to_value(&spec).unwrap();
    assert_eq!(written["tools"], document["tools"]);
    assert_eq!(
        written["uncertainty"]["tools"],
        document["uncertainty"]["tools"]
    );

    document["uncertainty"]["tools"]["torch"] = Value::Null;
    let spec = CellSpec::from_json(&document.to_string()).unwrap();
    let written = serde_json::to_value(&spec).unwrap();
    assert_eq!(written["uncertainty"]["tools"]["torch"], Value::Null);

    assert!(Cell::built_in().tool().is_none());
    let bench = serde_json::to_value(Cell::built_in().spec()).unwrap();
    assert!(bench.get("tools").is_none() && bench["uncertainty"].get("tools").is_none());
}

#[test]
fn a_tool_that_is_not_complete_is_rejected() {
    type Edit = fn(&mut Value);
    let cases: [(&str, &str, Edit); 11] = [
        ("tools", "one tool, found 2", |d| {
            let mut second = d["tools"][0].clone();
            second["id"] = json!("gripper");
            d["tools"].as_array_mut().unwrap().push(second);
            d["uncertainty"]["tools"]["gripper"] = Value::Null;
        }),
        ("tools[0].id", "letters, digits", |d| {
            d["tools"][0]["id"] = json!("a.b");
            d["uncertainty"]["tools"] =
                json!({"a.b": {"position_sigma_mm": 0.3, "rotation_sigma_deg": 0.2}});
        }),
        ("tools[0]", "missing field `parent_se3_self`", |d| {
            d["tools"][0]
                .as_object_mut()
                .unwrap()
                .remove("parent_se3_self");
        }),
        ("tools[0].parent", "unknown field", |d| {
            d["tools"][0]["parent"] = json!("ur5e/tool0");
        }),
        ("tools[0].parent_se3_self.scale", "unknown field", |d| {
            d["tools"][0]["parent_se3_self"]["scale"] = json!(1.0);
        }),
        ("tools[0].parent_se3_self.rotation", "length 1", |d| {
            d["tools"][0]["parent_se3_self"]["rotation"] = json!([0.0, 0.0, 0.5, 0.5]);
        }),
        // Millimetres in place of metres.
        (
            "tools[0].parent_se3_self.translation[2]",
            "between -10 and 10 m",
            |d| {
                d["tools"][0]["parent_se3_self"]["translation"] = json!([0.0, 0.0, 120.0]);
            },
        ),
        (
            "uncertainty.tools.torch",
            "Write null if it is not known",
            |d| {
                d["uncertainty"].as_object_mut().unwrap().remove("tools");
            },
        ),
        ("uncertainty.tools.torch", "has no tool `torch`", |d| {
            d.as_object_mut().unwrap().remove("tools");
        }),
        (
            "uncertainty.tools.torch.position_sigma_mm",
            "between 0 and 100 mm",
            |d| {
                d["uncertainty"]["tools"]["torch"]["position_sigma_mm"] = json!(-0.3);
            },
        ),
        (
            "uncertainty.tools.torch",
            "missing field `rotation_sigma_deg`",
            |d| {
                d["uncertainty"]["tools"]["torch"] = json!({"position_sigma_mm": 0.3});
            },
        ),
    ];
    for (path, message, edit) in cases {
        rejects(path, message, |d| {
            with_tool(d);
            edit(d);
        });
    }
    // A number that is not finite is not the same as `null` for the whole tool.
    let mut document = bench();
    with_tool(&mut document);
    let mut spec = CellSpec::from_json(&document.to_string()).unwrap();
    let sigma = spec.uncertainty.tools.get_mut("torch").unwrap();
    sigma.as_mut().unwrap().position_sigma_mm = f64::NAN;
    let error = spec.validate().unwrap_err();
    assert_eq!(error.issues.len(), 1, "{error}");
    assert_eq!(
        error.issues[0].path,
        "uncertainty.tools.torch.position_sigma_mm"
    );
}

/// Perception would rely on a camera pose that is wrong. The refusal names what the cell states and
/// the error against it, and an exact pose without an error is fine.
#[test]
fn a_camera_that_the_cell_states_as_exact_may_not_have_an_error() {
    let refusal = |edit: &dyn Fn(&mut Value), deviations: &CellDeviations| {
        let mut document = bench();
        edit(&mut document);
        let spec = CellSpec::from_json(&document.to_string()).unwrap();
        let cell = Cell::built_in().with_spec(spec).unwrap();
        Workcell::nominal(&cell).expect("nothing is wrong with the cell itself");
        match Workcell::from_cell(&cell, deviations) {
            Ok(_) => None,
            Err(SimError::InvalidConfig(text)) => Some(text),
            Err(other) => panic!("{other}"),
        }
    };
    let zero = |camera: &'static str, sigma: &'static str| {
        move |d: &mut Value| d["uncertainty"][camera][sigma] = json!(0.0)
    };
    let exact = |name: &'static str| {
        move |d: &mut Value| {
            d["uncertainty"]["assumed_exact"] = json!([name]);
        }
    };
    let cameras = |cameras| CellDeviations {
        cameras,
        ..CellDeviations::default()
    };
    let moved = cameras(CalibrationMismatch {
        eih_dx_mm: 0.5,
        ext_d_mm: [0.0, 1.5, 0.0],
        ..CalibrationMismatch::default()
    });
    let turned = cameras(CalibrationMismatch {
        eih_dtilt_deg: [0.0, 0.1],
        ext_drot_deg: [0.2, 0.0, 0.0],
        ..CalibrationMismatch::default()
    });
    let pair = CellDeviations {
        stereo: StereoCalibrationMismatch {
            eih_vergence_deg: 0.1,
            ..StereoCalibrationMismatch::default()
        },
        ..CellDeviations::default()
    };
    let (mm, deg) = ("position_sigma_mm", "rotation_sigma_deg");
    let right = "wrist_stereo.right.pose.ry";
    let left = "wrist_stereo.left.pose.tx";
    type Edit<'a> = &'a dyn Fn(&mut Value);
    let refused: [(Edit, &CellDeviations, &str, &str); 7] = [
        (
            &zero("external_camera", mm),
            &moved,
            "uncertainty.external_camera.position_sigma_mm of the cell is 0",
            "an error: calibration_mismatch.ext_d_mm = [0.0,1.5,0.0]. ",
        ),
        (
            &zero("external_camera", deg),
            &turned,
            "uncertainty.external_camera.rotation_sigma_deg of the cell is 0",
            "an error: calibration_mismatch.ext_drot_deg = [0.2,0.0,0.0]. ",
        ),
        (
            &zero("wrist_camera", mm),
            &moved,
            "uncertainty.wrist_camera.position_sigma_mm of the cell is 0",
            "an error: calibration_mismatch.eih_dx_mm = 0.5. ",
        ),
        (
            &zero("wrist_camera", deg),
            &turned,
            "uncertainty.wrist_camera.rotation_sigma_deg of the cell is 0",
            "an error: calibration_mismatch.eih_dtilt_deg = [0.0,0.1]. ",
        ),
        (
            &exact(right),
            &pair,
            "uncertainty.assumed_exact of the cell has wrist_stereo.right.pose.ry",
            "an error: stereo_mismatch.eih_vergence_deg = 0.1. ",
        ),
        (
            &exact(left),
            &moved,
            "uncertainty.assumed_exact of the cell has wrist_stereo.left.pose.tx",
            "an error: calibration_mismatch.eih_dx_mm = 0.5. ",
        ),
        (
            &|d| {
                zero("wrist_camera", mm)(d);
                zero("external_camera", mm)(d);
            },
            &moved,
            "uncertainty.wrist_camera.position_sigma_mm of the cell is 0",
            "uncertainty.external_camera.position_sigma_mm of the cell is 0",
        ),
    ];
    for (edit, deviations, stated, error) in refused {
        let text = refusal(edit, deviations).expect("refused");
        assert!(text.contains(stated) && text.contains(error), "{text}");
        assert!(
            text.contains("State an uncertainty as large as the error"),
            "{text}"
        );
    }
    let fine: [(Edit, &CellDeviations); 5] = [
        (&|_| {}, &moved),
        (&zero("external_camera", mm), &turned),
        (&zero("wrist_camera", deg), &moved),
        (&zero("external_camera", mm), &pair),
        (&exact(left), &pair),
    ];
    for (edit, deviations) in fine {
        assert_eq!(refusal(edit, deviations), None);
    }
}
