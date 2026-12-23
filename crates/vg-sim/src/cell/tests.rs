use etendue_scene::{FrameSpec, LaserSpec};
use nalgebra::{Point3, Translation3, UnitQuaternion, Vector3};
use serde_json::{Value, json};

use super::*;
use crate::disturbance::{
    CalibrationMismatch, LaserCalibrationMismatch, StereoCalibrationMismatch,
};
use crate::workcell::{
    CellDeviations, DEFAULT_INITIAL_Q, FLOOR_Z_WORLD_M, PEDESTAL_SIZE_M, TABLE_TOP_SIZE_M,
    UR5E_ROBOT_ID, Workcell,
};

/// A joint state away from the home pose.
const Q: [f64; 6] = [0.31, -1.42, 1.23, -1.71, -1.48, 0.27];

/// Every field of every deviation set, except `force_grazing_incidence`, which is none.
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
            force_grazing_incidence: false,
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
    serde_json::from_str(UR5E_BENCH_CELL_JSON).unwrap()
}

/// A laser on the wrist rig that lies in the built-in cell's laser plane.
fn laser_in_plane() -> LaserSpec {
    let plane = Cell::ur5e_bench().spec().laser_plane.unwrap();
    let normal = Vector3::from(plane.normal_cam);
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

/// The built-in cell with that laser in its scene.
fn bench_with_laser() -> Cell {
    let mut spec = Cell::ur5e_bench().spec().clone();
    spec.scene.lasers.push(laser_in_plane());
    spec.roles.laser = Some("laser".to_owned());
    Cell::new(spec, Cell::ur5e_bench().robot().clone()).unwrap()
}

#[test]
fn deviations_change_the_true_scene_and_nothing_the_controller_may_know() {
    let cell = bench_with_laser();
    let before = serde_json::to_string(cell.spec()).unwrap();
    let nominal = Workcell::from_cell(&cell, &CellDeviations::default()).unwrap();
    let deviated = Workcell::from_cell(&cell, &every_deviation()).unwrap();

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
    check_true_scene(&Cell::new(spec, cell.robot().clone()).unwrap());
}

fn check_true_scene(cell: &Cell) {
    let cell = Workcell::from_cell(cell, &every_deviation()).unwrap();
    let truth = cell.true_calibration().inner();
    let poses = cell.resolve_true_poses(&Q);
    let tcp = poses.world_se3_tcp;
    let (eih_l, eih_r) = poses.world_se3_cam_eih_stereo.unwrap();
    let (ext_l, ext_r) = poses.world_se3_cam_ext_stereo.unwrap();
    let (eih, ext) = (
        truth.stereo_eih.as_ref().unwrap(),
        truth.stereo_ext.as_ref().unwrap(),
    );
    for (name, scene, calibration) in [
        (
            "wrist",
            poses.world_se3_cam_eih,
            tcp * truth.eye_in_hand.parent_se3_camera,
        ),
        ("wrist left", eih_l, tcp * eih.left.parent_se3_camera),
        ("wrist right", eih_r, tcp * eih.right.parent_se3_camera),
        (
            "external",
            poses.world_se3_cam_ext,
            truth.external.parent_se3_camera,
        ),
        ("external left", ext_l, ext.left.parent_se3_camera),
        ("external right", ext_r, ext.right.parent_se3_camera),
        ("table", poses.world_se3_table, truth.world_se3_table),
    ] {
        let d = scene.inverse() * calibration;
        assert!(d.translation.vector.norm() < 1e-14, "{name}: {d}");
        assert!(d.rotation.angle() < 1e-7, "{name}: {d}");
    }

    // The drawn laser lies in the true light sheet and no longer in the assumed one.
    let (_, tool_se3_laser) = anchored_pose(cell.scene(), "laser").unwrap();
    let camera_se3_laser = truth.eye_in_hand.parent_se3_camera.inverse() * tool_se3_laser;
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

/// A laser close to the camera is where the file says, too.
#[test]
fn no_deviation_leaves_a_close_laser_plane_where_it_is() {
    let mut spec = Cell::ur5e_bench().spec().clone();
    spec.laser_plane.as_mut().unwrap().offset_m = 0.012;
    let cell = Cell::new(spec, Cell::ur5e_bench().robot().clone()).unwrap();
    let cell = Workcell::from_cell(&cell, &CellDeviations::default()).unwrap();
    let truth = cell.true_calibration().inner().laser_plane.unwrap();
    assert!((truth.offset_m - 0.012).abs() < 1e-15, "{truth:?}");
}

#[test]
fn grazing_incidence_is_another_cell_and_not_a_deviation() {
    let mut deviations = CellDeviations::default();
    deviations.laser.force_grazing_incidence = true;
    let error = Workcell::from_cell(Cell::ur5e_bench(), &deviations)
        .err()
        .unwrap();
    assert!(error.to_string().contains("force_grazing_incidence"));
}

#[test]
fn the_built_in_cell_file_loads_from_disk_like_the_embedded_one() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/cells/ur5e-bench.json");
    let loaded = Cell::load(&path).unwrap();
    let embedded = Cell::ur5e_bench();
    let text = |cell: &Cell| serde_json::to_string(cell.spec()).unwrap();
    assert_eq!(text(&loaded), text(embedded));
    assert_eq!(
        loaded.robot().link_poses(&Q),
        embedded.robot().link_poses(&Q)
    );
}

/// Written and read again, a cell file is the same document: no number loses a digit.
#[test]
fn a_cell_file_survives_a_round_trip() {
    let spec = Cell::ur5e_bench().spec();
    let text = serde_json::to_string(spec).unwrap();
    let again = CellSpec::from_json(&text).unwrap();
    assert_eq!(serde_json::to_string(&again).unwrap(), text);
}

/// Some parts of the workspace still use these constants instead of the cell file.
#[test]
fn the_built_in_cell_file_agrees_with_the_remaining_constants() {
    let spec = Cell::ur5e_bench().spec();
    let robot = &spec.scene.robots[0];
    assert_eq!(robot.id, UR5E_ROBOT_ID);
    assert_eq!(robot.initial_q.as_deref().unwrap(), DEFAULT_INITIAL_Q);
    assert_eq!(spec.table_size_m, TABLE_TOP_SIZE_M);
    assert_eq!(spec.floor_z_m, FLOOR_Z_WORLD_M);
    assert_eq!(spec.pedestal_size_m, PEDESTAL_SIZE_M);
    assert_eq!(spec.appearance, CellAppearance::default());

    let links = Workcell::new(&Default::default())
        .unwrap()
        .link_poses_world(&Q);
    let origin = |name: &str| {
        let link = links.iter().find(|l| l.name == name).unwrap();
        Point3::from(link.world_se3_link.translation.vector)
    };
    let from_file: Vec<_> = spec
        .arm_capsules
        .iter()
        .map(|c| crate::ArmCapsule {
            name: c.name.clone(),
            a_world: origin(&c.from_link),
            b_world: origin(&c.to_link),
            radius_m: c.radius_m,
        })
        .collect();
    assert_eq!(from_file, crate::build_ur5e_arm_capsules(&links));
}

/// Apply `edit` to the built-in cell's document and return the problems found in it.
fn problems(edit: impl FnOnce(&mut Value)) -> Vec<Issue> {
    let mut document = bench();
    edit(&mut document);
    let robot = Cell::ur5e_bench().robot().clone();
    match CellSpec::from_json(&document.to_string()).and_then(|spec| Cell::new(spec, robot)) {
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
    for role in ["robot", "tool", "table"] {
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
fn the_tool_is_the_robots_tool_link() {
    let found = problems(set("/roles/tool", json!("flange")));
    assert!(
        found
            .iter()
            .any(|i| i.path == "roles.wrist_camera" && i.message.contains("ur5e/flange")),
        "{found:?}"
    );
    rejects("roles.tool", "which is `tool0`", |d| {
        *d = serde_json::from_str(&d.to_string().replace("ur5e/tool0", "ur5e/flange")).unwrap();
        d["roles"]["tool"] = json!("flange");
    });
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
        "attached to `ur5e/tool0`, but it is attached to `world`",
        set("/scene/cameras/0/parent", json!("world")),
    );
    rejects(
        "roles.wrist_camera",
        "attached to `ur5e/forearm_link`",
        set("/scene/cameras/0/parent", json!("ur5e/forearm_link")),
    );
    rejects(
        "roles.external_camera",
        "attached to `world`, but it is attached to `ur5e/tool0`",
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
        "no stereo pair",
        remove("/roles", "external_stereo"),
    );
}

#[test]
fn numbers_that_are_not_finite_are_rejected() {
    // JSON has no such number, but one that is too large for an `f64` would become infinite.
    let text = UR5E_BENCH_CELL_JSON.replacen("\"fx\": 520.0", "\"fx\": 1e999", 1);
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
    let mut spec = Cell::ur5e_bench().spec().clone();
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
        "appearance.light.table_se3_light",
        "length 1",
        set(
            "/appearance/light/table_se3_light/rotation",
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
        "laser_plane.normal_cam",
        "length 1",
        set("/laser_plane/normal_cam", json!([-0.8, 0.0, -0.5])),
    );
    rejects(
        "laser_plane.offset_m",
        "must be > 0",
        set("/laser_plane/offset_m", json!(-0.2)),
    );
    rejects(
        "laser_plane",
        "roles.wrist_camera is missing",
        remove("/roles", "wrist_camera"),
    );
}

#[test]
fn a_drawn_laser_must_agree_with_the_laser_plane() {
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
        found[0].message.contains("attached to `ur5e/tool0`"),
        "{found:?}"
    );
    rejects("laser_plane", "missing", |d| {
        with(|_| {})(d);
        d.as_object_mut().unwrap().remove("laser_plane");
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
    rejects("scene.rigs[2]", "no link `hand`", |d| {
        let mut extra = d["scene"]["rigs"][0].clone();
        extra["id"] = json!("spare");
        extra["parent"] = json!("ur5e/hand");
        d["scene"]["rigs"].as_array_mut().unwrap().push(extra);
    });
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
            "/uncertainty/eih_pos_sigma_mm",
            "uncertainty.eih_pos_sigma_mm",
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
            "/appearance/ambient_frac",
            "appearance.ambient_frac",
            json!(1.5),
            "between 0 and 0.95",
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
            "/appearance/table/max_scratch_len_mm",
            "appearance.table.max_scratch_len_mm",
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
    let mut spec = Cell::ur5e_bench().spec().clone();
    let wrist = &mut spec.scene.cameras[0];
    (wrist.resolution, wrist.params.intrinsics.cx) = ([4096, 3072], 2048.0);
    let cell = Cell::new(spec, Cell::ur5e_bench().robot().clone()).unwrap();
    let cell = Workcell::from_cell(&cell, &CellDeviations::default()).unwrap();
    let error = cell.with_eye_in_hand_scale(4.0).err().unwrap().to_string();
    assert!(error.contains("14000000 pixels"), "{error}");
}

/// Nobody measured a value that the file leaves out, so none is filled in.
#[test]
fn a_missing_uncertainty_is_rejected() {
    rejects(
        "document",
        "missing field `uncertainty`",
        remove("", "uncertainty"),
    );
    for field in [
        "pixel_noise_floor_px",
        "eih_pos_sigma_mm",
        "eih_rot_sigma_deg",
        "table_z_sigma_mm",
        "focal_sigma_px",
        "principal_sigma_px",
    ] {
        rejects(
            "uncertainty",
            &format!("missing field `{field}`"),
            remove("/uncertainty", field),
        );
    }
}

#[test]
fn a_stereo_pair_without_its_uncertainty_is_rejected() {
    for (pair, at) in [
        ("wrist_stereo", "/uncertainty/wrist_stereo"),
        ("external_stereo", "/uncertainty/external_stereo"),
    ] {
        let path = format!("uncertainty.{pair}");
        rejects(&path, "missing", remove("/uncertainty", pair));
        for field in ["baseline_sigma_mm", "vergence_sigma_deg"] {
            let message = format!("missing field `{field}`");
            rejects(&path, &message, remove(at, field));
        }
    }
}

/// The built-in cell states its uncertainties, equal to the values used so far.
#[test]
fn the_built_in_cell_states_its_uncertainties() {
    let u = Cell::ur5e_bench().spec().uncertainty;
    let pair = Some(StereoUncertainty {
        baseline_sigma_mm: 0.05,
        vergence_sigma_deg: 0.02,
    });
    let expected = CellUncertainty {
        pixel_noise_floor_px: 0.15,
        eih_pos_sigma_mm: 0.15,
        eih_rot_sigma_deg: 0.05,
        table_z_sigma_mm: 0.20,
        focal_sigma_px: 0.0,
        principal_sigma_px: 0.0,
        wrist_stereo: pair,
        external_stereo: pair,
    };
    assert_eq!(u, expected);
}

/// Syntax errors and trailing text are problems of the whole document.
#[test]
fn a_broken_document_is_rejected_with_its_line() {
    let cut = &UR5E_BENCH_CELL_JSON[..UR5E_BENCH_CELL_JSON.len() / 2];
    let error = CellSpec::from_json(cut).err().unwrap().to_string();
    assert!(error.contains("line"), "{error}");
    let error = CellSpec::from_json(&format!("{UR5E_BENCH_CELL_JSON} {{}}"))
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
    std::fs::write(&path, UR5E_BENCH_CELL_JSON).unwrap();
    let error = Cell::load(&path).err().unwrap().to_string();
    std::fs::remove_file(&path).unwrap();
    assert!(
        error.contains("scene.robots[0].manifest: cannot read"),
        "{error}"
    );
}

/// A cell without an item has none: the simulation refuses it by name and invents nothing.
#[test]
fn a_missing_role_is_reported_and_not_filled_in() {
    let without = |edit: fn(&mut CellSpec)| {
        let mut spec = Cell::ur5e_bench().spec().clone();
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
        spec.scene.cameras.retain(|c| used.contains(&c.id));
        Cell::new(spec, Cell::ur5e_bench().robot().clone()).unwrap()
    };
    let refused = |cell: &Cell| {
        Workcell::from_cell(cell, &CellDeviations::default())
            .err()
            .unwrap()
            .to_string()
    };
    let no_external = without(|s| s.roles.external_camera = None);
    assert!(refused(&no_external).contains("`external_camera`"));
    let no_wrist = without(|s| {
        s.roles.wrist_camera = None;
        s.laser_plane = None;
    });
    assert!(refused(&no_wrist).contains("`wrist_camera`"));
    let no_laser = without(|s| s.laser_plane = None);
    assert!(refused(&no_laser).contains("`laser_plane`"));

    let no_stereo = without(|s| {
        (s.roles.wrist_stereo, s.roles.external_stereo) = (None, None);
        (s.uncertainty.wrist_stereo, s.uncertainty.external_stereo) = (None, None);
    });
    let cell = Workcell::from_cell(&no_stereo, &every_deviation()).unwrap();
    let poses = cell.resolve_true_poses(&Q);
    assert!(poses.world_se3_cam_eih_stereo.is_none());
    assert!(poses.world_se3_cam_ext_stereo.is_none());
    assert!(cell.assumed_world_se3_cam_eih_stereo(&Q).is_none());
    assert!(cell.assumed_world_se3_cam_ext_stereo().is_none());
    assert!(cell.assumed_calibration().inner().stereo_eih.is_none());
    assert!(cell.true_calibration().inner().stereo_ext.is_none());
}

/// The external camera moves with its deviation. A table or stereo pair that hangs on it would
/// be in one place for the scene and in another for the calibration.
#[test]
fn nothing_hangs_on_an_item_that_a_deviation_moves() {
    let camera = Cell::ur5e_bench().spec().scene.cameras[1]
        .parent_se3_self
        .inverse();
    let below_camera = |pose: &Value| {
        let pose: Isometry3<f64> = serde_json::from_value(pose.clone()).unwrap();
        json!(camera * pose)
    };
    rejects("roles.table", "hangs on `cam_ext`", |d| {
        let table = &mut d["scene"]["frames"][0];
        table["parent_se3_self"] = below_camera(&table["parent_se3_self"]);
        table["parent"] = json!("cam_ext");
    });
    // Through a frame as well.
    rejects("roles.table", "hangs on `cam_ext`", |d| {
        let mut mount = d["scene"]["frames"][0].clone();
        mount["id"] = json!("mount");
        mount["parent"] = json!("cam_ext");
        mount["parent_se3_self"] = below_camera(&mount["parent_se3_self"]);
        d["scene"]["frames"].as_array_mut().unwrap().push(mount);
        d["scene"]["frames"][0]["parent"] = json!("mount");
        d["scene"]["frames"][0]["parent_se3_self"] = json!(Isometry3::<f64>::identity());
    });
    let pair = problems(|d| {
        let rig = &mut d["scene"]["rigs"][1];
        rig["parent_se3_self"] = below_camera(&rig["parent_se3_self"]);
        rig["parent"] = json!("cam_ext");
    });
    let paths: Vec<_> = pair.iter().map(|i| i.path.as_str()).collect();
    assert_eq!(
        paths,
        ["roles.external_stereo.left", "roles.external_stereo.right"]
    );
    assert!(pair[0].message.contains("hangs on `cam_ext`"), "{pair:?}");
    let laser = problems(|d| {
        let mut laser = laser_in_plane();
        laser.parent = FrameRef::from("cam_eih");
        d["scene"]["lasers"] = json!([laser]);
        d["roles"]["laser"] = json!("laser");
    });
    assert!(laser[0].message.contains("hangs on `cam_eih`"), "{laser:?}");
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
    rejects("scene.cameras[6]", unused, |d| {
        let mut extra = d["scene"]["cameras"][0].clone();
        extra["id"] = json!("spare");
        d["scene"]["cameras"].as_array_mut().unwrap().push(extra);
    });
    rejects("scene.lasers[0]", unused, |d| {
        d["scene"]["lasers"] = json!([laser_in_plane()]);
    });
    rejects("scene.robots[0].reflectance", unused, |d| {
        d["scene"]["robots"][0]["reflectance"] = json!(0.4);
    });
}

/// The renderer would replace each of these values by another one.
#[test]
fn values_that_the_renderer_would_change_are_rejected() {
    rejects(
        "appearance.ambient_frac",
        "between 0 and 0.95",
        set("/appearance/ambient_frac", json!(0.96)),
    );
    rejects(
        "appearance.table.max_scratch_len_mm",
        "between 4 and 200 mm",
        set("/appearance/table/max_scratch_len_mm", json!(3.9)),
    );
    let up = json!([1.0, 0.0, 0.0, 0.0]);
    rejects(
        "appearance.light",
        "shine down on the table",
        set("/appearance/light/table_se3_light/rotation", up),
    );
    rejects(
        "appearance.light",
        "shine down on the table",
        set(
            "/appearance/light/table_se3_light/translation/2",
            json!(-0.5),
        ),
    );
}

#[test]
fn a_laser_deviation_is_applied_in_full_or_refused() {
    let mut spec = Cell::ur5e_bench().spec().clone();
    spec.laser_plane.as_mut().unwrap().offset_m = 0.012;
    let cell = Cell::new(spec, Cell::ur5e_bench().robot().clone()).unwrap();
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
            "/uncertainty/table_z_sigma_mm",
            "uncertainty.table_z_sigma_mm",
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
