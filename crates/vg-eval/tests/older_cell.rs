//! The static camera was a part of the scenario before it became the external camera of the cell, and
//! so was the laser that is almost parallel to the viewing rays. A file from that time gives the same
//! run, in the cell that has this camera or this laser.

mod older_form;

use older_form::{CELL_IN_TASK, with_cell_in_task, with_word, without_task};
use serde_json::{Value, json};
use vg_eval::golden::ScenarioRun;
use vg_eval::{LoggedConfig, ReadConfig, ScenarioConfig, ScenarioId, unknown_fields};
use vg_sim::{Cell, FIXED_CAMERA_CELL, GRAZING_LASER_CELL};

/// `value` at the path `at` of `document`, as the text of an error writes it.
fn set(document: &mut Value, at: &str, value: Value) {
    let pointer = format!("/{}", at.replace(['.', '['], "/").replace(']', ""));
    let (block, setting) = pointer.rsplit_once('/').unwrap();
    let block = document.pointer_mut(block).expect("a block");
    block[setting] = value;
}

type Form = fn(&ScenarioConfig) -> Value;

/// The forms in which the camera was in the scenario, with the block that had it.
const FORMS: [(Form, &str); 3] = [
    (with_cell_in_task, "task"),
    (with_word, "object_follow"),
    (without_task, "object_follow"),
];

fn read(file: &Value) -> Result<ScenarioConfig, String> {
    let of_value = serde_json::from_value::<ReadConfig>(file.clone());
    // From the text of the file, as a user gives it.
    let of_text = serde_json::from_str::<ReadConfig>(&file.to_string());
    assert_eq!(of_value.is_ok(), of_text.is_ok());
    let read = of_value.map_err(|e| e.to_string())?;
    assert!(read.notes().is_empty(), "{:?}", read.notes());
    Ok(read.config)
}

fn text(config: &ScenarioConfig) -> String {
    serde_json::to_string(config).unwrap()
}

/// The helper writes what these versions wrote.
#[test]
fn the_older_form_is_that_of_the_versions_with_it() {
    for line in CELL_IN_TASK.lines() {
        let file: Value = serde_json::from_str(line).unwrap();
        let id = ScenarioId::from_slug(file["id"].as_str().unwrap()).unwrap();
        assert_eq!(with_cell_in_task(&ScenarioConfig::preset(id)), file);
    }
}

#[test]
fn an_older_file_gets_the_cell_with_its_camera_and_keeps_every_other_setting() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G8StaticGuideCalibError);
    cfg.seed = 7;
    cfg.calibration_mismatch.eih_dx_mm = 0.4;
    cfg.calibration_mismatch.ext_d_mm = [0.1, 0.2, -0.3];
    let camera = cfg.object_follow_mut().unwrap().static_camera.as_mut();
    let camera = camera.unwrap();
    camera.search_half_extent_mm = 55.0;
    camera.mask.margin_mm = 4.0;
    camera.start_q = vec![0.1; 6];
    for (form, block) in FORMS {
        let mut file = form(&cfg);
        assert_eq!(text(&read(&file).unwrap()), text(&cfg));
        assert_eq!(unknown_fields(&file).fields, []);
        // A setting that the file leaves out had the value of the presets.
        let camera = &mut file[block]["static_camera"];
        camera.as_object_mut().unwrap().remove("range_m");
        camera["ext_mismatch_mm"].take();
        let mut without_error = cfg.clone();
        without_error.calibration_mismatch.ext_d_mm = [0.0; 3];
        assert_eq!(text(&read(&file).unwrap()), text(&without_error));
        // A name that no version knew is found beside them.
        file[block]["static_camera"]["range_mm"] = json!(850.0);
        let unknown = unknown_fields(&file).fields;
        assert_eq!(unknown.len(), 1, "{unknown:?}");
        assert_eq!(unknown[0].name, format!("{block}.static_camera.range_mm"));
    }
    // One of them is enough to know the form.
    let mut file = serde_json::to_value(&cfg).unwrap();
    file.as_object_mut().unwrap().remove("cell");
    let today = read(&file).unwrap();
    assert_eq!(today.cell, None, "the bench, as it is written");
    file["task"]["static_camera"]["focal_px"] = json!(2730.0);
    assert_eq!(
        read(&file).unwrap().cell.as_deref(),
        Some(FIXED_CAMERA_CELL)
    );
}

/// The task may state its kind after its settings.
#[test]
fn the_order_of_the_settings_does_not_matter() {
    let cfg = ScenarioConfig::preset(ScenarioId::G8StaticGuideCalibError);
    let mut file = with_cell_in_task(&cfg);
    let task = file["task"].take();
    let kind = json!({ "kind": task["kind"] }).to_string();
    let mut settings = task;
    settings.as_object_mut().unwrap().remove("kind");
    let settings = settings.to_string();
    let task = format!(
        "{},{}",
        settings.strip_suffix('}').unwrap(),
        kind.strip_prefix('{').unwrap()
    );
    let file = file
        .to_string()
        .replacen("\"task\":null", &format!("\"task\":{task}"), 1);
    let read: ReadConfig = serde_json::from_str(&file).unwrap();
    assert_eq!(text(&read.config), text(&cfg));
}

#[test]
fn an_older_setting_that_contradicts_the_file_is_refused_with_its_place() {
    let cfg = ScenarioConfig::preset(ScenarioId::G8StaticGuideCalibError);
    for (form, block) in FORMS {
        let refused = |change: &dyn Fn(&mut Value)| {
            let mut file = form(&cfg);
            change(&mut file);
            read(&file).unwrap_err()
        };
        // Its type, and that of a setting of today beside it.
        for (setting, at) in [
            ("range_m", format!("{block}.static_camera.range_m: ")),
            ("mask", format!("{block}.static_camera.mask: ")),
        ] {
            let why = refused(&|file| file[block]["static_camera"][setting] = json!("far"));
            assert!(why.contains(&at), "{why}");
        }
        // A camera that no cell can have.
        let why = refused(&|file| file[block]["static_camera"]["focal_px"] = json!(0.0));
        assert!(why.contains("No cell can have this camera: "), "{why}");
        // Two cameras, two errors of one camera and two names of one setting.
        let why = refused(&|file| file["cell"] = json!(FIXED_CAMERA_CELL));
        assert!(why.contains("leave this out"), "{why}");
        let why = refused(&|file| {
            file["calibration_mismatch"]["ext_d_mm"] = json!([0.1, 0.0, 0.0]);
        });
        assert!(why.contains("ext_mismatch_mm"), "{why}");
        let center = "search_center_mm";
        let why = refused(&|file| file[block]["static_camera"][center] = json!([1.0, 2.0, 40.0]));
        let start = format!("{block}.static_camera.{center}: leave this out");
        assert!(why.starts_with(&start), "{why}");
    }
}

const ASSETS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/");

fn fixed_camera_cell() -> Value {
    let text = std::fs::read_to_string(format!("{ASSETS}cells/{FIXED_CAMERA_CELL}.json")).unwrap();
    serde_json::from_str(&text).unwrap()
}

/// The cell of the file `document`, in the folder `name` of its own beside the robot.
fn cell_of(document: &Value, name: &str) -> Cell {
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    let robots = path.join("robots/ur5e");
    std::fs::create_dir_all(&robots).unwrap();
    std::fs::create_dir_all(path.join("cells")).unwrap();
    for file in ["robot.json", "robot.urdf"] {
        std::fs::copy(format!("{ASSETS}robots/ur5e/{file}"), robots.join(file)).unwrap();
    }
    let path = path.join("cells/mine.json");
    std::fs::write(&path, document.to_string()).unwrap();
    Cell::load(&path).unwrap()
}

/// No cell of the program has such a camera. The refusal says how to write a cell file that has it:
/// who follows it gets the run in the cell of the file with the camera of the file.
#[test]
fn an_older_file_with_a_camera_of_its_own_says_how_to_make_its_run() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G8StaticGuideCalibError);
    cfg.duration_s = 0.4;
    let camera = json!({
        "aim_mm": [5.0, -7.5, 38.0],
        "azimuth_deg": 171.0,
        "elevation_deg": 66.0,
        "range_m": 0.8,
        "resolution": [960, 600],
        "focal_px": 1290.0,
        "ext_sigma_mm": 0.4,
        "ext_sigma_deg": 0.03,
    });
    let mut runs = Vec::new();
    for (form, block) in FORMS {
        let mut file = form(&cfg);
        let stated = file[block]["static_camera"].as_object_mut().unwrap();
        stated.extend(camera.as_object().unwrap().clone());
        let as_saved = file.clone();
        let why = read(&file).unwrap_err();
        let (of_the_cell, of_the_file) = why.split_once("\nIn this configuration").expect("both");

        let mut cell = fixed_camera_cell();
        let mut settings = 0;
        let mut follow = |text: &str, document: &mut Value| {
            for (at, value) in text
                .lines()
                .filter_map(|line| line.strip_prefix("  ")?.split_once(" = "))
            {
                set(document, at, serde_json::from_str(value).unwrap());
                settings += 1;
            }
        };
        follow(of_the_cell, &mut cell);
        let start = format!("{block}.static_camera.");
        let named = why.strip_prefix(&start).expect("the place of the settings");
        let (named, _) = named.split_once(':').unwrap();
        let block = file[block]["static_camera"].as_object_mut().unwrap();
        for name in named.split(", ") {
            assert!(block.remove(name).is_some(), "{name}");
        }
        follow(of_the_file, &mut file);
        assert_eq!(settings, 8, "{why}");

        assert_eq!(unknown_fields(&file).fields, []);
        let today = read(&file).unwrap();
        let cell = cell_of(&cell, "older-camera");
        let run = ScenarioRun::run(&cell, &today).unwrap();
        runs.push(run.golden_hashes().unwrap());

        // A saved log is read, and drawn in its cell with that camera.
        let LoggedConfig(logged) = serde_json::from_value(as_saved).unwrap();
        let stated = logged.stated_cell.unwrap();
        assert_eq!(stated.way_to_run().as_deref(), Some(why.as_str()));
        let drawn = stated.in_cell(Cell::built_in()).unwrap();
        let external = |cell: &Cell| {
            let set = cell.assumed_calibration().unwrap();
            serde_json::to_value(set.external_camera).unwrap()
        };
        assert_eq!(external(&drawn), external(&cell));
        let mut config = logged.config;
        // Everything but the uncertainty, which nobody can see.
        let run = ScenarioRun::run(&drawn, &config).unwrap();
        let motion = &runs.last().unwrap().motion;
        assert_eq!(run.golden_hashes().unwrap().motion, *motion);
        // Its own cell is another one.
        config.duration_s = 0.1;
        let run = ScenarioRun::run(config.own_cell().unwrap(), &config).unwrap();
        let usual = run.golden_hashes().unwrap();
        let run = ScenarioRun::run(&drawn, &config).unwrap();
        assert_ne!(run.golden_hashes().unwrap().motion, usual.motion);
    }
    assert!(runs.iter().all(|run| *run == runs[0]), "{runs:?}");
}

/// The older versions ran a camera that counts as exact although it has an error. No cell can state
/// that, so the refusal does not promise the same run and names an uncertainty that a run can have.
#[test]
fn an_older_file_with_an_error_of_an_exact_camera_says_that_its_run_cannot_be_repeated() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G8StaticGuideCalibError);
    cfg.duration_s = 0.4;
    let cases: [((f64, f64), _, _); 5] = [
        // The sigmas and errors (mm, deg), then the sigmas of the cell.
        ((0.0, 0.02), ([1.0, -2.5, 0.0], [0.1; 3]), Some((2.5, 0.02))),
        ((0.3, 0.0), ([1.0; 3], [0.0, 0.0, -0.4]), Some((0.3, 0.4))),
        ((0.0, 0.0), ([0.5; 3], [0.2; 3]), Some((0.5, 0.2))),
        // An exact camera without an error is a cell of today.
        ((0.0, 0.0), ([0.0; 3], [0.0; 3]), None),
        ((0.0, 0.02), ([0.0; 3], [0.1; 3]), None),
    ];
    for (form, block) in FORMS {
        for ((sigma_mm, sigma_deg), (error_mm, error_deg), written) in cases {
            let mut file = form(&cfg);
            let camera = &mut file[block]["static_camera"];
            camera["ext_sigma_mm"] = json!(sigma_mm);
            camera["ext_sigma_deg"] = json!(sigma_deg);
            camera["ext_mismatch_mm"] = json!(error_mm);
            camera["ext_mismatch_deg"] = json!(error_deg);
            let why = read(&file).unwrap_err();
            assert_eq!(
                why.contains("cannot be repeated"),
                written.is_some(),
                "{why}"
            );
            assert_eq!(why.contains("For the same run"), written.is_none(), "{why}");
            let (mm, deg) = written.unwrap_or((sigma_mm, sigma_deg));
            let line = why
                .lines()
                .find_map(|l| l.strip_prefix("  uncertainty.external_camera = "));
            let sigmas: Value = serde_json::from_str(line.expect("the uncertainty")).unwrap();
            assert_eq!(sigmas["position_sigma_mm"], json!(mm), "{why}");
            assert_eq!(sigmas["rotation_sigma_deg"], json!(deg), "{why}");
            for (name, contradicts) in [
                ("ext_sigma_mm is 0", mm != sigma_mm),
                ("ext_sigma_deg is 0", deg != sigma_deg),
            ] {
                assert_eq!(why.contains(name), contradicts, "{why}");
            }
            if block != "task" || written.is_none() {
                continue;
            }

            // With these sigmas the cell runs, and the robot moves as with a sigma that is nearly 0.
            let mut today = cfg.clone();
            today.calibration_mismatch.ext_d_mm = error_mm;
            today.calibration_mismatch.ext_drot_deg = error_deg;
            let run = |sigmas: &Value| {
                let mut cell = fixed_camera_cell();
                cell["uncertainty"]["external_camera"] = sigmas.clone();
                let run = ScenarioRun::run(&cell_of(&cell, "exact-camera"), &today)?;
                run.golden_hashes()
            };
            let made = run(&sigmas).unwrap();
            let mut nearly = sigmas;
            nearly["position_sigma_mm"] = json!(sigma_mm.max(1e-9));
            nearly["rotation_sigma_deg"] = json!(sigma_deg.max(1e-9));
            let nearly = run(&nearly).unwrap();
            assert_eq!(made.motion, nearly.motion);
            assert_ne!(made, nearly, "the run states its uncertainty");
        }
    }
}

/// With a grazing laser the older versions took nothing else from `laser_mismatch`.
#[test]
fn an_older_file_with_a_grazing_laser_gets_its_cell() {
    let cfg = ScenarioConfig::preset(ScenarioId::E5GrazingRayGuard);
    assert_eq!(cfg.cell.as_deref(), Some(GRAZING_LASER_CELL));
    for form in [with_cell_in_task, with_word, without_task] {
        let mut file = form(&cfg);
        let (block, prefix) = if file["task"].is_object() {
            ("/task/laser_mismatch", "task.laser_mismatch")
        } else {
            ("/laser_mismatch", "laser_mismatch")
        };
        assert_eq!(text(&read(&file).unwrap()), text(&cfg));
        file.pointer_mut(block).unwrap()["offset_mm"] = json!(3.0);
        assert_eq!(unknown_fields(&file).fields, []);
        let LoggedConfig(logged) = serde_json::from_value(file.clone()).unwrap();
        assert_eq!(text(&logged.config), text(&cfg));
        assert_eq!(logged.left_out, [format!("{prefix}.offset_mm")]);
        let stated = logged.stated_cell.unwrap();
        assert_eq!(stated.way_to_run(), None);
        let drawn = stated.in_cell(Cell::built_in()).unwrap();
        assert_eq!(drawn.id(), cfg.own_cell().unwrap().id());

        // The laser of the bench keeps its error, and the cell that the file names.
        file.pointer_mut(block).unwrap()["force_grazing_incidence"] = json!(false);
        let bench = read(&file).unwrap();
        assert_eq!(bench.cell, None);
        assert_eq!(bench.seam().unwrap().laser_mismatch.offset_mm, 3.0);
        file["cell"] = json!(GRAZING_LASER_CELL);
        assert_eq!(read(&file).unwrap().cell, cfg.cell);

        // Two lasers, and a value of another type.
        for value in [json!(true), json!("yes")] {
            let is_flag = value == json!(true);
            file.pointer_mut(block).unwrap()["force_grazing_incidence"] = value;
            let why = read(&file).unwrap_err();
            // The older form has the place of a wrong type only in the text of the file.
            assert!(
                why.contains(if is_flag { prefix } else { "boolean" }),
                "{why}"
            );
        }
    }
}
