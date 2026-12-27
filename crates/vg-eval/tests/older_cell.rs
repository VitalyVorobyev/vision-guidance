//! The static camera was a part of the scenario before it became the external camera of the cell. A
//! file from that time gives the same run, in the cell that has this camera.

mod older_form;

use older_form::{CELL_IN_TASK, with_cell_in_task, with_word, without_task};
use serde_json::{Value, json};
use vg_eval::{ReadConfig, ScenarioConfig, ScenarioId, unknown_fields};
use vg_sim::FIXED_CAMERA_CELL;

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
        // Another camera.
        let why = refused(&|file| file[block]["static_camera"]["range_m"] = json!(0.9));
        assert!(
            why.contains("range_m") && why.contains(FIXED_CAMERA_CELL),
            "{why}"
        );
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
