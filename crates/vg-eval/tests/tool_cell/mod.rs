//! The built-in cell with a tool, for tests.

use serde_json::{Value, json};
use vg_sim::{BUILT_IN_CELL_JSON, Cell};

/// Read a cell file from a folder of its own, beside the robot of the built-in cell.
pub fn load(name: &str, edit: impl FnOnce(&mut Value)) -> Cell {
    let mut document: Value = serde_json::from_str(BUILT_IN_CELL_JSON).expect("built-in cell");
    let robot = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/robots/ur5e/robot.json"
    );
    let folder = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::create_dir_all(&folder).expect("a folder for the cell");
    let up = "../".repeat(folder.components().count());
    document["scene"]["robots"][0]["manifest"] =
        json!(format!("{up}{}", robot.trim_start_matches('/')));
    edit(&mut document);
    let file = folder.join("cell.json");
    std::fs::write(&file, document.to_string()).expect("write the cell");
    Cell::load(&file).expect("a valid cell")
}

/// The built-in cell with a tool whose tip is at `tip_m` and turned by `rotation` (x, y, z, w).
pub fn with_turned_tool(name: &str, tip_m: [f64; 3], rotation: [f64; 4]) -> Cell {
    load(name, |d| {
        d["tools"] = json!([{
            "id": "torch",
            "parent_se3_self": {"rotation": rotation, "translation": tip_m},
        }]);
        d["uncertainty"]["tools"] = json!({"torch": null});
    })
}

/// The built-in cell with a straight tool, `z_m` in front of the tool link.
pub fn with_tool(name: &str, x_m: f64, z_m: f64) -> Cell {
    with_turned_tool(name, [x_m, 0.0, z_m], [0.0, 0.0, 0.0, 1.0])
}
