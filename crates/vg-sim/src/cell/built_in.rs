//! The built-in cell. Its files are part of the program, so it needs no file system. This is the
//! only file of the workspace that names a robot; `scripts/check_robot_names.py` checks that.

use std::sync::OnceLock;

use super::{Cell, cell_id};

/// File name of the built-in cell without its extension.
const NAME: &str = "ur5e-bench";
/// The built-in cell file, `assets/cells/ur5e-bench.json`.
pub const BUILT_IN_CELL_JSON: &str = include_str!("../../../../assets/cells/ur5e-bench.json");
/// The robot manifest that this file names.
pub const BUILT_IN_ROBOT_JSON: &str = include_str!("../../../../assets/robots/ur5e/robot.json");
pub(super) const ROBOT_URDF: &str = include_str!("../../../../assets/robots/ur5e/robot.urdf");

impl Cell {
    /// The cell that a scenario runs in when the user gives no other one
    /// ([`BUILT_IN_CELL_JSON`]).
    ///
    /// # Panics
    /// If the embedded files are not valid, which a test excludes.
    #[must_use]
    pub fn built_in() -> &'static Self {
        static CELL: OnceLock<Cell> = OnceLock::new();
        CELL.get_or_init(|| {
            // Without the reader for a user's files, which would make the WebAssembly module
            // larger. A test reads the same file with it.
            let spec = serde_json::from_str(BUILT_IN_CELL_JSON).expect("built-in cell file");
            let manifest =
                serde_json::from_str(BUILT_IN_ROBOT_JSON).expect("built-in robot manifest");
            let id = cell_id(NAME, BUILT_IN_CELL_JSON, BUILT_IN_ROBOT_JSON, ROBOT_URDF)
                .expect("built-in files");
            Self::join(id, spec, manifest, ROBOT_URDF).expect("built-in cell")
        })
    }
}
