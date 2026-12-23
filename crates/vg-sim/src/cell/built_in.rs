//! The built-in cell. Its files are part of the program, so it needs no file system. This is the
//! only file of the workspace that names a robot; `scripts/check_robot_names.py` checks that.

use std::sync::OnceLock;

use vg_core::CellId;

use super::Cell;

/// File name of the built-in cell without its extension.
const NAME: &str = "ur5e-bench";
/// Its [`CellId::content_hash`]. A test computes it from the files and fails if this is old.
const CONTENT_HASH: &str = "e2c98bb6ab23b723";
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
            // Without the reader for a user's files and the hash of their content, which would
            // make the WebAssembly module larger. Tests do both with the same files.
            let spec = serde_json::from_str(BUILT_IN_CELL_JSON).expect("built-in cell file");
            let manifest =
                serde_json::from_str(BUILT_IN_ROBOT_JSON).expect("built-in robot manifest");
            let id = CellId {
                name: NAME.to_owned(),
                content_hash: CONTENT_HASH.to_owned(),
            };
            Self::join(id, spec, manifest, None, ROBOT_URDF).expect("built-in cell")
        })
    }
}
