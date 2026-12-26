//! The cells that are part of the program, so that they need no file system. This is the only file
//! of the workspace that names a robot; `scripts/check_robot_names.py` checks that.

use std::sync::OnceLock;

use vg_core::CellId;

use super::Cell;

/// A cell file that is part of the program, and what a test computes from it.
struct Embedded {
    /// File name without its extension.
    name: &'static str,
    /// [`CellId::content_hash`]. A test computes it from the files and fails if this is old.
    content_hash: &'static str,
    json: &'static str,
}

/// The bench first. The others are the bench with another camera or another laser.
const CELLS: [Embedded; 3] = [
    Embedded {
        name: "ur5e-bench",
        content_hash: "e2c98bb6ab23b723",
        json: BUILT_IN_CELL_JSON,
    },
    Embedded {
        name: FIXED_CAMERA_CELL,
        content_hash: "08875754e8348c50",
        json: include_str!("../../../../assets/cells/ur5e-fixed-camera.json"),
    },
    Embedded {
        name: GRAZING_LASER_CELL,
        content_hash: "deffffb08037c42f",
        json: include_str!("../../../../assets/cells/ur5e-grazing-laser.json"),
    },
];

/// Name of the cell whose external camera looks at the table at an angle and with a high
/// resolution, for the runs that a fixed camera guides.
pub const FIXED_CAMERA_CELL: &str = "ur5e-fixed-camera";
/// Name of the cell whose laser sheet is almost parallel to the viewing rays of the wrist camera,
/// so that the stripe cannot be measured safely.
pub const GRAZING_LASER_CELL: &str = "ur5e-grazing-laser";
/// The built-in cell file, `assets/cells/ur5e-bench.json`.
pub const BUILT_IN_CELL_JSON: &str = include_str!("../../../../assets/cells/ur5e-bench.json");
/// The robot manifest that this file names.
pub const BUILT_IN_ROBOT_JSON: &str = include_str!("../../../../assets/robots/ur5e/robot.json");
pub(super) const ROBOT_URDF: &str = include_str!("../../../../assets/robots/ur5e/robot.urdf");

impl Cell {
    /// The cell that a scenario runs in when neither the user nor the scenario names another one
    /// ([`BUILT_IN_CELL_JSON`]).
    ///
    /// # Panics
    /// If the embedded files are not valid, which a test excludes.
    #[must_use]
    pub fn built_in() -> &'static Self {
        Self::embedded(0)
    }

    /// Every cell that is part of the program, [`Self::built_in`] first.
    pub fn all_built_in() -> impl Iterator<Item = &'static Self> {
        (0..CELLS.len()).map(Self::embedded)
    }

    /// The cell of the program with this name, [`CellId::name`].
    #[must_use]
    pub fn built_in_with_name(name: &str) -> Option<&'static Self> {
        CELLS
            .iter()
            .position(|c| c.name == name)
            .map(Self::embedded)
    }

    /// Names of the cells that are part of the program.
    pub fn built_in_names() -> impl Iterator<Item = &'static str> {
        CELLS.iter().map(|c| c.name)
    }

    fn embedded(i: usize) -> &'static Self {
        static READ: [OnceLock<Cell>; CELLS.len()] = [const { OnceLock::new() }; CELLS.len()];
        READ[i].get_or_init(|| {
            // Without the reader for a user's files and the hash of their content, which would
            // make the WebAssembly module larger. Tests do both with the same files.
            let Embedded {
                name,
                content_hash,
                json,
            } = CELLS[i];
            let spec = serde_json::from_str(json).expect("built-in cell file");
            let manifest =
                serde_json::from_str(BUILT_IN_ROBOT_JSON).expect("built-in robot manifest");
            let id = CellId {
                name: name.to_owned(),
                content_hash: content_hash.to_owned(),
            };
            Self::join(id, spec, manifest, None, ROBOT_URDF).expect("built-in cell")
        })
    }
}
