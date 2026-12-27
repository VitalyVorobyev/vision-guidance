//! The cells a run can use: those of the program and those of the cell folder.
//!
//! A request names a cell by its [`CellId`]: name and content hash. The name is compared with the
//! files of the folder and never made into a path ([`CellFolder`]). A cell is read once, checked,
//! kept, and runs use the object that was checked.

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};

use vg_core::CellId;
use vg_eval::{ScenarioConfig, camera_mount_notes};
use vg_sim::{Cell, CellFolder, SimError, Workcell};

use crate::error::ApiError;
use crate::render::{CellTextures, encode_cell_textures};
use crate::wire::{CellInfo, CellList, CellState};

/// Most files of the cell folder that are read for one list.
pub const MAX_LISTED_CELLS: usize = 64;

/// Cells kept besides those of the last list, so that a page with an older version of a file can
/// still run what it shows.
const KEPT_CELLS: usize = 32;

/// A cell that passed every check, as the Studio uses it.
pub(crate) struct StudioCell {
    pub(crate) cell: Cell,
    textures: OnceLock<CellTextures>,
}

impl StudioCell {
    pub(crate) fn new(cell: Cell) -> Arc<Self> {
        Arc::new(Self {
            cell,
            textures: OnceLock::new(),
        })
    }

    /// The PNG `name` of the cell's surface textures, encoded on first use.
    pub(crate) fn texture_png(&self, name: &str) -> Result<&[u8], ApiError> {
        let textures = self
            .textures
            .get_or_init(|| encode_cell_textures(&self.cell));
        let (table, part) = textures.as_ref().map_err(ApiError::internal)?;
        match name {
            "table.png" => Ok(table),
            "part.png" => Ok(part),
            other => Err(ApiError::not_found(format!("no cell texture `{other}`"))),
        }
    }
}

/// Path under which everything of one cell is served, with a slash at the end. It holds the
/// content hash, so a browser never draws one cell with the files of another.
pub(crate) fn cell_url(id: &CellId) -> String {
    let mut name = String::new();
    for byte in id.name.bytes() {
        if byte.is_ascii_alphanumeric() || b"-_.~".contains(&byte) {
            name.push(char::from(byte));
        } else {
            name.push_str(&format!("%{byte:02X}"));
        }
    }
    format!("/api/cells/{name}/{}/", id.content_hash)
}

/// The cells of the program and the cell folder.
pub(crate) struct CellStore {
    /// The bench first, then those that some scenarios name.
    built_in: Vec<Arc<StudioCell>>,
    folder: Option<CellFolder>,
    /// Checked cells of the folder, the oldest first.
    checked: Mutex<Vec<Arc<StudioCell>>>,
}

impl CellStore {
    pub(crate) fn new(folder: Option<CellFolder>) -> Self {
        Self {
            built_in: Cell::all_built_in()
                .map(|cell| StudioCell::new(cell.clone()))
                .collect(),
            folder,
            checked: Mutex::new(Vec::new()),
        }
    }

    /// The bench, the cell of a scenario that names none.
    pub(crate) fn bench(&self) -> &Arc<StudioCell> {
        &self.built_in[0]
    }

    fn built_in(&self, id: &CellId) -> Option<&Arc<StudioCell>> {
        self.built_in.iter().find(|c| c.cell.id() == id)
    }

    /// Whether this is a cell of the program.
    pub(crate) fn is_built_in(&self, id: &CellId) -> bool {
        self.built_in(id).is_some()
    }

    /// The cell that `cfg` is made for. `what` runs in no other one, so `id` must be that cell if a
    /// request states it.
    pub(crate) fn own(
        &self,
        cfg: &ScenarioConfig,
        id: Option<&CellId>,
        what: &str,
    ) -> Result<Arc<StudioCell>, ApiError> {
        let own = own_cell(cfg)?;
        if id.is_some_and(|id| id != own) {
            return Err(ApiError::unprocessable(format!(
                "{what} of this scenario can only use the built-in cell `{}`; choose that cell \
                 first, or none",
                own.name
            )));
        }
        self.get(own)
    }

    /// The cell with this id. Reads the file when the cell is not kept, so call it on a blocking
    /// thread.
    pub(crate) fn get(&self, id: &CellId) -> Result<Arc<StudioCell>, ApiError> {
        if let Some(cell) = self.built_in(id) {
            return Ok(Arc::clone(cell));
        }
        if let Some(kept) = self.kept(id) {
            return Ok(kept);
        }
        let gone = || {
            ApiError::unprocessable(format!(
                "the cell `{}` has changed or is no longer in the cell folder; load the list of \
                 cells again and choose it there",
                id.name
            ))
        };
        let folder = self.folder.as_ref().ok_or_else(gone)?;
        let listed = folder.names().is_ok_and(|names| names.contains(&id.name));
        if !listed {
            return Err(gone());
        }
        let cell = folder
            .load(&id.name)
            .and_then(runnable)
            .map_err(|e| ApiError::from_sim(&e))?;
        if cell.id() != id {
            return Err(gone());
        }
        Ok(self.keep(cell))
    }

    /// A cell with the content of `id`, by preference the one with its name. Blocking.
    pub(crate) fn with_content_of(&self, id: &CellId) -> Option<Arc<StudioCell>> {
        let mut built_in = self.built_in.iter();
        if let Some(cell) = built_in.find(|c| c.cell.id().content_hash == id.content_hash) {
            return Some(Arc::clone(cell));
        }
        self.get(id).ok().or_else(|| {
            let cells = self.list().cells;
            let mut ids = cells.iter().filter_map(|c| c.id.as_ref());
            let same = ids.find(|c| c.content_hash == id.content_hash)?;
            self.get(same).ok()
        })
    }

    /// Whether the cell `name` is here, whatever its content.
    pub(crate) fn has_name(&self, name: &str) -> bool {
        let folder = self.folder.as_ref().and_then(|f| f.names().ok());
        let mut built_in = self.built_in.iter();
        built_in.any(|c| c.cell.id().name == name)
            || folder.is_some_and(|n| n.iter().any(|n| n == name))
    }

    /// Read the cell folder again: every cell with its id or with everything that is wrong with
    /// it. Blocking.
    pub(crate) fn list(&self) -> CellList {
        let built_in = self.built_in.iter();
        let mut cells: Vec<_> = built_in.map(|c| info(&c.cell, true)).collect();
        let mut notes = Vec::new();
        let Some(folder) = &self.folder else {
            return CellList { cells, notes };
        };
        let names = folder.names().unwrap_or_else(|e| {
            notes.push(format!("The cell folder cannot be read: {e}."));
            Vec::new()
        });
        if names.len() > MAX_LISTED_CELLS {
            notes.push(format!(
                "The cell folder has {} cell files; the first {MAX_LISTED_CELLS} are shown.",
                names.len()
            ));
        }
        for name in names.into_iter().take(MAX_LISTED_CELLS) {
            match folder.load(&name).and_then(runnable) {
                // The file of a built-in cell, unchanged.
                Ok(cell) if self.is_built_in(cell.id()) => {}
                Ok(cell) => {
                    cells.push(info(&cell, false));
                    self.keep(cell);
                }
                Err(error) => cells.push(refused(name, &error)),
            }
        }
        CellList { cells, notes }
    }

    fn kept(&self, id: &CellId) -> Option<Arc<StudioCell>> {
        let checked = self.checked.lock().expect("cells lock");
        checked.iter().find(|c| c.cell.id() == id).cloned()
    }

    fn keep(&self, cell: Cell) -> Arc<StudioCell> {
        let cell = StudioCell::new(cell);
        let mut checked = self.checked.lock().expect("cells lock");
        // Read again: the same content, but its robot may lie in another folder now.
        checked.retain(|c| c.cell.id() != cell.cell.id());
        if checked.len() >= MAX_LISTED_CELLS + KEPT_CELLS {
            checked.remove(0);
        }
        checked.push(Arc::clone(&cell));
        cell
    }

    /// The file `relative` of the cell's robot: a mesh that its manifest names, or `LICENSE`.
    /// `built_in_dir` holds the robots of the built-in cell (`--robot-assets-dir`).
    pub(crate) fn robot_file(
        &self,
        cell: &Cell,
        relative: &str,
        built_in_dir: &Path,
    ) -> Option<PathBuf> {
        if !self.is_built_in(cell.id()) {
            let folder = self.folder.as_ref()?;
            return match relative {
                "LICENSE" => folder.robot_license(cell),
                mesh => folder.mesh(cell, mesh),
            };
        }
        let mut meshes = cell
            .robot_manifest()
            .visuals
            .iter()
            .map(|v| v.mesh.as_str());
        let known = ["LICENSE"]
            .into_iter()
            .chain(&mut meshes)
            .find(|f| *f == relative)?;
        // The folder that holds the manifest named by the cell file.
        let manifest = Path::new(&cell.spec().scene.robots[0].manifest);
        let robot = manifest.parent().and_then(Path::file_name)?;
        Some(built_in_dir.join(robot).join(known)).filter(|f| f.is_file())
    }
}

/// Name and content of the cell that `cfg` is made for.
pub(crate) fn own_cell(cfg: &ScenarioConfig) -> Result<&'static CellId, ApiError> {
    let cell = cfg.own_cell();
    cell.map(Cell::id)
        .map_err(|e| ApiError::validation(vec![e]))
}

/// `cell`, if the simulator can run it.
fn runnable(cell: Cell) -> Result<Cell, SimError> {
    Workcell::nominal(&cell)?;
    Ok(cell)
}

fn info(cell: &Cell, built_in: bool) -> CellInfo {
    CellInfo {
        name: cell.id().name.clone(),
        built_in,
        state: CellState::Ready,
        id: Some(cell.id().clone()),
        robot: Some(cell.robot_manifest().name.clone()),
        problems: Vec::new(),
        notes: camera_mount_notes(cell),
    }
}

fn refused(name: String, error: &SimError) -> CellInfo {
    let state = match error {
        SimError::Cell { .. } => CellState::Invalid,
        _ => CellState::Unsupported,
    };
    CellInfo {
        name,
        built_in: false,
        state,
        id: None,
        robot: None,
        problems: problems(error),
        notes: Vec::new(),
    }
}

/// Every problem that `error` holds, one text each, with the path of its field.
pub(crate) fn problems(error: &SimError) -> Vec<String> {
    match error {
        SimError::Cell { error, .. } | SimError::UnsupportedCell(error) => {
            error.issues.iter().map(ToString::to_string).collect()
        }
        other => vec![other.to_string()],
    }
}
