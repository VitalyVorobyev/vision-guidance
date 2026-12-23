//! Cells from one folder, for a program that reads them for somebody else.
//!
//! [`Cell::load`] opens whatever path the cell file names, because the user of the command line
//! typed the first path. A server that takes a name from a web page must not: [`CellFolder`]
//! opens only regular files inside its folder, after following symbolic links.

use std::fs::File;
use std::io::Read;
use std::path::{Component, Path, PathBuf};

use super::{Cell, Checked, FoundText, MESHES_FIELD, Unread, issue};
use crate::error::{Result, SimError};

/// Folder of the cell files inside a [`CellFolder`].
const CELLS: &str = "cells";

/// Largest cell file, manifest or URDF that is read.
const MAX_TEXT_BYTES: u64 = 16 * 1024 * 1024;

/// A folder with cell files in `cells/*.json` and, anywhere inside it, the robots they name.
///
/// Nothing outside the folder is opened, whatever a cell file, a manifest or a symbolic link
/// says, and no message tells whether a file outside exists.
#[derive(Clone, Debug)]
pub struct CellFolder {
    /// Absolute, without symbolic links.
    root: PathBuf,
}

/// What a file name inside a cell or a manifest leads to.
enum Target {
    File(PathBuf),
    /// Would lie in the folder, but there is no such file.
    Missing,
    Outside,
}

/// `path` without `.` and `..`, by its text alone.
fn without_dots(path: &Path) -> PathBuf {
    let mut out = PathBuf::new();
    for part in path.components() {
        match part {
            Component::CurDir => {}
            Component::ParentDir => {
                out.pop();
            }
            other => out.push(other),
        }
    }
    out
}

fn is_relative(written: &str) -> bool {
    let rooted = |c| matches!(c, Component::Prefix(_) | Component::RootDir);
    !Path::new(written).components().any(rooted)
}

impl CellFolder {
    /// Use the folder `dir`.
    ///
    /// # Errors
    /// `dir` is not a folder that can be read.
    pub fn open(dir: &Path) -> std::io::Result<Self> {
        let root = dir.canonicalize()?;
        std::fs::read_dir(&root)?;
        Ok(Self { root })
    }

    /// The names of the cell files, `cells/<name>.json`, in alphabetical order. Hidden files are
    /// left out. Without a folder `cells` there are none.
    ///
    /// # Errors
    /// The folder cannot be read, or `cells` is a symbolic link out of it.
    pub fn names(&self) -> std::io::Result<Vec<String>> {
        let cells = match self.root.join(CELLS).canonicalize() {
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Vec::new()),
            cells => cells?,
        };
        if !cells.starts_with(&self.root) {
            let text = "`cells` is a symbolic link out of the cell folder";
            return Err(std::io::Error::other(text));
        }
        let mut names = Vec::new();
        for entry in std::fs::read_dir(cells)? {
            let file = entry?.file_name();
            if let Some(name) = file.to_str().and_then(|f| f.strip_suffix(".json"))
                && !name.is_empty()
                && !name.starts_with('.')
            {
                names.push(name.to_owned());
            }
        }
        names.sort();
        Ok(names)
    }

    /// Read the cell file `cells/<name>.json` and the robot it names. `name` must be one of
    /// [`Self::names`]; it is compared with them and never taken as a path.
    ///
    /// # Errors
    /// [`SimError::Cell`] with every problem found, as [`Cell::load`]. A manifest, a URDF or a
    /// mesh outside the folder is a problem, and so is an absolute path. A mesh that is missing
    /// is none: a robot can be simulated without it.
    pub fn load(&self, name: &str) -> Result<Cell> {
        let in_file = |error| SimError::Cell {
            file: format!("{CELLS}/{name}.json"),
            error,
        };
        let names = self
            .names()
            .map_err(|e| in_file(issue("document", format!("cannot list the cells: {e}"))))?;
        let Some(name) = names.iter().find(|n| *n == name) else {
            return Err(in_file(issue("document", "there is no such cell")));
        };
        let file = self.root.join(CELLS).join(format!("{name}.json"));
        let cell = Cell::from_files(&file, |base, written| self.read_text(base, written))
            .map_err(in_file)?;
        self.check_meshes(&cell).map_err(in_file)?;
        Ok(cell)
    }

    /// The file of the mesh that the robot of `cell` names `mesh` in its manifest. `None` when
    /// the manifest does not name it, or when the file is missing, is not in the folder or does
    /// not end in `.glb`. Links are followed again, because the file may have changed since the
    /// cell was loaded. The content of the file is not checked.
    #[must_use]
    pub fn mesh(&self, cell: &Cell, mesh: &str) -> Option<PathBuf> {
        let named = cell.robot_manifest().visuals.iter();
        named.map(|v| v.mesh.as_str()).find(|m| *m == mesh)?;
        let folder = cell.source.robot_folder.as_deref()?;
        match self.find(folder, mesh) {
            Target::File(file) if is_glb(&file) => Some(file),
            _ => None,
        }
    }

    /// The file `LICENSE` beside the robot's manifest. A link is not followed: it could give any
    /// other file of the folder this name.
    #[must_use]
    pub fn robot_license(&self, cell: &Cell) -> Option<PathBuf> {
        let folder = cell.source.robot_folder.as_deref()?;
        let Target::File(file) = self.find(folder, "LICENSE") else {
            return None;
        };
        let beside = folder.canonicalize().ok()?.join("LICENSE");
        (file == beside).then_some(file)
    }

    fn check_meshes(&self, cell: &Cell) -> Checked<()> {
        let folder = cell.source.robot_folder.as_deref().unwrap_or(&self.root);
        for visual in &cell.robot_manifest().visuals {
            let mesh = &visual.mesh;
            if matches!(self.find(folder, mesh), Target::Outside) {
                return Err(issue(MESHES_FIELD, outside(mesh)));
            }
            if !is_glb(Path::new(mesh)) {
                let text = format!("`{mesh}`: a mesh must be a glTF binary file, `.glb`");
                return Err(issue(MESHES_FIELD, text));
            }
        }
        Ok(())
    }

    /// The file that `written` means in a file of the folder `base`.
    fn find(&self, base: &Path, written: &str) -> Target {
        let path = base.join(written);
        if !is_relative(written) || !without_dots(&path).starts_with(&self.root) {
            return Target::Outside;
        }
        // The check above is on the text; this one follows symbolic links.
        match path.canonicalize() {
            Ok(file) if !file.starts_with(&self.root) => Target::Outside,
            Ok(file) if file.is_file() => Target::File(file),
            Ok(_) => Target::Missing,
            Err(_) => self.missing_or_outside(&path),
        }
    }

    /// Where a path that leads to no file ends: a link out of the folder is reported as such
    /// whether or not there is a file behind it.
    fn missing_or_outside(&self, path: &Path) -> Target {
        let there = path.ancestors().find(|p| p.symlink_metadata().is_ok());
        match there.map(Path::canonicalize) {
            Some(Ok(found)) if found.starts_with(&self.root) => Target::Missing,
            _ => Target::Outside,
        }
    }

    fn read_text(&self, base: &Path, written: &str) -> std::result::Result<FoundText, Unread> {
        let file = match self.find(base, written) {
            Target::File(file) => file,
            Target::Missing => {
                return Err(Unread {
                    text: format!("`{written}`: there is no such file"),
                    missing: true,
                });
            }
            Target::Outside => return Err(outside(written).into()),
        };
        let mut bytes = Vec::new();
        File::open(file)
            .and_then(|f| f.take(MAX_TEXT_BYTES + 1).read_to_end(&mut bytes))
            .map_err(|e| format!("cannot read `{written}`: {}", e.kind()))?;
        if bytes.len() as u64 > MAX_TEXT_BYTES {
            let limit = MAX_TEXT_BYTES / (1024 * 1024);
            return Err(format!("`{written}` is larger than {limit} MB").into());
        }
        let text = String::from_utf8(bytes).map_err(|_| format!("`{written}` is not a text"))?;
        Ok(FoundText {
            path: base.join(written),
            shown: written.to_owned(),
            text,
        })
    }
}

fn is_glb(file: &Path) -> bool {
    file.extension().unwrap_or_default() == "glb"
}

fn outside(written: &str) -> String {
    format!(
        "`{written}` must be a relative path to a file in the cell folder; a symbolic link must \
         not lead out of it either"
    )
}

#[cfg(test)]
mod tests;
