//! Workpiece identity ([`WorkpieceRef`]: built-in asset or local slug) and the runtime
//! [`WorkpieceLibrary`] that resolves it to an [`ObjectModel`] (G7, ADR 0016).
//!
//! Built-in models are compiled in. A *local* workpiece is a `vg-object-model/1` file in an
//! uncommitted directory, `<dir>/<slug>/model.json` (optionally with a display mesh
//! `<dir>/<slug>/<slug>.glb`), loaded on first use and cached for the library's lifetime. The
//! library is passed in explicitly; there is no global registry. WebAssembly builds have no
//! filesystem: there the library holds the built-ins only.

use std::fmt;
use std::str::FromStr;
use std::sync::Arc;

use serde::{Deserialize, Deserializer, Serialize, Serializer};

use crate::error::{CoreError, Result};
use crate::object_model::{ObjectModel, WorkpieceAssetId};

/// Environment variable naming the local workpiece directory, read by the server and the CLI
/// when no `--workpiece-dir` is given.
pub const LOCAL_WORKPIECES_DIR_ENV: &str = "VG_LOCAL_WORKPIECES_DIR";

/// Longest accepted local workpiece slug (bytes).
pub const LOCAL_WORKPIECE_SLUG_MAX_LEN: usize = 64;

/// Name of a local workpiece: 1–64 characters of `[a-z0-9_-]` (so never a path), and not the
/// slug of a built-in asset.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct LocalWorkpieceSlug(String);

impl LocalWorkpieceSlug {
    /// Validate `slug`.
    ///
    /// # Errors
    /// [`CoreError::Workpiece`] when `slug` is empty, too long, has a character outside
    /// `[a-z0-9_-]`, or names a built-in asset. The message does not echo an invalid slug.
    pub fn new(slug: &str) -> Result<Self> {
        let well_formed = !slug.is_empty()
            && slug.len() <= LOCAL_WORKPIECE_SLUG_MAX_LEN
            && slug
                .bytes()
                .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_' || b == b'-');
        if !well_formed {
            return Err(CoreError::Workpiece(format!(
                "invalid workpiece slug (expected 1-{LOCAL_WORKPIECE_SLUG_MAX_LEN} characters of [a-z0-9_-])"
            )));
        }
        if WorkpieceAssetId::from_slug(slug).is_some() {
            return Err(CoreError::Workpiece(format!(
                "`{slug}` is a built-in workpiece, not a local one"
            )));
        }
        Ok(Self(slug.to_owned()))
    }

    /// The slug.
    #[must_use]
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl fmt::Display for LocalWorkpieceSlug {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

/// Identity of a workpiece: a built-in asset or a local slug. Serialized as the plain slug
/// string (`"dome_fixture"`), exactly like [`WorkpieceAssetId`], so configurations, logs and
/// reports naming a built-in asset are byte-identical.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum WorkpieceRef {
    /// A compiled-in asset.
    Builtin(WorkpieceAssetId),
    /// A model loaded at runtime from the local workpiece directory.
    Local(LocalWorkpieceSlug),
}

impl WorkpieceRef {
    /// Parse a slug: a built-in asset's slug, otherwise a valid local slug.
    ///
    /// # Errors
    /// As [`LocalWorkpieceSlug::new`].
    pub fn parse(slug: &str) -> Result<Self> {
        match WorkpieceAssetId::from_slug(slug) {
            Some(id) => Ok(Self::Builtin(id)),
            None => LocalWorkpieceSlug::new(slug).map(Self::Local),
        }
    }

    /// The slug (directory name).
    #[must_use]
    pub fn slug(&self) -> &str {
        match self {
            Self::Builtin(id) => id.slug(),
            Self::Local(slug) => slug.as_str(),
        }
    }

    /// The built-in asset, if this is one.
    #[must_use]
    pub const fn builtin(&self) -> Option<WorkpieceAssetId> {
        match self {
            Self::Builtin(id) => Some(*id),
            Self::Local(_) => None,
        }
    }

    /// Whether this is a compiled-in asset.
    #[must_use]
    pub const fn is_builtin(&self) -> bool {
        matches!(self, Self::Builtin(_))
    }

    /// Human-readable name: the built-in title, or the local slug with `_` / `-` as spaces.
    #[must_use]
    pub fn title(&self) -> String {
        match self {
            Self::Builtin(id) => id.title().to_owned(),
            Self::Local(slug) => slug.as_str().replace(['_', '-'], " "),
        }
    }
}

impl From<WorkpieceAssetId> for WorkpieceRef {
    fn from(id: WorkpieceAssetId) -> Self {
        Self::Builtin(id)
    }
}

impl PartialEq<WorkpieceAssetId> for WorkpieceRef {
    fn eq(&self, other: &WorkpieceAssetId) -> bool {
        self.builtin() == Some(*other)
    }
}

impl fmt::Display for WorkpieceRef {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.slug())
    }
}

impl FromStr for WorkpieceRef {
    type Err = CoreError;

    fn from_str(s: &str) -> Result<Self> {
        Self::parse(s)
    }
}

impl Serialize for WorkpieceRef {
    fn serialize<S: Serializer>(&self, serializer: S) -> std::result::Result<S::Ok, S::Error> {
        serializer.serialize_str(self.slug())
    }
}

impl<'de> Deserialize<'de> for WorkpieceRef {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> std::result::Result<Self, D::Error> {
        let slug = String::deserialize(deserializer)?;
        Self::parse(&slug).map_err(serde::de::Error::custom)
    }
}

#[cfg(feature = "schema")]
impl schemars::JsonSchema for WorkpieceRef {
    fn schema_name() -> std::borrow::Cow<'static, str> {
        "WorkpieceRef".into()
    }

    fn json_schema(_: &mut schemars::SchemaGenerator) -> schemars::Schema {
        schemars::json_schema!({ "type": "string" })
    }
}

/// One workpiece a [`WorkpieceLibrary`] offers.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct WorkpieceEntry {
    /// Identity (the slug on the wire).
    pub id: WorkpieceRef,
    /// Human-readable name.
    pub title: String,
    /// Compiled in (`false`: loaded from the local workpiece directory).
    pub builtin: bool,
}

impl WorkpieceEntry {
    fn of(id: WorkpieceRef) -> Self {
        Self {
            title: id.title(),
            builtin: id.is_builtin(),
            id,
        }
    }
}

/// A local model and the [`content_hash`](crate::content_hash) of the file it was read from.
type HashedModel = (Arc<ObjectModel>, String);

/// Resolves a [`WorkpieceRef`] to its model: the built-ins, plus an optional local directory
/// of `<slug>/model.json` files. Loaded local models are cached, so every run and every
/// re-render of one library sees the same geometry. [`Default`] holds the built-ins only.
#[derive(Debug, Default)]
pub struct WorkpieceLibrary {
    #[cfg(not(target_arch = "wasm32"))]
    local: Option<local::LocalDir>,
}

impl WorkpieceLibrary {
    /// The built-in assets only.
    #[must_use]
    pub fn builtin_only() -> Self {
        Self::default()
    }

    /// The model of `id`: compiled in, or loaded (once) from the local directory.
    ///
    /// # Errors
    /// [`CoreError::Workpiece`] when a local slug has no readable `model.json` (or no local
    /// directory is configured), the file is malformed, or its `object_id` differs from the
    /// slug. Messages never name filesystem paths.
    pub fn model(&self, id: &WorkpieceRef) -> Result<Arc<ObjectModel>> {
        match id {
            WorkpieceRef::Builtin(b) => Ok(ObjectModel::builtin_arc(*b)),
            WorkpieceRef::Local(slug) => self.local_model(slug).map(|(model, _)| model),
        }
    }

    /// [`content_hash`](crate::content_hash) of the `model.json` that [`Self::model`] gives the
    /// model of, also when the file has changed since it was loaded. `None` for a built-in
    /// workpiece, which is part of the program.
    ///
    /// # Errors
    /// As [`Self::model`].
    pub fn content_hash(&self, id: &WorkpieceRef) -> Result<Option<String>> {
        match id {
            WorkpieceRef::Builtin(_) => Ok(None),
            WorkpieceRef::Local(slug) => self.local_model(slug).map(|(_, hash)| Some(hash)),
        }
    }

    /// Every workpiece on offer: the built-ins in their stable order, then the local
    /// directories holding a `model.json`, sorted by slug. Local models are listed, not parsed.
    #[must_use]
    pub fn entries(&self) -> Vec<WorkpieceEntry> {
        #[cfg(not(target_arch = "wasm32"))]
        let local = self
            .local
            .as_ref()
            .map_or_else(Vec::new, local::LocalDir::scan);
        #[cfg(target_arch = "wasm32")]
        let local: Vec<LocalWorkpieceSlug> = Vec::new();
        WorkpieceAssetId::ALL
            .into_iter()
            .map(WorkpieceRef::Builtin)
            .chain(local.into_iter().map(WorkpieceRef::Local))
            .map(WorkpieceEntry::of)
            .collect()
    }

    #[cfg(target_arch = "wasm32")]
    fn local_model(&self, slug: &LocalWorkpieceSlug) -> Result<HashedModel> {
        Err(CoreError::Workpiece(format!(
            "unknown workpiece `{slug}`: local workpieces are not available in this build"
        )))
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn local_model(&self, slug: &LocalWorkpieceSlug) -> Result<HashedModel> {
        match &self.local {
            Some(local) => local.model(slug),
            None => Err(CoreError::Workpiece(format!(
                "unknown workpiece `{slug}`: not a built-in, and no local workpiece directory is configured"
            ))),
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
impl WorkpieceLibrary {
    /// The built-ins plus the local models under `dir` (`<dir>/<slug>/model.json`). The
    /// directory is read lazily; it need not exist yet.
    #[must_use]
    pub fn with_local_dir(dir: impl Into<std::path::PathBuf>) -> Self {
        Self {
            local: Some(local::LocalDir::new(dir.into())),
        }
    }

    /// `dir` if given, else the directory named by [`LOCAL_WORKPIECES_DIR_ENV`] (when set and
    /// not empty), else the built-ins only.
    #[must_use]
    pub fn from_dir_or_env(dir: Option<std::path::PathBuf>) -> Self {
        dir.or_else(|| {
            std::env::var_os(LOCAL_WORKPIECES_DIR_ENV)
                .filter(|v| !v.is_empty())
                .map(std::path::PathBuf::from)
        })
        .map_or_else(Self::builtin_only, Self::with_local_dir)
    }

    /// The local workpiece directory, if any.
    #[must_use]
    pub fn local_dir(&self) -> Option<&std::path::Path> {
        self.local.as_ref().map(|l| l.root.as_path())
    }

    /// Path of the local display mesh `<dir>/<slug>/<slug>.glb` (which may not exist), or
    /// `None` without a local directory.
    #[must_use]
    pub fn local_glb_path(&self, slug: &LocalWorkpieceSlug) -> Option<std::path::PathBuf> {
        self.local_dir()
            .map(|d| d.join(slug.as_str()).join(format!("{slug}.glb")))
    }
}

#[cfg(not(target_arch = "wasm32"))]
mod local {
    use std::collections::BTreeMap;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex, PoisonError};

    use super::{HashedModel, LocalWorkpieceSlug, WorkpieceRef};
    use crate::cell_id::content_hash;
    use crate::error::{CoreError, Result};
    use crate::object_model::ObjectModel;

    /// File name of a local model inside its slug directory.
    const MODEL_FILE: &str = "model.json";

    #[derive(Debug)]
    pub(super) struct LocalDir {
        pub(super) root: PathBuf,
        loaded: Mutex<BTreeMap<LocalWorkpieceSlug, HashedModel>>,
    }

    impl LocalDir {
        pub(super) const fn new(root: PathBuf) -> Self {
            Self {
                root,
                loaded: Mutex::new(BTreeMap::new()),
            }
        }

        pub(super) fn model(&self, slug: &LocalWorkpieceSlug) -> Result<HashedModel> {
            let mut loaded = self.loaded.lock().unwrap_or_else(PoisonError::into_inner);
            if let Some(m) = loaded.get(slug) {
                return Ok(m.clone());
            }
            let model = self.load(slug)?;
            loaded.insert(slug.clone(), model.clone());
            Ok(model)
        }

        fn load(&self, slug: &LocalWorkpieceSlug) -> Result<HashedModel> {
            let err = |m: String| CoreError::Workpiece(format!("local workpiece `{slug}`: {m}"));
            let path = self.root.join(slug.as_str()).join(MODEL_FILE);
            let text = std::fs::read_to_string(&path).map_err(|e| {
                if e.kind() == std::io::ErrorKind::NotFound {
                    CoreError::Workpiece(format!(
                        "unknown workpiece `{slug}`: not a built-in, and not in the local workpiece directory"
                    ))
                } else {
                    err(format!("cannot read {MODEL_FILE} ({})", e.kind()))
                }
            })?;
            let model = ObjectModel::from_json(&text).map_err(|e| err(e.to_string()))?;
            if model.id != WorkpieceRef::Local(slug.clone()) {
                return Err(err(format!(
                    "{MODEL_FILE} names object `{}`; it must equal the directory name",
                    model.id
                )));
            }
            Ok((Arc::new(model), content_hash(text.as_bytes())))
        }

        /// Slug directories holding a model file, sorted.
        pub(super) fn scan(&self) -> Vec<LocalWorkpieceSlug> {
            let Ok(dir) = std::fs::read_dir(&self.root) else {
                return Vec::new();
            };
            let mut out: Vec<LocalWorkpieceSlug> = dir
                .filter_map(|e| {
                    let e = e.ok()?;
                    let slug = LocalWorkpieceSlug::new(e.file_name().to_str()?).ok()?;
                    e.path().join(MODEL_FILE).is_file().then_some(slug)
                })
                .collect();
            out.sort();
            out
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::{Path, PathBuf};

    /// A fresh directory under the system temp dir holding a copy of the dome model under
    /// `slug` (its `object_id` rewritten unless `keep_id`).
    fn temp_library(tag: &str, slug: &str, keep_id: bool) -> PathBuf {
        let root =
            std::env::temp_dir().join(format!("vg-core-workpieces-{}-{tag}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(root.join(slug)).unwrap();
        let text = WorkpieceAssetId::DomeFixture.model_json();
        let text = if keep_id {
            text.to_owned()
        } else {
            text.replace(
                "\"object_id\":\"dome_fixture\"",
                &format!("\"object_id\":\"{slug}\""),
            )
        };
        std::fs::write(root.join(slug).join("model.json"), text).unwrap();
        root
    }

    fn cleanup(root: &Path) {
        let _ = std::fs::remove_dir_all(root);
    }

    #[test]
    fn refs_serialize_as_the_plain_slug() {
        for id in WorkpieceAssetId::ALL {
            let r = WorkpieceRef::from(id);
            assert_eq!(
                serde_json::to_string(&r).unwrap(),
                serde_json::to_string(&id).unwrap()
            );
            let back: WorkpieceRef = serde_json::from_str(&format!("\"{}\"", id.slug())).unwrap();
            assert_eq!(back, id);
        }
        let local: WorkpieceRef = serde_json::from_str("\"bracket-v2_a\"").unwrap();
        assert_eq!(local.slug(), "bracket-v2_a");
        assert!(!local.is_builtin());
        assert_eq!(local.title(), "bracket v2 a");
        assert_eq!(serde_json::to_string(&local).unwrap(), "\"bracket-v2_a\"");
    }

    #[test]
    fn invalid_slugs_are_rejected_without_echo() {
        for bad in [
            "",
            "../x",
            "a/b",
            "a\\b",
            "Upper",
            "dot.json",
            "sp ace",
            &"a".repeat(65),
        ] {
            let err = WorkpieceRef::parse(bad).unwrap_err().to_string();
            assert!(err.contains("invalid workpiece slug"), "{bad:?}: {err}");
            assert!(serde_json::from_str::<WorkpieceRef>(&format!("{bad:?}")).is_err());
        }
        assert!(LocalWorkpieceSlug::new("dome_fixture").is_err());
    }

    #[test]
    fn builtin_only_library_resolves_builtins_and_rejects_local() {
        let lib = WorkpieceLibrary::default();
        for id in WorkpieceAssetId::ALL {
            let m = lib.model(&id.into()).unwrap();
            assert!(std::ptr::eq(&*m, ObjectModel::builtin(id)));
        }
        let err = lib
            .model(&WorkpieceRef::parse("some_part").unwrap())
            .unwrap_err()
            .to_string();
        assert!(err.contains("unknown workpiece `some_part`"), "{err}");
        assert_eq!(lib.entries().len(), WorkpieceAssetId::ALL.len());
        assert!(lib.entries().iter().all(|e| e.builtin));
    }

    #[test]
    fn local_models_load_list_and_cache() {
        let root = temp_library("load", "copy_part", false);
        // A stray file and a directory without a model are not listed.
        std::fs::write(root.join("README"), "x").unwrap();
        std::fs::create_dir_all(root.join("empty_dir")).unwrap();
        let lib = WorkpieceLibrary::with_local_dir(&root);
        let id = WorkpieceRef::parse("copy_part").unwrap();
        let a = lib.model(&id).unwrap();
        assert_eq!(a.id, id);
        assert_eq!(
            a.triangles,
            ObjectModel::builtin(WorkpieceAssetId::DomeFixture).triangles
        );
        assert!(Arc::ptr_eq(&a, &lib.model(&id).unwrap()), "cached");

        let file = root.join("copy_part").join("model.json");
        let text = std::fs::read(&file).unwrap();
        let hash = Some(crate::content_hash(&text));
        assert_eq!(lib.content_hash(&id).unwrap(), hash);
        // A file that changes later is not the one that the runs of this library use.
        std::fs::write(&file, [&text[..], b"\n"].concat()).unwrap();
        assert_eq!(lib.content_hash(&id).unwrap(), hash);
        let fresh = WorkpieceLibrary::with_local_dir(&root);
        assert_ne!(fresh.content_hash(&id).unwrap(), hash);
        let builtin = WorkpieceAssetId::DomeFixture.into();
        assert_eq!(lib.content_hash(&builtin).unwrap(), None);

        let entries = lib.entries();
        let local: Vec<_> = entries.iter().filter(|e| !e.builtin).collect();
        assert_eq!(local.len(), 1);
        assert_eq!(local[0].id, id);
        assert_eq!(local[0].title, "copy part");
        assert_eq!(
            lib.local_glb_path(&LocalWorkpieceSlug::new("copy_part").unwrap()),
            Some(root.join("copy_part").join("copy_part.glb"))
        );
        let missing = lib
            .model(&WorkpieceRef::parse("absent").unwrap())
            .unwrap_err()
            .to_string();
        assert!(missing.contains("unknown workpiece `absent`"), "{missing}");
        assert!(!missing.contains(root.to_str().unwrap()), "no path echo");
        cleanup(&root);
    }

    #[test]
    fn local_model_must_name_its_own_slug() {
        let root = temp_library("mismatch", "renamed_part", true);
        let lib = WorkpieceLibrary::with_local_dir(&root);
        let err = lib
            .model(&WorkpieceRef::parse("renamed_part").unwrap())
            .unwrap_err()
            .to_string();
        assert!(err.contains("must equal the directory name"), "{err}");
        assert!(!err.contains(root.to_str().unwrap()), "no path echo");
        cleanup(&root);
    }
}
