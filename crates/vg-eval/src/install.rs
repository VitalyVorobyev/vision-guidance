//! Where the program finds its data files.
//!
//! A released package holds the executable next to `assets/` and `web/`. A development build
//! reads the source checkout it was compiled in. This is the only place that decides between
//! the two.

use std::path::{Path, PathBuf};
use std::sync::OnceLock;

/// The file that makes a folder a package. Only `scripts/release_package.py` writes it. A
/// checkout does not have it: its `web/` holds sources and must never be served.
const PACKAGE_MARKER: &str = "assets/vision-guidance-release.json";

/// A data file that every package and every checkout has.
const DATA_FILE: &str = "assets/priors/e2_textured_prior.json";

/// Root of the source checkout this binary was compiled in. A release is built with
/// `VG_PACKAGED` set and knows no checkout.
const CHECKOUT: Option<&str> = match option_env!("VG_PACKAGED") {
    Some(_) => None,
    None => Some(concat!(env!("CARGO_MANIFEST_DIR"), "/../..")),
};

/// The folder that holds `assets/`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum InstallRoot {
    /// Folder of the executable of an unpacked release.
    Package(PathBuf),
    /// Source checkout the binary was compiled in. It may no longer exist, see
    /// [`InstallRoot::check`].
    Checkout(PathBuf),
    /// Folder of a released executable that is not in its package.
    /// [`InstallRoot::check`] refuses it.
    Missing(PathBuf),
}

impl InstallRoot {
    /// The root for the executable at `exe`: its folder if that is an unpacked release,
    /// otherwise the source checkout. Symbolic links to the executable are followed, so a
    /// package can be linked into a folder on the `PATH`.
    #[must_use]
    pub fn of_executable(exe: Option<&Path>) -> Self {
        Self::find(exe, CHECKOUT.map(Path::new))
    }

    fn find(exe: Option<&Path>, checkout: Option<&Path>) -> Self {
        let dir = exe
            .and_then(|exe| exe.canonicalize().ok())
            .and_then(|exe| exe.parent().map(Path::to_path_buf));
        match (dir, checkout) {
            (Some(dir), _) if dir.join(PACKAGE_MARKER).is_file() => Self::Package(dir),
            (_, Some(checkout)) => Self::Checkout(checkout.to_path_buf()),
            (dir, None) => Self::Missing(dir.unwrap_or_default()),
        }
    }

    /// The folder itself.
    #[must_use]
    pub fn path(&self) -> &Path {
        match self {
            Self::Package(dir) | Self::Checkout(dir) | Self::Missing(dir) => dir,
        }
    }

    /// The web page of a package, if it has one. A checkout builds its page separately, so
    /// there it is named on the command line.
    #[must_use]
    pub fn web_dir(&self) -> Option<PathBuf> {
        match self {
            Self::Package(dir) => {
                Some(dir.join("web")).filter(|web| web.join("index.html").is_file())
            }
            Self::Checkout(_) | Self::Missing(_) => None,
        }
    }

    /// `path` as given if it exists (relative to the working directory), otherwise under this
    /// root. A path that exists in neither place is returned unchanged.
    #[must_use]
    pub fn resolve(&self, path: &str) -> PathBuf {
        let direct = Path::new(path);
        if direct.exists() {
            return direct.to_path_buf();
        }
        let installed = self.path().join(path);
        if installed.exists() {
            return installed;
        }
        direct.to_path_buf()
    }

    /// Check that the data files are there.
    ///
    /// # Errors
    /// Neither a package nor a checkout was found; the message names the folder looked in.
    pub fn check(&self) -> anyhow::Result<()> {
        let found = self.path().join(DATA_FILE).is_file();
        let dir = self.path().display();
        match self {
            Self::Package(_) | Self::Checkout(_) if found => Ok(()),
            Self::Package(_) => anyhow::bail!(
                "the data files are missing: no `{DATA_FILE}` in `{dir}`; unpack the release again"
            ),
            Self::Checkout(_) => anyhow::bail!(
                "the data files are missing: no release next to the executable, and no \
                 `{DATA_FILE}` in the source checkout `{dir}`"
            ),
            Self::Missing(_) => anyhow::bail!(
                "the data files are missing: no `{PACKAGE_MARKER}` next to the executable in \
                 `{dir}`; keep the executable in the unpacked release folder"
            ),
        }
    }
}

/// The root of the running program.
pub fn install_root() -> &'static InstallRoot {
    static ROOT: OnceLock<InstallRoot> = OnceLock::new();
    ROOT.get_or_init(|| InstallRoot::of_executable(std::env::current_exe().ok().as_deref()))
}

/// [`InstallRoot::resolve`] for the running program: a frozen prior or proposal file named by a
/// configuration.
#[must_use]
pub fn resolve_prior_path(path: &str) -> PathBuf {
    install_root().resolve(path)
}

#[cfg(test)]
mod tests {
    use super::*;

    const PRIOR: &str = "assets/priors/e6_variant_prior.json";

    /// A folder with an executable, removed when dropped.
    struct Folder(PathBuf);

    impl Folder {
        fn new(tag: &str) -> Self {
            let dir = std::env::temp_dir().join(format!("vg-install-{}-{tag}", std::process::id()));
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(&dir).unwrap();
            let folder = Self(dir.canonicalize().unwrap());
            folder.write("vg-server", "");
            folder
        }

        fn package(tag: &str) -> Self {
            let folder = Self::new(tag);
            folder.write(PACKAGE_MARKER, "{}");
            folder.write(DATA_FILE, "{}");
            folder
        }

        fn write(&self, name: &str, text: &str) {
            let file = self.0.join(name);
            std::fs::create_dir_all(file.parent().unwrap()).unwrap();
            std::fs::write(file, text).unwrap();
        }

        fn root(&self) -> InstallRoot {
            InstallRoot::of_executable(Some(&self.0.join("vg-server")))
        }
    }

    impl Drop for Folder {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    #[test]
    fn a_package_is_recognised_by_its_marker_file_only() {
        let package = Folder::package("marker");
        assert_eq!(package.root(), InstallRoot::Package(package.0.clone()));

        let other = Folder::new("other-program");
        other.write("assets/logo.json", "{}");
        other.write("web/index.html", "");
        assert!(matches!(other.root(), InstallRoot::Checkout(_)));
        assert_eq!(other.root().web_dir(), None);
    }

    /// An executable copied into the root of a checkout must not publish the web sources.
    #[test]
    fn a_checkout_is_not_a_package() {
        let checkout = Folder::new("checkout");
        for file in [DATA_FILE, "Cargo.toml", "web/index.html", "web/.env.local"] {
            checkout.write(file, "");
        }
        assert!(matches!(checkout.root(), InstallRoot::Checkout(_)));
        assert_eq!(checkout.root().web_dir(), None);
        // The checkout this test was built from, with the real files.
        let here = InstallRoot::of_executable(None);
        assert!(!here.path().join(PACKAGE_MARKER).exists());
    }

    #[test]
    fn a_released_executable_outside_its_package_is_refused() {
        let folder = Folder::new("released");
        folder.write(DATA_FILE, "{}");
        folder.write("web/index.html", "");
        let root = InstallRoot::find(Some(&folder.0.join("vg-server")), None);
        assert_eq!(root, InstallRoot::Missing(folder.0.clone()));
        assert_eq!(root.web_dir(), None);
        let message = root.check().unwrap_err().to_string();
        assert!(
            message.contains(&folder.0.display().to_string()),
            "{message}"
        );

        folder.write(PACKAGE_MARKER, "{}");
        let root = InstallRoot::find(Some(&folder.0.join("vg-server")), None);
        assert!(root.check().is_ok());
    }

    #[test]
    fn without_an_executable_path_the_checkout_is_used() {
        let root = InstallRoot::of_executable(None);
        assert!(matches!(root, InstallRoot::Checkout(_)));
        assert!(root.check().is_ok());
        assert!(root.resolve(PRIOR).is_file());
    }

    #[cfg(unix)]
    #[test]
    fn a_link_to_the_executable_leads_to_the_package() {
        let package = Folder::package("linked");
        let bin = Folder::new("bin");
        let link = bin.0.join("studio");
        std::os::unix::fs::symlink(package.0.join("vg-server"), &link).unwrap();
        assert_eq!(
            InstallRoot::of_executable(Some(&link)),
            InstallRoot::Package(package.0.clone())
        );
    }

    #[test]
    fn a_package_resolves_its_own_files_and_not_those_of_the_checkout() {
        let package = Folder::package("resolve");
        package.write("assets/priors/mine.json", "{}");
        let root = package.root();
        let mine = package.0.join("assets/priors/mine.json");
        assert_eq!(root.resolve("assets/priors/mine.json"), mine);
        assert_eq!(root.resolve(PRIOR), PathBuf::from(PRIOR));
    }

    #[test]
    fn the_page_is_served_only_with_its_index() {
        let package = Folder::package("web");
        assert_eq!(package.root().web_dir(), None);
        package.write("web/index.html", "");
        assert_eq!(package.root().web_dir(), Some(package.0.join("web")));
    }

    #[test]
    fn missing_data_files_are_reported_with_their_folder() {
        let folder = Folder::new("nothing");
        for root in [
            InstallRoot::Checkout(folder.0.clone()),
            InstallRoot::Package(folder.0.clone()),
        ] {
            let message = root.check().unwrap_err().to_string();
            assert!(
                message.contains(&folder.0.display().to_string()),
                "{message}"
            );
        }
    }
}
