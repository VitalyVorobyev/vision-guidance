//! Name of the running program, for the logs that it writes.
//!
//! Only the programs depend on this crate. With every commit it is compiled again and so is what
//! depends on it, which for a library would be the whole workspace.

/// Version and commit, `0.1.0 (0123456789ab)`. The commit ends in `-dirty` if the sources had
/// changes or new files that no commit holds, also in `.cargo/config.toml`. Files that git ignores
/// and Cargo settings outside the repository do not count. Only the version, `0.1.0`, if the
/// program was built without git, for example from a source archive.
pub const PROGRAM: &str = env!("VG_PROGRAM");

#[cfg(test)]
mod tests {
    #[test]
    fn the_name_begins_with_the_version_and_a_commit_is_in_brackets() {
        let rest = super::PROGRAM
            .strip_prefix(env!("CARGO_PKG_VERSION"))
            .unwrap();
        if rest.is_empty() {
            return;
        }
        let commit = rest.strip_prefix(" (").and_then(|r| r.strip_suffix(')'));
        let commit = commit.unwrap();
        let hash = commit.strip_suffix("-dirty").unwrap_or(commit);
        assert!(hash.len() >= 12, "{commit}");
        assert!(hash.bytes().all(|b| b.is_ascii_hexdigit()), "{commit}");
    }
}
