//! Which cell a run was made in, and what its files held.

use serde::{Deserialize, Serialize};

/// Name of a cell and a hash of what it says, so that a run can be repeated in the same cell.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CellId {
    /// File name of the cell without its extension.
    pub name: String,
    /// Hash of the cell file, the robot's manifest and its URDF ([`fnv1a64`]), 16 hexadecimal
    /// digits. Names and places of the files, white space, line ends, comments of the URDF, the
    /// order of JSON fields and the way a number is written do not count.
    ///
    /// Some files that behave the same still differ: in a description or another name for an
    /// item, in the order of a list or of XML elements and attributes, in an optional field that
    /// is left out or written with its default. The link meshes are not part of the hash. It is
    /// no protection against a file that was changed on purpose.
    pub content_hash: String,
}

/// What a file held that a run read besides its configuration and its cell.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FileContent {
    /// Slug of a local workpiece, or the path of a file as the configuration has it.
    pub name: String,
    /// [`content_hash`] of the bytes that the run read. For a workpiece they are those of its
    /// `model.json`: the display mesh changes only the picture.
    pub content_hash: String,
}

/// [`fnv1a64`] of the bytes of a file, 16 hexadecimal digits.
///
/// It finds a file that was changed by accident or by further work. It does not protect against
/// a deliberate change: another content with the same hash is easy to make.
#[must_use]
pub fn content_hash(bytes: &[u8]) -> String {
    format!("{:016x}", fnv1a64(bytes))
}

/// 64-bit FNV-1a hash.
#[must_use]
pub fn fnv1a64(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |h, &b| {
        (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
    })
}

#[cfg(test)]
mod tests {
    /// Reference values of the algorithm's authors.
    #[test]
    fn fnv1a64_gives_the_published_values() {
        assert_eq!(super::fnv1a64(b""), 0xcbf2_9ce4_8422_2325);
        assert_eq!(super::fnv1a64(b"a"), 0xaf63_dc4c_8601_ec8c);
        assert_eq!(super::fnv1a64(b"foobar"), 0x8594_4171_f739_67e8);
    }
}
