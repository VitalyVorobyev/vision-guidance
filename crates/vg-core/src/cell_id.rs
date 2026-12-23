//! Which cell a run was made in.

use serde::{Deserialize, Serialize};

/// Name of a cell and a hash of what it says, so that a run can be repeated in the same cell.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CellId {
    /// File name of the cell without its extension.
    pub name: String,
    /// Hash of the cell file, the robot's manifest and its URDF ([`fnv1a64`]), 16 hexadecimal
    /// digits. It does not depend on the name of the file or on white space and field order in
    /// the two JSON files. It is no protection against a file that was changed on purpose.
    pub content_hash: String,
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
