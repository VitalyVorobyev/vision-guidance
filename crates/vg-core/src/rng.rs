//! Deterministic seeded pseudo-random number generator (`ChaCha8Rng`).
//!
//! No OS entropy is permitted anywhere in the simulation or evaluation stack.

use rand::{Rng, RngExt, SeedableRng};
use rand_chacha::ChaCha8Rng;
use rand_distr::{Distribution, Normal};

/// Deterministic RNG wrapper seeded from an explicit `u64`.
#[derive(Clone, Debug)]
pub struct DeterministicRng {
    inner: ChaCha8Rng,
}

impl DeterministicRng {
    /// Create a new deterministic generator from `seed`.
    #[must_use]
    pub fn new(seed: u64) -> Self {
        Self {
            inner: ChaCha8Rng::seed_from_u64(seed),
        }
    }

    /// Mutable access to the underlying seeded `ChaCha8Rng` for shared deterministic physics crates.
    pub fn inner_mut(&mut self) -> &mut ChaCha8Rng {
        &mut self.inner
    }

    /// Derive a sub-stream generator deterministically by mixing `salt`.
    #[must_use]
    pub fn fork(&mut self, salt: u64) -> Self {
        let next_seed = self.inner.next_u64() ^ salt.wrapping_mul(0x9E37_79B9_7F4A_7C15);
        Self::new(next_seed)
    }

    /// Sample a uniform `f64` in `[0, 1)`.
    #[must_use]
    pub fn uniform01(&mut self) -> f64 {
        self.inner.random::<f64>()
    }

    /// Sample a uniform `f64` in `[low, high]`.
    #[must_use]
    pub fn uniform_range(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.uniform01()
    }

    /// Sample from a zero-mean Gaussian with standard deviation `std_dev`.
    #[must_use]
    pub fn normal(&mut self, mean: f64, std_dev: f64) -> f64 {
        if std_dev <= 0.0 {
            return mean;
        }
        let dist = Normal::new(mean, std_dev).expect("finite non-negative std_dev");
        dist.sample(&mut self.inner)
    }

    /// Sample `true` with probability `p`.
    #[must_use]
    pub fn bernoulli(&mut self, p: f64) -> bool {
        if p <= 0.0 {
            false
        } else if p >= 1.0 {
            true
        } else {
            self.uniform01() < p
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn same_seed_is_bit_identical() {
        let mut a = DeterministicRng::new(42);
        let mut b = DeterministicRng::new(42);
        for _ in 0..32 {
            assert_eq!(a.normal(0.0, 1.5).to_bits(), b.normal(0.0, 1.5).to_bits());
            assert_eq!(a.uniform01().to_bits(), b.uniform01().to_bits());
        }
    }
}
