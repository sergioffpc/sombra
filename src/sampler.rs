use rand::{RngExt, SeedableRng};

/// Generates low-level random values in `[0, 1)` used to drive
/// sampling decisions throughout the renderer.
///
/// Implementations may range from simple pseudo-random generators
/// to low-discrepancy sequences (Sobol, Halton).
pub trait Sampler {
    /// Returns a single uniform random value in `[0, 1)`.
    fn sample_u(&mut self) -> f32;

    /// Returns a pair of correlated uniform random values in `[0, 1)²`.
    ///
    /// For quasi-random samplers, the two components are jointly
    /// stratified rather than independently drawn.
    fn sample_uv(&mut self) -> (f32, f32);
}

/// A simple pseudo-random sampler backed by a fast PRNG.
///
/// Uses `SmallRng` for speed. Deterministic when seeded, making
/// renders reproducible. Suitable as a baseline sampler before
/// switching to a low-discrepancy sequence.
#[derive(Clone, Debug)]
pub struct RandomSampler {
    rng: rand::rngs::SmallRng,
}

impl RandomSampler {
    /// Creates a new sampler with the given seed.
    ///
    /// Different seeds produce independent streams, making it safe
    /// to create one sampler per thread or per scanline.
    pub fn new(seed: u64) -> Self {
        Self {
            rng: rand::rngs::SmallRng::seed_from_u64(seed),
        }
    }
}

impl Sampler for RandomSampler {
    fn sample_u(&mut self) -> f32 {
        self.rng.random()
    }

    fn sample_uv(&mut self) -> (f32, f32) {
        (self.rng.random(), self.rng.random())
    }
}

