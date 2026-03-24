use nalgebra::{UnitVector3, Vector3};

use crate::{collision::Ray, sampler::Sampler, spectrum::Spectrum};

/// Result of scattering a ray off a surface.
pub struct ScatterSample {
    /// The scattered ray direction.
    pub wi: UnitVector3<f32>,
    /// Attenuation (BRDF * cos_theta / pdf).
    pub attenuation: Spectrum,
}

/// Defines how a surface interacts with light.
pub trait Material: Sync {
    /// Returns the emitted radiance at this surface point.
    ///
    /// Returns black for non-emissive materials.
    fn emit(&self) -> Spectrum {
        Spectrum::BLACK
    }

    /// Scatters an incoming ray at the surface.
    ///
    /// Returns `None` if the ray is absorbed (e.g. russian roulette
    /// termination or total internal reflection failure).
    fn sample_scatter(
        &self,
        ray: &Ray,
        n: &UnitVector3<f32>,
        sampler: &mut dyn Sampler,
    ) -> Option<ScatterSample>;
}

/// A perfect Lambertian (diffuse) surface.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LambertianMaterial {
    albedo: Spectrum,
}

impl LambertianMaterial {
    pub fn new(albedo: Spectrum) -> Self {
        Self { albedo }
    }
}

impl Material for LambertianMaterial {
    fn sample_scatter(
        &self,
        _ray: &Ray,
        n: &UnitVector3<f32>,
        sampler: &mut dyn Sampler,
    ) -> Option<ScatterSample> {
        let wi = cosine_sample_hemisphere(n, sampler);
        Some(ScatterSample {
            wi,
            attenuation: self.albedo,
        })
    }
}

/// A pure emissive material for area lights.
///
/// Emits a constant radiance from the surface but does not scatter
/// incoming light. Rays that hit this surface see the emitted color
/// but do not bounce further.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EmissiveMaterial {
    emission: Spectrum,
}

impl EmissiveMaterial {
    pub fn new(emission: Spectrum) -> Self {
        Self { emission }
    }
}

impl Material for EmissiveMaterial {
    fn emit(&self) -> Spectrum {
        self.emission
    }

    fn sample_scatter(
        &self,
        _ray: &Ray,
        _n: &UnitVector3<f32>,
        _sampler: &mut dyn Sampler,
    ) -> Option<ScatterSample> {
        // Pure emitter — absorbs all incoming light.
        None
    }
}

/// Samples a direction on the hemisphere with a cosine-weighted distribution.
///
/// Produces directions biased towards the normal, matching the
/// Lambertian BRDF importance sampling (pdf = cos_theta / pi).
#[inline(always)]
fn cosine_sample_hemisphere(n: &UnitVector3<f32>, sampler: &mut dyn Sampler) -> UnitVector3<f32> {
    let (u, v) = sampler.sample_uv();

    // Concentric disk mapping
    let r = u.sqrt();
    let phi = 2.0 * std::f32::consts::PI * v;
    let x = r * phi.cos();
    let y = r * phi.sin();
    let z = (1.0 - u).sqrt();

    // Build orthonormal basis around normal
    let w = n;
    let a = if w.x.abs() > 0.9 {
        Vector3::y()
    } else {
        Vector3::x()
    };
    let t = w.cross(&a).normalize();
    let b = w.cross(&t);

    UnitVector3::new_unchecked(t * x + b * y + w.into_inner() * z)
}
