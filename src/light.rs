use nalgebra::{Point3, UnitVector3};

use crate::{sampler::Sampler, scene::Instance, spectrum::Spectrum};

/// A light source in the scene.
///
/// Lights are separated from surface instances to allow the integrator
/// to perform Next Event Estimation (NEE) — sampling lights directly
/// rather than relying on scattered rays to find them by chance.
pub enum Light<'a> {
    /// An area light defined by an emissive [`Instance`].
    ///
    /// Emits light from its surface — the instance's material must return
    /// a non-black value from `emit()`. Supports soft shadows and
    /// physically correct area lighting.
    Area { instance: Instance<'a> },
    /// An infinitesimally small point light that emits equally in all directions.
    ///
    /// Intensity falls off with the square of the distance (`1/d²`).
    Point {
        /// World-space position of the light.
        p: Point3<f32>,
        /// Emitted intensity.
        i: Spectrum,
    },
    /// A light infinitely far away emitting in a single direction.
    ///
    /// Models the sun or other distant light sources. No distance attenuation.
    /// Shadow rays use `distance = f32::MAX` to cover the entire scene.
    Directional {
        /// Direction the light is coming FROM (towards the light).
        d: UnitVector3<f32>,
        /// Emitted irradiance.
        i: Spectrum,
    },
    /// A point light with a cone-shaped emission pattern.
    ///
    /// Emits full intensity within `inner_angle` and fades smoothly to zero
    /// at `outer_angle` using a quadratic falloff. No emission outside the cone.
    Spot {
        /// World-space position of the light.
        p: Point3<f32>,
        /// Direction the cone is pointing towards.
        d: UnitVector3<f32>,
        /// Emitted intensity at full brightness.
        i: Spectrum,
        /// Half-angle of the inner cone in radians — full intensity within this angle.
        inner_angle: f32,
        /// Half-angle of the outer cone in radians — zero intensity beyond this angle.
        outer_angle: f32,
    },
}

impl<'a> Light<'a> {
    /// Samples the contribution of this light at a surface point.
    ///
    /// Given a point `p` and its outward normal `n`, returns a [`LightSample`]
    /// containing the direction towards the light, the radiance contribution,
    /// and the distance to the light.
    ///
    /// The caller is responsible for casting a shadow ray using `wi` and `distance`
    /// to determine if the light is occluded.
    pub fn sample_light(
        &self,
        p: &Point3<f32>,
        n: &UnitVector3<f32>,
        sampler: &mut dyn Sampler,
    ) -> LightSample {
        match self {
            Light::Area { instance } => {
                let surface_sample = instance.sample_surface(sampler);
                let to_light = surface_sample.p - p;
                let distance = to_light.norm();
                if distance < f32::EPSILON {
                    return LightSample {
                        wi: *n,
                        radiance: Spectrum::BLACK,
                        distance: 0.0,
                    };
                }
                let wi = UnitVector3::new_normalize(to_light);
                let cos_surface = n.dot(&wi).max(0.0);
                let cos_light = surface_sample.n.dot(&(-wi)).max(0.0);
                // if either angle is >= 90°, the light cannot contribute
                let radiance = if cos_surface <= 0.0 || cos_light <= 0.0 {
                    Spectrum::BLACK
                } else {
                    let pdf = 1.0 / instance.surface_area();
                    instance.emit() * cos_surface * cos_light / (distance * distance * pdf)
                };
                LightSample {
                    wi,
                    radiance,
                    distance,
                }
            }
            Light::Point { p: light_p, i } => {
                let to_light = light_p - p;
                let distance = to_light.norm();
                if distance < f32::EPSILON {
                    return LightSample {
                        wi: *n,
                        radiance: Spectrum::BLACK,
                        distance: 0.0,
                    };
                }
                let wi = UnitVector3::new_normalize(to_light);
                let cos_surface = n.dot(&wi).max(0.0);
                // inverse square law attenuation
                let radiance = *i * cos_surface / (distance * distance);
                LightSample {
                    wi,
                    radiance,
                    distance,
                }
            }
            Light::Directional { d, i } => {
                let wi = UnitVector3::new_normalize(-d.into_inner());
                let cos_surface = n.dot(&wi).max(0.0);
                let radiance = *i * cos_surface;
                // distance is MAX so shadow rays cover the entire scene
                LightSample {
                    wi,
                    radiance,
                    distance: f32::MAX,
                }
            }
            Light::Spot {
                p: light_p,
                d,
                i,
                inner_angle,
                outer_angle,
            } => {
                let to_light = light_p - p;
                let distance = to_light.norm();
                if distance < f32::EPSILON {
                    return LightSample {
                        wi: *n,
                        radiance: Spectrum::BLACK,
                        distance: 0.0,
                    };
                }
                let wi = UnitVector3::new_normalize(to_light);
                let cos_surface = n.dot(&wi).max(0.0);
                let cos_angle = d.dot(&(-wi));
                let cos_inner = inner_angle.cos();
                let cos_outer = outer_angle.cos();
                // quadratic falloff between inner and outer cone
                let falloff = ((cos_angle - cos_outer) / (cos_inner - cos_outer))
                    .clamp(0.0, 1.0)
                    .powi(2);
                let radiance = *i * cos_surface * falloff / (distance * distance);
                LightSample {
                    wi,
                    radiance,
                    distance,
                }
            }
        }
    }
}

/// The result of sampling a light source at a surface point.
///
/// Contains all information needed by the integrator to evaluate
/// the direct lighting contribution and cast a shadow ray.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LightSample {
    /// Direction from the surface point towards the light.
    pub wi: UnitVector3<f32>,
    /// Radiance contributed by the light at the surface point.
    ///
    /// Already accounts for cosine foreshortening, distance attenuation,
    /// and the light's emission. Zero if the surface faces away from the light.
    pub radiance: Spectrum,
    /// Distance to the light source.
    ///
    /// Used to bound the shadow ray interval — the ray should only test
    /// for occluders within `(ε, distance - ε)`.
    /// Set to `f32::MAX` for directional lights.
    pub distance: f32,
}

