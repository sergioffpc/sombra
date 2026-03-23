use crate::{
    collision::Ray, sampler::Sampler, scene::Scene, spatial::SpatialPartition, spectrum::Spectrum,
};

pub trait Integrator {
    fn radiance(&self, ray: &Ray, sampler: &mut dyn Sampler) -> Spectrum;
}

pub struct PathIntegrator<'a> {
    scene: &'a Scene<'a>,
    spatial: &'a dyn SpatialPartition,
    max_depth: u32,
}

impl<'a> PathIntegrator<'a> {
    pub fn new(scene: &'a Scene<'a>, spatial: &'a dyn SpatialPartition, max_depth: u32) -> Self {
        Self {
            scene,
            spatial,
            max_depth,
        }
    }

    fn li(&self, ray: &Ray, sampler: &mut dyn Sampler, depth: u32) -> Spectrum {
        if depth == 0 {
            return Spectrum::BLACK;
        }

        let Some(intersection) = self.spatial.intersect(ray, &(f32::EPSILON..=f32::MAX)) else {
            return Spectrum::WHITE;
        };

        let instance = &intersection.instance;
        let collision = &intersection.collision;

        let emitted_light = instance.emit();
        let Some(scatter_sample) = instance.sample_scatter(ray, &collision.n, sampler) else {
            return emitted_light;
        };

        // TODO: MIS MIS combina múltiplas estratégias de amostragem usando pesos que minimizam a variância. No path tracer tens duas estratégias:
        // BSDF sampling — o scatter atual
        // Light sampling — o NEE atual
        // O peso MIS mais comum é o power heuristic:
        let direct_light = self
            .scene
            .lights_iter()
            .fold(Spectrum::BLACK, |acc, light| {
                let light_sample = light.sample_light(&collision.p, &collision.n, sampler);

                let shadow_ray = Ray::new_unchecked(collision.p, light_sample.wi.into_inner());
                if self
                    .spatial
                    .intersect(
                        &shadow_ray,
                        &(f32::EPSILON..=(light_sample.distance - f32::EPSILON)),
                    )
                    .is_none()
                {
                    acc + scatter_sample.attenuation * light_sample.radiance
                } else {
                    acc
                }
            });

        let scattered_ray = Ray::new_unchecked(collision.p, scatter_sample.wi.into_inner());
        let indirect_light =
            scatter_sample.attenuation * self.li(&scattered_ray, sampler, depth - 1);

        emitted_light + direct_light + indirect_light
    }
}

impl<'a> Integrator for PathIntegrator<'a> {
    fn radiance(&self, ray: &Ray, sampler: &mut dyn Sampler) -> Spectrum {
        self.li(ray, sampler, self.max_depth)
    }
}
