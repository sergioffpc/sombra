use crate::{
    collision::{BoundingBox, Collidable, Collision, Ray},
    light::Light,
    material::{Material, ScatterSample},
    primitive::{Primitive, SurfaceSample},
    sampler::Sampler,
    spectrum::Spectrum,
};
use nalgebra::{Affine3, Matrix4, UnitVector3};
use std::ops::RangeInclusive;

/// A container of [`Instance`]s that make up a renderable scene.
///
/// `Scene` is intentionally a plain container — collision queries are
/// delegated to a [`SpatialPartition`] (e.g. BVH) built from its instances.
#[derive(Default)]
pub struct Scene<'a> {
    instances: Vec<Instance<'a>>,
    lights: Vec<Light<'a>>,
}

impl<'a> Scene<'a> {
    /// Adds a primitive instance to the scene.
    pub fn add_instance(&mut self, instance: Instance<'a>) {
        self.instances.push(instance)
    }

    /// Adds a light instance to the scene.
    pub fn add_light(&mut self, light: Light<'a>) {
        self.lights.push(light)
    }

    /// Returns an iterator over all surfaces in the scene.
    pub fn surfaces_iter(&self) -> impl Iterator<Item = &Instance<'_>> {
        self.instances
            .iter()
            .chain(self.lights.iter().filter_map(|light| match light {
                Light::Area { instance } => Some(instance),
                _ => None,
            }))
    }

    /// Returns an iterator over all light instances in the scene.
    pub fn lights_iter(&self) -> impl Iterator<Item = &Light<'_>> {
        self.lights.iter()
    }
}

/// A primitive placed in the world with an affine transform and a material.
///
/// Owns references to its primitive and material — the scene does not need
/// to store them separately. Handles conversion between object space and
/// world space for both positions and normals.
pub struct Instance<'a> {
    primitive: &'a dyn Primitive,
    material: &'a dyn Material,
    /// Transform from object space to world space.
    object_to_world: Matrix4<f32>,
    /// Transpose of the inverse of `object_to_world`.
    /// Normals must be transformed by this matrix to remain perpendicular
    /// to surfaces after non-uniform scaling or shearing.
    normal_to_world: Matrix4<f32>,
    /// Inverse of `object_to_world`, used to transform rays into object space.
    world_to_object: Matrix4<f32>,
}

impl<'a> Instance<'a> {
    /// Creates a new instance from a primitive, material, and affine transform.
    ///
    /// Automatically derives `world_to_object` and `normal_to_world` from `object_to_world`.
    pub fn new(
        primitive: &'a dyn Primitive,
        material: &'a dyn Material,
        object_to_world: &Affine3<f32>,
    ) -> Self {
        let world_to_object = object_to_world.inverse();
        let normal_to_world = world_to_object
            .matrix()
            .fixed_view::<3, 3>(0, 0)
            .into_owned()
            .transpose();
        Self {
            primitive,
            material,
            object_to_world: object_to_world.to_homogeneous(),
            normal_to_world: normal_to_world.to_homogeneous(),
            world_to_object: world_to_object.to_homogeneous(),
        }
    }

    pub fn bounds(&self) -> BoundingBox {
        self.primitive.bounds().transform(&self.object_to_world)
    }

    pub fn sample_surface(&self, sampler: &mut dyn Sampler) -> SurfaceSample {
        let sample = self.primitive.sample_surface(sampler);

        SurfaceSample {
            p: self.object_to_world.transform_point(&sample.p),
            n: UnitVector3::new_normalize(self.normal_to_world.transform_vector(&sample.n)),
        }
    }

    pub fn surface_area(&self) -> f32 {
        self.primitive.surface_area(&self.object_to_world)
    }

    pub fn emit(&self) -> Spectrum {
        self.material.emit()
    }

    pub fn sample_scatter(
        &self,
        ray: &Ray,
        n: &UnitVector3<f32>,
        sampler: &mut dyn Sampler,
    ) -> Option<ScatterSample> {
        self.material.sample_scatter(ray, n, sampler)
    }

    /// Returns the object-to-world transform matrix.
    pub fn object_to_world(&self) -> &Matrix4<f32> {
        &self.object_to_world
    }

    /// Returns the normal-to-world transform matrix.
    pub fn normal_to_world(&self) -> &Matrix4<f32> {
        &self.normal_to_world
    }

    /// Returns the world-to-object transform matrix.
    pub fn world_to_object(&self) -> &Matrix4<f32> {
        &self.world_to_object
    }
}

impl<'a> Collidable for Instance<'a> {
    /// Tests for a collision by transforming the ray into object space,
    /// delegating to the primitive, and transforming the result back to world space.
    fn collides(&self, ray: &Ray, interval: &RangeInclusive<f32>) -> Option<Collision> {
        let inv_ray = ray.transform(&self.world_to_object);
        self.primitive
            .collides(&inv_ray, interval)
            .map(|collision| Collision {
                p: self.object_to_world.transform_point(&collision.p),
                n: UnitVector3::new_normalize(self.normal_to_world.transform_vector(&collision.n)),
                t: collision.t,
            })
    }

    /// Tests for a collision without returning details.
    /// Used for shadow and occlusion rays where only presence matters.
    fn collides_p(&self, ray: &Ray, interval: &RangeInclusive<f32>) -> bool {
        let inv_ray = ray.transform(&self.world_to_object);
        self.primitive.collides_p(&inv_ray, interval)
    }
}
