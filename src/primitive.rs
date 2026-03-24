use crate::{
    collision::{BoundingBox, Collidable, Collision, Ray},
    sampler::Sampler,
};
use nalgebra::{Matrix4, Point3, UnitVector3, Vector3};
use std::ops::RangeInclusive;

/// A geometric object that can be intersected by rays.
pub trait Primitive: Collidable + Sync {
    /// Returns the axis-aligned bounding box enclosing this primitive in object space.
    ///
    /// Used by acceleration structures (e.g. BVH) for construction and traversal.
    fn bounds(&self) -> BoundingBox;

    /// Returns a uniformly sampled point on the surface of this primitive in object space.
    ///
    /// Used by NEE (Next Event Estimation) to sample area lights directly.
    /// The caller is responsible for transforming the result to world space.
    fn sample_surface(&self, sampler: &mut dyn Sampler) -> SurfaceSample;

    /// Returns the surface area of this primitive in world space.
    ///
    /// Takes the object-to-world `transform` to account for scaling.
    /// For uniform scaling, the area scales by the square of the scale factor,
    /// approximated via the cube root of the upper 3×3 determinant.
    ///
    /// Used as the PDF denominator for [`sample_surface`](Primitive::sample_surface):
    /// the probability density of any sampled point is `1 / surface_area(transform)`.
    fn surface_area(&self, transform: &Matrix4<f32>) -> f32;
}

/// A uniformly sampled point on a primitive's surface.
///
/// Returned by [`Primitive::sample`] and used in NEE to construct
/// shadow rays towards area lights.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceSample {
    /// The world-space position on the surface.
    pub p: Point3<f32>,
    /// The outward surface normal at the sampled point.
    pub n: UnitVector3<f32>,
}

/// A unit sphere centered at the origin.
///
/// Use object-to-world transforms to place and scale in the scene.
pub struct SpherePrimitive;

impl Primitive for SpherePrimitive {
    fn bounds(&self) -> BoundingBox {
        BoundingBox {
            min: Point3::new(-1.0, -1.0, -1.0),
            max: Point3::new(1.0, 1.0, 1.0),
        }
    }

    fn sample_surface(&self, sampler: &mut dyn Sampler) -> SurfaceSample {
        let (u, v) = sampler.sample_uv();
        let theta = 2.0 * std::f32::consts::PI * u;
        let phi = (1.0 - 2.0 * v).acos();
        let n = UnitVector3::new_unchecked(Vector3::new(
            phi.sin() * theta.cos(),
            phi.sin() * theta.sin(),
            phi.cos(),
        ));

        SurfaceSample {
            p: Point3::from(n.into_inner()),
            n,
        }
    }

    fn surface_area(&self, transform: &Matrix4<f32>) -> f32 {
        4.0 * std::f32::consts::PI
            * transform
                .fixed_view::<3, 3>(0, 0)
                .determinant()
                .abs()
                .cbrt()
                .powi(2)
    }
}

impl Collidable for SpherePrimitive {
    fn collides(&self, ray: &Ray, interval: &RangeInclusive<f32>) -> Option<Collision> {
        let a = Vector3::dot(&ray.d, &ray.d);
        let half_b = Vector3::dot(&ray.o.coords, &ray.d);
        let c = Vector3::dot(&ray.o.coords, &ray.o.coords) - 1.0;
        let (t0, t1) = quadratic_solver(a, half_b, c)?;
        let t = if interval.contains(&t0) {
            t0
        } else if interval.contains(&t1) {
            t1
        } else {
            return None;
        };
        let p = ray.at(t);
        let n = UnitVector3::new_normalize(p.coords);
        Some(Collision { p, n, t })
    }

    fn collides_p(&self, ray: &Ray, interval: &RangeInclusive<f32>) -> bool {
        let a = Vector3::dot(&ray.d, &ray.d);
        let half_b = Vector3::dot(&ray.o.coords, &ray.d);
        let c = Vector3::dot(&ray.o.coords, &ray.o.coords) - 1.0;
        if let Some((t0, t1)) = quadratic_solver(a, half_b, c) {
            interval.contains(&t0) || interval.contains(&t1)
        } else {
            false
        }
    }
}

/// A unit quad in the XZ plane, centered at the origin.
///
/// Spans `[-0.5, 0.5]` in X and Z, at Y = 0, facing +Y.
/// Use object-to-world transforms to position, orient, and scale
/// the quad to form walls, floors, ceilings, and light panels.
pub struct QuadPrimitive;

impl Primitive for QuadPrimitive {
    fn bounds(&self) -> BoundingBox {
        // Thin slab so the BVH doesn't degenerate on a zero-volume box.
        BoundingBox {
            min: Point3::new(-0.5, -0.001, -0.5),
            max: Point3::new(0.5, 0.001, 0.5),
        }
    }

    fn sample_surface(&self, sampler: &mut dyn Sampler) -> SurfaceSample {
        let (u, v) = sampler.sample_uv();
        SurfaceSample {
            p: Point3::new(u - 0.5, 0.0, v - 0.5),
            n: UnitVector3::new_unchecked(Vector3::y()),
        }
    }

    fn surface_area(&self, transform: &Matrix4<f32>) -> f32 {
        // The object-space quad is 1×1. In world space the area scales
        // by the magnitude of the cross product of the two edge vectors.
        let edge_x = transform.transform_vector(&Vector3::new(1.0, 0.0, 0.0));
        let edge_z = transform.transform_vector(&Vector3::new(0.0, 0.0, 1.0));
        edge_x.cross(&edge_z).norm()
    }
}

impl Collidable for QuadPrimitive {
    fn collides(&self, ray: &Ray, interval: &RangeInclusive<f32>) -> Option<Collision> {
        // The quad lies in the XZ plane at Y = 0.
        // Intersect ray with Y = 0 plane.
        if ray.d.y.abs() < f32::EPSILON {
            return None; // Ray parallel to quad
        }
        let t = -ray.o.y / ray.d.y;
        if !interval.contains(&t) {
            return None;
        }
        let p = ray.at(t);
        // Check if hit point is within the unit quad bounds
        if p.x < -0.5 || p.x > 0.5 || p.z < -0.5 || p.z > 0.5 {
            return None;
        }
        let n = UnitVector3::new_unchecked(Vector3::y());
        Some(Collision { p, n, t })
    }

    fn collides_p(&self, ray: &Ray, interval: &RangeInclusive<f32>) -> bool {
        if ray.d.y.abs() < f32::EPSILON {
            return false;
        }
        let t = -ray.o.y / ray.d.y;
        if !interval.contains(&t) {
            return false;
        }
        let p = ray.at(t);
        p.x >= -0.5 && p.x <= 0.5 && p.z >= -0.5 && p.z <= 0.5
    }
}

/// Solves the quadratic equation `a*t² + 2*half_b*t + c = 0`.
///
/// Returns the two roots ordered as `(t0, t1)` where `t0 <= t1`,
/// or `None` if the discriminant is negative.
#[inline(always)]
fn quadratic_solver(a: f32, half_b: f32, c: f32) -> Option<(f32, f32)> {
    let discrim = half_b * half_b - a * c;
    if discrim < 0.0 {
        return None;
    }
    let root = discrim.sqrt();
    let inv_a = 1.0 / a;
    Some(((-half_b - root) * inv_a, (-half_b + root) * inv_a))
}
