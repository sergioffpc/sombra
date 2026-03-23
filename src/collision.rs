use std::ops::RangeInclusive;

use nalgebra::{Matrix4, Point3, UnitVector3, Vector3};

/// A trait for objects that can be tested for intersection with a ray.
///
/// Types implementing `Collidable` participate in ray-casting or ray-tracing
/// pipelines by reporting whether (and where) a given ray strikes their surface.
pub trait Collidable {
    /// Tests whether `ray` intersects this object within the given parametric
    /// `interval`.
    ///
    /// Only hits whose `t` value falls within `interval` are considered.
    /// Returns `Some(Collision)` for the closest valid hit, or `None` if
    /// no intersection exists in that range.
    fn collides(&self, ray: &Ray, interval: &RangeInclusive<f32>) -> Option<Collision>;

    /// Tests whether `ray` intersects this object within the given parametric
    /// `interval`, without computing full collision details.
    ///
    /// This is a predicate (hence the `_p` suffix) intended as a fast path
    /// for cases like shadow rays where only the existence of an intersection
    /// matters, not its location or normal.
    fn collides_p(&self, ray: &Ray, interval: &RangeInclusive<f32>) -> bool;
}

/// The result of a ray–surface intersection test.
///
/// Captures everything needed to shade or bounce a ray at the point of contact:
/// the world-space hit point, the outward-facing surface normal, and the
/// parametric distance along the ray.
#[derive(Clone, Copy, Debug)]
pub struct Collision {
    /// The world-space position where the ray struck the surface.
    pub p: Point3<f32>,

    /// The unit-length outward surface normal at the hit point.
    pub n: UnitVector3<f32>,

    /// The ray parameter at the intersection (`p = ray.origin + t * ray.dir`).
    ///
    /// A positive `t` indicates a hit in front of the ray origin; values are
    /// expected to be > 0 for valid intersections.
    pub t: f32,
}

/// A ray defined by an origin point and a direction.
///
/// By convention, rays created with [`Ray::new`] have a normalized
/// direction. Use [`Ray::new_unchecked`] when the direction is already
/// known to be unit length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ray {
    /// Ray origin.
    pub o: Point3<f32>,
    /// Ray direction (expected to be unit length).
    pub d: Vector3<f32>,
}

impl Ray {
    /// Creates a new ray, normalizing the direction.
    pub fn new(o: Point3<f32>, d: Vector3<f32>) -> Self {
        Self::new_unchecked(o, d.normalize())
    }

    /// Creates a new ray without normalizing the direction.
    ///
    /// The caller must ensure `d` is already unit length.
    pub fn new_unchecked(o: Point3<f32>, d: Vector3<f32>) -> Self {
        Self { o, d }
    }

    /// Returns the point at parameter `t` along the ray
    pub fn at(&self, t: f32) -> Point3<f32> {
        self.o + self.d * t
    }

    /// Transforms the ray by the given homogeneous transformation.
    ///
    /// Does not re-normalize the direction. If the transform contains
    /// non-uniform scale, the caller should normalize afterwards.
    pub fn transform(&self, transform: &Matrix4<f32>) -> Self {
        Self::new_unchecked(
            transform.transform_point(&self.o),
            transform.transform_vector(&self.d),
        )
    }
}

/// An axis-aligned bounding box (AABB) defined by its minimum and maximum corners.
///
/// The default value is an invalid/empty box with `min = +∞` and `max = -∞`,
/// which is the identity element for [`include_point`](BoundingBox::include_point)
/// and [`include_box`](BoundingBox::include_box).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundingBox {
    /// The minimum corner of the box in each axis.
    pub min: Point3<f32>,
    /// The maximum corner of the box in each axis.
    pub max: Point3<f32>,
}

impl BoundingBox {
    /// Returns the center point of the bounding box.
    pub fn centroid(&self) -> Point3<f32> {
        self.min + (self.max - self.min) * 0.5
    }

    /// Expands the bounding box to include the given point.
    pub fn include_point(&mut self, p: &Point3<f32>) {
        self.min = self.min.inf(p);
        self.max = self.max.sup(p);
    }

    /// Expands the bounding box to include another bounding box.
    pub fn include_box(&mut self, other: &Self) {
        self.min = self.min.inf(&other.min);
        self.max = self.max.sup(&other.max);
    }

    /// Returns the total surface area of the bounding box.
    ///
    /// Used by the SAH (Surface Area Heuristic) to evaluate split costs
    /// during acceleration structure construction.
    pub fn surface_area(&self) -> f32 {
        let extent = self.max - self.min;
        2.0 * (extent.x * extent.y + extent.x * extent.z + extent.y * extent.z)
    }

    /// Returns a new bounding box transformed by the given matrix.
    ///
    /// All 8 corners are transformed individually and a new tight AABB is
    /// computed from the results. This is necessary because rotations and
    /// shears can change which corner is the min and which is the max.
    pub fn transform(&self, transform: &Matrix4<f32>) -> Self {
        let corners = [
            Point3::new(self.min.x, self.min.y, self.min.z),
            Point3::new(self.max.x, self.min.y, self.min.z),
            Point3::new(self.min.x, self.max.y, self.min.z),
            Point3::new(self.max.x, self.max.y, self.min.z),
            Point3::new(self.min.x, self.min.y, self.max.z),
            Point3::new(self.max.x, self.min.y, self.max.z),
            Point3::new(self.min.x, self.max.y, self.max.z),
            Point3::new(self.max.x, self.max.y, self.max.z),
        ];
        let transformed = corners
            .iter()
            .map(|p| transform.transform_point(p))
            .collect::<Vec<_>>();
        Self {
            min: transformed
                .iter()
                .fold(Point3::new(f32::MAX, f32::MAX, f32::MAX), |acc, p| {
                    Point3::new(acc.x.min(p.x), acc.y.min(p.y), acc.z.min(p.z))
                }),
            max: transformed
                .iter()
                .fold(Point3::new(f32::MIN, f32::MIN, f32::MIN), |acc, p| {
                    Point3::new(acc.x.max(p.x), acc.y.max(p.y), acc.z.max(p.z))
                }),
        }
    }
}

impl Collidable for BoundingBox {
    /// Not applicable — a bounding box is not a renderable primitive.
    fn collides(&self, _ray: &Ray, _interval: &RangeInclusive<f32>) -> Option<Collision> {
        unreachable!("not a renderable primitive")
    }

    /// Tests whether the ray intersects this bounding box within the given interval.
    ///
    /// Uses the slab method: intersects the ray with each pair of parallel planes
    /// and checks if the resulting intervals overlap.
    fn collides_p(&self, ray: &Ray, interval: &RangeInclusive<f32>) -> bool {
        let mut tmin = *interval.start();
        let mut tmax = *interval.end();
        for i in 0..3 {
            let inv_d = 1.0 / ray.d[i];
            let mut t0 = (self.min[i] - ray.o[i]) * inv_d;
            let mut t1 = (self.max[i] - ray.o[i]) * inv_d;
            if inv_d < 0.0 {
                std::mem::swap(&mut t0, &mut t1);
            }
            tmin = tmin.max(t0);
            tmax = tmax.min(t1);
            if tmax < tmin {
                return false;
            }
        }
        true
    }
}

impl Default for BoundingBox {
    /// Returns an empty bounding box with `min = +∞` and `max = -∞`.
    ///
    /// This is the identity element for union operations — any point or box
    /// included into a default box will produce a tight fit around that input.
    fn default() -> Self {
        Self {
            min: Point3::new(f32::INFINITY, f32::INFINITY, f32::INFINITY),
            max: Point3::new(f32::NEG_INFINITY, f32::NEG_INFINITY, f32::NEG_INFINITY),
        }
    }
}
