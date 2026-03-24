use std::ops::RangeInclusive;

use indicatif::ProgressBar;

use crate::{
    collision::{BoundingBox, Collidable, Collision, Ray},
    scene::Instance,
};

/// A spatial acceleration structure that supports ray intersection queries.
///
/// Implementations are free to use any underlying algorithm (BVH, KD-tree, etc.).
/// The integrator uses this trait to remain agnostic to the acceleration structure.
pub trait SpatialPartition: Sync {
    /// Returns the closest intersection of the ray within the given interval, if any.
    fn intersect(&self, ray: &Ray, interval: &RangeInclusive<f32>) -> Option<Intersection<'_>>;

    /// Returns the closest intersection of the ray within the given interval,
    /// without computing full collision details.
    fn intersect_p(&self, ray: &Ray, interval: &RangeInclusive<f32>) -> bool;
}

/// The result of a ray intersection query against a [`SpatialPartition`].
///
/// Contains a reference to the intersected instance and the geometric
/// details of the collision, sufficient for shading and further ray generation.
pub struct Intersection<'a> {
    /// The intersected instance.
    pub instance: &'a Instance<'a>,
    /// Geometric details of the intersection in world space.
    pub collision: Collision,
}

/// A strategy for partitioning a set of instances into two groups during BVH construction.
///
/// Implementations may use different heuristics (e.g. SAH, median split)
/// and are passed to [`BvhSpatial::new`] to decouple the splitting logic
/// from the tree construction.
pub trait Partitioner {
    /// Returns the index at which to split `instances` into left and right children.
    ///
    /// The returned index `i` means instances `[0, i)` go left and `[i, len)` go right.
    /// Returning `0` or `instances.len()` signals that no useful split was found,
    /// and the caller should create a leaf instead.
    fn split<'a>(&self, instances: &[&'a Instance<'a>]) -> usize;
}

/// A [`Partitioner`] that uses the Surface Area Heuristic (SAH) with binning.
///
/// Evaluates 31 candidate splits across 32 uniform bins on the axis of greatest
/// centroid extent. Chooses the split that minimizes the expected ray intersection
/// cost, weighted by the surface area of each child's bounding box.
pub struct SahPartitioner;

impl Partitioner for SahPartitioner {
    /// Computes the SAH-optimal split index for the given instances.
    ///
    /// Steps:
    /// 1. Compute the AABB of all instance centroids.
    /// 2. Select the axis of greatest extent.
    /// 3. Bin instances into 32 uniform bins along that axis.
    /// 4. Evaluate the SAH cost for each of the 31 split points.
    /// 5. Return the number of instances that fall left of the best split.
    fn split<'a>(&self, instances: &[&'a Instance<'a>]) -> usize {
        let mut centroid_bounds = BoundingBox::default();
        for instance in instances.iter() {
            centroid_bounds.include_point(&instance.bounds().centroid());
        }

        let extent = centroid_bounds.max - centroid_bounds.min;
        let axis = if extent.x > extent.y && extent.x > extent.z {
            0
        } else if extent.y > extent.z {
            1
        } else {
            2
        };

        const NUM_BINS: usize = 32;
        let mut bin_counts = [0usize; NUM_BINS];
        let mut bin_bounds = [BoundingBox::default(); NUM_BINS];
        for instance in instances.iter() {
            let bounds = instance.bounds();
            let centroid = bounds.centroid();
            let t = (centroid[axis] - centroid_bounds.min[axis])
                / (centroid_bounds.max[axis] - centroid_bounds.min[axis]);
            let bin = (t * NUM_BINS as f32) as usize;
            let bin = bin.min(NUM_BINS - 1);
            bin_counts[bin] += 1;
            bin_bounds[bin].include_box(&bounds);
        }

        let mut best_cost = f32::MAX;
        let mut best_split = instances.len() / 2;
        for i in 1..NUM_BINS {
            let mut left_bounds = BoundingBox::default();
            let mut left_count = 0;
            for j in 0..i {
                left_bounds.include_box(&bin_bounds[j]);
                left_count += bin_counts[j];
            }

            let mut right_bounds = BoundingBox::default();
            let mut right_count = 0;
            for j in i..NUM_BINS {
                right_bounds.include_box(&bin_bounds[j]);
                right_count += bin_counts[j];
            }

            // SAH cost: surface_area * object_count for each side
            let cost = left_bounds.surface_area() * left_count as f32
                + right_bounds.surface_area() * right_count as f32;
            if cost < best_cost {
                best_cost = cost;
                best_split = i;
            }
        }

        instances
            .iter()
            .filter(|instance| {
                let bounds = instance.bounds();
                let centroid = bounds.centroid();
                let t = (centroid[axis] - centroid_bounds.min[axis])
                    / (centroid_bounds.max[axis] - centroid_bounds.min[axis]);
                let bin = ((t * NUM_BINS as f32) as usize).min(NUM_BINS - 1);
                bin < best_split
            })
            .count()
    }
}

/// A Bounding Volume Hierarchy (BVH) acceleration structure.
///
/// Built once from a set of instances and used for fast ray intersection queries.
/// Construction uses a configurable [`Partitioner`] to split instances at each node.
pub struct BvhSpatial<'a> {
    root: BvhNode<'a>,
}

impl<'a> BvhSpatial<'a> {
    /// Builds a BVH from the given instances.
    ///
    /// - `partitioner` determines the split strategy at each node.
    /// - `threshold` is the maximum number of instances in a leaf node.
    /// - `progress` is incremented as instances are placed into leaf nodes.
    pub fn new(
        instances: Vec<&'a Instance<'a>>,
        partitioner: &dyn Partitioner,
        threshold: usize,
        progress: &ProgressBar,
    ) -> Self {
        let root = Self::build(instances, partitioner, threshold, progress);
        progress.finish();
        Self { root }
    }

    /// Recursively builds the BVH tree.
    ///
    /// Creates a leaf if the instance count is below `threshold` or if the
    /// partitioner returns a degenerate split. Otherwise splits and recurses.
    fn build(
        mut instances: Vec<&'a Instance<'a>>,
        partitioner: &dyn Partitioner,
        threshold: usize,
        progress: &ProgressBar,
    ) -> BvhNode<'a> {
        let mut bounds = BoundingBox::default();
        for instance in instances.iter() {
            bounds.include_box(&instance.bounds());
        }

        if instances.len() < threshold {
            progress.inc(instances.len() as u64);
            return BvhNode::Leaf { bounds, instances };
        }

        let at = partitioner.split(&instances);
        if at == 0 || at == instances.len() {
            progress.inc(instances.len() as u64);
            return BvhNode::Leaf { bounds, instances };
        }

        let right = instances.split_off(at);
        let left = instances;
        BvhNode::Branch {
            bounds,
            left: Box::new(Self::build(left, partitioner, threshold, progress)),
            right: Box::new(Self::build(right, partitioner, threshold, progress)),
        }
    }
}

impl<'a> SpatialPartition for BvhSpatial<'a> {
    fn intersect(&self, ray: &Ray, interval: &RangeInclusive<f32>) -> Option<Intersection<'_>> {
        self.root.intersect(ray, interval)
    }

    fn intersect_p(&self, ray: &Ray, interval: &RangeInclusive<f32>) -> bool {
        self.root.intersect_p(ray, interval)
    }
}

/// A node in the BVH tree.
///
/// Each node stores a bounding box used to cull ray traversal early.
/// Leaves hold a list of instances; branches hold two child nodes.
pub enum BvhNode<'a> {
    /// A leaf node containing a small number of instances.
    Leaf {
        /// World-space AABB enclosing all instances in this leaf.
        bounds: BoundingBox,
        /// The instances stored at this leaf.
        instances: Vec<&'a Instance<'a>>,
    },
    /// An interior node with two child subtrees.
    Branch {
        /// World-space AABB enclosing both children.
        bounds: BoundingBox,
        left: Box<BvhNode<'a>>,
        right: Box<BvhNode<'a>>,
    },
}

impl<'a> BvhNode<'a> {
    /// Traverses the BVH and returns the closest intersection within the interval.
    ///
    /// For leaves, tests all instances and returns the nearest hit.
    /// For branches, tests the left child first and uses its hit distance
    /// to tighten the interval for the right child, avoiding unnecessary traversal.
    fn intersect(&self, ray: &Ray, interval: &RangeInclusive<f32>) -> Option<Intersection<'_>> {
        match self {
            BvhNode::Leaf { bounds, instances } if bounds.collides_p(ray, interval) => {
                let t_min = *interval.start();
                let mut t_max = *interval.end();
                let mut nearest_hit = None;
                for instance in instances.iter() {
                    if let Some(collision) = instance.collides(ray, &(t_min..=t_max)) {
                        t_max = collision.t;
                        nearest_hit = Some(Intersection {
                            instance,
                            collision,
                        });
                    }
                }
                nearest_hit
            }
            BvhNode::Branch {
                bounds,
                left,
                right,
            } if bounds.collides_p(ray, interval) => {
                let left_hit = left.intersect(ray, interval);
                let right_interval = match &left_hit {
                    Some(l) => *interval.start()..=l.collision.t,
                    None => interval.clone(),
                };
                let right_hit = right.intersect(ray, &right_interval);
                match (left_hit, right_hit) {
                    (Some(l), Some(r)) => Some(if l.collision.t < r.collision.t { l } else { r }),
                    (hit, None) | (None, hit) => hit,
                }
            }
            _ => None,
        }
    }

    // Tests whether any intersection exists within the interval, without
    /// computing full collision details.
    ///
    /// This is the predicate counterpart of [`intersect`](BvhNode::intersect),
    /// intended as a fast path for shadow and occlusion rays where only the
    /// existence of an intersection matters.
    fn intersect_p(&self, ray: &Ray, interval: &RangeInclusive<f32>) -> bool {
        match self {
            BvhNode::Leaf { bounds, instances } if bounds.collides_p(ray, interval) => instances
                .iter()
                .any(|instance| instance.collides_p(ray, interval)),
            BvhNode::Branch {
                bounds,
                left,
                right,
            } if bounds.collides_p(ray, interval) => {
                left.intersect_p(ray, interval) || right.intersect_p(ray, interval)
            }
            _ => false,
        }
    }
}
