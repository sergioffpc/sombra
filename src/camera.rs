use nalgebra::{Isometry3, Vector2, Vector3};

use crate::collision::Ray;

/// Generates viewing rays from film coordinates.
pub trait Camera {
    /// Casts a ray through the given film coordinates.
    ///
    /// `u` and `v` are in `[0, 1]`, where `(0, 0)` is the top-left
    /// corner and `(1, 1)` is the bottom-right corner of the image.
    fn cast_ray(&self, u: f32, v: f32) -> Ray;
}

/// An ideal perspective camera with an infinitely small aperture.
///
/// All rays originate from a single point (the camera position) and
/// pass through the virtual viewport at z = -1 in camera space.
/// The camera is positioned in the scene via a rigid-body transform.
#[derive(Clone, Copy, Debug)]
pub struct PinholeCamera {
    /// Viewport dimensions in world units at z = -1.
    viewport: Vector2<f32>,
    /// Transform from camera space to world space.
    camera_to_world: Isometry3<f32>,
}

impl PinholeCamera {
    /// Creates a new pinhole camera.
    ///
    /// `fovy` is the vertical field of view in radians. `aspect` is the
    /// ratio of image width to height. `camera_to_world` places and
    /// orients the camera in the scene.
    pub fn new(aspect: f32, fovy: f32, camera_to_world: Isometry3<f32>) -> Self {
        let h = 2.0 * f32::tan(fovy / 2.0);
        let w = aspect * h;
        let viewport = Vector2::new(w, h);
        Self {
            viewport,
            camera_to_world,
        }
    }
}

impl Camera for PinholeCamera {
    fn cast_ray(&self, u: f32, v: f32) -> Ray {
        let x = (u - 0.5) * self.viewport.x;
        let y = (0.5 - v) * self.viewport.y;
        let z = -1.0;
        Ray::new(
            self.camera_to_world.translation.vector.into(),
            self.camera_to_world
                .transform_vector(&Vector3::new(x, y, z)),
        )
    }
}

