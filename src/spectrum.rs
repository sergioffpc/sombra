/// An RGB triplet representing a spectral radiance value.
///
/// All arithmetic operations are component-wise. Scalar multiplication
/// and division scale all three channels uniformly.
///
/// `#[repr(C)]` guarantees a contiguous `[f32; 3]` memory layout,
/// making it safe to pass directly to GPU APIs or image buffers.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Spectrum {
    pub r: f32,
    pub g: f32,
    pub b: f32,
}

impl Spectrum {
    pub const BLACK: Self = Self::splat(0.0);
    pub const WHITE: Self = Self::splat(1.0);
    pub const RED: Self = Self::new(1.0, 0.0, 0.0);
    pub const GREEN: Self = Self::new(0.0, 1.0, 0.0);
    pub const BLUE: Self = Self::new(0.0, 0.0, 1.0);

    /// Creates a new spectrum from individual channel values.
    #[inline(always)]
    pub const fn new(r: f32, g: f32, b: f32) -> Self {
        Self { r, g, b }
    }

    /// Creates a spectrum with all channels set to the same value.
    #[inline(always)]
    pub const fn splat(v: f32) -> Self {
        Self { r: v, g: v, b: v }
    }

    /// Returns `true` if all channels are exactly zero.
    #[inline(always)]
    pub fn is_black(&self) -> bool {
        self.r == 0.0 && self.g == 0.0 && self.b == 0.0
    }

    /// Clamps each channel independently to `[min, max]`.
    #[inline(always)]
    pub fn clamp(&self, min: f32, max: f32) -> Self {
        Self {
            r: self.r.clamp(min, max),
            g: self.g.clamp(min, max),
            b: self.b.clamp(min, max),
        }
    }

    /// Returns the per-channel square root.
    ///
    /// Useful for applying gamma correction (linear → sRGB approximation).
    #[inline(always)]
    pub fn sqrt(&self) -> Self {
        Self {
            r: self.r.sqrt(),
            g: self.g.sqrt(),
            b: self.b.sqrt(),
        }
    }
}

impl std::ops::Add<Spectrum> for Spectrum {
    type Output = Self;
    #[inline(always)]
    fn add(self, rhs: Spectrum) -> Self::Output {
        Self::new(self.r + rhs.r, self.g + rhs.g, self.b + rhs.b)
    }
}

impl std::ops::AddAssign<Spectrum> for Spectrum {
    #[inline(always)]
    fn add_assign(&mut self, rhs: Spectrum) {
        *self = *self + rhs
    }
}

impl std::ops::Sub<Spectrum> for Spectrum {
    type Output = Self;
    #[inline(always)]
    fn sub(self, rhs: Spectrum) -> Self::Output {
        Self::new(self.r - rhs.r, self.g - rhs.g, self.b - rhs.b)
    }
}

impl std::ops::SubAssign<Spectrum> for Spectrum {
    #[inline(always)]
    fn sub_assign(&mut self, rhs: Spectrum) {
        *self = *self - rhs
    }
}

impl std::ops::Mul<Spectrum> for Spectrum {
    type Output = Self;
    #[inline(always)]
    fn mul(self, rhs: Spectrum) -> Self::Output {
        Self::new(self.r * rhs.r, self.g * rhs.g, self.b * rhs.b)
    }
}

impl std::ops::MulAssign<Spectrum> for Spectrum {
    #[inline(always)]
    fn mul_assign(&mut self, rhs: Spectrum) {
        *self = *self * rhs
    }
}

impl std::ops::Div<Spectrum> for Spectrum {
    type Output = Self;
    #[inline(always)]
    fn div(self, rhs: Spectrum) -> Self::Output {
        Self::new(self.r / rhs.r, self.g / rhs.g, self.b / rhs.b)
    }
}

impl std::ops::DivAssign<Spectrum> for Spectrum {
    #[inline(always)]
    fn div_assign(&mut self, rhs: Spectrum) {
        *self = *self / rhs
    }
}

impl std::ops::Mul<f32> for Spectrum {
    type Output = Self;
    #[inline(always)]
    fn mul(self, rhs: f32) -> Self::Output {
        Self::new(self.r * rhs, self.g * rhs, self.b * rhs)
    }
}

impl std::ops::MulAssign<f32> for Spectrum {
    #[inline(always)]
    fn mul_assign(&mut self, rhs: f32) {
        *self = *self * rhs
    }
}

/// Division by scalar uses reciprocal multiplication for performance.
impl std::ops::Div<f32> for Spectrum {
    type Output = Self;
    #[inline(always)]
    fn div(self, rhs: f32) -> Self::Output {
        let inv = 1.0 / rhs;
        Self::new(self.r * inv, self.g * inv, self.b * inv)
    }
}

impl std::ops::DivAssign<f32> for Spectrum {
    #[inline(always)]
    fn div_assign(&mut self, rhs: f32) {
        *self = *self / rhs
    }
}

impl std::ops::Mul<Spectrum> for f32 {
    type Output = Spectrum;
    #[inline(always)]
    fn mul(self, rhs: Spectrum) -> Self::Output {
        Spectrum::new(self * rhs.r, self * rhs.g, self * rhs.b)
    }
}
