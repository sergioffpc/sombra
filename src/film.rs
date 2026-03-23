use std::io::Error;

use crate::spectrum::Spectrum;
use indicatif::{ParallelProgressIterator, ProgressBar};
use rayon::{iter::IndexedParallelIterator, iter::ParallelIterator, slice::ParallelSliceMut};

/// A single pixel sample accumulator.
///
/// Types implementing this trait collect radiance samples and produce
/// a final resolved color value.
pub trait Pixel {
    /// Accumulates a radiance sample into the pixel.
    fn add_sample(&mut self, sample: Spectrum);

    /// Computes the final pixel color from accumulated samples.
    fn evaluate(&self) -> Spectrum;
}

/// A 2D image buffer composed of generic pixel accumulators.
///
/// The film collects per-pixel radiance samples during rendering and
/// resolves them into a final image that can be written to disk.
/// Rendering is parallelized over scanlines.
#[derive(Clone, Debug)]
pub struct Film<P> {
    width: u32,
    height: u32,
    pixels: Vec<P>,
}

impl<P> Film<P>
where
    P: Pixel + Clone + Default + Send,
{
    /// Creates a new film with the given dimensions.
    ///
    /// All pixels are initialized to their default state.
    pub fn new(width: u32, height: u32) -> Self {
        Self {
            width,
            height,
            pixels: vec![P::default(); (width * height) as usize],
        }
    }

    /// Processes the film in parallel, one scanline at a time.
    ///
    /// The closure `f` receives the scanline index `y`, a mutable slice
    /// of pixels for that row, and the film dimensions `(width, height)`.
    /// A progress bar is displayed during execution.
    pub fn scanlines<F>(&mut self, f: F, progress: &ProgressBar)
    where
        F: Fn(usize, &mut [P], u32, u32) + Sync,
    {
        self.pixels
            .par_chunks_mut(self.width as usize)
            .progress_with(progress.clone())
            .enumerate()
            .for_each(|(y, row)| f(y, row, self.width, self.height));
        progress.finish();
    }

    /// Resolves all pixels and writes the resulting image as OpenEXR.
    ///
    /// Each pixel is evaluated to produce its final color before encoding.
    pub fn write_to<W>(&self, writer: &mut W) -> std::io::Result<()>
    where
        W: std::io::Write + std::io::Seek,
    {
        let mut imgbuf = image::ImageBuffer::new(self.width, self.height);
        for (x, y, rgb) in imgbuf.enumerate_pixels_mut() {
            let index = y * self.width + x;
            let sample = self.pixels[index as usize].evaluate();
            *rgb = image::Rgb([sample.r, sample.g, sample.b]);
        }
        imgbuf
            .write_to(writer, image::ImageFormat::OpenExr)
            .map_err(Error::other)
    }
}

/// A pixel accumulator that computes the arithmetic mean of all samples.
///
/// This is equivalent to a box filter reconstruction where every sample
/// contributes equally to the final pixel value.
#[derive(Clone, Copy, Debug, Default)]
pub struct UnweightedPixel {
    /// Running sum of all radiance samples.
    samples_sum: Spectrum,
    /// Number of samples accumulated.
    samples_count: usize,
}

impl Pixel for UnweightedPixel {
    fn add_sample(&mut self, sample: Spectrum) {
        self.samples_sum += sample;
        self.samples_count += 1;
    }

    /// Returns the average of all accumulated samples, or black if no
    /// samples have been added.
    fn evaluate(&self) -> Spectrum {
        if self.samples_count == 0 {
            return Spectrum::BLACK;
        }
        self.samples_sum / self.samples_count as f32
    }
}
