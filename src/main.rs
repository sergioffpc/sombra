use std::{fs::File, io::BufWriter, path::PathBuf};

use clap::Parser;
use indicatif::{MultiProgress, ProgressBar, ProgressStyle};
use nalgebra::{Affine3, Translation3};
use sombra::{
    camera::{Camera, PinholeCamera},
    film::{Film, Pixel, UnweightedPixel},
    integrator::{Integrator, PathIntegrator},
    light::Light,
    material::LambertianMaterial,
    primitive::SpherePrimitive,
    sampler::{RandomSampler, Sampler},
    scene::{Instance, Scene},
    spatial::{BvhSpatial, SahPartitioner},
    spectrum::Spectrum,
};
use tracing_subscriber::{EnvFilter, fmt, layer::SubscriberExt, util::SubscriberInitExt};

#[derive(Debug, Parser)]
#[command(author, version, about = "A physically-based path tracer")]
struct Args {
    /// Image width in pixels
    #[arg(long, default_value_t = 1280)]
    width: u32,
    /// Image height in pixels
    #[arg(long, default_value_t = 720)]
    height: u32,
    /// Number of samples per pixel
    #[arg(long, default_value_t = 16)]
    spp: u32,
    /// Output file path (.exr)
    #[arg(short, long, default_value = "output.exr")]
    output: PathBuf,
}

fn main() {
    let args = Args::parse();

    tracing_subscriber::registry()
        .with(fmt::layer())
        .with(EnvFilter::from_default_env())
        .init();

    let camera = PinholeCamera::new(
        16.0 / 9.0,
        60f32.to_radians(),
        Translation3::new(0.0, 0.0, 5.0).into(),
    );

    let mut scene = Scene::default();
    let sphere_primitive = SpherePrimitive;
    let lambertian_material = LambertianMaterial::new(Spectrum::BLUE);
    let sphere_instance =
        Instance::new(&sphere_primitive, &lambertian_material, Affine3::identity());
    scene.add_surface(sphere_instance);

    let surfaces = scene
        .surfaces_iter()
        .chain(scene.lights_iter().filter_map(|light| match light {
            Light::Area { instance } => Some(instance),
            _ => None,
        }))
        .collect::<Vec<_>>();

    let multi = MultiProgress::new();
    let style =
        ProgressStyle::with_template("[{elapsed_precise}] {bar:40.cyan/blue} {pos}/{len} ({eta})")
            .unwrap()
            .progress_chars("█▉▊▋▌▍▎▏ ");

    let build_pb = multi.add(ProgressBar::new(surfaces.len() as u64));
    build_pb.set_prefix("Build");
    build_pb.set_style(style.clone());

    let render_pb = multi.add(ProgressBar::new(args.height as u64));
    render_pb.set_prefix("Render");
    render_pb.set_style(style);

    let spatial = BvhSpatial::new(surfaces, &SahPartitioner, 4, &build_pb);
    let integrator = PathIntegrator::new(&scene, &spatial, 8);

    let mut film = Film::<UnweightedPixel>::new(args.width, args.height);
    film.scanlines(
        |y, row, width, height| {
            let mut sampler = RandomSampler::new(y as u64);
            for (x, pixel) in row.iter_mut().enumerate() {
                for _ in 0..args.spp {
                    let (du, dv) = sampler.sample_uv();
                    let u = (x as f32 + du) / width as f32;
                    let v = (y as f32 + dv) / height as f32;
                    let ray = camera.cast_ray(u, v);
                    let radiance = integrator.radiance(&ray, &mut sampler);
                    pixel.add_sample(radiance);
                }
            }
        },
        &render_pb,
    );

    let file = File::create(args.output).unwrap();
    let mut buffer = BufWriter::new(file);
    film.write_to(&mut buffer).unwrap()
}
