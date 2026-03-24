use std::{fs::File, io::BufWriter, path::PathBuf};

use clap::Parser;
use indicatif::{MultiProgress, ProgressBar, ProgressStyle};
use nalgebra::{Affine3, Matrix4, Translation3, Vector3};
use sombra::{
    camera::{Camera, PinholeCamera},
    film::{Film, Pixel, UnweightedPixel},
    integrator::{Integrator, PathIntegrator},
    light::Light,
    material::{EmissiveMaterial, LambertianMaterial},
    primitive::{QuadPrimitive, SpherePrimitive},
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
    #[arg(long, default_value_t = 512)]
    width: u32,
    /// Image height in pixels
    #[arg(long, default_value_t = 512)]
    height: u32,
    /// Number of samples per pixel
    #[arg(long, default_value_t = 64)]
    spp: u32,
    /// Output file path (.exr)
    #[arg(short, long, default_value = "output.exr")]
    output: PathBuf,
}

/// Builds an affine transform from a 4×4 homogeneous matrix.
///
/// This is a helper to construct transforms that combine
/// translation, rotation, and non-uniform scale — which
/// `Affine3` constructors don't directly support.
fn affine_from_columns(
    sx: Vector3<f32>,
    sy: Vector3<f32>,
    sz: Vector3<f32>,
    t: Vector3<f32>,
) -> Affine3<f32> {
    #[rustfmt::skip]
    let m = Matrix4::new(
        sx.x, sy.x, sz.x, t.x,
        sx.y, sy.y, sz.y, t.y,
        sx.z, sy.z, sz.z, t.z,
        0.0,  0.0,  0.0,  1.0,
    );
    // Safety: the upper-left 3×3 has non-zero determinant for all
    // our wall/sphere transforms, so this is a valid affine transform.
    Affine3::from_matrix_unchecked(m)
}

/// Creates a wall instance from a quad primitive.
///
/// The unit quad sits in the XZ plane at Y=0, facing +Y.
/// We orient it by specifying:
///   - `normal`: the direction the wall faces (becomes the local +Y)
///   - `up`:     which direction is "up" on the wall surface (becomes local +Z)
///   - `center`: world-space position of the wall center
///   - `size`:   (width, height) of the wall
fn make_wall<'a>(
    quad: &'a QuadPrimitive,
    material: &'a dyn sombra::material::Material,
    center: Vector3<f32>,
    normal: Vector3<f32>,
    up: Vector3<f32>,
    size: (f32, f32),
) -> Instance<'a> {
    let n = normal.normalize();
    let u = up.normalize();
    let r = n.cross(&u).normalize();
    // Map object-space axes:
    //   object X → right direction (scaled by width)
    //   object Y → normal direction (unscaled — the quad is flat)
    //   object Z → up direction (scaled by height)
    let sx = r * size.0;
    let sy = n;
    let sz = u * size.1;
    Instance::new(quad, material, affine_from_columns(sx, sy, sz, center))
}

fn main() {
    let args = Args::parse();

    tracing_subscriber::registry()
        .with(fmt::layer())
        .with(EnvFilter::from_default_env())
        .init();

    // ── Cornell Box dimensions ───────────────────────────────────
    // The box is 2×2×2 centered at the origin, so walls go from -1 to +1.
    let box_size = 2.0;

    // ── Camera ───────────────────────────────────────────────────
    // Looking down -Z from just outside the front opening.
    let camera = PinholeCamera::new(
        1.0,                         // square aspect ratio
        std::f32::consts::FRAC_PI_3, // 60° vertical FOV
        Translation3::new(0.0, 0.0, 3.8).into(),
    );

    // ── Materials ────────────────────────────────────────────────
    let white_mat = LambertianMaterial::new(Spectrum::new(0.73, 0.73, 0.73));
    let red_mat = LambertianMaterial::new(Spectrum::new(0.65, 0.05, 0.05));
    let green_mat = LambertianMaterial::new(Spectrum::new(0.12, 0.45, 0.15));
    let light_mat = EmissiveMaterial::new(Spectrum::new(15.0, 15.0, 15.0));
    let blue_sphere_mat = LambertianMaterial::new(Spectrum::new(0.15, 0.15, 0.65));
    let yellow_sphere_mat = LambertianMaterial::new(Spectrum::new(0.8, 0.7, 0.1));

    // ── Primitives ───────────────────────────────────────────────
    let quad = QuadPrimitive;
    let sphere = SpherePrimitive;

    // ── Scene ────────────────────────────────────────────────────
    let mut scene = Scene::default();

    // Floor (Y = -1, facing +Y)
    let floor = make_wall(
        &quad,
        &white_mat,
        Vector3::new(0.0, -1.0, 0.0),
        Vector3::y(),
        Vector3::new(0.0, 0.0, -1.0),
        (box_size, box_size),
    );
    scene.add_instance(floor);

    // Ceiling (Y = +1, facing -Y)
    let ceiling = make_wall(
        &quad,
        &white_mat,
        Vector3::new(0.0, 1.0, 0.0),
        -Vector3::y(),
        Vector3::new(0.0, 0.0, 1.0),
        (box_size, box_size),
    );
    scene.add_instance(ceiling);

    // Back wall (Z = -1, facing +Z)
    let back = make_wall(
        &quad,
        &white_mat,
        Vector3::new(0.0, 0.0, -1.0),
        Vector3::z(),
        Vector3::y(),
        (box_size, box_size),
    );
    scene.add_instance(back);

    // Left wall (X = -1, facing +X) — RED
    let left = make_wall(
        &quad,
        &red_mat,
        Vector3::new(-1.0, 0.0, 0.0),
        Vector3::x(),
        Vector3::y(),
        (box_size, box_size),
    );
    scene.add_instance(left);

    // Right wall (X = +1, facing -X) — GREEN
    let right = make_wall(
        &quad,
        &green_mat,
        Vector3::new(1.0, 0.0, 0.0),
        -Vector3::x(),
        Vector3::y(),
        (box_size, box_size),
    );
    scene.add_instance(right);

    // ── Ceiling light panel ──────────────────────────────────────
    // Small quad slightly below the ceiling, facing down.
    let light_panel = make_wall(
        &quad,
        &light_mat,
        Vector3::new(0.0, 0.99, 0.0),
        -Vector3::y(),
        Vector3::new(0.0, 0.0, 1.0),
        (0.6, 0.6),
    );
    let light_instance = Instance::new(
        &quad,
        &light_mat,
        affine_from_columns(
            Vector3::new(0.6, 0.0, 0.0),  // X scale
            Vector3::new(0.0, -1.0, 0.0), // normal = -Y
            Vector3::new(0.0, 0.0, 0.6),  // Z scale
            Vector3::new(0.0, 0.99, 0.0), // position
        ),
    );
    scene.add_instance(light_panel);
    scene.add_light(Light::Area {
        instance: light_instance,
    });

    // ── Spheres ──────────────────────────────────────────────────
    // Left sphere — larger, sits on the floor
    let left_sphere_transform = affine_from_columns(
        Vector3::new(0.5, 0.0, 0.0),
        Vector3::new(0.0, 0.5, 0.0),
        Vector3::new(0.0, 0.0, 0.5),
        Vector3::new(-0.4, -0.5, -0.2),
    );
    let left_sphere = Instance::new(&sphere, &blue_sphere_mat, left_sphere_transform);
    scene.add_instance(left_sphere);

    // Right sphere — smaller, sits on the floor
    let right_sphere_transform = affine_from_columns(
        Vector3::new(0.35, 0.0, 0.0),
        Vector3::new(0.0, 0.35, 0.0),
        Vector3::new(0.0, 0.0, 0.35),
        Vector3::new(0.45, -0.65, 0.3),
    );
    let right_sphere = Instance::new(&sphere, &yellow_sphere_mat, right_sphere_transform);
    scene.add_instance(right_sphere);

    // ── Build acceleration structure ─────────────────────────────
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

    // ── Render ───────────────────────────────────────────────────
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

    // ── Output ───────────────────────────────────────────────────
    let file = File::create(&args.output).unwrap();
    let mut buffer = BufWriter::new(file);
    film.write_to(&mut buffer).unwrap();
}

