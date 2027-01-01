//! Fixed, moving scene: cargo run --locked --release -p simivo-gpu --example indirect_scale
//! This checks equivalence on one adapter, not relative performance or a frame-rate target.
use simivo_gpu::{Headless, IndirectRenderer, RectInstance, visible_indices};
use std::time::{Duration, Instant};

const COUNT: usize = 512 * 256;
const SIZE: [u32; 2] = [641, 359];
const VIEWS: [[i32; 2]; 8] =
    [[-320, -178], [0, 0], [197, 89], [440, 205], [895, 409], [1300, 680], [1536, 768], [9, 17]];

fn animate(scene: &mut Vec<RectInstance>, frame: i32) {
    scene.clear();
    // Each opaque 2x2 rectangle moves inside its own 3x3 cell. Draw order cannot change the image.
    for i in 0..COUNT {
        let col = (i % 512) as i32;
        let row = (i / 512) as i32;
        let x = col * 3 + (row + frame) % 2;
        let y = row * 3 + (col + frame / 2) % 2;
        let color = [i as u8, (i >> 8) as u8, 128 + (i >> 16) as u8, 255];
        scene.push(RectInstance::new([x, y], [x + 2, y + 2], color));
    }
}

fn reference_image(scene: &[RectInstance], ids: &[u32], origin: [i32; 2]) -> image::RgbaImage {
    let mut image = image::RgbaImage::new(SIZE[0], SIZE[1]);
    for &id in ids {
        let r = scene[id as usize];
        let span = |axis: usize| {
            let start = (r.min[axis] - origin[axis]).max(0);
            let end = (r.max[axis] - origin[axis]).min(SIZE[axis] as i32);
            start as u32..end as u32
        };
        for y in span(1) {
            for x in span(0) {
                image.put_pixel(x, y, image::Rgba(r.rgba));
            }
        }
    }
    image
}

fn wait(gpu: &Headless, submission: wgpu::SubmissionIndex) -> Result<(), String> {
    let poll = wgpu::PollType::Wait { submission_index: Some(submission), timeout: Some(Duration::from_secs(30)) };
    gpu.device.poll(poll).map_err(|e| format!("draw did not complete: {e}"))?;
    Ok(())
}

fn main() -> Result<(), String> {
    let gpu = Headless::new()?;
    let info = gpu.device.adapter_info();
    println!("Adapter: {} ({:?}, {:?}), driver {}", info.name, info.backend, info.device_type, info.driver);
    if info.device_type == wgpu::DeviceType::Cpu {
        return Err("hardware benchmark requires a non-CPU adapter".into());
    }
    println!("{COUNT} moving rectangles, {}x{}, one indirect draw per frame", SIZE[0], SIZE[1]);
    println!("Requires compute, vertex storage reads and indirect execution. Results are adapter-specific.");
    println!("CPU: validation + cull + ID vector. GPU path: validation + upload + encode + cull/draw + wait.");
    println!("Wall times, not GPU timestamps. Different workloads; no speedup implied.");
    println!("Setup, warm-up, animation, ID/pixel readbacks and comparisons are outside both timers.");

    let mut renderer = IndirectRenderer::new(&gpu, SIZE, COUNT)?;
    let mut scene = Vec::with_capacity(COUNT);
    animate(&mut scene, 0);
    renderer.upload(&scene)?;
    wait(&gpu, renderer.draw(VIEWS[0])?)?;

    for (frame, origin) in VIEWS.into_iter().enumerate() {
        animate(&mut scene, frame as i32);
        let start = Instant::now();
        let expected = visible_indices(&scene, origin, SIZE)?;
        let cpu = start.elapsed();

        let start = Instant::now();
        renderer.upload(&scene)?;
        wait(&gpu, renderer.draw(origin)?)?;
        let gpu_path = start.elapsed();

        let mut actual = renderer.read_visible()?;
        let visible = actual.len();
        if visible != expected.len() {
            return Err(format!("frame {frame}: indirect count {visible}, expected {}", expected.len()));
        }
        actual.sort_unstable();
        if actual != expected {
            return Err(format!("frame {frame}: compacted IDs differ from the CPU reference"));
        }
        let pixels = gpu.picture(renderer.target(), SIZE);
        let reference = reference_image(&scene, &expected, origin);
        for (x, y, pixel) in pixels.enumerate_pixels() {
            let wanted = reference.get_pixel(x, y);
            if pixel != wanted {
                return Err(format!("frame {frame}, pixel ({x}, {y}): {pixel:?}, expected {wanted:?}"));
            }
        }
        println!("frame={frame} visible={visible} cpu={cpu:?} gpu_path={gpu_path:?} IDs and pixels match");
    }
    Ok(())
}
