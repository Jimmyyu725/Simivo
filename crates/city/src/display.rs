//! One world unit per pixel. Only explicit verification reads back a completed frame.

use simivo::gpu::{Headless, IndirectRenderer, PackedMarker, RectInstance, headless, visible_indices};
use simivo::spatial::Point;
use std::time::Duration;

pub const SIZE: [u32; 2] = [640, 360];
const MAP: i32 = 3200;
const A: i32 = 25 * 32 + 16;
const B: i32 = 75 * 32 + 16;
// Opaque, identical ink makes overlapping markers independent of GPU compaction order.
const INK: [u8; 4] = [255; 4];

fn camera(tick: u64) -> [i32; 2] {
    let t = (tick.saturating_sub(1) % 300) as i32 + 1;
    let middle = MAP / 2;
    let center = match t {
        1..=60 => middle,
        61..=120 => middle + (A - middle) * (t - 60) / 60,
        121..=180 => A,
        181..=240 => B,
        _ => B + (middle - B) * (t - 240) / 60,
    };
    SIZE.map(|length| center - length as i32 / 2)
}

fn pack(scene: &mut [RectInstance], points: &[Point], vehicles: usize) -> Result<(), String> {
    if points.len() != scene.len() {
        return Err(format!("expected {} city points, got {}", scene.len(), points.len()));
    }
    // Never reorder or pre-cull: the GPU must see the permanent slice indices.
    for (id, (rect, &Point { x, y })) in scene.iter_mut().zip(points).enumerate() {
        if !(0..MAP).contains(&x) || !(0..MAP).contains(&y) {
            return Err(format!("entity {id} outside the city: ({x}, {y})"));
        }
        let side = if id < vehicles { 2 } else { 1 };
        *rect = RectInstance::new([x, y], [x + side, y + side], INK);
    }
    Ok(())
}

fn rasterize(pixels: &mut [[u8; 4]], scene: &[RectInstance], ids: &[u32], origin: [i32; 2]) {
    pixels.fill([0; 4]);
    for &id in ids {
        let rect = scene[id as usize];
        let span = |axis: usize| {
            let lo = (rect.min[axis] - origin[axis]).max(0);
            let hi = (rect.max[axis] - origin[axis]).min(SIZE[axis] as i32);
            lo as usize..hi as usize
        };
        let x = span(0);
        for y in span(1) {
            let row = y * SIZE[0] as usize;
            pixels[row + x.start..row + x.end].fill(rect.rgba);
        }
    }
}

pub struct Display<'a> {
    gpu: &'a Headless,
    renderer: IndirectRenderer<'a>,
    vehicles: usize,
    scene: Vec<RectInstance>,
    markers: Option<Vec<PackedMarker>>,
    origin: Option<[i32; 2]>,
    reference: Vec<[u8; 4]>,
}

impl<'a> Display<'a> {
    pub fn new(gpu: &'a Headless, entities: usize, vehicles: usize, packed: bool) -> Result<Self, String> {
        let info = gpu.device.adapter_info();
        if !matches!(info.device_type, wgpu::DeviceType::IntegratedGpu | wgpu::DeviceType::DiscreteGpu) {
            return Err(format!("city display requires a hardware GPU, got {} ({:?})", info.name, info.device_type));
        }
        if vehicles > entities {
            return Err("vehicle count exceeds city population".into());
        }
        Ok(Self {
            gpu,
            renderer: if packed {
                IndirectRenderer::new_markers(gpu, SIZE, entities)?
            } else {
                IndirectRenderer::new(gpu, SIZE, entities)?
            },
            markers: packed.then(|| vec![PackedMarker::default(); entities]),
            vehicles,
            scene: vec![RectInstance::new([0; 2], [1; 2], INK); entities],
            origin: None,
            reference: vec![[0; 4]; (SIZE[0] * SIZE[1]) as usize],
        })
    }

    /// Pack, upload, cull, draw and wait for this submission, without mapping any buffers.
    pub fn draw(&mut self, points: &[Point], tick: u64) -> Result<(), String> {
        self.origin = None;
        if let Some(markers) = self.markers.as_mut() {
            assert_eq!(points.len(), markers.len());
            for (id, (item, &p)) in markers.iter_mut().zip(points).enumerate() {
                if !(0..MAP).contains(&p.x) || !(0..MAP).contains(&p.y) {
                    return Err(format!("entity {id} outside the city"));
                }
                *item = PackedMarker::new(p.x, p.y, 1 + u32::from(id < self.vehicles)).ok_or("invalid marker")?;
            }
            self.renderer.upload_markers(markers)?;
        } else {
            pack(&mut self.scene, points, self.vehicles)?;
            self.renderer.upload(&self.scene)?;
        }
        let origin = camera(tick);
        let submission = self.renderer.draw(origin)?;
        let wait = wgpu::PollType::Wait { submission_index: Some(submission), timeout: Some(Duration::from_secs(30)) };
        let status = self.gpu.device.poll(wait).map_err(|e| format!("city draw at tick {tick}: {e}"))?;
        if !status.wait_finished() {
            return Err(format!("city draw at tick {tick} did not finish"));
        }
        self.origin = Some(origin);
        Ok(())
    }

    /// Compare every compacted ID and every RGBA byte outside the frame timer.
    pub fn verify(&mut self, points: &[Point]) -> Result<usize, String> {
        // Build the CPU oracle from original coordinates, not by decoding the packed inputs.
        pack(&mut self.scene, points, self.vehicles)?;
        let origin = self.origin.ok_or("no completed city frame")?;
        let expected = visible_indices(&self.scene, origin, SIZE)?;
        let mut actual = self.renderer.read_visible()?;
        actual.sort_unstable();
        if actual != expected {
            return Err(format!("visible IDs differ at {origin:?}: GPU {}, CPU {}", actual.len(), expected.len()));
        }

        rasterize(&mut self.reference, &self.scene, &expected, origin);
        let pixels = headless::read(&self.gpu.device, &self.gpu.queue, self.renderer.target(), SIZE)?;
        if pixels.len() != self.reference.len() * 4 {
            return Err(format!("unexpected readback size: {} bytes", pixels.len()));
        }
        for (i, (got, want)) in pixels.as_chunks::<4>().0.iter().zip(&self.reference).enumerate() {
            if got != want {
                let x = i % SIZE[0] as usize;
                let y = i / SIZE[0] as usize;
                return Err(format!("city pixel ({x}, {y}) at {origin:?}: GPU {got:?}, CPU {want:?}"));
            }
        }
        Ok(actual.len())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn camera_tracks_one_based_phases_and_repeats() {
        assert_eq!(camera(1), [1280, 1420]);
        assert_eq!(camera(60), camera(1));
        assert!(camera(61)[0] < camera(60)[0]);
        for tick in [120, 121, 180] {
            assert_eq!(camera(tick), [496, 636]);
        }
        for tick in [181, 240] {
            assert_eq!(camera(tick), [2096, 2236]);
        }
        assert!(camera(241)[0] < camera(240)[0]);
        assert_eq!(camera(300), camera(1));
        for tick in 1..=300 {
            assert_eq!(camera(tick), camera(tick + 300));
        }
    }

    #[test]
    fn clipping_and_overlap_preserve_ids_but_count_pixel_coverage_once() {
        let mut scene = [RectInstance::new([0; 2], [1; 2], INK); 4];
        let points = [Point::new(9, 9), Point::new(10, 10), Point::new(649, 369), Point::new(650, 10)];
        pack(&mut scene, &points, 1).unwrap();
        let ids = visible_indices(&scene, [10, 10], SIZE).unwrap();
        assert_eq!(ids, [0, 1, 2]);
        let mut pixels = vec![INK; (SIZE[0] * SIZE[1]) as usize];
        rasterize(&mut pixels, &scene, &ids, [10, 10]);
        assert_eq!(pixels[0], INK);
        assert_eq!(pixels.last(), Some(&INK));
        assert_eq!(pixels.iter().filter(|&&p| p != [0; 4]).count(), 2);
        assert!(pack(&mut scene, &points[..3], 1).is_err());
        assert!(pack(&mut scene, &[Point::new(MAP, 0); 4], 1).is_err());
    }
}
