#![cfg(feature = "render")]

use simivo_bevy::graph::{Pipeline, RenderHost};
use simivo_gpu::{Headless, headless::open};
use wgpu::{Buffer, BufferUsages, CommandEncoder, util::DeviceExt};

struct Copies<'a> {
    gpu: &'a Headless,
    first: Buffer,
    second: Buffer,
    read: Buffer,
    received: Vec<u32>,
}

impl Pipeline for Copies<'static> {
    type Input = u32;
    type Frame = u32;

    fn prepare(&mut self, encoder: &mut CommandEncoder, input: u32) -> u32 {
        let source = self.gpu.device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("source"),
            contents: &input.to_ne_bytes(),
            usage: BufferUsages::COPY_SRC,
        });
        encoder.copy_buffer_to_buffer(&source, 0, &self.first, 0, 4);
        input
    }

    fn draw(&mut self, encoder: &mut CommandEncoder, _: &mut u32) {
        encoder.copy_buffer_to_buffer(&self.first, 0, &self.second, 0, 4);
    }

    fn composite(&mut self, encoder: &mut CommandEncoder, _: &mut u32) {
        encoder.copy_buffer_to_buffer(&self.second, 0, &self.read, 0, 4);
    }

    fn submitted(&mut self, frame: u32) {
        let bytes = open(&self.gpu.device, &self.read).expect("read back after submit");
        assert_eq!(&bytes[..], &frame.to_ne_bytes());
        drop(bytes);
        self.read.unmap();
        self.received.push(frame);
    }
}

#[test]
#[ignore = "requires a graphics adapter"]
fn all_passes_share_the_host_device_and_submit_once_per_target() {
    let gpu = Headless::shared().expect("render worker needs a GPU");
    let buffer = |usage| {
        gpu.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("transfer"),
            size: 4,
            usage: usage | BufferUsages::COPY_DST,
            mapped_at_creation: false,
        })
    };
    let passes = Copies {
        gpu,
        first: buffer(BufferUsages::COPY_SRC),
        second: buffer(BufferUsages::COPY_SRC),
        read: buffer(BufferUsages::MAP_READ),
        received: Vec::new(),
    };
    let mut host = RenderHost::new(&gpu.device, &gpu.queue, passes);
    host.run(17);
    std::thread::scope(|scope| {
        scope.spawn(|| host.run(42)).join().unwrap();
    });
    assert_eq!(&host.pipeline().received, &[17, 42]);
    assert_eq!(host.submissions(), 2);
}
