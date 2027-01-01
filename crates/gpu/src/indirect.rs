//! GPU-driven batches of pixel-aligned rectangles. Upload the scene once, then pan by changing
//! the viewport origin. Only diagnostics need to bring the compacted indices back to the CPU.
//!
//! Coordinates are signed world pixels, with x right and y down. Both rectangles and the viewport
//! include their minimum and exclude their maximum. Touching an edge does not count as visible.
//! Compaction is unordered: overlapping rectangles replace one another in unspecified order.

use crate::{Headless, OUT, headless};
use bytemuck::{Pod, Zeroable};
use wgpu::BufferUsages as Usage;
use wgpu::util::DrawIndirectArgs;

/// A nonempty world rectangle with a straight RGBA8 colour. The slice index is its ID.
/// Both the CPU reference and the GPU upload reject empty or inverted bounds.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Pod, Zeroable)]
pub struct RectInstance {
    pub min: [i32; 2],
    pub max: [i32; 2],
    pub rgba: [u8; 4],
    // Align the next WGSL rectangle to vec2<i32>.
    padding: u32,
}

impl RectInstance {
    pub const fn new(min: [i32; 2], max: [i32; 2], rgba: [u8; 4]) -> Self {
        Self { min, max, rgba, padding: 0 }
    }
}

/// An opaque white square. Coordinates are in 0..=16383, side in 1..=16 pixels.
/// This representation needs four bytes per instance instead of 24.
#[repr(transparent)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Pod, Zeroable)]
pub struct PackedMarker(u32);

impl PackedMarker {
    /// Reject out-of-range values rather than wrapping coordinates or sizes.
    pub fn new(x: i32, y: i32, side: u32) -> Option<Self> {
        if !(0..16384).contains(&x) || !(0..16384).contains(&y) || !(1..=16).contains(&side) {
            return None;
        }
        Some(Self((x as u32) | ((y as u32) << 14) | ((side - 1) << 28)))
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Input {
    Rectangles,
    Markers,
}

impl Input {
    fn stride(self) -> u64 {
        match self {
            Self::Rectangles => size_of::<RectInstance>() as u64,
            Self::Markers => size_of::<PackedMarker>() as u64,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Frame {
    min: [i32; 2],
    max: [i32; 2],
    count: u32,
    padding: [u32; 3],
}

impl Frame {
    fn new(min: [i32; 2], size: [u32; 2], count: u32) -> Result<Self, String> {
        let end = |start: i32, length: u32| {
            if length == 0 || length > i32::MAX as u32 {
                return Err("viewport dimensions must be positive signed pixel counts");
            }
            start.checked_add_unsigned(length).ok_or("viewport exceeds signed world coordinates")
        };
        let max = [end(min[0], size[0])?, end(min[1], size[1])?];
        Ok(Self { min, max, count, padding: [0; 3] })
    }
}

fn validate_instances(instances: &[RectInstance]) -> Result<u32, String> {
    let count = u32::try_from(instances.len()).map_err(|_| "too many instances for 32-bit indices")?;
    if let Some(i) = instances.iter().position(|r| r.min[0] >= r.max[0] || r.min[1] >= r.max[1]) {
        return Err(format!("rectangle {i} must have positive width and height"));
    }
    Ok(count)
}

/// CPU reference in input order. Sort the indices from [`IndirectRenderer::read_visible`]
/// before comparing them to this result. No GPU or window is required.
pub fn visible_indices(instances: &[RectInstance], origin: [i32; 2], size: [u32; 2]) -> Result<Vec<u32>, String> {
    let frame = Frame::new(origin, size, validate_instances(instances)?)?;
    let mut visible = Vec::new();
    for (i, r) in instances.iter().enumerate() {
        if r.min[0] < frame.max[0] && r.max[0] > frame.min[0] && r.min[1] < frame.max[1] && r.max[1] > frame.min[1] {
            visible.push(i as u32);
        }
    }
    Ok(visible)
}

// Matches @workgroup_size in indirect.wgsl.
const GROUP_SIZE: u32 = 64;
const EMPTY_DRAW: DrawIndirectArgs =
    DrawIndirectArgs { vertex_count: 4, instance_count: 0, first_vertex: 0, first_instance: 0 };
const HEADER_BYTES: u64 = size_of::<DrawIndirectArgs>() as u64;

fn list_bytes(count: u32) -> u64 {
    HEADER_BYTES + u64::from(count) * 4
}

fn check_limits(input: Input, limits: &wgpu::Limits, size: [u32; 2], capacity: usize) -> Result<u32, String> {
    Frame::new([0; 2], size, 0)?;
    if size.into_iter().any(|n| n > limits.max_texture_dimension_2d) {
        return Err("offscreen size exceeds the device's 2D texture limit".into());
    }
    // Headless::picture copies whole rows with a padded u32 stride.
    let row = (u64::from(size[0]) * 4).next_multiple_of(u64::from(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT));
    if row > u64::from(u32::MAX) || row * u64::from(size[1]) > limits.max_buffer_size {
        return Err("offscreen size exceeds the padded readback limit".into());
    }
    let capacity = u32::try_from(capacity).map_err(|_| "capacity exceeds 32-bit indices")?;
    if capacity == 0 || capacity.div_ceil(GROUP_SIZE) > limits.max_compute_workgroups_per_dimension {
        return Err("capacity must fit a nonempty one-dimensional compute dispatch".into());
    }
    if limits.max_compute_workgroup_size_x < GROUP_SIZE
        || limits.max_compute_invocations_per_workgroup < GROUP_SIZE
        || limits.max_storage_buffers_per_shader_stage < 2
        || limits.max_storage_buffers_in_vertex_stage == 0
    {
        return Err("indirect rectangles require 64-lane compute and vertex storage reads".into());
    }
    let input_bytes = u64::from(capacity) * input.stride();
    if input_bytes.max(list_bytes(capacity)) > limits.max_buffer_size.min(limits.max_storage_buffer_binding_size) {
        return Err("capacity exceeds the device's storage buffer limits".into());
    }
    Ok(capacity)
}

/// A fixed-capacity offscreen batch for one [`Headless`] device. Requires compute, vertex storage
/// reads and single indirect execution, but no multi-draw or nonzero first-instance features.
/// Pipelines, bindings, scene, draw list, staging buffer and target are reused across frames.
pub struct IndirectRenderer<'a> {
    gpu: &'a Headless,
    size: [u32; 2],
    capacity: u32,
    input: Input,
    count: u32,
    drawn: bool,
    frame: wgpu::Buffer,
    instances: wgpu::Buffer,
    draws: wgpu::Buffer,
    staging: Option<wgpu::Buffer>,
    compute: wgpu::ComputePipeline,
    compute_group: wgpu::BindGroup,
    render: wgpu::RenderPipeline,
    render_group: wgpu::BindGroup,
    target: wgpu::TextureView,
}

impl<'a> IndirectRenderer<'a> {
    fn pipelines(device: &wgpu::Device, input: Input) -> Result<(wgpu::ComputePipeline, wgpu::RenderPipeline), String> {
        let validation = device.push_error_scope(wgpu::ErrorFilter::Validation);
        let source = match input {
            Input::Rectangles => concat!(include_str!("indirect.wgsl"), "\n", include_str!("rectangles.wgsl")),
            Input::Markers => concat!(include_str!("indirect.wgsl"), "\n", include_str!("markers.wgsl")),
        };
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("indirect instances"),
            source: wgpu::ShaderSource::Wgsl(source.into()),
        });
        let compute = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("cull and compact"),
            layout: None,
            module: &shader,
            entry_point: Some("cull"),
            compilation_options: Default::default(),
            cache: None,
        });
        let render = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("indirect rectangles"),
            layout: None,
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("quad"),
                compilation_options: Default::default(),
                buffers: &[Some(wgpu::VertexBufferLayout {
                    array_stride: 4,
                    step_mode: wgpu::VertexStepMode::Instance,
                    attributes: &wgpu::vertex_attr_array![0 => Uint32],
                })],
            },
            primitive: wgpu::PrimitiveState { topology: wgpu::PrimitiveTopology::TriangleStrip, ..Default::default() },
            depth_stencil: None,
            multisample: Default::default(),
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("shade"),
                compilation_options: Default::default(),
                targets: &[Some(OUT.into())],
            }),
            multiview_mask: None,
            cache: None,
        });
        if let Some(error) = pollster::block_on(validation.pop()) {
            return Err(format!("indirect pipelines: {error}"));
        }
        Ok((compute, render))
    }

    /// Allocate for at most `capacity` rectangles. The initial scene is empty.
    pub fn new(gpu: &'a Headless, size: [u32; 2], capacity: usize) -> Result<Self, String> {
        Self::allocate(gpu, size, capacity, Input::Rectangles)
    }

    /// Allocate a renderer for [`PackedMarker`] uploads only.
    pub fn new_markers(gpu: &'a Headless, size: [u32; 2], capacity: usize) -> Result<Self, String> {
        Self::allocate(gpu, size, capacity, Input::Markers)
    }

    fn allocate(gpu: &'a Headless, size: [u32; 2], capacity: usize, input: Input) -> Result<Self, String> {
        let device = &gpu.device;
        if device.queue() != gpu.queue {
            return Err("the queue does not belong to the headless device".into());
        }
        let capacity = check_limits(input, &device.limits(), size, capacity)?;
        let (compute, render) = Self::pipelines(device, input)?;
        let validation = device.push_error_scope(wgpu::ErrorFilter::Validation);
        let buffer = |label, size, usage| {
            device.create_buffer(&wgpu::BufferDescriptor { label: Some(label), size, usage, mapped_at_creation: false })
        };
        let frame = buffer("viewport", size_of::<Frame>() as u64, Usage::UNIFORM | Usage::COPY_DST);
        let bytes = u64::from(capacity) * input.stride();
        let instances = buffer("rectangles", bytes, Usage::STORAGE | Usage::COPY_DST);
        let draws = buffer(
            "indirect args and indices",
            list_bytes(capacity),
            Usage::STORAGE | Usage::INDIRECT | Usage::VERTEX | Usage::COPY_DST | Usage::COPY_SRC,
        );
        let entries = [
            wgpu::BindGroupEntry { binding: 0, resource: frame.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 1, resource: instances.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 2, resource: draws.as_entire_binding() },
        ];
        let compute_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("cull inputs and output"),
            layout: &compute.get_bind_group_layout(0),
            entries: &entries,
        });
        let render_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("rectangle inputs"),
            layout: &render.get_bind_group_layout(0),
            entries: &entries[..2],
        });
        let texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("offscreen rectangles"),
            size: wgpu::Extent3d { width: size[0], height: size[1], depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: OUT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                | wgpu::TextureUsages::COPY_SRC
                | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let target = texture.create_view(&Default::default());
        if let Some(error) = pollster::block_on(validation.pop()) {
            return Err(format!("indirect resources: {error}"));
        }
        Ok(Self {
            gpu,
            size,
            capacity,
            input,
            count: 0,
            drawn: false,
            frame,
            instances,
            draws,
            staging: None,
            compute,
            compute_group,
            render,
            render_group,
            target,
        })
    }

    /// Replace the scene, including with an empty slice. Rejected uploads leave the previous scene intact.
    pub fn upload(&mut self, instances: &[RectInstance]) -> Result<(), String> {
        if self.input != Input::Rectangles || instances.len() > self.capacity as usize {
            return Err("rectangle upload does not match renderer format or capacity".into());
        }
        self.write(validate_instances(instances)?, bytemuck::cast_slice(instances));
        Ok(())
    }

    /// Replace the entire scene of a [`Self::new_markers`] renderer.
    pub fn upload_markers(&mut self, markers: &[PackedMarker]) -> Result<(), String> {
        if self.input != Input::Markers || markers.len() > self.capacity as usize {
            return Err("marker upload does not match renderer format or capacity".into());
        }
        self.write(markers.len() as u32, bytemuck::cast_slice(markers));
        Ok(())
    }

    fn write(&mut self, count: u32, data: &[u8]) {
        if count != 0 {
            self.gpu.queue.write_buffer(&self.instances, 0, data);
        }
        self.count = count;
        self.drawn = false;
    }

    /// Submit culling and one indirect triangle-strip draw together, without waiting for GPU results.
    /// The target is cleared to transparent even if the scene is empty or nothing intersects the view.
    pub fn draw(&mut self, origin: [i32; 2]) -> Result<wgpu::SubmissionIndex, String> {
        let frame = Frame::new(origin, self.size, self.count)?;
        let device = &self.gpu.device;
        let validation = device.push_error_scope(wgpu::ErrorFilter::Validation);
        let mut encoder = device.create_command_encoder(&Default::default());
        if self.count != 0 {
            let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("cull and compact"),
                ..Default::default()
            });
            pass.set_pipeline(&self.compute);
            pass.set_bind_group(0, &self.compute_group, &[]);
            pass.dispatch_workgroups(self.count.div_ceil(GROUP_SIZE), 1, 1);
        }
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("indirect rectangles"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.target,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                ..Default::default()
            });
            pass.set_pipeline(&self.render);
            pass.set_bind_group(0, &self.render_group, &[]);
            pass.set_vertex_buffer(0, self.draws.slice(HEADER_BYTES..));
            pass.draw_indirect(&self.draws, 0);
        }
        let commands = encoder.finish();
        if let Some(error) = pollster::block_on(validation.pop()) {
            return Err(format!("indirect commands: {error}"));
        }
        // Queue writes precede both passes. Only the header needs resetting; old IDs past the count are never used.
        let queue = &self.gpu.queue;
        queue.write_buffer(&self.frame, 0, bytemuck::bytes_of(&frame));
        queue.write_buffer(&self.draws, 0, EMPTY_DRAW.as_bytes());
        let submission = queue.submit([commands]).ok_or("indirect submission failed")?;
        self.drawn = true;
        Ok(submission)
    }

    /// Premultiplied RGBA8 output for sampling or [`Headless::picture`], overwritten on the next draw.
    pub fn target(&self) -> &wgpu::TextureView {
        &self.target
    }

    /// Blocking diagnostic for the most recent draw. Length is the GPU-written indirect instance count.
    /// Order is unspecified. Call only after drawing the current scene.
    pub fn read_visible(&mut self) -> Result<Vec<u32>, String> {
        if !self.drawn {
            return Err("draw the current scene before reading visibility".into());
        }
        let mut encoder = self.gpu.device.create_command_encoder(&Default::default());
        // Diagnostics are optional. Keep the buffer only after a successful
        // map/unmap cycle: a failed map can leave a buffer unusable for copies.
        let staging = self.staging.take().unwrap_or_else(|| {
            self.gpu.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("visibility readback"),
                size: list_bytes(self.capacity),
                usage: Usage::MAP_READ | Usage::COPY_DST,
                mapped_at_creation: false,
            })
        });
        encoder.copy_buffer_to_buffer(&self.draws, 0, &staging, 0, list_bytes(self.count));
        self.gpu.queue.submit([encoder.finish()]).ok_or("visibility copy submission failed")?;
        let bytes = headless::open(&self.gpu.device, &staging)?;
        let result = decode_list(&bytes, self.count);
        drop(bytes);
        staging.unmap();
        self.staging = Some(staging);
        result
    }
}

fn decode_list(bytes: &[u8], count: u32) -> Result<Vec<u32>, String> {
    let words: &[u32] = bytemuck::try_cast_slice(bytes).map_err(|_| "misaligned draw list")?;
    let [vertices, instances, 0, 0, ids @ ..] = words else {
        return Err("invalid indirect draw header".into());
    };
    if *vertices != EMPTY_DRAW.vertex_count || *instances > count || *instances as usize > ids.len() {
        return Err("invalid indirect draw count".into());
    }
    let visible = &ids[..*instances as usize];
    if visible.iter().any(|&id| id >= count) {
        return Err("invalid compacted rectangle index".into());
    }
    Ok(visible.to_vec())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn half_open_intersections_do_not_subtract_world_coordinates() {
        let rect = |lo, hi| RectInstance::new(lo, hi, [255; 4]);
        let instances = [
            rect([-5, 0], [-2, 1]),
            rect([-3, -3], [-1, -1]),
            rect([2, 0], [3, 1]),
            rect([0, -5], [1, -2]),
            rect([0, 2], [1, 3]),
            rect([1, 1], [3, 3]),
            rect([i32::MIN; 2], [i32::MAX; 2]),
            rect([-2; 2], [2; 2]),
        ];
        assert_eq!(visible_indices(&instances, [-2; 2], [4; 2]).unwrap(), [1, 5, 6, 7]);
        assert_eq!(visible_indices(&instances, [i32::MIN; 2], [1; 2]).unwrap(), [6]);
        assert!(visible_indices(&[], [0; 2], [1; 2]).unwrap().is_empty());
    }

    #[test]
    fn malformed_rectangles_and_views_are_rejected_even_offscreen() {
        for end in [[0, 1], [1, 0], [-1, 1], [1, -1]] {
            let bad = RectInstance::new([0; 2], end, [255; 4]);
            assert!(visible_indices(&[bad], [20; 2], [5; 2]).is_err());
        }
        assert!(visible_indices(&[], [0; 2], [0, 1]).is_err());
        assert!(visible_indices(&[], [0; 2], [1, u32::MAX]).is_err());
        assert!(visible_indices(&[], [0, i32::MAX], [1; 2]).is_err());
        assert!(visible_indices(&[], [i32::MAX - 1; 2], [1; 2]).is_ok());
    }

    #[test]
    fn capacity_covers_dispatch_storage_and_padded_readback() {
        let limits = wgpu::Limits { max_compute_workgroups_per_dimension: 1, ..Default::default() };
        assert!(check_limits(Input::Rectangles, &limits, [1; 2], 0).is_err());
        assert!(check_limits(Input::Rectangles, &limits, [1; 2], 64).is_ok());
        assert!(check_limits(Input::Rectangles, &limits, [1; 2], 65).is_err());
        assert!(check_limits(Input::Rectangles, &limits, [1; 2], usize::MAX).is_err());
        assert!(check_limits(Input::Rectangles, &limits, [1, limits.max_texture_dimension_2d + 1], 1).is_err());
        let small = wgpu::Limits { max_storage_buffer_binding_size: 24, max_buffer_size: 256, ..limits };
        assert!(check_limits(Input::Rectangles, &small, [64, 1], 1).is_ok());
        assert!(check_limits(Input::Rectangles, &small, [65, 1], 1).is_err());
        assert!(check_limits(Input::Rectangles, &small, [1; 2], 2).is_err());
    }

    #[test]
    fn marker_layout_covers_all_bits() {
        assert_eq!(size_of::<PackedMarker>(), 4);
        assert_eq!(PackedMarker::new(16383, 16383, 16), Some(PackedMarker(u32::MAX)));
        for (x, y, side) in [(-1, 0, 1), (0, 16384, 1), (0, 0, 0), (1, 1, 17)] {
            assert_eq!(PackedMarker::new(x, y, side), None);
        }
    }

    #[test]
    fn draw_list_uses_only_the_active_prefix_and_validates_the_header() {
        assert_eq!(size_of::<RectInstance>(), 24);
        assert_eq!(size_of::<Frame>(), 32);
        assert_eq!(HEADER_BYTES, 16);
        let decode = |words: &[u32]| decode_list(bytemuck::cast_slice(words), 2);
        assert_eq!(decode(&[4, 1, 0, 0, 1, 99]).unwrap(), [1]);
        assert!(decode(&[4, 2, 0, 0, 0]).is_err());
        assert!(decode(&[4, 3, 0, 0, 0, 1, 0]).is_err());
        assert!(decode(&[4, 1, 0, 0, 2]).is_err());
        assert!(decode(&[4, 0, 0, 1]).is_err());
        assert!(decode(&[0, 0, 0, 0]).is_err());
    }
}
