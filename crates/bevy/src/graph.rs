//! A native Bevy render graph for hosts which already own their swapchain.
//! The device, queue and render targets are shared. No extra adapter, window or readback.

use bevy_app::TaskPoolOptions;
use bevy_ecs::prelude::*;
use bevy_render::renderer::{PendingCommandBuffers, RenderDevice, RenderGraph, RenderGraphSystems, RenderQueue};
use wgpu::CommandEncoder;

/// A single target, from scene extraction to delivery. Submission belongs to the graph.
/// The host retains presentation ownership, including the UI pass.
pub trait Pipeline: 'static {
    type Input: 'static;
    type Frame: 'static;

    fn prepare(&mut self, encoder: &mut CommandEncoder, input: Self::Input) -> Self::Frame;
    fn draw(&mut self, encoder: &mut CommandEncoder, frame: &mut Self::Frame);
    fn composite(&mut self, encoder: &mut CommandEncoder, frame: &mut Self::Frame);
    fn submitted(&mut self, frame: Self::Frame);
}

/// The pipeline and its current packet stay on the calling thread. In particular, terrain
/// schedulers may own single-consumer receivers and need not implement Sync.
struct State<P: Pipeline> {
    pipeline: P,
    input: Option<P::Input>,
    recording: Option<(CommandEncoder, P::Frame)>,
    submitted: Option<P::Frame>,
    count: u64,
}

pub struct RenderHost<P: Pipeline> {
    world: World,
    state: Option<Box<State<P>>>,
}

impl<P: Pipeline> RenderHost<P> {
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue, pipeline: P) -> Self {
        TaskPoolOptions::default().create_default_pools();
        let mut world = World::new();
        world.insert_resource(RenderDevice::from(device.clone()));
        world.insert_resource(RenderQueue::new(queue.clone()));
        world.init_resource::<PendingCommandBuffers>();
        let mut graph = RenderGraph::base_schedule();
        graph.add_systems((
            prepare::<P>.in_set(RenderGraphSystems::Begin),
            (draw::<P>, composite::<P>).chain().in_set(RenderGraphSystems::Render),
            submit::<P>.in_set(RenderGraphSystems::Submit),
            finish::<P>.in_set(RenderGraphSystems::Finish),
        ));
        world.add_schedule(graph);
        let state = State { pipeline, input: None, recording: None, submitted: None, count: 0 };
        Self { world, state: Some(Box::new(state)) }
    }

    pub fn pipeline(&self) -> &P {
        &self.state.as_ref().expect("idle render graph").pipeline
    }

    pub fn pipeline_mut(&mut self) -> &mut P {
        &mut self.state.as_mut().expect("idle render graph").pipeline
    }

    pub fn submissions(&self) -> u64 {
        self.state.as_ref().expect("idle render graph").count
    }

    /// Execute once per target, including auxiliary targets such as portraits.
    pub fn run(&mut self, input: P::Input) {
        // Only bind thread-affine values during execution. Between targets the owner can
        // transfer a Send pipeline to another thread without moving a live NonSend resource.
        let mut state = self.state.take().expect("idle render graph");
        state.input = Some(input);
        self.world.insert_non_send(state);
        self.world.run_schedule(RenderGraph);
        self.state = self.world.remove_non_send::<Box<State<P>>>();
    }
}

fn prepare<P: Pipeline>(mut state: NonSendMut<Box<State<P>>>, device: Res<RenderDevice>) {
    let input = state.input.take().expect("graph needs a frame");
    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("Simivo") });
    let frame = state.pipeline.prepare(&mut encoder, input);
    state.recording = Some((encoder, frame));
}

fn draw<P: Pipeline>(state: NonSendMut<Box<State<P>>>) {
    let state = state.into_inner();
    let (encoder, frame) = state.recording.as_mut().expect("prepare precedes draw");
    state.pipeline.draw(encoder, frame);
}

fn composite<P: Pipeline>(state: NonSendMut<Box<State<P>>>) {
    let state = state.into_inner();
    let (encoder, frame) = state.recording.as_mut().expect("draw precedes composite");
    state.pipeline.composite(encoder, frame);
}

fn submit<P: Pipeline>(
    mut state: NonSendMut<Box<State<P>>>,
    mut pending: ResMut<PendingCommandBuffers>,
    queue: Res<RenderQueue>,
) {
    let (encoder, frame) = state.recording.take().expect("composite precedes submission");
    pending.push_encoder(encoder, "Simivo");
    queue.submit(pending.finish());
    state.submitted = Some(frame);
    state.count += 1;
}

fn finish<P: Pipeline>(mut state: NonSendMut<Box<State<P>>>) {
    let frame = state.submitted.take().expect("submit precedes readback");
    state.pipeline.submitted(frame);
}
