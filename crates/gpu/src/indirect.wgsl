struct Frame {
    lo: vec2i,
    hi: vec2i,
    @size(16) count: u32,
}

struct Rect {
    lo: vec2i,
    hi: vec2i,
    rgba: u32,
    padding: u32,
}

// The first 16 bytes are DrawIndirectArgs. The rest is an instance-rate vertex buffer.
struct DrawList {
    vertex_count: u32,
    instance_count: atomic<u32>,
    first_vertex: u32,
    first_instance: u32,
    indices: array<u32>,
}

@group(0) @binding(0) var<uniform> frame: Frame;
@group(0) @binding(1) var<storage, read> rects: array<Rect>;
@group(0) @binding(2) var<storage, read_write> draws: DrawList;

// Reserve a single contiguous output range per nonempty group, not one global atomic per hit.
var<workgroup> hits: atomic<u32>;
var<workgroup> base_index: u32;

@compute @workgroup_size(64)
fn cull(@builtin(global_invocation_id) id: vec3u, @builtin(local_invocation_index) lane: u32) {
    var keep = false;
    var slot = 0u;
    if id.x < frame.count {
        let rect = rects[id.x];
        keep = all(rect.lo < frame.hi) && all(rect.hi > frame.lo);
        if keep {
            slot = atomicAdd(&hits, 1u);
        }
    }
    // Even lanes beyond the end of the input must reach both barriers.
    workgroupBarrier();
    if lane == 0u {
        let count = atomicLoad(&hits);
        if count != 0u {
            base_index = atomicAdd(&draws.instance_count, count);
        }
    }
    workgroupBarrier();
    if keep {
        draws.indices[base_index + slot] = id.x;
    }
}

struct Vertex {
    @builtin(position) position: vec4f,
    @location(0) @interpolate(flat) color: vec4f,
}

@vertex
fn quad(@builtin(vertex_index) vertex: u32, @location(0) index: u32) -> Vertex {
    let rect = rects[index];
    // Clip before subtracting: even a rectangle spanning the entire i32 range is safe.
    let lo = max(rect.lo, frame.lo) - frame.lo;
    let hi = min(rect.hi, frame.hi) - frame.lo;
    let corner = vec2u(vertex & 1u, vertex >> 1u);
    let pixel = select(lo, hi, corner != vec2u(0u));
    let uv = vec2f(pixel) / vec2f(frame.hi - frame.lo);
    let clip = uv * vec2f(2.0, -2.0) + vec2f(-1.0, 1.0);
    let color = unpack4x8unorm(rect.rgba);
    return Vertex(vec4f(clip, 0.0, 1.0), vec4f(color.rgb * color.a, color.a));
}

@fragment
fn shade(in_vertex: Vertex) -> @location(0) vec4f {
    return in_vertex.color;
}
