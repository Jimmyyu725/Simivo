@group(0) @binding(1) var<storage, read> markers: array<u32>;

// Matches PackedMarker: x and y use 14 bits each, side minus one uses 4.
fn instance_rect(index: u32) -> Rect {
    let code = markers[index];
    let lo = vec2i(i32(code & 16383u), i32((code >> 14u) & 16383u));
    let side = i32(code >> 28u) + 1;
    return Rect(lo, lo + vec2i(side), 0xffffffffu, 0u);
}
