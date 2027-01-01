@group(0) @binding(1) var<storage, read> rects: array<Rect>;

fn instance_rect(index: u32) -> Rect {
    return rects[index];
}
