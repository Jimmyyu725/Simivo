//! Run explicitly on a render worker. Do not silently skip missing hardware.
use simivo_gpu::{Headless, IndirectRenderer, RectInstance, visible_indices};

const SIZE: [u32; 2] = [65, 5];

fn check_frame(
    gpu: &Headless,
    renderer: &mut IndirectRenderer<'_>,
    scene: &[RectInstance],
    origin: [i32; 2],
) -> Result<(), String> {
    let expected = visible_indices(scene, origin, SIZE)?;
    renderer.draw(origin)?;
    let mut actual = renderer.read_visible()?;
    assert_eq!(actual.len(), expected.len(), "indirect count at {origin:?}");
    actual.sort_unstable();
    assert_eq!(actual, expected, "compacted indices at {origin:?}");

    // Independent pixel oracle: test each point against the full, non-overlapping input.
    let picture = gpu.picture(renderer.target(), SIZE);
    for (x, y, pixel) in picture.enumerate_pixels() {
        let wx = origin[0] + x as i32;
        let wy = origin[1] + y as i32;
        let rect = scene.iter().find(|r| r.min[0] <= wx && wx < r.max[0] && r.min[1] <= wy && wy < r.max[1]);
        let color = rect.map_or([0; 4], |r| r.rgba);
        assert_eq!(pixel.0, color, "origin {origin:?}, pixel ({x}, {y})");
    }
    Ok(())
}

#[test]
#[ignore = "requires a hardware adapter with compute and indirect drawing"]
fn reused_draw_list_matches_cpu_indices_and_offscreen_pixels() -> Result<(), String> {
    let gpu = Headless::new()?;
    let info = gpu.device.adapter_info();
    eprintln!("adapter: {} ({:?}, {:?})", info.name, info.backend, info.device_type);
    assert_ne!(info.device_type, wgpu::DeviceType::Cpu, "software rendering is not a hardware test");
    assert!(IndirectRenderer::new(&gpu, [0, 1], 65).is_err());
    assert!(IndirectRenderer::new(&gpu, SIZE, 0).is_err());
    let mut renderer = IndirectRenderer::new(&gpu, SIZE, 65)?;
    assert!(renderer.read_visible().is_err());

    // All slots used, including one lane of a second workgroup. Pan without re-uploading.
    let columns: Vec<_> = (0..65).map(|x| RectInstance::new([x, 0], [x + 1, 5], [x as u8, 255, 17, 255])).collect();
    renderer.upload(&columns)?;
    for origin in [[0, 0], [64, 0], [65, 0], [-29, 2], [0, -5], [0, 0]] {
        check_frame(&gpu, &mut renderer, &columns, origin)?;
    }
    assert!(renderer.draw([i32::MAX, 0]).is_err());
    assert!(renderer.upload(&[columns[0]; 66]).is_err());
    assert!(renderer.upload(&[RectInstance::new([1; 2], [1; 2], [255; 4])]).is_err());
    check_frame(&gpu, &mut renderer, &columns, [0; 2])?;

    // Shrink inside a partial workgroup, then clear it. Stale IDs and counts must not survive.
    let corners =
        [RectInstance::new([-5, -2], [2, 1], [64, 0, 0, 128]), RectInstance::new([63, 3], [70, 6], [0, 0, 255, 255])];
    renderer.upload(&corners)?;
    assert!(renderer.read_visible().is_err());
    check_frame(&gpu, &mut renderer, &corners, [0; 2])?;
    renderer.upload(&[])?;
    check_frame(&gpu, &mut renderer, &[], [0; 2])?;

    let wide = [RectInstance::new([i32::MIN; 2], [i32::MAX; 2], [13, 37, 11, 255])];
    renderer.upload(&wide)?;
    check_frame(&gpu, &mut renderer, &wide, [i32::MIN, i32::MAX - 5])
}
