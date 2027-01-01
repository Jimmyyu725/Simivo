# Simivo Sandbox

A small desktop playground for a fixed-step clock, congestion and area selection.
It has its own procedural streets and software framebuffer. It is independent
of both the City benchmark and the battle throughput test.

```sh
cargo run --locked --release -p simivo-sandbox -- 10000
```

The optional argument is the unit count (1 to 1,000,000). Start small.
Population is not a performance guarantee. Linux needs X11; on a headless host
a virtual X server can exercise window creation and software presentation.

- Zoom at the cursor with the wheel; pan with WASD or the middle mouse button.
- Drag a box with the left button. Right-click to send the selected group to a
  destination. Selection is in world coordinates, not screen pixels.
- Use J to introduce or release a bottleneck in the central plaza.
- Space pauses or resumes. N pauses and advances exactly one fixed tick.
  Minus and equals adjust speed. R resets the scene. Escape closes the window.
- The right panel tracks frame intervals and simulation time. Rendering,
  input and presentation are not included in the simulation counter.

For automated checks, use a new output path:

```sh
cargo test --locked --release -p simivo-sandbox
xvfb-run -a -s "-screen 0 1280x800x24" cargo run --locked --release -p simivo-sandbox -- --smoke target/sandbox.ppm 10000
```

The smoke sequence drives commands with a fixed 20 ms input interval. The HUD
in that image therefore shows a synthetic timebase, **not** a measured desktop
frame rate. The script does not establish physical keyboard or mouse behavior.
