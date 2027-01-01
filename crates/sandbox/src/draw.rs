//! Pixel-space rendering only. All rectangles, including the clip, are half-open.
use crate::input::{Camera, Controls};
use crate::world::World;
use crate::{BOTTOM, H, Hud, MAP, PANEL, TOP, W, XY};
use font8x8::{BASIC_FONTS, UnicodeFonts};

const NAVY: u32 = 0x101e30;
const EDGE: u32 = 0x294359;
const WHITE: u32 = 0xecf6ff;
const MUTED: u32 = 0x9bb6cb;
const CYAN: u32 = 0x55d5f9;
const MINT: u32 = 0x98f6d6;
const YELLOW: u32 = 0xffeb62;
const AMBER: u32 = 0xff993f;
const ROAD: f32 = 128.0;
const PLAZA: f32 = ROAD * 1.25;
const VIEW: [i32; 4] = [0, TOP as i32, PANEL as i32, BOTTOM as i32];

struct Canvas<'a> {
    pixels: &'a mut [u32],
    clip: [i32; 4],
}

impl Canvas<'_> {
    fn rect(&mut self, x: i32, y: i32, w: i32, h: i32, color: u32) {
        let [left, top, right, bottom] = self.clip;
        let (x0, x1) = (x.max(left), (x + w).min(right));
        if x0 >= x1 {
            return;
        }
        for row in y.max(top)..(y + h).min(bottom) {
            let base = row as usize * W;
            self.pixels[base + x0 as usize..base + x1 as usize].fill(color);
        }
    }

    fn outline(&mut self, x: i32, y: i32, w: i32, h: i32, color: u32) {
        self.rect(x, y, w, 1, color);
        self.rect(x, y + h - 1, w, 1, color);
        self.rect(x, y, 1, h, color);
        self.rect(x + w - 1, y, 1, h, color);
    }

    fn corners(&mut self, x: i32, y: i32, w: i32, h: i32, color: u32) {
        let arm = 11.min(w / 2).min(h / 2);
        if arm < 2 {
            return;
        }
        for (lx, sx) in [(x, x), (x + w - arm, x + w - 2)] {
            for (ly, sy) in [(y, y), (y + h - arm, y + h - 2)] {
                self.rect(lx, sy, arm, 2, color);
                self.rect(sx, ly, 2, arm, color);
            }
        }
    }

    fn text(&mut self, mut x: i32, y: i32, s: &str, scale: i32, color: u32) {
        for ch in s.chars() {
            if let Some(glyph) = BASIC_FONTS.get(ch) {
                for (row, bits) in glyph.into_iter().enumerate() {
                    for col in 0..8 {
                        if bits & (1 << col) != 0 {
                            self.rect(x + col * scale, y + row as i32 * scale, scale, scale, color);
                        }
                    }
                }
            }
            x += 8 * scale;
        }
    }

    fn right(&mut self, end: i32, y: i32, s: &str, color: u32) {
        self.text(end - s.len() as i32 * 8, y, s, 1, color);
    }
}

// Bound off-screen geometry before taking differences or adding stroke widths.
fn pixel(p: XY) -> [i32; 2] {
    p.map(|v| v.round().clamp(-1_000_000.0, 1_000_000.0) as i32)
}

fn streets(c: &mut Canvas<'_>, camera: &Camera, plaza: Option<(i32, i32, i32)>) {
    c.rect(0, VIEW[1], VIEW[2], VIEW[3] - VIEW[1], 0x070f1c);
    for y in (VIEW[1] + 16..VIEW[3]).step_by(32) {
        for x in (16..VIEW[2]).step_by(32) {
            c.rect(x, y, 2, 2, 0x193044);
        }
    }

    let grid: [[i32; 2]; 17] = std::array::from_fn(|i| pixel(camera.screen([i as f32 * ROAD; 2])));
    let [left, top] = grid[0];
    let [right, bottom] = grid[16];
    let (w, h) = (right - left + 1, bottom - top + 1);
    let blocks = [0x0b1e31, 0x0b2134, 0x0c2336, 0x0d2538];
    for (row, ys) in grid.windows(2).enumerate() {
        for (col, xs) in grid.windows(2).enumerate() {
            let (x, y) = (xs[0][0], ys[0][1]);
            let (bw, bh) = (xs[1][0] - x, ys[1][1] - y);
            c.rect(x, y, bw, bh, blocks[(row * 3 + col + row * col) % 4]);
            if bw >= 48 && bh >= 48 {
                c.outline(x + 7, y + 7, bw - 13, bh - 13, 0x143046);
            }
        }
    }

    if let Some((cx, cy, radius)) = plaza {
        // Concentric heat bands sit under the roads, not over the selection.
        let bands = [(1.0, 0xa26133), (0.96, 0x392b2c), (0.72, 0x503127), (0.4, 0x713b23)];
        for (fraction, color) in bands {
            let r = (radius as f32 * fraction) as i32;
            for y in (cy - r).max(VIEW[1])..=(cy + r).min(VIEW[3] - 1) {
                let half = ((r as f32).powi(2) - ((y - cy) as f32).powi(2)).sqrt() as i32;
                c.rect(cx - half, y, half * 2 + 1, 1, color);
            }
        }
    }

    for (i, &[x, y]) in grid.iter().enumerate() {
        let (band, line) = if i % 4 == 0 { (5, 0x34829c) } else { (3, 0x21556e) };
        c.rect(x - band / 2, top, band, h, 0x103449);
        c.rect(left, y - band / 2, w, band, 0x103449);
        c.rect(x, top, 1, h, line);
        c.rect(left, y, w, 1, line);
    }
    for &[x, _] in grid.iter().step_by(4) {
        for &[_, y] in grid.iter().step_by(4) {
            c.rect(x - 1, y - 1, 3, 3, 0x67bbcf);
        }
    }
    c.corners(left - 3, top - 3, w + 6, h + 6, CYAN);
}

fn traffic(c: &mut Canvas<'_>, world: &World, camera: &Camera) -> usize {
    let spacing = MAP * camera.zoom / (world.units.len().max(1) as f32).sqrt();
    let size = (spacing * 0.45).clamp(1.0, 4.0) as i32;
    let mut selected = 0;
    // The selected pass wins collisions, even inside a dense bottleneck.
    for highlight in [false, true] {
        if highlight && selected == 0 {
            break;
        }
        let d = if highlight { size + 1 } else { size };
        for unit in &world.units {
            if unit.selected != highlight {
                if unit.selected {
                    selected += 1;
                }
                continue;
            }
            let [x, y] = camera.screen(unit.pos);
            if !(-4.0..=PANEL as f32 + 4.0).contains(&x)
                || !(TOP as f32 - 4.0..=BOTTOM as f32 + 4.0).contains(&y)
            {
                continue;
            }
            let [dx, dy] = unit.pos.map(|v| v - MAP * 0.5);
            let color = if highlight {
                YELLOW
            } else if world.jam && dx * dx + dy * dy <= PLAZA * PLAZA {
                AMBER
            } else {
                MINT
            };
            c.rect(x.round() as i32 - d / 2, y.round() as i32 - d / 2, d, d, color);
        }
    }
    selected
}

fn marquee(c: &mut Canvas<'_>, a: XY, b: XY) {
    let [ax, ay] = pixel(a);
    let [bx, by] = pixel(b);
    let (x, y) = (ax.min(bx).max(0), ay.min(by).max(VIEW[1]));
    let (end, bottom) = ((ax.max(bx) + 1).min(VIEW[2]), (ay.max(by) + 1).min(VIEW[3]));
    if x >= end || y >= bottom {
        return;
    }
    for row in y..bottom {
        let base = row as usize * W;
        for p in &mut c.pixels[base + x as usize..base + end as usize] {
            // Blend 1/8 yellow without carrying between RGB channels.
            *p = *p - ((*p & 0xf8f8f8) >> 3) + ((YELLOW & 0xf8f8f8) >> 3);
        }
    }
    c.outline(x, y, end - x, bottom - y, YELLOW);
    c.corners(x, y, end - x, bottom - y, YELLOW);
}

fn map_labels(c: &mut Canvas<'_>, jam: bool, zoom: f32) {
    let (label, color) = if jam { ("CENTER JAM", AMBER) } else { ("FREE FLOW", MINT) };
    let y = VIEW[1] + 16;
    c.rect(16, y, 122, 28, NAVY);
    c.outline(16, y, 122, 28, EDGE);
    c.rect(27, y + 11, 6, 6, color);
    c.text(44, y + 10, label, 1, color);

    let y = VIEW[3] - 48;
    let units = (96.0 / zoom).log2().floor().exp2().clamp(1.0, MAP);
    let length = (units * zoom).round().clamp(1.0, 96.0) as i32;
    c.rect(16, y, 196, 32, NAVY);
    c.outline(16, y, 196, 32, EDGE);
    c.rect(28, y + 17, length, 1, CYAN);
    c.rect(28, y + 13, 1, 5, CYAN);
    c.rect(28 + length, y + 13, 1, 5, CYAN);
    c.right(200, y + 12, &format!("{units:.0} u"), WHITE);
}

fn header(c: &mut Canvas<'_>, world: &World, hud: &Hud) {
    c.rect(0, 0, W as i32, TOP as i32, NAVY);
    c.rect(0, TOP as i32 - 1, W as i32, 1, EDGE);
    // Three staggered lanes form the Simivo mark.
    for (i, color) in [MINT, CYAN, 0x508ddd].into_iter().enumerate() {
        for row in 0..8 {
            c.rect(30 - 4 * i as i32 - row / 2, 16 + i as i32 * 11 + row, 26, 1, color);
        }
    }
    c.text(72, 25, "SIMIVO", 2, WHITE);
    c.rect(188, 19, 1, 26, EDGE);
    c.text(209, 28, "TRAFFIC SANDBOX", 1, MUTED);
    let ticks = format!("{:08}", world.ticks);
    c.right(632 - ticks.len() as i32 * 8, 28, "TICK", MUTED);
    c.right(648, 28, &ticks, WHITE);
    c.rect(671, 19, 1, 26, EDGE);
    c.text(696, 28, "SPEED", 1, MUTED);
    c.text(756, 25, &format!("{:.2}x", hud.speed), 2, WHITE);
    let (status, fg, bg) = if hud.paused {
        ("PAUSED", YELLOW, 0x393523)
    } else {
        ("RUNNING", MINT, 0x123a3a)
    };
    c.rect(884, 14, 196, 36, bg);
    if hud.paused {
        c.rect(919, 25, 4, 14, fg);
        c.rect(927, 25, 4, 14, fg);
    } else {
        c.rect(912, 27, 10, 10, fg);
    }
    c.text(if hud.paused { 947 } else { 939 }, 25, status, 2, fg);
}

fn section(c: &mut Canvas<'_>, y: i32, title: &str) {
    c.rect(884, y - 1, 3, 10, CYAN);
    c.text(896, y, title, 1, CYAN);
    let line = 908 + 8 * title.len() as i32;
    c.rect(line, y + 3, 1080 - line, 1, EDGE);
}

fn history(c: &mut Canvas<'_>, samples: &[f32]) {
    let peak = samples.iter().copied().fold(0.0, f32::max);
    let ceiling = ((peak / 10.0).floor() + 1.0).max(2.0) * 10.0;
    let count = samples.len();
    let unit = if count == 1 { "FRAME" } else { "FRAMES" };
    c.text(884, 309, &format!("{count} {unit}"), 1, MUTED);
    c.right(1080, 309, &format!("0-{ceiling:.0} ms"), MUTED);
    c.rect(884, 328, 196, 64, 0x081624);
    c.outline(884, 328, 196, 64, EDGE);
    for y in [344, 360, 376] {
        c.rect(885, y, 194, 1, 0x162f43);
    }
    if samples.is_empty() {
        return;
    }
    // Interpolate across the full width even while the rolling history fills.
    let last = samples.len() - 1;
    let mut prev = None;
    for i in 0..=186 {
        let t = i as f32 * last as f32 / 186.0;
        let j = t as usize;
        let ms = samples[j] + (samples[(j + 1).min(last)] - samples[j]) * t.fract();
        let y = 387 - ((ms / ceiling).clamp(0.0, 1.0) * 54.0).round() as i32;
        let x = 889 + i;
        let old = prev.unwrap_or(y);
        c.rect(x, y, 1, 388 - y, 0x104052);
        c.rect(x, old.min(y), 1, (old - y).abs() + 2, CYAN);
        prev = Some(y);
        if i == 186 {
            c.rect(x - 2, y - 2, 5, 5, WHITE);
        }
    }
}

fn panel(c: &mut Canvas<'_>, hud: &Hud, total: usize, selected: usize) {
    c.rect(VIEW[2], VIEW[1], W as i32 - VIEW[2], VIEW[3] - VIEW[1], NAVY);
    c.rect(VIEW[2], VIEW[1], 1, VIEW[3] - VIEW[1], EDGE);
    section(c, 87, "POPULATION");
    c.text(884, 115, &total.to_string(), 2, WHITE);
    c.right(1080, 121, "UNITS", MUTED);
    c.text(884, 152, "SELECTED", 1, YELLOW);
    c.right(1080, 152, &selected.to_string(), YELLOW);
    c.rect(884, 173, 196, 4, EDGE);
    if selected > 0 {
        let width = (196 * selected / total.max(1)).max(1);
        c.rect(884, 173, width as i32, 4, YELLOW);
    }

    section(c, 205, "PERFORMANCE");
    c.text(884, 230, &format!("{:.0}", hud.fps), 2, MINT);
    c.right(1080, 236, "FPS", MUTED);
    c.text(884, 264, "SIMULATION", 1, MUTED);
    c.right(1080, 264, &format!("{:.2} ms", hud.sim_ms), WHITE);
    c.text(884, 285, "FRAME TIME", 1, MUTED);
    c.right(1080, 285, &format!("{:.2} ms", hud.frame_ms), WHITE);
    history(c, &hud.history);

    section(c, 419, "INPUT GUIDE");
    let rows = [
        ("LMB", "Drag to select"),
        ("RMB", "Move selected"),
        ("WHEEL", "Zoom at cursor"),
        ("MMB", "Drag to pan"),
        ("WASD", "Pan camera"),
        ("ESC", "Exit sandbox"),
    ];
    for (i, (key, action)) in rows.into_iter().enumerate() {
        let y = 449 + i as i32 * 31;
        c.rect(884, y - 6, 62, 21, 0x1a3046);
        c.outline(884, y - 6, 62, 21, EDGE);
        c.text(915 - key.len() as i32 * 4, y + 1, key, 1, CYAN);
        c.text(962, y + 1, action, 1, WHITE);
    }
}

fn toolbar(c: &mut Canvas<'_>, paused: bool, jam: bool) {
    c.rect(0, VIEW[3], W as i32, H as i32 - VIEW[3], NAVY);
    c.rect(0, VIEW[3], W as i32, 1, EDGE);
    let buttons = [
        (16, 128, if paused { "PLAY" } else { "PAUSE" }, "SPACE", Some(MINT)),
        (136, 230, "STEP", "N", None),
        (238, 320, "SLOW", "-", None),
        (328, 410, "FAST", "=", None),
        (418, 554, if jam { "CLEAR JAM" } else { "ADD JAM" }, "J", jam.then_some(AMBER)),
        (562, 662, "RESET", "R", None),
    ];
    for (x, end, label, key, accent) in buttons {
        let width = end - x;
        let cap = key.len() as i32 * 8 + 10;
        c.rect(x, 650, width, 40, accent.unwrap_or(0x1a3249));
        c.outline(x, 650, width, 40, accent.unwrap_or(0x37566f));
        c.rect(end - cap - 8, 660, cap, 20, 0x0a1929);
        c.text(end - cap - 3, 666, key, 1, accent.unwrap_or(CYAN));
        let center = x + (width - cap - 8) / 2;
        let ink = if accent.is_some() { NAVY } else { WHITE };
        c.text(center - label.len() as i32 * 4, 666, label, 1, ink);
    }
    c.rect(683, 655, 1, 30, EDGE);
    let legend = [(709, "UNITS", MINT), (813, "SELECTED", YELLOW), (943, "CONGESTION", AMBER)];
    for (x, label, color) in legend {
        c.rect(x, 666, 8, 8, color);
        c.text(x + 18, 666, label, 1, WHITE);
    }
}

pub fn draw(buf: &mut [u32], world: &World, controls: &Controls, hud: &Hud) {
    if buf.len() < W * H {
        return;
    }
    let mut c = Canvas { pixels: buf, clip: VIEW };
    let plaza = world.jam.then(|| {
        let [cx, cy] = pixel(controls.camera.screen([MAP * 0.5; 2]));
        let r = (PLAZA * controls.camera.zoom).clamp(1.0, 1_000_000.0) as i32;
        (cx, cy, r)
    });
    streets(&mut c, &controls.camera, plaza);
    let selected = traffic(&mut c, world, &controls.camera);
    if let Some((cx, cy, r)) = plaza {
        c.corners(cx - r, cy - r, 2 * r + 1, 2 * r + 1, AMBER);
    }
    map_labels(&mut c, world.jam, controls.camera.zoom);
    if let Some((a, b)) = controls.selection {
        marquee(&mut c, a, b);
    }
    c.clip = [0, 0, W as i32, H as i32];
    header(&mut c, world, hud);
    panel(&mut c, hud, world.units.len(), selected);
    toolbar(&mut c, hud.paused, world.jam);
}
