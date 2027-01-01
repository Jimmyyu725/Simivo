//! Translate window input into camera motion and discrete sandbox commands.

use crate::{BOTTOM, MAP, PANEL, TOP, XY};
use minifb::{Key, KeyRepeat, MouseButton, MouseMode, Window};

const HALF: XY = [PANEL as f32 / 2.0, (BOTTOM - TOP) as f32 / 2.0];
const MID: XY = [HALF[0], TOP as f32 + HALF[1]];
// Leave a 16-pixel gutter at full zoom-out. A single visible marquee
// can then include the whole map, even with a million slots.
const MIN_ZOOM: f32 = (BOTTOM - TOP - 32) as f32 / MAP;
const MAX_ZOOM: f32 = 8.0;
const CLICK_RADIUS: f32 = 4.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Action {
    Pause,
    Step,
    Slower,
    Faster,
    Jam,
    Reset,
    Select(XY, XY),
    Order(XY),
}

pub struct Camera {
    pub center: XY,
    /// Screen pixels per world unit.
    pub zoom: f32,
}

impl Default for Camera {
    fn default() -> Self {
        Self { center: [MAP / 2.0; 2], zoom: 0.5 }
    }
}

impl Camera {
    // Keep projections unclipped so the renderer can cull off-screen points.
    pub fn screen(&self, p: XY) -> XY {
        std::array::from_fn(|i| MID[i] + (p[i] - self.center[i]) * self.zoom)
    }

    pub fn world(&self, p: XY) -> XY {
        std::array::from_fn(|i| self.center[i] + (p[i] - MID[i]) / self.zoom)
    }

    fn pan(&mut self, pixels: XY) {
        for (i, delta) in pixels.into_iter().enumerate() {
            let margin = (HALF[i] / self.zoom).min(MAP * 0.5);
            self.center[i] = (self.center[i] + delta / self.zoom).clamp(margin, MAP - margin);
        }
    }

    fn zoom_at(&mut self, cursor: XY, wheel: f32) {
        if wheel == 0.0 || !wheel.is_finite() {
            return;
        }
        let zoom = (self.zoom * 1.2_f32.powf(wheel)).clamp(MIN_ZOOM, MAX_ZOOM);
        if zoom != self.zoom {
            let anchor = self.world(cursor);
            self.zoom = zoom;
            let projected = self.screen(anchor);
            self.pan([projected[0] - cursor[0], projected[1] - cursor[1]]);
        }
    }
}

fn in_view([x, y]: XY) -> bool {
    (0.0..PANEL as f32).contains(&x) && (TOP as f32..BOTTOM as f32).contains(&y)
}

fn clip([x, y]: XY) -> XY {
    [x.clamp(0.0, (PANEL as f32).next_down()), y.clamp(TOP as f32, (BOTTOM as f32).next_down())]
}

fn button([x, y]: XY) -> Option<Action> {
    if !(650.0..690.0).contains(&y) {
        return None;
    }
    match x {
        16.0..128.0 => Some(Action::Pause),
        136.0..230.0 => Some(Action::Step),
        238.0..320.0 => Some(Action::Slower),
        328.0..410.0 => Some(Action::Faster),
        418.0..554.0 => Some(Action::Jam),
        562.0..662.0 => Some(Action::Reset),
        _ => None,
    }
}

#[derive(Clone, Copy, Default)]
struct Buttons {
    left: bool,
    middle: bool,
    right: bool,
}

#[derive(Default)]
pub struct Controls {
    pub camera: Camera,
    /// Drag origin and current endpoint in screen pixels.
    pub selection: Option<(XY, XY)>,
    previous: Buttons,
    dragging: Option<XY>,
    pressed_button: Option<Action>,
}

impl Controls {
    pub fn poll(&mut self, window: &Window) -> Vec<Action> {
        let mut actions = self.keyboard(|key| window.is_key_down(key), |key| window.is_key_pressed(key, KeyRepeat::No));
        let cursor = window.get_mouse_pos(MouseMode::Pass).map(|(x, y)| [x, y]);
        let buttons = Buttons {
            left: window.get_mouse_down(MouseButton::Left),
            middle: window.get_mouse_down(MouseButton::Middle),
            right: window.get_mouse_down(MouseButton::Right),
        };
        let wheel = window.get_scroll_wheel().map_or(0.0, |(_, y)| y);
        actions.extend(self.pointer(cursor, buttons, wheel));
        actions
    }

    fn keyboard(&mut self, down: impl Fn(Key) -> bool, pressed: impl Fn(Key) -> bool) -> Vec<Action> {
        if self.selection.is_none() && self.dragging.is_none() {
            let axis = |a, b| (i8::from(down(b)) - i8::from(down(a))) as f32;
            let dx = axis(Key::A, Key::D);
            let dy = axis(Key::W, Key::S);
            if dx != 0.0 || dy != 0.0 {
                let speed = 8.0 / dx.hypot(dy);
                self.camera.pan([dx * speed, dy * speed]);
            }
        }
        [
            (Key::Space, Action::Pause),
            (Key::N, Action::Step),
            (Key::Minus, Action::Slower),
            (Key::Equal, Action::Faster),
            (Key::J, Action::Jam),
            (Key::R, Action::Reset),
        ]
        .into_iter()
        .filter_map(|(key, action)| pressed(key).then_some(action))
        .collect()
    }

    fn pointer(&mut self, cursor: Option<XY>, now: Buttons, wheel: f32) -> Option<Action> {
        let prev = std::mem::replace(&mut self.previous, now);
        let Some(p) = cursor.filter(|[x, y]| x.is_finite() && y.is_finite()) else {
            self.selection = None;
            self.dragging = None;
            self.pressed_button = None;
            return None;
        };

        // A press owns the gesture until release, even across the viewport edge.
        if let Some((start, _)) = self.selection {
            let end = clip(p);
            self.selection = now.left.then_some((start, end));
            return (!now.left).then(|| self.select(start, end));
        }
        if let Some(last) = self.dragging {
            let end = clip(p);
            self.camera.pan([last[0] - end[0], last[1] - end[1]]);
            self.dragging = now.middle.then_some(end);
            return None;
        }
        if let Some(pressed) = self.pressed_button {
            // Fire on matching release so holding Reset cannot reset every frame.
            if !now.left {
                self.pressed_button = None;
                return (button(p) == Some(pressed)).then_some(pressed);
            }
            return None;
        }

        if !in_view(p) {
            if now.left && !prev.left {
                self.pressed_button = button(p);
            }
            return None;
        }
        self.camera.zoom_at(p, wheel);
        if now.left && !prev.left {
            self.selection = Some((p, p));
        } else if now.middle && !prev.middle {
            self.dragging = Some(p);
        } else if now.right && !prev.right {
            // Rounding at the right/bottom edge must not yield MAP itself.
            let target = self.camera.world(p).map(|v| v.clamp(0.0, MAP.next_down()));
            return Some(Action::Order(target));
        }
        None
    }

    fn select(&self, a: XY, b: XY) -> Action {
        let mut lo = [a[0].min(b[0]), a[1].min(b[1])];
        let mut hi = [a[0].max(b[0]), a[1].max(b[1])];
        if (hi[0] - lo[0]).max(hi[1] - lo[1]) < CLICK_RADIUS {
            lo = clip(a.map(|v| v - CLICK_RADIUS));
            hi = clip(a.map(|v| v + CLICK_RADIUS));
        }
        let bound = |p| self.camera.world(p).map(|v| v.clamp(0.0, MAP));
        Action::Select(bound(lo), bound(hi))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const UP: Buttons = Buttons { left: false, middle: false, right: false };
    const LEFT: Buttons = Buttons { left: true, ..UP };
    const MIDDLE: Buttons = Buttons { middle: true, ..UP };
    const RIGHT: Buttons = Buttons { right: true, ..UP };

    fn near(a: XY, b: XY) {
        assert!((a[0] - b[0]).abs() < 0.001 && (a[1] - b[1]).abs() < 0.001, "{a:?} != {b:?}");
    }

    #[test]
    fn projection_and_anchored_zoom() {
        let mut camera = Camera::default();
        near(camera.screen([1024.0; 2]), [432.0, 352.0]);
        near(camera.world([0.0, 64.0]), [160.0, 448.0]);
        let cursor = [176.5, 510.0];
        let anchor = camera.world(cursor);
        camera.zoom_at(cursor, 2.0);
        assert!(camera.zoom > 0.5);
        near(camera.screen(anchor), cursor);
        near(camera.world(camera.screen([-100.0, 2500.0])), [-100.0, 2500.0]);
        camera.zoom_at(cursor, -2.0);
        near(camera.world(cursor), anchor);
    }

    #[test]
    fn camera_stays_inside_map_at_both_limits() {
        let mut c = Controls::default();
        c.camera.zoom_at(MID, -100.0);
        assert_eq!(c.camera.zoom, MIN_ZOOM);
        c.camera.pan([-1e6; 2]);
        near(c.camera.center, [MAP * 0.5; 2]);
        assert!(c.camera.world([0.0, TOP as f32]).into_iter().all(|x| x < 0.0));
        c.camera.zoom_at(MID, 100.0);
        assert_eq!(c.camera.zoom, MAX_ZOOM);
        c.camera.pan([1e6; 2]);
        near(c.camera.world([PANEL as f32, BOTTOM as f32]), [MAP; 2]);
        let corner = clip([1000.0, 700.0]);
        let Some(Action::Order(p)) = c.pointer(Some(corner), RIGHT, 0.0) else {
            panic!("expected order");
        };
        assert!(p.into_iter().all(|v| (0.0..MAP).contains(&v)));
    }

    #[test]
    fn zoom_out_then_marquee_and_move_the_whole_population() {
        let mut c = Controls::default();
        let mut world = crate::world::World::new(100_000);
        c.pointer(Some(MID), UP, -100.0);
        c.pointer(Some([8.0, 70.0]), LEFT, 0.0);
        let Some(Action::Select(a, b)) = c.pointer(Some([850.0, 636.0]), UP, 0.0) else {
            panic!("missing full-map drag");
        };
        world.select(a, b);
        assert_eq!(world.selected(), 100_000);
        let before: Vec<_> = world.units.iter().map(|u| u.pos).collect();
        let Some(Action::Order(dest)) = c.pointer(Some(MID), RIGHT, 0.0) else {
            panic!("missing order");
        };
        world.order(dest);
        world.step();
        assert!(world.units.iter().zip(before).filter(|(u, old)| u.pos != *old).count() > 99_000);
    }

    #[test]
    fn toolbar_requires_matching_release_and_half_open_bounds() {
        let mut c = Controls::default();
        for (x, end, action) in [
            (16.0, 128.0, Action::Pause),
            (136.0, 230.0, Action::Step),
            (238.0, 320.0, Action::Slower),
            (328.0, 410.0, Action::Faster),
            (418.0, 554.0, Action::Jam),
            (562.0, 662.0, Action::Reset),
        ] {
            assert_eq!(button([x, 649.9]), None);
            assert_eq!(button([x, 690.0]), None);
            assert_eq!(button([end, 650.0]), None);
            let start = Some([x, 650.0]);
            assert_eq!(c.pointer(start, LEFT, 0.0), None);
            assert_eq!(c.pointer(start, LEFT, 0.0), None);
            assert_eq!(c.pointer(Some([end - 0.1, 689.9]), UP, 0.0), Some(action));
            assert_eq!(c.pointer(start, UP, 0.0), None);
        }
        assert_eq!(c.pointer(Some([20.0, 660.0]), LEFT, 0.0), None);
        assert_eq!(c.pointer(Some([150.0, 660.0]), UP, 0.0), None);
    }

    #[test]
    fn selection_uses_screen_preview_and_sorted_world_bounds() {
        let mut c = Controls::default();
        let start = [600.0, 500.0];
        let end = [200.0, 100.0];
        assert_eq!(c.pointer(Some(start), LEFT, 0.0), None);
        assert_eq!(c.pointer(Some(end), LEFT, 1.0), None);
        assert_eq!(c.selection, Some((start, end)));
        assert_eq!(c.pointer(Some(end), UP, 0.0), Some(Action::Select([560.0, 520.0], [1360.0, 1320.0])));
        assert!(c.selection.is_none());
        assert_eq!(c.pointer(Some(MID), LEFT, 0.0), None);
        assert_eq!(c.pointer(Some(MID), UP, 0.0), Some(Action::Select([1016.0; 2], [1032.0; 2])));
        assert_eq!(c.pointer(Some(MID), LEFT, 0.0), None);
        let Some(Action::Select(_, hi)) = c.pointer(Some([990.0, 670.0]), UP, 0.0) else {
            panic!("expected a clipped selection");
        };
        near(hi, [1888.0, 1600.0]);
    }

    #[test]
    fn outside_presses_do_not_leak_into_view() {
        let mut c = Controls::default();
        for p in [[-0.1, 90.0], [0.0, 63.9], [864.0, 90.0], [100.0, 640.0]] {
            for buttons in [LEFT, MIDDLE, RIGHT] {
                assert_eq!(c.pointer(Some(p), buttons, 1.0), None);
                assert_eq!(c.pointer(Some(MID), buttons, 0.0), None);
                assert_eq!(c.pointer(Some(MID), UP, 0.0), None);
            }
        }
        assert_eq!(c.camera.zoom, 0.5);
        assert_eq!(c.pointer(Some(MID), LEFT, 0.0), None);
        assert_eq!(c.pointer(None, UP, 0.0), None);
        assert!(c.selection.is_none());
        assert_eq!(c.pointer(Some([0.0, 64.0]), RIGHT, 0.0), Some(Action::Order([160.0, 448.0])));
        assert_eq!(c.pointer(Some(MID), RIGHT, 0.0), None);
    }

    #[test]
    fn drag_tracks_cursor_and_keys_distinguish_hold_from_press() {
        let mut c = Controls::default();
        assert_eq!(c.pointer(Some(MID), MIDDLE, 0.0), None);
        assert_eq!(c.pointer(Some([450.0, 340.0]), MIDDLE, 0.0), None);
        near(c.camera.screen([1024.0; 2]), [450.0, 340.0]);
        assert_eq!(c.pointer(Some([452.0, 342.0]), UP, 0.0), None);
        near(c.camera.center, [984.0, 1044.0]);
        assert!(c.keyboard(|k| k == Key::D, |_| false).is_empty());
        near(c.camera.center, [1000.0, 1044.0]);
        assert!(c.keyboard(|k| k == Key::W, |_| false).is_empty());
        near(c.camera.center, [1000.0, 1028.0]);
        assert!(c.keyboard(|k| k == Key::A, |_| false).is_empty());
        assert!(c.keyboard(|k| k == Key::S, |_| false).is_empty());
        near(c.camera.center, [984.0, 1044.0]);
        for (key, action) in [
            (Key::Space, Action::Pause),
            (Key::N, Action::Step),
            (Key::Minus, Action::Slower),
            (Key::Equal, Action::Faster),
            (Key::J, Action::Jam),
            (Key::R, Action::Reset),
        ] {
            assert_eq!(c.keyboard(|_| false, |k| k == key), [action]);
        }
    }
}
