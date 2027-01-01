//! Standalone software-rendered sandbox. Simulation ticks never depend on the draw order.
mod draw;
mod input;
mod world;

use input::{Action, Controls};
use minifb::{Key, Window, WindowOptions};
use simivo::core::{Schedule, Tick};
use std::{
    error::Error,
    io::Write,
    time::{Duration, Instant},
};
use world::World;

pub const W: usize = 1100;
pub const H: usize = 700;
pub const MAP: f32 = 2048.0;
pub const TOP: usize = 64;
pub const BOTTOM: usize = 640;
pub const PANEL: usize = 864;
pub type XY = [f32; 2];

pub struct Hud {
    pub paused: bool,
    pub speed: f32,
    pub fps: f32,
    pub sim_ms: f32,
    pub frame_ms: f32,
    pub history: Vec<f32>,
}

struct App {
    hud: Hud,
    controls: Controls,
    sim: Schedule<World>,
    world: World,
}

impl App {
    fn new(count: usize) -> Self {
        let mut sim = Schedule::new(Duration::from_millis(20), 8).unwrap();
        sim.add_module(|world: &mut World, _: Tick| world.step());
        Self {
            hud: Hud { paused: false, speed: 1.0, fps: 0., sim_ms: 0., frame_ms: 0., history: Vec::with_capacity(96) },
            controls: Controls::default(),
            world: World::new(count),
            sim,
        }
    }

    fn action(&mut self, action: Action) {
        match action {
            Action::Pause => {
                self.hud.paused = !self.hud.paused;
                if self.hud.paused { self.sim.pause() } else { self.sim.resume() }
            }
            Action::Step => {
                self.sim.pause();
                self.hud.paused = true;
                self.sim.run_ticks(&mut self.world, 1).unwrap();
            }
            Action::Slower => self.hud.speed = (self.hud.speed * 0.5).max(0.25),
            Action::Faster => self.hud.speed = (self.hud.speed * 2.).min(4.0),
            Action::Jam => self.world.toggle_jam(),
            Action::Reset => *self = Self::new(self.world.units.len()),
            Action::Select(a, b) => self.world.select(a, b),
            Action::Order(p) => self.world.order(p),
        }
    }

    fn frame(&mut self, elapsed: Duration, buf: &mut [u32]) {
        let start = Instant::now();
        self.sim.advance(&mut self.world, elapsed.min(Duration::from_millis(100)).mul_f32(self.hud.speed)).unwrap();
        self.hud.sim_ms = start.elapsed().as_secs_f32() * 1000.;
        self.hud.frame_ms = elapsed.as_secs_f32() * 1000.;
        self.hud.fps = 1000. / self.hud.frame_ms.max(0.001);
        if self.hud.history.len() == 96 {
            self.hud.history.remove(0);
        }
        self.hud.history.push(self.hud.frame_ms);
        draw::draw(buf, &self.world, &self.controls, &self.hud);
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    let scripted = args.first().is_some_and(|s| s == "--smoke");
    let count = args.get(if scripted { 2 } else { 0 }).map_or(Ok(10_000), |s| s.parse::<usize>())?;
    if !(1..=1_000_000).contains(&count) {
        return Err("expected 1..=1000000 units".into());
    }
    let mut window = Window::new("Simivo Sandbox", W, H, WindowOptions::default())?;
    window.set_target_fps(60);
    let mut app = App::new(count);
    let mut buf = vec![0; W * H];
    let mut previous = Instant::now();
    let mut frame = 0;
    while window.is_open() && !window.is_key_down(Key::Escape) {
        let now = Instant::now();
        let dt = now - previous;
        previous = now;
        for action in app.controls.poll(&window) {
            app.action(action);
        }
        if scripted {
            match frame {
                1 => app.action(Action::Jam),
                24 => app.action(Action::Pause),
                25 => app.action(Action::Step),
                26 => app.action(Action::Faster),
                27 => app.action(Action::Select([730., 735.], [1170., 1270.])),
                _ => {}
            }
        }
        app.frame(if scripted { Duration::from_millis(20) } else { dt }, &mut buf);
        window.update_with_buffer(&buf, W, H)?;
        frame += 1;
        if scripted && frame == 30 {
            assert_eq!(app.world.ticks, 25);
            assert!(app.world.jam && app.hud.paused && app.hud.speed == 2.);
            let mut f =
                std::io::BufWriter::new(std::fs::File::create_new(args.get(1).ok_or("--smoke NEW.ppm [count]")?)?);
            writeln!(f, "P6\n{W} {H}\n255")?;
            for px in buf {
                f.write_all(&px.to_be_bytes()[1..])?;
            }
            f.flush()?;
            println!("frames={frame} units={count} selected={} ticks={}", app.world.selected(), app.world.ticks);
            return Ok(());
        }
    }
    if scripted {
        return Err("smoke window closed early".into());
    }
    Ok(())
}

#[test]
fn pause_step_resume_and_order() {
    let mut app = App::new(100_000);
    app.action(Action::Select([0., 0.], [MAP, MAP]));
    assert_eq!(app.world.selected(), 100_000);
    app.action(Action::Order([512., 128.]));
    app.action(Action::Pause);
    app.sim.advance(&mut app.world, Duration::from_secs(1)).unwrap();
    assert_eq!(app.world.ticks, 0);
    app.action(Action::Step);
    assert_eq!(app.world.ticks, 1);
    app.action(Action::Pause);
    app.sim.advance(&mut app.world, Duration::from_millis(40)).unwrap();
    assert_eq!(app.world.ticks, 3);
}
