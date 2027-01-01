//! Team A's fixed overview. Only verification reads back the completed GPU frame.

use crate::{Battle, Pos, SIZE, Unit, fog::Fog};
use simivo::gpu::{Headless, IndirectRenderer, RectInstance, headless};
use std::time::Duration;

const SIDE: usize = 640;
const FRAME: [u32; 2] = [SIDE as u32; 2];
const COLORS: [[u8; 4]; 2] = [[0, 255, 255, 255], [255, 0, 0, 255]];
// GPU IDs are slice indices. Keep hidden slots outside the half-open viewport.
const HIDDEN: RectInstance = RectInstance::new([-1; 2], [0; 2], [0; 4]);

struct Marker {
    slot: u32,
    pos: Pos,
    team: u8,
}

fn pack<'s>(
    units: &[Unit],
    fog: &Fog,
    slots: &'s mut [RectInstance],
    visible: &mut Vec<Marker>,
) -> Result<&'s [RectInstance], String> {
    let scene = slots.get_mut(..units.len()).ok_or("battle roster exceeds view capacity")?;
    visible.clear();
    for (slot, (u, rect)) in units.iter().zip(scene.iter_mut()).enumerate() {
        *rect = HIDDEN;
        if !u.alive() {
            continue;
        }
        let Pos { x, y } = u.pos;
        if u.team > 1 || !(0..SIZE).contains(&x) || !(0..SIZE).contains(&y) {
            return Err(format!("invalid battle unit {slot}: team {}, position ({x}, {y})", u.team));
        }
        if u.team != 0 && !fog.visible(0, u.pos) {
            continue;
        }
        // Retain the original inputs, not decoded rectangles, for the untimed CPU oracle.
        visible.push(Marker { slot: slot as u32, pos: u.pos, team: u.team });
        let min = [x, y].map(|v| v * SIDE as i32 / SIZE);
        *rect = RectInstance::new(min, min.map(|v| v + 1), COLORS[u.team as usize]);
    }
    Ok(scene)
}

fn check_frame(visible: &[Marker], ids: &mut [u32], pixels: &[u8]) -> Result<(), String> {
    if ids.len() != visible.len() {
        return Err(format!("battle visible count: GPU {}, CPU {}", ids.len(), visible.len()));
    }
    if pixels.len() != SIDE * SIDE * 4 {
        return Err(format!("unexpected battle readback size: {} bytes", pixels.len()));
    }
    ids.sort_unstable();
    let mut coverage = vec![0_u8; SIDE * SIDE];
    for (&id, marker) in ids.iter().zip(visible) {
        if id != marker.slot {
            return Err(format!("battle visible slot: GPU {id}, CPU {}", marker.slot));
        }
        let x = marker.pos.x as usize * SIDE / SIZE as usize;
        let y = marker.pos.y as usize * SIDE / SIZE as usize;
        coverage[y * SIDE + x] |= 1 << marker.team;
    }
    // Atomic compaction is unordered. Only teams present at this pixel can win.
    for (i, (&rgba, teams)) in pixels.as_chunks::<4>().0.iter().zip(coverage).enumerate() {
        let valid = (teams == 0 && rgba == [0; 4])
            || (teams & 1 != 0 && rgba == COLORS[0])
            || (teams & 2 != 0 && rgba == COLORS[1]);
        if !valid {
            return Err(format!("battle pixel ({}, {}): GPU {rgba:?}, CPU team mask {teams}", i % SIDE, i / SIDE));
        }
    }
    Ok(())
}

pub struct View<'a> {
    gpu: &'a Headless,
    renderer: IndirectRenderer<'a>,
    slots: Vec<RectInstance>,
    visible: Vec<Marker>,
    completed: bool,
}

impl<'a> View<'a> {
    pub fn new(gpu: &'a Headless, capacity: usize) -> Result<Self, String> {
        let info = gpu.device.adapter_info();
        if !matches!(info.device_type, wgpu::DeviceType::IntegratedGpu | wgpu::DeviceType::DiscreteGpu) {
            return Err(format!("battle view requires a hardware GPU, got {} ({:?})", info.name, info.device_type));
        }
        Ok(Self {
            gpu,
            renderer: IndirectRenderer::new(gpu, FRAME, capacity)?,
            slots: vec![HIDDEN; capacity],
            visible: Vec::with_capacity(capacity),
            completed: false,
        })
    }

    /// Submit one frame per fixed simulation step and wait without mapping buffers.
    pub fn draw(&mut self, battle: &Battle) -> Result<(), String> {
        self.completed = false;
        let scene = pack(battle.units(), &battle.fog, &mut self.slots, &mut self.visible)?;
        self.renderer.upload(scene)?;
        let submission = self.renderer.draw([0; 2])?;
        let wait = wgpu::PollType::Wait { submission_index: Some(submission), timeout: Some(Duration::from_secs(30)) };
        let status = self.gpu.device.poll(wait).map_err(|e| format!("battle draw: {e}"))?;
        if !status.wait_finished() {
            return Err("battle submission did not finish".into());
        }
        self.completed = true;
        Ok(())
    }

    pub fn verify(&mut self) -> Result<usize, String> {
        if !self.completed {
            return Err("no completed battle frame".into());
        }
        let mut ids = self.renderer.read_visible()?;
        let pixels = headless::read(&self.gpu.device, &self.gpu.queue, self.renderer.target(), FRAME)?;
        check_frame(&self.visible, &mut ids, &pixels)?;
        // A visible slot may share a pixel with many others, particularly
        // under sustained reinforcement. Report both counts outside timing.
        let occupied = pixels.as_chunks::<4>().0.iter().filter(|rgba| rgba[3] != 0).count();
        eprintln!("verified_markers={} occupied_pixels={occupied}", ids.len());
        Ok(ids.len())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use simivo::gpu::visible_indices;

    #[test]
    fn hidden_and_dead_slots_do_not_renumber_visible_units() {
        let ally = Unit { hp: 100, pos: Pos::new(SIZE - 1, SIZE - 1), ..Unit::default() };
        let enemy = Unit { team: 1, ..ally };
        let units = [ally, Unit { hp: 0, ..ally }, Unit { pos: Pos::new(0, 0), ..enemy }, enemy];
        let mut fog = Fog::new();
        fog.update(&units, 1);
        let mut slots = [RectInstance::new([0; 2], [1; 2], COLORS[0]); 4];
        let mut visible = Vec::new();
        let scene = pack(&units, &fog, &mut slots, &mut visible).unwrap();
        assert_eq!(visible_indices(scene, [0; 2], FRAME).unwrap(), [0, 3]);
        assert_eq!(scene[0].min, [639, 639]);
        assert_eq!(scene[0].rgba, COLORS[0]);
        assert_eq!(scene[3].rgba, COLORS[1]);
        assert_eq!(visible.iter().map(|m| m.slot).collect::<Vec<_>>(), [0, 3]);
        let empty = pack(&[], &fog, &mut slots, &mut visible).unwrap();
        assert!(empty.is_empty() && visible.is_empty());
        assert!(pack(&units, &fog, &mut slots[..3], &mut visible).is_err());
    }

    #[test]
    fn overlap_allows_either_team_but_never_missing_ids_or_stray_pixels() {
        let pos = Pos::new(0, 0);
        let markers = [Marker { slot: 1, pos, team: 0 }, Marker { slot: 3, pos, team: 1 }];
        let mut pixels = vec![0; SIDE * SIDE * 4];
        assert!(check_frame(&markers, &mut [1, 3], &pixels).is_err());
        for color in COLORS {
            pixels[..4].copy_from_slice(&color);
            check_frame(&markers, &mut [3, 1], &pixels).unwrap();
        }
        assert!(check_frame(&markers[..1], &mut [1], &pixels).is_err());
        assert!(check_frame(&markers, &mut [1, 1], &pixels).is_err());
        assert!(check_frame(&markers, &mut [1], &pixels).is_err());
        pixels[4] = 255;
        assert!(check_frame(&markers, &mut [1, 3], &pixels).is_err());
    }
}
