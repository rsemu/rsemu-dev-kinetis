//! One 32-pad PORT and GPIO pair. PCR selects the digital function,
//! input pull, open drain, lock and interrupt mode. Outputs drive wires
//! after dropping the register lock, including loopback connections.

use crate::peripheral::{Block, Lines, class, load_words, merge, save_words};
use alloc::sync::Arc;
use rsemu_core::device::{DeviceClass, ResetKind};
use rsemu_core::error::Result;
use rsemu_core::machine::validate::{ClassSchema, PortDir, port_index};
use rsemu_core::props::Props;
use rsemu_core::state::{ChunkReader, ChunkWriter};
use rsemu_core::sync::{LockRank, Mutex};
use rsemu_core::wire::{Drive, Level, WireSource};

#[derive(Debug, Default, Clone, Copy)]
struct State {
    pcr: [u32; 32],
    filter: [u32; 3],
    pdor: u32,
    pddr: u32,
    pdir: u32,
    inputs: u32,
    wired: u32,
    flags: u32,
}

impl State {
    fn drive(&self, i: usize) -> Drive {
        let reg = self.pcr[i];
        let bit = 1 << i;
        if reg & 0x700 == 0x100 && self.pddr & bit != 0 {
            if self.pdor & bit == 0 {
                return Drive::Low;
            }
            if reg & 0x20 == 0 {
                return Drive::High;
            }
        }
        if reg & 2 != 0 {
            Drive::weak(Level::from_bool(reg & 1 != 0))
        } else {
            Drive::HiZ
        }
    }

    fn sample(&mut self) {
        let old = self.pdir;
        self.pdir = 0;
        for (i, reg) in self.pcr.iter().enumerate() {
            if reg & 0x700 == 0 {
                continue;
            }
            let bit = 1 << i;
            let high = if self.wired & bit != 0 {
                self.inputs & bit != 0
            } else {
                matches!(self.drive(i), Drive::High | Drive::WeakHigh)
            };
            if high {
                self.pdir |= bit;
            }
            let was = old & bit != 0;
            let fire = match (reg >> 16) & 15 {
                8 => !high,
                9 => !was && high,
                10 => was && !high,
                11 => high != was,
                12 => high,
                _ => false,
            };
            if fire {
                self.flags |= bit;
            }
        }
    }

    fn configure(&mut self, i: usize, v: u32, m: u32) {
        if v & (1 << 24) != 0 {
            self.flags &= !(1 << i);
        }
        let mask = if self.pcr[i] & 0x8000 != 0 {
            0xf_0000
        } else {
            0xf_8777
        };
        self.pcr[i] = merge(self.pcr[i], v, m & mask);
    }
}

#[derive(Debug)]
pub(crate) struct Port {
    lines: Lines,
    state: Mutex<State>,
    pins: Mutex<[Option<WireSource>; 32]>,
}

impl Block for Port {
    const CLASS: &'static DeviceClass =
        &class::<Self>("kinetis.port", "K8x PORT and GPIO bank", &[]);
    const MAP: &'static [(&'static str, u32, u32)] = &[("port", 0, 0xcc), ("gpio", 0x100, 0x18)];
    fn new(props: &Props) -> Result<Arc<Self>> {
        props.reader().finish()?;
        Ok(Arc::new(Self {
            lines: Lines::default(),
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            pins: Mutex::with_rank(LockRank::LEAF, Default::default()),
        }))
    }
    fn lines(&self) -> &Lines {
        &self.lines
    }
    fn accessible(&self, off: u32) -> bool {
        off >= 0x100 || self.lines.enabled()
    }
    fn schema(s: ClassSchema) -> ClassSchema {
        s.port_bank("in", PortDir::In, 32)
            .port_bank("out", PortDir::Out, 32)
    }
    fn input_index(&self, port: &str) -> Option<u32> {
        let i = port_index(port, "in", 32)?;
        self.state.lock().wired |= 1 << i;
        Some(i)
    }
    fn input(&self, i: u32, level: Level) {
        let mut s = self.state.lock();
        s.inputs = merge(s.inputs, u32::from(level.is_high()) << i, 1 << i);
        s.sample();
    }
    fn output(&self, port: &str, src: WireSource) -> bool {
        let Some(i) = port_index(port, "out", 32) else {
            return false;
        };
        self.pins.lock()[i as usize] = Some(src);
        true
    }
    fn read(&self, off: u32, _: u32, _: bool) -> u32 {
        let s = self.state.lock();
        match off {
            0..=0x7c => s.pcr[off as usize / 4] | ((s.flags >> (off / 4)) & 1) << 24,
            0xa0 => s.flags,
            0xc0..=0xc8 => s.filter[(off as usize - 0xc0) / 4],
            0x100 => s.pdor,
            0x110 => s.pdir,
            0x114 => s.pddr,
            _ => 0,
        }
    }
    fn write(&self, off: u32, v: u32, m: u32) {
        let mut s = self.state.lock();
        match off {
            0..=0x7c => s.configure(off as usize / 4, v, m),
            0x80 | 0x84 => {
                let base = if off == 0x80 { 0 } else { 16 };
                for i in 0..16 {
                    if (v >> 16) & (1 << i) != 0 {
                        s.configure(base + i, v & 0xffff, 0xffff);
                    }
                }
            }
            0xa0 => s.flags &= !v,
            0xc0..=0xc8 => {
                let i = (off as usize - 0xc0) / 4;
                s.filter[i] = merge(s.filter[i], v, m & [u32::MAX, 1, 31][i]);
            }
            0x100 => s.pdor = merge(s.pdor, v, m),
            0x104 => s.pdor |= v,
            0x108 => s.pdor &= !v,
            0x10c => s.pdor ^= v,
            0x114 => s.pddr = merge(s.pddr, v, m),
            _ => {}
        }
        s.sample();
    }
    fn refresh(&self) {
        let s = *self.state.lock();
        self.lines.drive(s.flags != 0);
        let pins = self.pins.lock().clone();
        for (i, pin) in pins.iter().enumerate() {
            if let Some(pin) = pin {
                pin.drive(s.drive(i));
            }
        }
    }
    fn reset(&self, _: ResetKind) {
        let mut s = self.state.lock();
        *s = State {
            inputs: s.inputs,
            wired: s.wired,
            ..State::default()
        };
    }
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        save_words(w, &s.pcr)?;
        save_words(w, &s.filter)?;
        save_words(w, &[s.pdor, s.pddr, s.pdir, s.inputs, s.flags])
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = self.state.lock();
        load_words(r, &mut s.pcr)?;
        load_words(r, &mut s.filter)?;
        let mut words = [0; 5];
        load_words(r, &mut words)?;
        [s.pdor, s.pddr, s.pdir, s.inputs, s.flags] = words;
        Ok(())
    }
}
