//! Reproducible TRNG register model. ENT0..15 expose a block of 512 bits.
//! Leaving program mode makes a block ready. Reading ENT15 releases the
//! entire block. The synthetic stream is unsuitable for generating keys.

use crate::peripheral::{Block, Lines, class, load_words, merge, save_words};
use alloc::sync::Arc;
use rsemu_core::device::{DeviceClass, Export, ExportId, PropertySpec, ResetKind};
use rsemu_core::entropy::EntropyMeter;
use rsemu_core::error::Result;
use rsemu_core::machine::realize::BindCtx;
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::rand::{Stream, derive_seed};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{LockRank, Mutex};

const PROGRAM: u32 = 1 << 16;
const VALID: u32 = 1 << 10;

#[derive(Debug)]
struct State {
    regs: [u32; 16],
    entropy: [u32; 16],
    stream: Stream,
    unread: u64,
    ctrl: u32,
    mask: u32,
}

impl State {
    fn new(seed: u64) -> Self {
        let mut regs = [0; 16];
        regs[0] = PROGRAM | 0x2000;
        Self {
            regs,
            entropy: [0; 16],
            stream: Stream::new(seed),
            unread: 0,
            ctrl: 0,
            mask: 0,
        }
    }
    fn next(&mut self) {
        for word in &mut self.entropy {
            *word = self.stream.next_u32();
        }
        self.unread = u64::MAX;
        self.regs[0] |= VALID;
    }
    fn status(&self) -> u32 {
        if self.regs[0] & VALID != 0 { 2 } else { 0 }
    }
}

#[derive(Debug)]
pub(crate) struct Trng {
    lines: Lines,
    state: Mutex<State>,
    seed: u64,
    meter: Arc<EntropyMeter>,
}

impl Block for Trng {
    const CLASS: &'static DeviceClass = &class::<Self>(
        "kinetis.trng",
        "K8x deterministic entropy blocks",
        &[PropertySpec {
            name: "seed",
            kind: ValueKind::Uint,
            required: false,
            summary: "replay seed for synthetic entropy",
        }],
    );
    const MAP: &'static [(&'static str, u32, u32)] = &[("regs", 0, 0xf8)];
    fn new(props: &Props) -> Result<Arc<Self>> {
        let mut r = props.reader();
        let seed = r.or("seed", 1u64)?;
        r.finish()?;
        Ok(Arc::new(Self {
            lines: Lines::default(),
            state: Mutex::with_rank(LockRank::DEVICE, State::new(seed)),
            seed,
            meter: Arc::new(EntropyMeter::new()),
        }))
    }
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        *self.state.lock() = State::new(derive_seed(self.seed, ctx.path()));
        Ok(())
    }
    fn export(&self, id: ExportId) -> Option<Export> {
        self.meter.answer(id)
    }
    fn lines(&self) -> &Lines {
        &self.lines
    }
    fn read(&self, off: u32, lanes: u32, debug: bool) -> u32 {
        let mut s = self.state.lock();
        match off {
            0..=0x3c => s.regs[off as usize / 4],
            0x40..=0x7c if s.regs[0] & VALID != 0 => {
                let i = (off as usize - 0x40) / 4;
                let data = s.entropy[i];
                if !debug {
                    let mut mask = 0u64;
                    for lane in 0..4 {
                        if lanes & (255 << (lane * 8)) != 0 {
                            mask |= 1 << (4 * i + lane);
                        }
                    }
                    let count = (s.unread & mask).count_ones();
                    self.meter.deliver(u64::from(count));
                    s.unread &= !mask;
                    if i == 15 {
                        s.next();
                    }
                }
                data
            }
            0xb4 => s.ctrl,
            0xb8 => s.mask,
            0xbc => s.status() & s.ctrl,
            _ => 0,
        }
    }
    fn write(&self, off: u32, v: u32, m: u32) {
        let mut s = self.state.lock();
        match off {
            0 => {
                let was = s.regs[0] & PROGRAM != 0;
                if v & 0x40 != 0 {
                    s.regs[1..].fill(0);
                }
                s.regs[0] = merge(s.regs[0], v, m & 0x1_00af);
                if s.regs[0] & PROGRAM != 0 {
                    s.regs[0] = (s.regs[0] & !VALID) | 0x2000;
                } else if was {
                    s.regs[0] &= !0x2000;
                    s.next();
                }
            }
            4..=0x38 if s.regs[0] & PROGRAM != 0 => {
                let i = off as usize / 4;
                s.regs[i] = merge(s.regs[i], v, m);
            }
            0xb4 => s.ctrl = merge(s.ctrl, v, m & 7),
            0xb8 => s.mask = merge(s.mask, v, m & 7),
            _ => {}
        }
    }
    fn refresh(&self) {
        let active = {
            let s = self.state.lock();
            s.status() & s.ctrl & s.mask != 0
        };
        self.lines.drive(active);
    }
    fn reset(&self, _: ResetKind) {
        let mut s = self.state.lock();
        *s = State::new(s.stream.seed());
    }
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.state.lock();
        save_words(w, &s.regs)?;
        save_words(w, &s.entropy)?;
        s.stream.save(w)?;
        w.write_u64(s.unread)?;
        w.write_u32(s.ctrl)?;
        w.write_u32(s.mask)
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = self.state.lock();
        load_words(r, &mut s.regs)?;
        load_words(r, &mut s.entropy)?;
        s.stream.load(r)?;
        s.unread = r.read_u64()?;
        s.ctrl = r.read_u32()?;
        s.mask = r.read_u32()?;
        Ok(())
    }
}
