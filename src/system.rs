//! K82 system integration. The MCG selections, FLL multiplier tables,
//! PLL bounds, SCGC fields and dividers follow the NXP register descriptions.
//! A selected crystal is stable immediately. The scheduler applies an exact
//! core clock ratio at its next boundary.

use crate::peripheral::{Block, Lines, class, load_words, merge, save_words};
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use rsemu_core::clock::{ClockControl, DomainId, Rational};
use rsemu_core::device::{DeviceClass, PropertySpec, ResetKind};
use rsemu_core::error::{Error, Result};
use rsemu_core::machine::realize::BindCtx;
use rsemu_core::machine::validate::{ClassSchema, PortDir, port_index};
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{LockRank, Mutex};
use rsemu_core::wire::{Level, WireSource};

const RESET_HZ: u64 = 32_768 * 640;
const GATES: usize = 14;

#[derive(Debug, Clone, Copy)]
struct State {
    options: [u32; 2],
    sim: [u32; 27],
    mcg: [u32; 4],
    osc: u32,
    pmc: [u32; 3],
    smc: u32,
    pmprot_written: bool,
    wdog: [u32; 6],
    unlock: u8,
}

impl Default for State {
    fn default() -> Self {
        let mut sim = [0; 27];
        sim[0x24 / 4] = 0x8200_0008; // K8x, subfamily 2, 100 pins
        sim[0x3c / 4] = 1; // SCGC6.FTF
        sim[0x44 / 4] = 0x0001_0000;
        sim[0x4c / 4] = 9 << 24; // 256 KiB P-Flash
        sim[0x50 / 4] = 0x2000_0000; // MAXADDR0 in units of 8 KiB
        Self {
            options: [0x8000_b000, 0],
            sim,
            mcg: [4, 0, 2, 0],
            osc: 0,
            pmc: [0x0004_1010, 0, 0],
            smc: 1 << 24,
            pmprot_written: false,
            wdog: [0x01d3, 0x0400_0000, 0, 0, 0, 0],
            unlock: 0,
        }
    }
}

impl State {
    fn clock(&self, crystal: u64) -> (Rational, u32) {
        let [c1, c2, _, c4] = self.mcg[0].to_le_bytes();
        let [c5, c6, _, _] = self.mcg[1].to_le_bytes();
        let oscsel = self.mcg[3] & 3;
        let external = match oscsel {
            1 => 32_768,
            2 => 48_000_000,
            _ => crystal,
        };
        let fast = c2 & 1 != 0;
        let irc = if fast {
            4_000_000 >> ((self.mcg[2] >> 1) & 7)
        } else {
            32_768
        };
        let internal = c1 & 4 != 0;
        let pll = c6 & 0x40 != 0;
        let prdiv = u64::from(c5 & 7) + 1;
        let locked = (pll || c5 & 0x40 != 0)
            && prdiv <= 7
            && (8_000_000 * prdiv..=16_000_000 * prdiv).contains(&external);
        let clks = match c1 >> 6 {
            0 if pll => 3,
            3 => 0,
            n => n,
        };
        let status = u32::from(fast)
            | (u32::from(c2 & 4 != 0) << 1)
            | (u32::from(clks) << 2)
            | (u32::from(internal) << 4)
            | (u32::from(pll) << 5)
            | (u32::from(locked) << 6);
        let (num, den) = match clks {
            1 => (irc, 1),
            2 => (external, 1),
            3 if locked => (external * (16 + u64::from(c6 & 31)), 2 * prdiv),
            3 => (external, 1),
            _ => {
                let range = usize::from((c4 >> 5) & 3);
                let mult = if c4 & 0x80 != 0 {
                    [732, 1464, 2197, 2929][range]
                } else {
                    640 * (1 + range as u64)
                };
                let frdiv = usize::from((c1 >> 3) & 7);
                let divisor = if c2 & 0x30 != 0 && oscsel != 1 {
                    [32, 64, 128, 256, 512, 1024, 1280, 1536][frdiv]
                } else {
                    1 << frdiv
                };
                if internal {
                    (32_768 * mult, 1)
                } else {
                    (external * mult, divisor)
                }
            }
        };
        let divider = u64::from(self.sim[0x44 / 4] >> 28) + 1;
        (
            Rational::new(num, den * divider * RESET_HZ).expect("bounded K82 divisors"),
            status,
        )
    }

    fn gates(&self) -> u32 {
        // gate0..4 PORTA..E, 5..9 LPUART0..4, 10 FTFA, 11 TRNG,
        // 12 USB0, 13 LTC. GPIO itself has a separate always-on path.
        let scgc2 = self.sim[0x2c / 4];
        let mut mask = (self.sim[0x38 / 4] >> 9) & 31;
        if self.sim[1] & (3 << 26) != 0 {
            mask |= ((scgc2 >> 4) & 15) << 5 | ((scgc2 >> 22) & 1) << 9;
        }
        mask | ((self.sim[0x3c / 4] & 1) << 10)
            | ((self.sim[0x30 / 4] & 1) << 11)
            | (((self.sim[0x34 / 4] >> 18) & 1) << 12)
            | (((scgc2 >> 17) & 1) << 13)
    }

    fn write(&mut self, off: u32, v: u32, m: u32) {
        let i = (off as usize & 0xff) / 4;
        match off {
            0 => self.options[0] = merge(self.options[0], v, m & 0xe00c_0000),
            4 => self.options[1] = merge(self.options[1], v, m & 0x0700_0000),
            0x1004..=0x1020 | 0x1028..=0x1048 | 0x1064..=0x1068 => {
                self.sim[i] = merge(self.sim[i], v, m)
            }
            0x2000..=0x200c => {
                let mask = match i {
                    1 => 0x0000_ffff,
                    2 => 0xffff_005e,
                    _ => u32::MAX,
                };
                self.mcg[i] = merge(self.mcg[i], v, m & mask);
            }
            0x3000 => self.osc = merge(self.osc, v, m & 0xff),
            0x4000..=0x4008 => {
                self.pmc[i] = merge(self.pmc[i], v, m & [0x000b_6763, 0, 0x0f00_0000][i])
            }
            0x5000 => {
                let writable = if self.pmprot_written {
                    0x00ff_6700
                } else {
                    0x00ff_67aa
                };
                self.pmprot_written |= m & 255 != 0;
                self.smc = merge(self.smc, v, m & writable);
                let mode = match (self.smc >> 13) & 3 {
                    2 if self.smc & 0x20 != 0 => 4,   // VLPR
                    3 if self.smc & 0x80 != 0 => 128, // HSRUN
                    _ => 1,
                };
                self.smc = self.smc & 0x00ff_ffff | mode << 24;
            }
            // The watchdog configuration window opens on the two halfword
            // unlock writes. No watchdog timeout source is connected.
            0x700c if m >> 16 != 0 && self.wdog[0] & 0x10 != 0 => {
                self.unlock = match (self.unlock, v >> 16) {
                    (_, 0xc520) => 1,
                    (1, 0xd928) => 2,
                    _ => 0,
                };
            }
            0x7000..=0x7008 | 0x7014 if self.unlock == 2 => {
                self.wdog[i] = merge(self.wdog[i], v, m);
                if i == 0 {
                    self.unlock = 0;
                }
            }
            _ => {}
        }
    }
}

#[derive(Debug, Default)]
struct Output {
    clock: Option<Arc<ClockControl>>,
    domain: Option<DomainId>,
    ratio: Option<Rational>,
    gates: Option<u32>,
    pins: [Option<WireSource>; GATES],
}

#[derive(Debug)]
pub(crate) struct System {
    state: Mutex<State>,
    lines: Lines,
    output: Mutex<Output>,
    crystal: u64,
    cpu_clock: Option<String>,
}

impl Block for System {
    const CLASS: &'static DeviceClass = &class::<Self>(
        "kinetis.system",
        "K8x MCG, SIM, power modes and clock gates",
        &[
            PropertySpec {
                name: "crystal-hz",
                kind: ValueKind::Uint,
                required: false,
                summary: "external MCG reference in hertz",
            },
            PropertySpec {
                name: "cpu-clock",
                kind: ValueKind::Str,
                required: false,
                summary: "CPU clock object derived from the reset frequency",
            },
        ],
    );
    const MAP: &'static [(&'static str, u32, u32)] = &[
        ("sim", 0, 0x106c),
        ("mcg", 0x2000, 16),
        ("osc", 0x3000, 4),
        ("pmc", 0x4000, 12),
        ("smc", 0x5000, 4),
        ("rcm", 0x6000, 12),
        ("wdog", 0x7000, 24),
    ];

    fn new(props: &Props) -> Result<Arc<Self>> {
        let mut r = props.reader();
        let crystal = r.or_range("crystal-hz", 12_000_000u64, 1..=50_000_000)?;
        let cpu_clock = r.optional_str("cpu-clock")?.map(ToString::to_string);
        r.finish()?;
        Ok(Arc::new(Self {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            lines: Lines::default(),
            output: Mutex::with_rank(LockRank::LEAF, Output::default()),
            crystal,
            cpu_clock,
        }))
    }
    fn lines(&self) -> &Lines {
        &self.lines
    }
    fn schema(s: ClassSchema) -> ClassSchema {
        s.port_bank("gate", PortDir::Out, GATES as u32)
    }
    fn output(&self, port: &str, src: WireSource) -> bool {
        let Some(n) = port_index(port, "gate", GATES as u32) else {
            return false;
        };
        let mut o = self.output.lock();
        o.pins[n as usize] = Some(src);
        o.gates = None;
        true
    }
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if let Some(name) = &self.cpu_clock {
            let d = ctx
                .peer(name)?
                .domain()
                .ok_or_else(|| Error::Property("cpu-clock requires a clock domain".into()))?;
            self.output.lock().domain = Some(d);
        }
        Ok(())
    }
    fn clock(&self, control: Arc<ClockControl>) {
        self.output.lock().clock = Some(control);
        self.refresh();
    }
    fn read(&self, off: u32, _: u32, _: bool) -> u32 {
        let i = (off as usize & 0xff) / 4;
        let s = self.state.lock();
        match off {
            0 | 4 => s.options[i],
            0x1000..=0x1068 => s.sim[i],
            0x2004 => s.mcg[1] | s.clock(self.crystal).1 << 16,
            0x2000..=0x200c => s.mcg[i],
            0x3000 => s.osc,
            0x4000..=0x4008 => s.pmc[i],
            0x5000 => s.smc,
            0x6000 | 0x6008 => 0x82, // POR and LVD
            0x7000..=0x7014 => s.wdog[i],
            _ => 0,
        }
    }
    fn write(&self, off: u32, v: u32, m: u32) {
        self.state.lock().write(off, v, m);
    }
    fn refresh(&self) {
        let state = *self.state.lock();
        let ratio = state.clock(self.crystal).0;
        let mask = state.gates();
        let mut out = self.output.lock();
        let request = if out.ratio != Some(ratio) {
            let target = out.clock.clone().zip(out.domain);
            if target.is_some() {
                out.ratio = Some(ratio);
            }
            target
        } else {
            None
        };
        let changed = out.gates != Some(mask);
        out.gates = Some(mask);
        let pins = changed.then(|| out.pins.clone());
        drop(out);
        if let Some((clock, domain)) = request {
            clock.request_ratio(domain, ratio);
        }
        let Some(pins) = pins else { return };
        for (i, p) in pins.iter().enumerate() {
            if let Some(pin) = p {
                pin.set(Level::from_bool(mask & (1 << i) != 0));
            }
        }
    }
    fn reset(&self, _: ResetKind) {
        *self.state.lock() = State::default();
        self.output.lock().gates = None;
    }
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        save_words(w, &s.options)?;
        save_words(w, &s.sim)?;
        save_words(w, &s.mcg)?;
        w.write_u32(s.osc)?;
        save_words(w, &s.pmc)?;
        w.write_u32(s.smc)?;
        w.write_u8(u8::from(s.pmprot_written))?;
        save_words(w, &s.wdog)?;
        w.write_u8(s.unlock)
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::default();
        load_words(r, &mut s.options)?;
        load_words(r, &mut s.sim)?;
        load_words(r, &mut s.mcg)?;
        s.osc = r.read_u32()?;
        load_words(r, &mut s.pmc)?;
        s.smc = r.read_u32()?;
        s.pmprot_written = r.read_u8()? != 0;
        load_words(r, &mut s.wdog)?;
        s.unlock = r.read_u8()?;
        *self.state.lock() = s;
        let mut out = self.output.lock();
        out.gates = None;
        out.ratio = None;
        Ok(())
    }
}
