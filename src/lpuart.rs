//! Byte-oriented LPUART. TX completes at the DATA write. RX is sampled
//! on guest accesses and scheduler ticks so an idle CPU can wake on RDRF.
//! LPUART0 and 1 have eight FIFO entries, the other instances one.

use crate::peripheral::{Block, Lines, class, load_words, merge, save_words};
use alloc::sync::Arc;
use rsemu_core::device::{DeviceClass, PropertySpec, ResetKind};
use rsemu_core::error::Result;
use rsemu_core::host::chardev::{CharDevice, CharPort, ports};
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{LockRank, Mutex};

const RE: u32 = 1 << 18;
const TE: u32 = 1 << 19;
const RDRF: u32 = 1 << 21;

#[derive(Debug, Default)]
struct State {
    regs: [u32; 8],
    rx: [u8; 8],
    count: usize,
}

impl State {
    fn reset() -> Self {
        let mut s = Self::default();
        s.regs[0] = 0x0f00_0004;
        s
    }

    fn status(&self) -> u32 {
        let watermark = ((self.regs[7] >> 16) & 255) as usize;
        self.regs[1] | 0xc0_0000 | if self.count > watermark { RDRF } else { 0 }
    }

    fn take(&mut self, peek: bool) -> u32 {
        if self.count == 0 {
            if !peek {
                self.regs[6] |= 1 << 16;
            }
            return 1 << 12;
        }
        let byte = self.rx[0];
        if !peek {
            self.rx.rotate_left(1);
            self.count -= 1;
            self.rx[self.count] = 0;
        }
        u32::from(byte)
    }
}

#[derive(Debug)]
pub(crate) struct Lpuart {
    lines: Lines,
    state: Mutex<State>,
    port: Arc<CharPort>,
    fifo: bool,
}

impl Lpuart {
    fn receive(&self) {
        let room = {
            let s = self.state.lock();
            if s.regs[2] & RE == 0 {
                return;
            }
            let capacity: usize = if self.fifo && s.regs[6] & 8 != 0 {
                8
            } else {
                1
            };
            capacity.saturating_sub(s.count)
        };
        if room == 0 {
            return;
        }
        let mut bytes = [0; 8];
        let n = self.port.read(&mut bytes[..room]);
        if n == 0 {
            return;
        }
        let mut s = self.state.lock();
        let at = s.count;
        let end = (at + n).min(8);
        s.rx[at..end].copy_from_slice(&bytes[..end - at]);
        s.count = end;
        s.regs[1] |= 1 << 30;
    }
}

impl Block for Lpuart {
    const POLL: bool = true;
    const CLASS: &'static DeviceClass = &class::<Self>(
        "kinetis.lpuart",
        "K8x low-power UART",
        &[
            PropertySpec {
                name: "port",
                kind: ValueKind::Str,
                required: false,
                summary: "host character port",
            },
            PropertySpec {
                name: "fifo",
                kind: ValueKind::Bool,
                required: false,
                summary: "eight-entry RX/TX FIFO hardware",
            },
        ],
    );
    const MAP: &'static [(&'static str, u32, u32)] = &[("regs", 0, 32)];
    fn new(props: &Props) -> Result<Arc<Self>> {
        let mut r = props.reader();
        let name = r.or_str("port", "console")?;
        let fifo = r.or("fifo", true)?;
        r.finish()?;
        Ok(Arc::new(Self {
            lines: Lines::default(),
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            port: ports::attach(props, name)?,
            fifo,
        }))
    }
    fn lines(&self) -> &Lines {
        &self.lines
    }
    fn read(&self, off: u32, m: u32, debug: bool) -> u32 {
        if !debug {
            self.receive();
        }
        let mut s = self.state.lock();
        let i = off as usize / 4;
        match off {
            4 => s.status(),
            12 => s.take(debug || m & 255 == 0),
            24 => {
                s.regs[6]
                    | if self.fifo { 0x22 } else { 0 }
                    | (1 << 23)
                    | (u32::from(s.count == 0) << 22)
            }
            28 => s.regs[7] | (s.count as u32) << 24,
            _ => s.regs[i],
        }
    }
    fn write(&self, off: u32, v: u32, m: u32) {
        let mut s = self.state.lock();
        let i = off as usize / 4;
        match off {
            4 => {
                s.regs[1] = merge(s.regs[1], v, m & 0x3e00_0000);
                s.regs[1] &= !(v & 0xc01f_c000);
            }
            12 if v & 0x1000 == 0 && m & 255 != 0 && s.regs[2] & TE != 0 => {
                if s.regs[2] & 0xa0 == 0x80 {
                    if s.regs[2] & RE != 0 {
                        let at = s.count;
                        if at < 8 && (at == 0 || self.fifo && s.regs[6] & 8 != 0) {
                            s.rx[at] = v as u8;
                            s.count += 1;
                        } else {
                            s.regs[1] |= 1 << 19;
                        }
                    }
                } else {
                    drop(s);
                    let _ = self.port.write_byte(v as u8);
                }
            }
            12 => {}
            24 => {
                if v & (1 << 14) != 0 {
                    s.count = 0;
                    s.rx = [0; 8];
                }
                s.regs[6] = merge(s.regs[6], v, m & if self.fifo { 0x1f88 } else { 0x1f00 });
                s.regs[6] &= !(v & 0x3_0000);
            }
            28 => s.regs[7] = merge(s.regs[7], v, m & if self.fifo { 0x0007_0007 } else { 0 }),
            _ => s.regs[i] = merge(s.regs[i], v, m),
        }
    }
    fn poll(&self) {
        self.receive();
        self.refresh();
    }
    fn refresh(&self) {
        let irq = {
            let s = self.state.lock();
            let status = s.status();
            (s.regs[2] & status & 0x00f0_0000) != 0
                || (s.regs[2] & (status << 8) & 0x0f00_0000) != 0
                || (s.regs[6] & (s.regs[6] >> 8) & 0x300) != 0
        };
        self.lines.drive(irq);
    }
    fn reset(&self, _: ResetKind) {
        *self.state.lock() = State::reset();
    }
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.state.lock();
        save_words(w, &s.regs)?;
        w.write_all(&s.rx)?;
        w.write_u8(s.count as u8)
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = self.state.lock();
        load_words(r, &mut s.regs)?;
        s.rx.copy_from_slice(r.take(8)?);
        s.count = usize::from(r.read_u8()?).min(8);
        Ok(())
    }
}
