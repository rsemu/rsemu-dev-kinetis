//! Kinetis USB FS in device mode. NXP AN12597 §4.1 and AN3492 describe
//! the 512-byte buffer descriptor table, ownership and alternating banks.
//! The host drives transactions through the rsemu USB bus. All DMA runs
//! without the register lock. Only internal SRAM can hold writable buffers.

use crate::peripheral::{Block, Lines, class};
use alloc::sync::{Arc, Weak};
use rsemu_bus::usb::{
    Completion, DeviceAddress, SetupPacket, Speed, Status, UsbBus, UsbDevice, buses,
};
use rsemu_core::device::{DeviceClass, PropertySpec, ResetKind};
use rsemu_core::error::{Error, Result};
use rsemu_core::machine::realize::BindCtx;
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::space::{AddressSpace, MemAttrs, RequesterId};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use rsemu_core::value::Width;

const ISTAT: usize = 0x80 / 4;
const INTEN: usize = 0x84 / 4;
const ERRSTAT: usize = 0x88 / 4;
const ERREN: usize = 0x8c / 4;
const STAT: usize = 0x90 / 4;
const CTL: usize = 0x94 / 4;
const ADDR: usize = 0x98 / 4;
const ENDPT: usize = 0xc0 / 4;
const CONTROL: usize = 0x108 / 4;
const TOKEN_DONE: u8 = 8;
const BUSY: u8 = 32;
const OWN: u32 = 128;
const REGS: usize = 0x160 / 4;

#[derive(Debug)]
struct State {
    regs: [u8; REGS],
    odd: u32,
    tokens: [u8; 4],
    count: usize,
}

impl Default for State {
    fn default() -> Self {
        let mut regs = [0; REGS];
        regs[0] = 4;
        regs[1] = !regs[0] & 0x3f;
        regs[2] = 0x33;
        Self {
            regs,
            odd: 0,
            tokens: [0; 4],
            count: 0,
        }
    }
}

impl State {
    fn enabled(&self) -> bool {
        self.regs[CTL] & 9 == 1 && self.regs[CONTROL] & 16 != 0
    }
    fn flags(&self) -> u8 {
        let token = if self.count > 0 { TOKEN_DONE } else { 0 };
        let error = if self.regs[ERRSTAT] & self.regs[ERREN] != 0 {
            2
        } else {
            0
        };
        self.regs[ISTAT] | token | error
    }
    fn page(&self) -> u64 {
        (u64::from(self.regs[0x9c / 4] & 0xfe) << 8)
            | (u64::from(self.regs[0xb0 / 4]) << 16)
            | (u64::from(self.regs[0xb4 / 4]) << 24)
    }
    fn clear(&mut self, v: u8) {
        self.regs[ISTAT] &= !v;
        if self.count > 0 && v & TOKEN_DONE != 0 {
            self.count -= 1;
            self.tokens.rotate_left(1);
            self.tokens[self.count] = 0;
        }
    }
}

#[derive(Debug)]
pub(crate) struct Usb {
    lines: Lines,
    state: Mutex<State>,
    bus: Arc<UsbBus>,
    port: u8,
    attached: AtomicBool,
    gadget: Arc<Gadget>,
    dma: Mutex<Option<(Weak<AddressSpace>, RequesterId)>>,
}

#[derive(Debug)]
struct Gadget(Weak<Usb>);

enum Packet<'a> {
    Setup(&'a [u8; 8]),
    Out(&'a [u8]),
    In(&'a mut [u8]),
}

impl Usb {
    fn fail(&self, flag: u8, peek: bool) -> Completion {
        if !peek {
            self.state.lock().regs[ERRSTAT] |= flag;
            self.refresh();
        }
        Completion::nak()
    }

    fn packet(&self, ep: u8, packet: Packet<'_>, peek: bool) -> Completion {
        if ep >= 16 {
            return Completion::stall();
        }
        let setup = matches!(packet, Packet::Setup(_));
        let transmit = matches!(packet, Packet::In(_));
        let channel = 2 * ep + u8::from(transmit);
        let (at, odd) = {
            let s = self.state.lock();
            if !s.enabled() || !self.lines.enabled() {
                return Completion::absent();
            }
            let cfg = s.regs[ENDPT + usize::from(ep)];
            if cfg & 2 != 0 && !setup {
                return Completion::stall();
            }
            let enable = if transmit { 4 } else { 8 };
            if cfg & enable == 0 || s.regs[CTL] & BUSY != 0 || s.count == 4 {
                return Completion::nak();
            }
            let odd = (s.odd >> channel) & 1;
            (s.page() + u64::from(channel) * 16 + u64::from(odd) * 8, odd)
        };
        let Some((space, requester)) = self.dma.lock().clone() else {
            return Completion::absent();
        };
        let Some(space) = space.upgrade() else {
            return Completion::absent();
        };
        let attrs = MemAttrs::DEFAULT.with_requester(requester);
        if !in_sram(at, 8) {
            return self.fail(32, peek);
        }
        let Ok(descriptor) = space.read(at, Width::U32, attrs) else {
            return self.fail(32, peek);
        };
        let bd = descriptor as u32;
        if bd & OWN == 0 {
            return Completion::nak();
        }
        if bd & 4 != 0 && !setup {
            if !peek {
                self.state.lock().regs[ISTAT] |= 128;
                self.refresh();
            }
            return Completion::stall();
        }
        let Ok(buffer) = space.read(at + 4, Width::U32, attrs) else {
            return self.fail(32, peek);
        };
        let capacity = ((bd >> 16) & 1023) as usize;
        let (length, pid) = match packet {
            Packet::Setup(bytes) => (bytes.len(), 13),
            Packet::Out(bytes) => (bytes.len(), 1),
            Packet::In(_) => (capacity, 9),
        };
        if length > capacity {
            return self.fail(128, peek);
        }
        if length > 0 && !(in_sram(buffer, length) || transmit && buffer + length as u64 <= 0x40000)
        {
            return self.fail(32, peek);
        }
        let result = match packet {
            Packet::Setup(bytes) => space.write_bytes(buffer, bytes, attrs),
            Packet::Out(bytes) => space.write_bytes(buffer, bytes, attrs),
            Packet::In(dst) => {
                if dst.len() < length {
                    return Completion {
                        status: Status::Babble,
                        len: 0,
                    };
                }
                space.read_bytes(buffer, &mut dst[..length], attrs)
            }
        };
        if result.is_err() {
            return self.fail(32, peek);
        }
        if !peek {
            let finished = (bd & 0x40) | (pid << 2) | (length as u32) << 16;
            if space
                .write(at, Width::U32, u64::from(finished), attrs)
                .is_err()
            {
                return self.fail(32, false);
            }
            let mut s = self.state.lock();
            let count = s.count;
            if count == 4 {
                return Completion::nak();
            }
            s.tokens[count] = ep << 4 | u8::from(transmit) << 3 | (odd as u8) << 2;
            s.count += 1;
            s.odd ^= 1 << channel;
            if setup {
                s.regs[CTL] |= BUSY;
                s.regs[ENDPT + usize::from(ep)] &= !2;
            }
            drop(s);
            self.refresh();
        }
        Completion::ack(length as u64)
    }
}

fn in_sram(at: u64, len: usize) -> bool {
    at >= 0x1fff_0000 && at + len as u64 <= 0x2003_0000
}

impl UsbDevice for Gadget {
    fn speed(&self) -> Speed {
        Speed::Full
    }
    fn address(&self) -> DeviceAddress {
        self.0.upgrade().map_or(DeviceAddress::DEFAULT, |d| {
            DeviceAddress(d.state.lock().regs[ADDR] & 127)
        })
    }
    fn bus_reset(&self) {
        if let Some(d) = self.0.upgrade() {
            let mut s = d.state.lock();
            s.regs[ADDR] = 0;
            s.regs[CTL] &= !BUSY;
            s.regs[ISTAT] = 1;
            s.regs[ERRSTAT] = 0;
            s.odd = 0;
            s.count = 0;
            s.tokens.fill(0);
            drop(s);
            d.refresh();
        }
    }
    fn start_of_frame(&self, frame: u16) {
        if let Some(d) = self.0.upgrade() {
            let mut s = d.state.lock();
            s.regs[0xa0 / 4] = frame as u8;
            s.regs[0xa4 / 4] = (frame >> 8) as u8 & 7;
            s.regs[ISTAT] |= 4;
            drop(s);
            d.refresh();
        }
    }
    fn resume(&self) {
        if let Some(d) = self.0.upgrade() {
            d.state.lock().regs[ISTAT] |= 32;
            d.refresh();
        }
    }
    fn setup(&self, endpoint: u8, packet: SetupPacket) -> Status {
        self.0.upgrade().map_or(Status::NoDevice, |d| {
            d.packet(endpoint, Packet::Setup(&packet.encode()), false)
                .status
        })
    }
    fn transfer_in(&self, ep: u8, dst: &mut [u8]) -> Completion {
        self.0
            .upgrade()
            .map_or_else(Completion::absent, |d| d.packet(ep, Packet::In(dst), false))
    }
    fn peek_in(&self, ep: u8, dst: &mut [u8]) -> Completion {
        self.0
            .upgrade()
            .map_or_else(Completion::absent, |d| d.packet(ep, Packet::In(dst), true))
    }
    fn transfer_out(&self, ep: u8, src: &[u8]) -> Completion {
        self.0.upgrade().map_or_else(Completion::absent, |d| {
            d.packet(ep, Packet::Out(src), false)
        })
    }
}

impl Block for Usb {
    const CLASS: &'static DeviceClass = &class::<Self>(
        "kinetis.usbfs",
        "K8x full-speed USB device",
        &[
            PropertySpec {
                name: "bus",
                kind: ValueKind::Str,
                required: false,
                summary: "USB fabric",
            },
            PropertySpec {
                name: "port",
                kind: ValueKind::Uint,
                required: false,
                summary: "zero-based USB port",
            },
        ],
    );
    const MAP: &'static [(&'static str, u32, u32)] = &[("regs", 0, 0x160)];
    fn new(props: &Props) -> Result<Arc<Self>> {
        let mut r = props.reader();
        let port = r.or_range("port", 0u64, 0..=31)? as u8;
        let name = r.or_str("bus", "usb")?;
        r.finish()?;
        let bus = buses::attach(props, name, port + 1)?;
        Ok(Arc::new_cyclic(|weak| Self {
            lines: Lines::default(),
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            bus,
            port,
            attached: AtomicBool::new(false),
            gadget: Arc::new(Gadget(weak.clone())),
            dma: Mutex::with_rank(LockRank::LEAF, None),
        }))
    }
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = ctx
            .space()
            .ok_or_else(|| Error::Property("USB FS requires a DMA address space".into()))?;
        *self.dma.lock() = Some((Arc::downgrade(space), ctx.requester()));
        Ok(())
    }
    fn lines(&self) -> &Lines {
        &self.lines
    }
    fn read(&self, off: u32, _: u32, _: bool) -> u32 {
        let s = self.state.lock();
        u32::from(match off as usize / 4 {
            ISTAT => s.flags(),
            STAT => s.tokens[0],
            i => s.regs[i],
        })
    }
    fn write(&self, off: u32, v: u32, m: u32) {
        if m & 255 == 0 {
            return;
        }
        let v = v as u8;
        let i = off as usize / 4;
        let mut s = self.state.lock();
        match off {
            0..=12 | 0x18 | 0x90 | 0xa0 | 0xa4 | 0x104 => {}
            0x10 | 0x88 | 0x15c => s.regs[i] &= !v,
            0x80 => s.clear(v),
            0x94 => {
                if v & 2 != 0 {
                    s.odd = 0;
                }
                s.regs[i] = (v & 0x1f) | (v & s.regs[i] & BUSY);
            }
            0x9c => s.regs[i] = v & 0xfe,
            0x10c if v & 0x80 != 0 => *s = State::default(),
            0x14
            | 0x1c
            | 0x84
            | 0x8c
            | 0x98
            | 0xac
            | 0xb0
            | 0xb4
            | 0xc0..=0x100
            | 0x108
            | 0x10c
            | 0x114
            | 0x12c
            | 0x140
            | 0x144
            | 0x154 => s.regs[i] = v,
            _ => {}
        }
    }
    fn refresh(&self) {
        let (want, irq) = {
            let s = self.state.lock();
            (
                self.lines.enabled() && s.enabled(),
                s.flags() & s.regs[INTEN] != 0,
            )
        };
        self.lines.drive(irq);
        if self.attached.swap(want, Ordering::Relaxed) != want {
            if want {
                if self.bus.attach(self.port, self.gadget.clone()).is_err() {
                    self.attached.store(false, Ordering::Relaxed);
                }
            } else {
                self.bus.detach(self.port);
            }
        }
    }
    fn reset(&self, _: ResetKind) {
        *self.state.lock() = State::default();
    }
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.state.lock();
        w.write_all(&s.regs)?;
        w.write_u32(s.odd)?;
        w.write_all(&s.tokens)?;
        w.write_u8(s.count as u8)
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::default();
        s.regs.copy_from_slice(r.take(REGS)?);
        s.odd = r.read_u32()?;
        s.tokens.copy_from_slice(r.take(4)?);
        s.count = usize::from(r.read_u8()?);
        if s.count > 4 {
            return Err(Error::State("USB FS status FIFO overrun".into()));
        }
        *self.state.lock() = s;
        Ok(())
    }
}
