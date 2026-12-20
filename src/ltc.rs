//! K82 LTC AES data path, using purecrypto's block ciphers. Register fields
//! are from MK82F25615.h. The ECB and CBC AAI values are NXP's mode constants
//! in fsl_ltc.h (MCUXpresso 8a289764, BSD-3-Clause). Byte swapping is applied
//! at the FIFO, key and context boundaries independently.
//!
//! Only full AES blocks are accepted. Unsupported operations set STA.EI
//! and ESTA. They never synthesize a result or set the completion bit.

use crate::peripheral::{Block, Lines, class, merge};
use alloc::collections::VecDeque;
use alloc::sync::Arc;
use purecrypto::cipher::{Aes128, Aes192, Aes256, BlockCipher};
use rsemu_core::device::{DeviceClass, ResetKind};
use rsemu_core::error::{Error, Result};
use rsemu_core::props::Props;
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{LockRank, Mutex};

const DONE: u32 = 1 << 16;
const ERROR: u32 = 1 << 20;
const AES: u32 = 0x10_0000;
const ECB: u32 = 0x200;
const CBC: u32 = 0x100;
const OUTPUT_WORDS: usize = 16;
const KEY_LOCK: u32 = 1 << 31;

struct State {
    mode: u32,
    control: u32,
    status: u32,
    error: u32,
    size: u32,
    remaining: u32,
    key: [u8; 32],
    context: [u8; 64],
    input: [u8; 16],
    used: usize,
    output: VecDeque<u32>,
}

impl Default for State {
    fn default() -> Self {
        Self {
            mode: 0,
            control: 0,
            status: 0,
            error: 0,
            size: 0,
            remaining: 0,
            key: [0; 32],
            context: [0; 64],
            input: [0; 16],
            used: 0,
            output: VecDeque::new(),
        }
    }
}

fn swap(v: u32, control: u32, bit: u32) -> u32 {
    if control & (1 << bit) != 0 {
        v.swap_bytes()
    } else {
        v
    }
}

fn word(bytes: &[u8], i: usize) -> u32 {
    u32::from_be_bytes(bytes[i..i + 4].try_into().expect("word in register array"))
}

impl State {
    fn fail(&mut self, reason: u32) {
        self.error = reason;
        self.status = ERROR;
        self.remaining = 0;
        self.used = 0;
    }
    fn check_mode(&mut self) {
        if self.mode & 0xff_0000 != AES {
            self.fail(15);
        } else if !matches!(self.mode & 0x1ff0, ECB | CBC) || self.mode & 2 != 0 {
            self.fail(0x101);
        }
    }

    fn push(&mut self, data: u32) {
        if self.status & ERROR != 0 {
            return;
        }
        self.check_mode();
        if self.status & ERROR != 0 {
            return;
        }
        if self.remaining == 0 || self.output.len() + 4 > OUTPUT_WORDS {
            self.fail(0x106);
            return;
        }
        let bytes = swap(data, self.control, 16).to_be_bytes();
        self.input[self.used..self.used + 4].copy_from_slice(&bytes);
        self.used += 4;
        if self.used < 16 {
            return;
        }
        self.used = 0;
        let enc = self.mode & 1 != 0;
        let cbc = self.mode & 0x1ff0 == CBC;
        let mut block = self.input;
        if cbc && enc {
            for (b, iv) in block.iter_mut().zip(&self.context) {
                *b ^= *iv;
            }
        }
        macro_rules! crypt {
            ($kind:ty,$len:literal) => {{
                let key: [u8; $len] = self.key[..$len].try_into().expect("validated key size");
                let cipher = <$kind>::new(&key);
                if enc {
                    cipher.encrypt_block(&mut block);
                } else {
                    cipher.decrypt_block(&mut block);
                }
            }};
        }
        match self.size {
            16 => crypt!(Aes128, 16),
            24 => crypt!(Aes192, 24),
            32 => crypt!(Aes256, 32),
            _ => {
                self.fail(0x103);
                return;
            }
        }
        if cbc {
            if enc {
                self.context[..16].copy_from_slice(&block);
            } else {
                for (b, iv) in block.iter_mut().zip(&self.context) {
                    *b ^= *iv;
                }
                self.context[..16].copy_from_slice(&self.input);
            }
        }
        for i in (0..16).step_by(4) {
            self.output.push_back(word(&block, i));
        }
        self.remaining -= 16;
        if self.remaining == 0 {
            self.status |= DONE;
        }
    }

    fn clear(&mut self, v: u32) {
        if v & 1 != 0 {
            self.mode = 0;
        }
        if v & 4 != 0 {
            self.remaining = 0;
        }
        if v & 32 != 0 {
            self.context.fill(0);
        }
        if v & 64 != 0 {
            self.key.fill(0);
            self.size = 0;
            self.control &= !KEY_LOCK;
        }
        if v & (1 << 30) != 0 {
            self.output.clear();
        }
        if v & (1 << 31) != 0 {
            self.used = 0;
            self.input.fill(0);
        }
    }
}

pub(crate) struct Ltc {
    lines: Lines,
    state: Mutex<State>,
}

impl core::fmt::Debug for Ltc {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Ltc").finish_non_exhaustive()
    }
}

impl Block for Ltc {
    const CLASS: &'static DeviceClass = &class::<Self>("kinetis.ltc", "K8x LTC AES FIFO", &[]);
    const MAP: &'static [(&'static str, u32, u32)] = &[("regs", 0, 4096)];
    fn new(props: &Props) -> Result<Arc<Self>> {
        props.reader().finish()?;
        Ok(Arc::new(Self {
            lines: Lines::default(),
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
        }))
    }
    fn lines(&self) -> &Lines {
        &self.lines
    }
    fn read(&self, off: u32, _: u32, debug: bool) -> u32 {
        let mut s = self.state.lock();
        match off {
            0 => s.mode,
            8 => s.size,
            16 => s.remaining,
            0x34 => s.control,
            0x48 => {
                s.status
                    | if s.remaining != 0 && s.mode != 0 {
                        2
                    } else {
                        0
                    }
            }
            0x4c => s.error,
            0x100..=0x13c => swap(word(&s.context, off as usize - 0x100), s.control, 23),
            0x200..=0x21c if s.control & KEY_LOCK == 0 => {
                swap(word(&s.key, off as usize - 0x200), s.control, 21)
            }
            0x7c0 => {
                let count = s.output.len();
                (s.used as u32 / 4)
                    | ((count as u32) << 16)
                    | u32::from(count + 4 > OUTPUT_WORDS) << 15
                    | u32::from(count == OUTPUT_WORDS) << 31
            }
            0x7f0 => {
                let value = if debug {
                    s.output.front().copied()
                } else {
                    s.output.pop_front()
                };
                swap(value.unwrap_or(0), s.control, 17)
            }
            _ => 0,
        }
    }
    fn write(&self, off: u32, v: u32, m: u32) {
        let mut s = self.state.lock();
        match off {
            0 => {
                s.mode = merge(s.mode, v, m);
                s.status &= !DONE;
                if s.mode != 0 {
                    s.check_mode();
                }
            }
            8 => s.size = merge(s.size, v, m & 63),
            16 => {
                s.remaining = merge(s.remaining, v, m & 0xfff);
                s.status &= !DONE;
                if !s.remaining.is_multiple_of(16) {
                    s.fail(0x102);
                }
            }
            0x30 if v & 0x47 != 0 => *s = State::default(),
            0x34 => s.control = merge(s.control, v, m) | s.control & KEY_LOCK,
            0x40 => s.clear(v),
            0x48 => {
                s.status &= !(v & (ERROR | DONE));
                if v & ERROR != 0 {
                    s.error = 0;
                }
            }
            0x100..=0x13c => {
                let i = off as usize - 0x100;
                let value = merge(
                    word(&s.context, i),
                    swap(v, s.control, 22),
                    swap(m, s.control, 22),
                );
                s.context[i..i + 4].copy_from_slice(&value.to_be_bytes());
            }
            0x200..=0x21c => {
                let i = off as usize - 0x200;
                let value = merge(
                    word(&s.key, i),
                    swap(v, s.control, 20),
                    swap(m, s.control, 20),
                );
                s.key[i..i + 4].copy_from_slice(&value.to_be_bytes());
            }
            0x7e0 if m == u32::MAX => s.push(v),
            0x7e0 => s.fail(0x106),
            _ => {}
        }
    }
    fn refresh(&self) {
        let irq = {
            let s = self.state.lock();
            s.control & 1 == 0 && s.status & (DONE | ERROR) != 0
        };
        self.lines.drive(irq);
    }
    fn reset(&self, _: ResetKind) {
        *self.state.lock() = State::default();
    }
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.state.lock();
        for v in [s.mode, s.control, s.status, s.error, s.size, s.remaining] {
            w.write_u32(v)?;
        }
        w.write_all(&s.key)?;
        w.write_all(&s.context)?;
        w.write_all(&s.input)?;
        w.write_u8(s.used as u8)?;
        w.write_u8(s.output.len() as u8)?;
        for &v in &s.output {
            w.write_u32(v)?;
        }
        Ok(())
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State {
            mode: r.read_u32()?,
            control: r.read_u32()?,
            status: r.read_u32()?,
            error: r.read_u32()?,
            size: r.read_u32()?,
            remaining: r.read_u32()?,
            ..State::default()
        };
        s.key.copy_from_slice(r.take(32)?);
        s.context.copy_from_slice(r.take(64)?);
        s.input.copy_from_slice(r.take(16)?);
        s.used = usize::from(r.read_u8()?);
        let count = usize::from(r.read_u8()?);
        if s.used >= 16
            || !s.used.is_multiple_of(4)
            || count > OUTPUT_WORDS
            || s.remaining > 4095
            || !s.remaining.is_multiple_of(16)
        {
            return Err(Error::State("invalid LTC FIFO or transfer length".into()));
        }
        for _ in 0..count {
            s.output.push_back(r.read_u32()?);
        }
        *self.state.lock() = s;
        Ok(())
    }
}
