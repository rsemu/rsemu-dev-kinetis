//! FTFA command interface and the MK82FN256 program array. NXP's K82
//! feature table specifies 4 KiB sectors, four-byte longword writes and
//! 32 protection bands. FPROT and the option bytes latch on reset.
//! No command can change the protection latch back to writable.

use crate::peripheral::{Block, Lines, class, load_words, merge, save_words};
use alloc::sync::Arc;
use alloc::vec;
use rsemu_core::device::{DeviceClass, PropertySpec, ResetKind};
use rsemu_core::error::{Error, Result};
use rsemu_core::machine::validate::ClassSchema;
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::space::{Mapping, Perms, RamStore, Region, RegionRef};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{LockRank, Mutex};

const SIZE: u64 = 256 << 10;
const SECTOR: u64 = 4096;
const CCIF: u32 = 0x80;
const ACCESS: u32 = 0x20;
const PROTECT: u32 = 0x10;
const FAIL: u32 = 1;

#[derive(Debug)]
pub(crate) struct Ftfa {
    lines: Lines,
    regs: Mutex<[u32; 5]>,
    array: Arc<RamStore>,
    flash: RegionRef,
}

fn word(flash: &RamStore, at: u64) -> u32 {
    let mut bytes = [0; 4];
    // Callers validate the command's address before reaching the store.
    let _ = flash.read_at(at, &mut bytes);
    u32::from_le_bytes(bytes)
}

impl Ftfa {
    fn latches(flash: &RamStore) -> [u32; 5] {
        [
            CCIF | (word(flash, 0x40c) << 16),
            0,
            0,
            0,
            word(flash, 0x408),
        ]
    }
    fn command(&self, regs: [u32; 5]) -> u32 {
        let at = u64::from(regs[1] & 0xff_ffff);
        let command = regs[1] >> 24;
        if at >= SIZE {
            return ACCESS;
        }
        let protected = regs[4] & (1 << (at / (SIZE / 32))) == 0;
        match command {
            6 if at.is_multiple_of(4) => {
                if protected {
                    return PROTECT;
                }
                let old = word(&self.array, at);
                let new = regs[2];
                if new & !old != 0 {
                    return FAIL;
                }
                if self.array.write_at(at, &new.to_le_bytes()).is_err() {
                    return ACCESS;
                }
                0
            }
            9 => {
                if protected {
                    return PROTECT;
                }
                if self.array.fill(at & !(SECTOR - 1), SECTOR, 0xff).is_err() {
                    return ACCESS;
                }
                0
            }
            // Read 1s Section. FCCOB4:5 is a count of 16-byte phrases.
            1 if at.is_multiple_of(16) => {
                let len = u64::from(regs[2] >> 16) * 16;
                if len == 0 || at + len > SIZE {
                    return ACCESS;
                }
                if (at..at + len)
                    .step_by(4)
                    .all(|n| word(&self.array, n) == u32::MAX)
                {
                    0
                } else {
                    FAIL
                }
            }
            // Program Check compares against FCCOB8..B.
            2 if at.is_multiple_of(4) => u32::from(word(&self.array, at) != regs[3]),
            _ => ACCESS,
        }
    }
}

impl Block for Ftfa {
    const CLASS: &'static DeviceClass = &class::<Self>(
        "kinetis.ftfa",
        "MK82 program flash and FTFA commands",
        &[PropertySpec {
            name: "image",
            kind: ValueKind::Media,
            required: false,
            summary: "initial raw program flash contents",
        }],
    );
    const MAP: &'static [(&'static str, u32, u32)] = &[("regs", 0, 0x2c)];
    fn new(props: &Props) -> Result<Arc<Self>> {
        let mut r = props.reader();
        let image = r
            .optional_media("image")?
            .map(rsemu_core::props::Media::to_bytes);
        r.finish()?;
        let array = Arc::new(RamStore::try_new(SIZE)?);
        array.fill(0, SIZE, 0xff)?;
        if let Some(image) = image {
            if image.len() as u64 > SIZE {
                return Err(Error::Property("MK82 image exceeds 256 KiB".into()));
            }
            array.write_at(0, &image)?;
        }
        // Keep reads on the core's executable RAM path. A flash command
        // updates that same store, which also participates in snapshots.
        let flash = Arc::new(Region::container(
            "flash",
            SIZE,
            vec![
                Mapping::new(Arc::new(Region::ram("array", array.clone())), 0)
                    .with_perms(Perms::RX),
            ],
        ));
        Ok(Arc::new(Self {
            lines: Lines::default(),
            regs: Mutex::with_rank(LockRank::DEVICE, Self::latches(&array)),
            array,
            flash,
        }))
    }
    fn lines(&self) -> &Lines {
        &self.lines
    }
    fn extra_region(&self, name: &str) -> Option<RegionRef> {
        (name == "flash").then(|| self.flash.clone())
    }
    fn schema(s: ClassSchema) -> ClassSchema {
        s.region("flash")
    }
    fn read(&self, off: u32, _: u32, _: bool) -> u32 {
        self.regs.lock().get(off as usize / 4).copied().unwrap_or(0)
    }
    fn write(&self, off: u32, v: u32, m: u32) {
        let mut regs = self.regs.lock();
        let i = off as usize / 4;
        match off {
            0 => {
                regs[0] = merge(regs[0], v, m & 0xc000);
                regs[0] &= !(v & 0x70);
                if v & CCIF != 0 && regs[0] & (ACCESS | PROTECT) == 0 {
                    regs[0] &= !(CCIF | FAIL);
                    let cmd = *regs;
                    drop(regs);
                    let status = self.command(cmd);
                    self.regs.lock()[0] |= CCIF | status;
                }
            }
            4 | 8 | 12 => regs[i] = merge(regs[i], v, m),
            16 => regs[4] &= v | !m,
            _ => {}
        }
    }
    fn refresh(&self) {
        let flags = self.regs.lock()[0];
        self.lines.drive(flags & (flags >> 8) & 0xc0 != 0);
    }
    fn reset(&self, _: ResetKind) {
        let reset = Self::latches(&self.array);
        *self.regs.lock() = reset;
    }
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        save_words(w, &*self.regs.lock())?;
        let mut chunk = [0; 1024];
        for at in (0..SIZE).step_by(chunk.len()) {
            self.array.read_at(at, &mut chunk)?;
            w.write_all(&chunk)?;
        }
        Ok(())
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut regs = [0; 5];
        load_words(r, &mut regs)?;
        self.array.write_at(0, r.take(SIZE as usize)?)?;
        *self.regs.lock() = regs;
        Ok(())
    }
}
