//! Little-endian register lanes, clock-enable inputs and interrupt pins.
//! Each bank names its own windows. An access is split at word boundaries
//! before the block sees it, including a debugger's multiword reads.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt::Debug;
use rsemu_core::clock::ClockControl;
use rsemu_core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use rsemu_core::error::{BusError, Error, Result};
use rsemu_core::machine::realize::{BindCtx, Instance};
use rsemu_core::machine::validate::{ClassSchema, PortDir, PropSchema};
use rsemu_core::props::Props;
use rsemu_core::sched::{Budget, Consumed};
use rsemu_core::space::{MemAttrs, MemOps, MemResult, Region, RegionRef};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use rsemu_core::wire::{Level, WireId, WireSink, WireSource};

pub(crate) fn merge(old: u32, v: u32, mask: u32) -> u32 {
    (old & !mask) | (v & mask)
}

pub(crate) fn save_words(w: &mut ChunkWriter<'_>, words: &[u32]) -> Result<()> {
    for &word in words {
        w.write_u32(word)?;
    }
    Ok(())
}

pub(crate) fn load_words(r: &mut ChunkReader<'_>, words: &mut [u32]) -> Result<()> {
    for word in words {
        *word = r.read_u32()?;
    }
    Ok(())
}

#[derive(Debug)]
pub(crate) struct Lines {
    enabled: AtomicBool,
    irq: Mutex<Option<WireSource>>,
}

impl Default for Lines {
    fn default() -> Self {
        Self {
            enabled: AtomicBool::new(true),
            irq: Mutex::with_rank(LockRank::LEAF, None),
        }
    }
}

impl Lines {
    pub(crate) fn enabled(&self) -> bool {
        self.enabled.load(Ordering::Relaxed)
    }

    pub(crate) fn drive(&self, high: bool) {
        let irq = self.irq.lock().clone();
        if let Some(irq) = irq {
            irq.set(Level::from_bool(self.enabled() && high));
        }
    }
}

pub(crate) const fn class<P: Block>(
    name: &'static str,
    summary: &'static str,
    properties: &'static [PropertySpec],
) -> DeviceClass {
    DeviceClass {
        name,
        version: 1,
        summary,
        properties,
        construct: |p| Ok(Box::new(Unit::<P>::new(p)?)),
    }
}

pub(crate) trait Block: Debug + Send + Sync + 'static {
    const CLASS: &'static DeviceClass;
    const POLL: bool = false;
    // Machine region name, offset within this block and byte length.
    const MAP: &'static [(&'static str, u32, u32)];
    fn new(props: &Props) -> Result<Arc<Self>>
    where
        Self: Sized;
    fn lines(&self) -> &Lines;
    fn read(&self, off: u32, lanes: u32, debug: bool) -> u32;
    fn write(&self, off: u32, value: u32, lanes: u32);
    fn reset(&self, kind: ResetKind);
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()>;
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()>;
    fn refresh(&self) {}
    fn poll(&self) {}
    fn export(&self, _: ExportId) -> Option<Export> {
        None
    }
    fn accessible(&self, _off: u32) -> bool {
        self.lines().enabled()
    }
    fn extra_region(&self, _name: &str) -> Option<RegionRef> {
        None
    }
    fn schema(schema: ClassSchema) -> ClassSchema {
        schema
    }
    fn bind(&self, _ctx: &BindCtx<'_>) -> Result<()> {
        Ok(())
    }
    fn clock(&self, _control: Arc<ClockControl>) {}
    fn output(&self, _port: &str, _src: WireSource) -> bool {
        false
    }
    fn input_index(&self, _port: &str) -> Option<u32> {
        None
    }
    fn input(&self, _line: u32, _level: Level) {}
}

#[derive(Debug)]
struct Window<P> {
    block: Arc<P>,
    base: u32,
}

fn lanes(offset: u64, length: usize) -> (usize, usize, u32) {
    let lane = (offset & 3) as usize;
    let n = length.min(4 - lane);
    (lane, n, (u32::MAX >> (32 - 8 * n)) << (lane * 8))
}

impl<P: Block> MemOps for Window<P> {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let mut done = 0;
        while done < dst.len() {
            let at = offset + done as u64;
            let off = self.base + (at as u32 & !3);
            let (lane, n, mask) = lanes(at, dst.len() - done);
            let value = if self.block.accessible(off) {
                self.block.read(off, mask, attrs.debug)
            } else {
                0
            };
            dst[done..done + n].copy_from_slice(&value.to_le_bytes()[lane..lane + n]);
            done += n;
        }
        if !attrs.debug {
            self.block.refresh();
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        let mut done = 0;
        while done < src.len() {
            let at = offset + done as u64;
            let off = self.base + (at as u32 & !3);
            let (lane, n, mask) = lanes(at, src.len() - done);
            if self.block.accessible(off) {
                let mut bytes = [0; 4];
                bytes[lane..lane + n].copy_from_slice(&src[done..done + n]);
                self.block.write(off, u32::from_le_bytes(bytes), mask);
            }
            done += n;
        }
        self.block.refresh();
        Ok(())
    }
}

#[derive(Debug)]
struct Input<P>(Arc<P>);

impl<P: Block> WireSink for Input<P> {
    fn set_level(&self, _source: WireId, line: u32, level: Level) {
        if line == u32::MAX {
            self.0
                .lines()
                .enabled
                .store(level.is_high(), Ordering::Relaxed);
        } else {
            self.0.input(line, level);
        }
        self.0.refresh();
    }
}

#[derive(Debug)]
pub(crate) struct Unit<P> {
    block: Arc<P>,
    regions: Vec<RegionRef>,
    sink: Arc<Input<P>>,
}

impl<P: Block> Unit<P> {
    pub(crate) fn new(props: &Props) -> Result<Self> {
        let block = P::new(props)?;
        let regions = P::MAP
            .iter()
            .map(|&(name, base, size)| {
                Arc::new(Region::io(
                    name,
                    u64::from(size),
                    Arc::new(Window {
                        block: block.clone(),
                        base,
                    }),
                ))
            })
            .collect();
        Ok(Self {
            sink: Arc::new(Input(block.clone())),
            block,
            regions,
        })
    }
    pub(crate) fn schema() -> ClassSchema {
        let mut s = ClassSchema::new(P::CLASS.name)
            .port("gate", PortDir::In)
            .port("irq", PortDir::Out);
        for &(name, _, _) in P::MAP {
            s = s.region(name);
        }
        if P::MAP.len() == 1 {
            s = s.region("");
        }
        for prop in P::CLASS.properties {
            s = s.prop(PropSchema::new(prop.name, prop.kind));
        }
        P::schema(s)
    }
}

impl<P: Block> Device for Unit<P> {
    fn class(&self) -> &'static DeviceClass {
        P::CLASS
    }
    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }
    fn region(&self, name: &str) -> Option<RegionRef> {
        if name.is_empty() && self.regions.len() == 1 {
            return self.regions.first().cloned();
        }
        P::MAP
            .iter()
            .position(|&(n, _, _)| n == name)
            .map(|i| self.regions[i].clone())
            .or_else(|| self.block.extra_region(name))
    }
    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let line = if port == "gate" {
            self.block.lines().enabled.store(false, Ordering::Relaxed);
            u32::MAX
        } else {
            self.block.input_index(port)?
        };
        Some(SinkPin {
            sink: self.sink.clone(),
            line,
        })
    }
    fn connect(&self, port: &str, src: WireSource) -> Result<()> {
        if port == "irq" {
            *self.block.lines().irq.lock() = Some(src);
        } else if !self.block.output(port, src) {
            return Err(Error::Property(alloc::format!("unknown output {port}")));
        }
        Ok(())
    }
    fn announce(&self, _: &str) {
        self.block.refresh();
    }
    fn export(&self, id: ExportId) -> Option<Export> {
        self.block.export(id)
    }
    fn is_runnable(&self) -> bool {
        P::POLL
    }
    fn run(&self, budget: Budget) -> Consumed {
        if self.block.lines().enabled() {
            self.block.poll();
        }
        Consumed::new(budget.ticks)
    }
    fn attach_clock_control(&self, control: Arc<ClockControl>) {
        self.block.clock(control);
    }
    fn reset(&self, kind: ResetKind) {
        self.block.reset(kind);
        self.block.refresh();
    }
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        w.write_u8(u8::from(self.block.lines().enabled()))?;
        self.block.save(w)
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let enabled = r.read_u8()? != 0;
        self.block.load(r)?;
        self.block.lines().enabled.store(enabled, Ordering::Relaxed);
        self.block.refresh();
        Ok(())
    }
}

impl<P: Block> Instance for Unit<P> {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        self.block.bind(ctx)
    }
}
