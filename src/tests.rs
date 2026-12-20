use crate::peripheral::{Block, Unit};
use crate::{ftfa::Ftfa, ltc::Ltc, port::Port, system::System};
use rsemu_core::device::{Device, ResetKind};
use rsemu_core::machine::Catalog;
use rsemu_core::props::{Media, Props, Value};
use rsemu_core::space::{MemAttrs, RegionKind};

#[test]
fn family_registration_is_idempotent_and_complete() {
    let mut catalog = Catalog::new();
    crate::register(&mut catalog).unwrap();
    crate::register(&mut catalog).unwrap();
    for name in [
        "kinetis.system",
        "kinetis.port",
        "kinetis.ftfa",
        "kinetis.lpuart",
        "kinetis.usbfs",
        "kinetis.ltc",
        "kinetis.trng",
    ] {
        assert!(catalog.registry().get(name).is_some(), "{name}");
    }
}

#[test]
fn mcg_byte_lanes_and_hsrun_permission() {
    let clocks = Unit::<System>::new(&Props::new()).unwrap();
    let region = clocks.region("smc").unwrap();
    let RegionKind::Io(io) = region.kind() else {
        unreachable!()
    };
    let mut data = [0; 4];
    io.write(1, &[0x60], MemAttrs::DEFAULT).unwrap();
    io.read(0, &mut data, MemAttrs::DEBUG).unwrap();
    assert_eq!(data[3], 1);
    io.write(0, &[0x80, 0x60], MemAttrs::DEFAULT).unwrap();
    io.read(0, &mut data, MemAttrs::DEBUG).unwrap();
    assert_eq!(data, [0x80, 0x60, 0, 0x80]);
    assert!(io.write(1, &[0], MemAttrs::DEBUG).is_err());
    io.write(0, &[0], MemAttrs::DEFAULT).unwrap();
    io.read(0, &mut data, MemAttrs::DEBUG).unwrap();
    assert_eq!(data[0], 0x80, "PMPROT is write-once");
    clocks.reset(ResetKind::Warm);
    io.read(0, &mut data, MemAttrs::DEBUG).unwrap();
    assert_eq!(data, [0, 0, 0, 1]);
}

#[test]
fn port_level_interrupt_reasserts_until_the_pin_changes() {
    let port = Port::new(&Props::new()).unwrap();
    port.write(0, 0xc_0103, u32::MAX);
    port.write(0xa0, 1, u32::MAX);
    assert_eq!(port.read(0xa0, u32::MAX, false), 1);
    port.write(0x114, 1, u32::MAX);
    port.write(0xa0, 1, u32::MAX);
    assert_eq!(port.read(0xa0, u32::MAX, false), 0);
}

#[test]
fn flash_configuration_is_latched_and_large_images_are_rejected() {
    let mut image = alloc::vec![0xff;0x410];
    image[0x408] = 0xfe;
    image[0x40c] = 0x52;
    let props = Props::new().with("image", Value::Media(Media::new("test", image)));
    let flash = Ftfa::new(&props).unwrap();
    assert_eq!(flash.read(0, u32::MAX, true) >> 16, 0xff52);
    flash.write(4, 0x0900_0000, u32::MAX);
    flash.write(0, 0x80, 255);
    assert_eq!(flash.read(0, u32::MAX, true) & 255, 0x90);
    let large = Media::new("large", alloc::vec![0;256*1024+1]);
    assert!(Ftfa::new(&Props::new().with("image", Value::Media(large))).is_err());
}

#[test]
fn invalid_ltc_lengths_and_key_sizes_raise_errors() {
    let ltc = Ltc::new(&Props::new()).unwrap();
    ltc.write(0, 0x10_020d, u32::MAX);
    ltc.write(16, 17, u32::MAX);
    assert_eq!(ltc.read(0x4c, u32::MAX, true), 0x102);
    ltc.write(0x48, 1 << 20, u32::MAX);
    ltc.write(16, 16, u32::MAX);
    ltc.write(8, 3, u32::MAX);
    for _ in 0..4 {
        ltc.write(0x7e0, 0, u32::MAX);
    }
    assert_eq!(ltc.read(0x4c, u32::MAX, true), 0x103);
    assert_eq!(ltc.read(0x48, u32::MAX, true), 1 << 20);
    assert_eq!(ltc.read(0x7c0, u32::MAX, true), 0);
}
