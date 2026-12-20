//! Synthetic reset, MMIO, interrupt and snapshot tests.
#![cfg(all(feature = "std", feature = "machine-mk82fn256"))]
use rsemu_core::clock::GlobalTime;
use rsemu_core::host::chardev::{CharPort, ports};
use rsemu_core::machine::{Catalog, Machine};
use rsemu_core::space::MemAttrs;
use rsemu_core::value::Width;
use std::sync::Arc;

// tests/boot.s assembled for Cortex-M4, encoded as Thumb halfwords.
const PROGRAM: &[u16] = &[
    0xf240, 0x0000, 0xf2c4, 0x0004, 0xf248, 0x012c, 0x1840, 0x2110, 0x6001, 0x2101, 0x0689, 0xf840,
    0x1c28, 0x2101, 0x0249, 0x60c1, 0xf249, 0x0000, 0xf2c4, 0x0004, 0xf240, 0x1100, 0x60c1, 0xf24f,
    0x0000, 0xf2c4, 0x000f, 0x2108, 0x6141, 0x6041, 0x6901, 0xf04f, 0x5200, 0x6011, 0xf244, 0x0000,
    0xf2c4, 0x000c, 0x2103, 0x0489, 0x6081, 0x214b, 0x7301, 0xf24e, 0x1300, 0xf2ce, 0x0300, 0xf04f,
    0x4180, 0x6019, 0x210b, 0x0489, 0x6081, 0xbf30, 0xe7fd,
];
const UART_IRQ: &[u16] = &[0x68c1, 0x6051, 0x4770];

fn firmware() -> Vec<u8> {
    let mut image = vec![0xff; 0x500];
    image[..4].copy_from_slice(&0x2003_0000u32.to_le_bytes());
    image[4..8].copy_from_slice(&0x201u32.to_le_bytes());
    for (i, word) in PROGRAM.iter().enumerate() {
        image[0x200 + i * 2..0x202 + i * 2].copy_from_slice(&word.to_le_bytes());
    }
    image[0xb8..0xbc].copy_from_slice(&0x301u32.to_le_bytes());
    for (i, word) in UART_IRQ.iter().enumerate() {
        image[0x300 + i * 2..0x302 + i * 2].copy_from_slice(&word.to_le_bytes());
    }
    image
}

fn board(image: Vec<u8>) -> (Machine, Arc<CharPort>) {
    let mut c = Catalog::new();
    rsemu_dev_kinetis::register(&mut c).unwrap();
    let desc = c.machine("mk82fn256").unwrap();
    let options = c.build_options().with_media("firmware", image);
    let console = ports::open(&options.realize.hosts, "console").unwrap();
    let m = rsemu_core::machine::build(desc.name, desc.source, c.registry(), &options).unwrap();
    (m, console)
}
fn read(m: &Machine, addr: u64) -> u32 {
    m.space("mem")
        .unwrap()
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .unwrap() as u32
}
fn write(m: &Machine, addr: u64, v: u32) {
    m.space("mem")
        .unwrap()
        .write(addr, Width::U32, u64::from(v), MemAttrs::DEFAULT)
        .unwrap();
}
fn run(m: &mut Machine) {
    m.step_until(m.now().saturating_add(GlobalTime::from_nanos(25_000)))
        .unwrap();
}

#[test]
fn reset_executes_thumb_and_enables_gpio_and_uart() {
    let (mut m, console) = board(firmware());
    assert_eq!(read(&m, 0), 0x2003_0000);
    assert_eq!(read(&m, 0x4004_8024) >> 24, 0x82);
    assert_eq!(read(&m, 0x4006_4004) >> 16, 0x10);
    assert_eq!(read(&m, 0x400c_4004), 0);
    run(&mut m);
    assert_eq!(read(&m, 0x2000_0000), 8);
    assert_eq!(console.drain(), b"K");
    write(&m, 0x400f_f00c, 8);
    assert_eq!(read(&m, 0x400f_f010), 0);
}

const MCG: u64 = 0x4006_4000;
const SIM: u64 = 0x4004_7000;
const FTFA: u64 = 0x4002_0000;
const PORTA: u64 = 0x4004_9000;
const GPIOA: u64 = 0x400f_f000;
const UART: u64 = 0x400c_4000;
fn byte(m: &Machine, addr: u64, v: u8) {
    m.space("mem")
        .unwrap()
        .write(addr, Width::U8, u64::from(v), MemAttrs::DEFAULT)
        .unwrap();
}

#[test]
fn serial_rx_wakes_wfi_through_the_nvic() {
    let (mut m, console) = board(firmware());
    run(&mut m);
    assert_eq!(console.feed(b"R"), 1);
    assert_eq!(
        read(&m, UART + 12),
        1 << 12,
        "debugger cannot consume pending host input"
    );
    run(&mut m);
    run(&mut m);
    assert_eq!(read(&m, 0x2000_0004), u32::from(b'R'));
    assert_eq!(read(&m, UART + 4) & (1 << 21), 0);
}

#[test]
fn clock_tracks_external_bypass_pll_and_dividers() {
    let (mut m, _) = board(firmware());
    let cpu = m.device("cpu").unwrap().domain().unwrap();
    let hz = |m: &Machine| m.clocks().domain_frequency(cpu).unwrap().num();
    run(&mut m);
    assert_eq!(hz(&m), 20_971_520);
    byte(&m, MCG + 1, 0x24);
    byte(&m, MCG, 0x98);
    run(&mut m);
    assert_eq!((read(&m, MCG + 4) >> 16) & 0x1e, 0x0a);
    assert_eq!(hz(&m), 12_000_000);
    byte(&m, MCG + 5, 0x49); // 12 MHz * (16+9) / 2
    assert_eq!((read(&m, MCG + 4) >> 16) & 0x60, 0x60);
    byte(&m, MCG, 0x18);
    run(&mut m);
    assert_eq!(hz(&m), 150_000_000);
    assert_eq!((read(&m, MCG + 4) >> 16) & 12, 12);
    write(&m, SIM + 0x1044, 0x1335_0000);
    run(&mut m);
    assert_eq!(hz(&m), 75_000_000);
    byte(&m, MCG + 4, 7); // reference is now outside the specified range
    assert_eq!(read(&m, MCG + 4) & (1 << 22), 0);
}

fn flash_command(m: &Machine, cmd: u32, data: u32) -> u32 {
    write(m, FTFA + 4, cmd);
    write(m, FTFA + 8, data);
    byte(m, FTFA, 0x80);
    read(m, FTFA) & 255
}

#[test]
fn flash_program_protection_errors_and_state_roundtrip() {
    let (mut m, _) = board(firmware());
    run(&mut m);
    assert_eq!(read(&m, 0x6000), u32::MAX);
    assert!(
        m.space("mem")
            .unwrap()
            .write(0x6000, Width::U32, 0, MemAttrs::DEFAULT)
            .is_err()
    );
    assert_eq!(flash_command(&m, 0x0600_6000, 0xdead_beef), 0x80);
    assert_eq!(read(&m, 0x6000), 0xdead_beef);
    assert_eq!(flash_command(&m, 0x0600_6000, u32::MAX), 0x81);
    let snap = m.save().unwrap();
    assert_eq!(flash_command(&m, 0x0900_6000, 0), 0x80);
    assert_eq!(read(&m, 0x6000), u32::MAX);
    m.load(&snap).unwrap();
    assert_eq!(read(&m, 0x6000), 0xdead_beef);
    write(&m, FTFA + 16, !(1 << 3));
    assert_eq!(flash_command(&m, 0x0900_6000, 0), 0x90);
    assert_eq!(read(&m, 0x6000), 0xdead_beef);
    byte(&m, FTFA, 0x10);
    assert_eq!(flash_command(&m, 0x0600_5001, 0), 0xa0);
}

#[test]
fn pin_interrupts_pull_mux_lock_and_gate() {
    let (m, _) = board(firmware());
    write(&m, PORTA, 0x103);
    assert_eq!(read(&m, PORTA), 0);
    write(&m, SIM + 0x1038, 1 << 9);
    write(&m, PORTA, 0xb_8103); // pull high, GPIO, lock, either edge
    assert_eq!(read(&m, GPIOA + 16), 1);
    write(&m, PORTA + 0xa0, 1);
    write(&m, GPIOA + 20, 1);
    assert_eq!(read(&m, PORTA + 0xa0), 1);
    assert_eq!(read(&m, GPIOA + 16), 0);
    write(&m, PORTA, 1 << 24);
    assert_eq!(read(&m, PORTA) & 0xffff, 0x8103);
    assert_eq!(read(&m, PORTA + 0xa0), 0);
    write(&m, PORTA + 0x80, 0x0006_0103);
    assert_eq!(read(&m, GPIOA + 16), 6);
}
