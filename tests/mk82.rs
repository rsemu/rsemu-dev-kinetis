//! Synthetic reset, MMIO, interrupt and snapshot tests.
#![cfg(all(feature = "std", feature = "machine-mk82fn256"))]
use rsemu_bus::usb::{Completion, DeviceAddress, SetupPacket, Status, UsbBus, buses};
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
    0x0000, 0xf2c4, 0x000f, 0x2108, 0x6141, 0x6041, 0x6901, 0xf04f, 0x5200, 0x6011, 0xf64e, 0x5088,
    0xf2ce, 0x0000, 0xf44f, 0x0170, 0x6001, 0xf3bf, 0x8f4f, 0xf3bf, 0x8f6f, 0xeeb7, 0x0a08, 0xee70,
    0x0a00, 0xedc2, 0x0a02, 0xf244, 0x0000, 0xf2c4, 0x000c, 0x2103, 0x0489, 0x6081, 0x214b, 0x7301,
    0xf24e, 0x1300, 0xf2ce, 0x0300, 0xf04f, 0x4180, 0x6019, 0x210b, 0x0489, 0x6081, 0xbf30, 0xe7fd,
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
    let (m, console, _) = board_with_usb(image);
    (m, console)
}

fn board_with_usb(image: Vec<u8>) -> (Machine, Arc<CharPort>, Arc<UsbBus>) {
    let mut c = Catalog::new();
    rsemu_dev_kinetis::register(&mut c).unwrap();
    let desc = c.machine("mk82fn256").unwrap();
    let options = c.build_options().with_media("firmware", image);
    let console = ports::open(&options.realize.hosts, "console").unwrap();
    let m = rsemu_core::machine::build(desc.name, desc.source, c.registry(), &options).unwrap();
    let usb = buses::open(&options.realize.hosts, "usb", 1).unwrap();
    (m, console, usb)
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
    assert_eq!(read(&m, 0x2000_0008), 0x4040_0000, "VADD.F32 gives 3.0");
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

const TRNG: u64 = 0x400a_0000;
const LTC: u64 = 0x400d_1000;

fn guest(m: &Machine, addr: u64) -> u32 {
    m.space("mem")
        .unwrap()
        .read(addr, Width::U32, MemAttrs::DEFAULT)
        .unwrap() as u32
}

#[test]
fn trng_releases_only_on_guest_ent15_and_replays_across_snapshot() {
    let (m, _) = board(firmware());
    write(&m, SIM + 0x1030, 1);
    assert_eq!(read(&m, TRNG) & 0x10000, 0x10000);
    write(&m, TRNG + 0xb4, 2);
    write(&m, TRNG + 0xb8, 2);
    write(&m, TRNG, 0);
    assert_eq!(read(&m, TRNG) & 0x400, 0x400);
    assert_eq!(read(&m, TRNG + 0xbc), 2);
    let first = guest(&m, TRNG + 0x40);
    let last = read(&m, TRNG + 0x7c);
    assert_eq!(guest(&m, TRNG + 0x40), first);
    let snapshot = m.save().unwrap();
    assert_eq!(guest(&m, TRNG + 0x7c), last);
    let next = guest(&m, TRNG + 0x40);
    assert_ne!(next, first);
    let (mut other, _) = board(firmware());
    other.load(&snapshot).unwrap();
    assert_eq!(guest(&other, TRNG + 0x7c), last);
    assert_eq!(guest(&other, TRNG + 0x40), next);
}

fn words(m: &Machine, at: u64, data: &[u32]) {
    for (i, &v) in data.iter().enumerate() {
        write(m, at + 4 * i as u64, v);
    }
}

#[test]
fn ltc_aes_ecb_known_answers_and_debug_nonconsumption() {
    let (m, _) = board(firmware());
    write(&m, SIM + 0x102c, 1 << 17);
    // FIPS 197 Appendix C. The accelerator receives big-endian words.
    let input = [0x00112233, 0x44556677, 0x8899aabb, 0xccddeeff];
    let key = [
        0x00010203, 0x04050607, 0x08090a0b, 0x0c0d0e0f, 0x10111213, 0x14151617, 0x18191a1b,
        0x1c1d1e1f,
    ];
    for (size, expected) in [
        (16, [0x69c4e0d8, 0x6a7b0430, 0xd8cdb780, 0x70b4c55a]),
        (24, [0xdda97ca4, 0x864cdfe0, 0x6eaf70a0, 0xec0d7191]),
        (32, [0x8ea2b7ca, 0x516745bf, 0xeafc4990, 0x4b496089]),
    ] {
        write(&m, LTC + 0x30, 1);
        words(&m, LTC + 0x200, &key);
        write(&m, LTC + 8, size);
        write(&m, LTC, 0x10_020d);
        write(&m, LTC + 0x10, 16);
        for v in input {
            write(&m, LTC + 0x7e0, v);
        }
        assert_eq!(read(&m, LTC + 0x48), 1 << 16);
        assert_eq!(read(&m, LTC + 0x7f0), expected[0]);
        for v in expected {
            assert_eq!(guest(&m, LTC + 0x7f0), v);
        }
        assert_eq!(read(&m, LTC + 0x7c0), 0);
    }
}

#[test]
fn ltc_cbc_chains_across_snapshot_and_rejects_unsupported_operations() {
    let (mut m, _) = board(firmware());
    write(&m, SIM + 0x102c, 1 << 17);
    // NIST SP 800-38A, F.2.2 CBC-AES128.Decrypt. Use the swap controls.
    let iv: [u32; 4] = [0x00010203, 0x04050607, 0x08090a0b, 0x0c0d0e0f];
    let key: [u32; 4] = [0x2b7e1516, 0x28aed2a6, 0xabf71588, 0x09cf4f3c];
    write(&m, LTC + 0x34, 0x53_0000);
    words(&m, LTC + 0x100, &iv.map(u32::swap_bytes));
    words(&m, LTC + 0x200, &key.map(u32::swap_bytes));
    write(&m, LTC + 8, 16);
    write(&m, LTC, 0x10_010c);
    write(&m, LTC + 16, 32);
    let ciphertext: [u32; 8] = [
        0x7649abac, 0x8119b246, 0xcee98e9b, 0x12e9197d, 0x5086cb9b, 0x507219ee, 0x95db113a,
        0x917678b2,
    ];
    for &word in &ciphertext[..5] {
        write(&m, LTC + 0x7e0, word.swap_bytes());
    }
    let snapshot = m.save().unwrap();
    write(&m, LTC + 0x30, 1);
    m.load(&snapshot).unwrap();
    for &word in &ciphertext[5..] {
        write(&m, LTC + 0x7e0, word.swap_bytes());
    }
    let plaintext: [u32; 8] = [
        0x6bc1bee2, 0x2e409f96, 0xe93d7e11, 0x7393172a, 0xae2d8a57, 0x1e03ac9c, 0x9eb76fac,
        0x45af8e51,
    ];
    for word in plaintext {
        assert_eq!(guest(&m, LTC + 0x7f0), word.swap_bytes());
    }
    write(&m, LTC, 0x3f_0000);
    assert_eq!(read(&m, LTC + 0x48), 1 << 20);
    assert_eq!(read(&m, LTC + 0x4c), 15);
    assert_eq!(read(&m, LTC + 0x7c0), 0);
}

const USB: u64 = 0x4007_2000;
const BDT: u64 = 0x2000_1000;

fn attach_usb(m: &Machine, bus: &UsbBus) {
    assert!(!bus.connected(0));
    write(m, SIM + 0x1034, 1 << 18);
    byte(m, USB + 0x9c, 0x10);
    byte(m, USB + 0xb0, 0);
    byte(m, USB + 0xb4, 0x20);
    byte(m, USB + 0xc0, 13);
    byte(m, USB + 0x94, 1);
    byte(m, USB + 0x108, 16);
    assert!(bus.connected(0));
    bus.reset_port(0);
    bus.set_enabled(0, true);
    assert_eq!(read(m, USB + 0x80), 1);
    byte(m, USB + 0x80, 1);
}

#[test]
fn usb_control_transfer_hands_off_owned_descriptors_and_tokens() {
    let (mut m, _, bus) = board_with_usb(firmware());
    attach_usb(&m, &bus);
    let default = DeviceAddress::DEFAULT;
    let request = SetupPacket::decode(&[0x80, 6, 0, 1, 0, 0, 4, 0]);
    assert_eq!(bus.setup(default, 0, request), Status::Nak);
    words(
        &m,
        BDT,
        &[
            0x0040_0080,
            0x2000_1200,
            0x0040_0080,
            0x2000_1300,
            0x0004_00c0,
            0x2000_1400,
        ],
    );
    write(&m, 0x2000_1400, 0x0200_0112);
    assert_eq!(bus.setup(default, 0, request), Status::Ack);
    assert_eq!(read(&m, 0x2000_1200), 0x0100_0680);
    assert_eq!(read(&m, BDT), 0x0008_0034);
    assert_eq!(read(&m, USB + 0x80), 8);
    assert_eq!(read(&m, USB + 0x90), 0);
    assert_eq!(read(&m, USB + 0x94) & 32, 32);
    let mut data = [0; 4];
    assert_eq!(bus.read(default, 0, &mut data), Completion::nak());
    byte(&m, USB + 0x94, 1);
    assert_eq!(bus.peek(default, 0, &mut data), Completion::ack(4));
    assert_eq!(read(&m, BDT + 16), 0x0004_00c0);
    assert_eq!(bus.read(default, 0, &mut data), Completion::ack(4));
    assert_eq!(data, [18, 1, 0, 2]);
    assert_eq!(read(&m, BDT + 16), 0x0004_0064);
    byte(&m, USB + 0x80, 8);
    assert_eq!(read(&m, USB + 0x90), 8);
    let state = m.save().unwrap();
    assert_eq!(bus.write(default, 0, &[]), Completion::ack(0));
    byte(&m, USB + 0x80, 8);
    assert_eq!(read(&m, USB + 0x90), 4);
    assert_eq!(read(&m, BDT + 8), 4);
    m.load(&state).unwrap();
    assert_eq!(read(&m, USB + 0x90), 8);
    assert_eq!(bus.write(default, 0, &[]), Completion::ack(0));
    assert_eq!(read(&m, BDT + 8), 4);
    byte(&m, USB + 0x98, 5);
    assert_eq!(bus.write(default, 0, &[]), Completion::absent());
    assert_eq!(bus.write(DeviceAddress(5), 0, &[]), Completion::nak());
    byte(&m, USB + 0x108, 0);
    assert!(!bus.connected(0));
}

#[test]
fn usb_dma_refuses_bad_buffers_and_preserves_ownership_on_error() {
    let (m, _, bus) = board_with_usb(firmware());
    attach_usb(&m, &bus);
    let addr = DeviceAddress::DEFAULT;
    byte(&m, USB + 0xc4, 9);
    words(&m, BDT + 32, &[0x0004_0080, 0x4007_2000]);
    byte(&m, USB + 0x8c, 32);
    assert_eq!(bus.write(addr, 1, &[1, 2, 3, 4]), Completion::nak());
    assert_eq!(read(&m, BDT + 32), 0x0004_0080);
    assert_eq!(read(&m, USB + 0x88), 32);
    assert_eq!(read(&m, USB + 0x80), 2);
    byte(&m, USB + 0x88, 32);
    assert_eq!(read(&m, USB + 0x80), 0);
    write(&m, BDT + 36, 0x2000_1200);
    byte(&m, USB + 0xc4, 11);
    assert_eq!(bus.write(addr, 1, &[1, 2, 3, 4]), Completion::stall());
    byte(&m, USB + 0xc4, 9);
    assert_eq!(bus.write(addr, 1, &[1, 2, 3, 4]), Completion::ack(4));
    assert_eq!(read(&m, 0x2000_1200), 0x0403_0201);
    assert_eq!(read(&m, USB + 0x90), 0x10);
    byte(&m, USB + 0x10c, 128);
    assert!(!bus.connected(0));
}
