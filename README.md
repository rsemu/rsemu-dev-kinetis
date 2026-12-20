# rsemu-dev-kinetis

NXP Kinetis microcontrollers for [rsemu](https://github.com/rsemu/rsemu).

The default features are `std` and
`dev-kinetis`. Disable default features and enable `dev-kinetis` for a
`no_std` build with `alloc`.

Enable `machine-mk82fn256` for the [MK82FN256](docs/platforms/mk82fn256.md)
Cortex-M4F machine. It accepts a raw 256 KiB or smaller flash image in the
`firmware` slot. The simulated TRNG is deterministic and intended for tests.

Add the family to `Cargo.toml`.

```toml
[dependencies]
rsemu-core = "0.2.8"
rsemu-dev-kinetis = { version = "0.1", features = ["machine-mk82fn256"] }
```

Register it in `src/main.rs` and run `cargo run` to check the firmware slot.

```rust
use rsemu_core::machine::Catalog;

fn main() -> rsemu_core::Result<()> {
    let mut catalog = Catalog::new();
    rsemu_dev_kinetis::register(&mut catalog)?;
    let board = catalog.machine("mk82fn256").expect("MK82 board");
    assert_eq!(board.media, &["firmware"]);
    Ok(())
}
```

Run `cargo test --all-features` to exercise the device family.
See [CLAUDE.md](CLAUDE.md) for the development conventions.

## License

MIT. See [LICENSE](LICENSE).
