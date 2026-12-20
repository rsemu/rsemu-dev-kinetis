# rsemu-dev-kinetis

NXP Kinetis microcontrollers for [rsemu](https://github.com/rsemu/rsemu).

This is an unreleased Rust library. Its default features are `std` and
`dev-kinetis`. Disable default features and enable `dev-kinetis` for a
`no_std` build with `alloc`.

Enable `machine-mk82fn256` for the [MK82FN256](docs/platforms/mk82fn256.md)
Cortex-M4F machine. It accepts a raw 256 KiB or smaller flash image in the
`firmware` slot. The simulated TRNG is deterministic and intended for tests.

```rust
let mut catalog = rsemu_core::machine::Catalog::new();
rsemu_dev_kinetis::register(&mut catalog)?;
let board = catalog.machine("mk82fn256").expect("enable machine-mk82fn256");
```

Run `cargo test --all-features` to exercise the device family.
See [CLAUDE.md](CLAUDE.md) for the development conventions.

## License

MIT. See [LICENSE](LICENSE).
