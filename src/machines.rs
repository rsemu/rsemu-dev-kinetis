//! Built-in Kinetis machine descriptions.
use rsemu_core::machine::CatalogEntry;

/// MK82FN256 with internal flash, 256 KiB SRAM and five low-power UARTs.
pub static MK82FN256: CatalogEntry = CatalogEntry {
    name: "mk82fn256",
    summary: "NXP Kinetis MK82FN256 Cortex-M4F, 256 KiB program flash and 256 KiB SRAM",
    media: &["firmware"],
    source: include_str!("../machines/mk82fn256.machine"),
};
