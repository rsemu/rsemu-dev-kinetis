//! NXP Kinetis microcontrollers for rsemu.

#![cfg_attr(not(feature = "std"), no_std)]
#![cfg_attr(docsrs, feature(doc_cfg))]

/// Package version recorded with machine snapshots.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// Add this family to a machine catalog. Repeated calls are harmless.
///
/// # Errors
///
/// Returns an error if the catalog contains conflicting registrations.
#[cfg(feature = "dev-kinetis")]
pub fn register(catalog: &mut rsemu_core::machine::Catalog) -> rsemu_core::Result<()> {
    catalog.versioned_family("dev-kinetis", VERSION, |_| Ok(()))
}
