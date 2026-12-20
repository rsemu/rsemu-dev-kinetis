//! NXP Kinetis microcontrollers for rsemu.
//!
//! Register data and feature flags follow NXP's MK82F25615.h and
//! MK82F25615_features.h, MCUXpresso SDK revision 8a289764, BSD-3-Clause,
//! © 1997–2016 Freescale Semiconductor, Inc. and © 2016–2018 NXP.
//! Those headers describe K82P121M150SF5RM rev. 0, May 2015.

#![cfg_attr(not(feature = "std"), no_std)]
#![cfg_attr(docsrs, feature(doc_cfg))]

/// Package version recorded with machine snapshots.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

#[cfg(feature = "dev-kinetis")]
extern crate alloc;

#[cfg(feature = "dev-kinetis")]
mod ftfa;
#[cfg(feature = "dev-kinetis")]
mod lpuart;
#[cfg(feature = "dev-kinetis")]
mod ltc;
#[cfg(feature = "machine-mk82fn256")]
pub mod machines;
#[cfg(feature = "dev-kinetis")]
mod peripheral;
#[cfg(feature = "dev-kinetis")]
mod port;
#[cfg(feature = "dev-kinetis")]
mod system;
#[cfg(feature = "dev-kinetis")]
mod trng;
#[cfg(feature = "dev-kinetis")]
mod usb;

/// Add this family to a machine catalog. Repeated calls are harmless.
///
/// # Errors
///
/// Returns an error if the catalog contains conflicting registrations.
#[cfg(feature = "dev-kinetis")]
pub fn register(catalog: &mut rsemu_core::machine::Catalog) -> rsemu_core::Result<()> {
    use alloc::sync::Arc;
    use peripheral::{Block, Unit};

    macro_rules! classes {
        ($c:ident, $($ty:ty),+ $(,)?) => {
            $c.add_classes(
                |r| {
                    $(r.add(<$ty>::CLASS)?;)+
                    Ok(())
                },
                |b| {
                    $(b.bind(<$ty>::CLASS.name, |props| {
                        Ok(Arc::new(Unit::<$ty>::new(props)?))
                    })?;)+
                    Ok(())
                },
                alloc::vec![$(Unit::<$ty>::schema()),+],
            )?
        };
    }
    catalog.versioned_family("dev-kinetis", VERSION, |catalog| {
        classes!(
            catalog,
            system::System,
            port::Port,
            lpuart::Lpuart,
            ftfa::Ftfa,
            trng::Trng,
            ltc::Ltc,
            usb::Usb,
        );
        #[cfg(feature = "machine-mk82fn256")]
        {
            rsemu_cpu_arm::register(catalog)?;
            rsemu_bus::register(catalog)?;
            catalog.add_machine(&machines::MK82FN256)?;
        }
        Ok(())
    })
}

#[cfg(all(test, feature = "dev-kinetis"))]
mod tests;
