//! Minimal light product composition shell.
//!
//! [`LightProduct`] is the whole product: one [`Product`] implementation, split
//! across one submodule per contract method it actually implements (`mesh`,
//! `events`). The split is by *layer*, not by feature: the mesh adapter names
//! only the lamp decoder, the event adapter names only the indication and
//! pairing seams, and neither has to know how the other works. Every other
//! contract method is a platform default and has no lamp body at all.
//!
//! This module stays the single place where the composition is declared and
//! where the platform's generic tasks are instantiated.

mod events;
mod mesh;

use core::convert::Infallible;

use tlsr8266_platform::api::{MeshRequest, MeshResponse, PlatformEvent, Product, RebootIndication};

/// The one product: a CCT lamp with no product-specific GATT profile.
pub struct LightProduct;

impl Product for LightProduct {
    /// The lamp serves no product-owned GATT attribute, so the id type is
    /// uninhabited and [`Self::PROFILE`] is empty. Every read and write is
    /// therefore refused by the contract defaults.
    type GattId = Infallible;

    const PROFILE: &'static [tlsr8266_platform::api::ProductAttribute<Self::GattId>] = &[];

    fn on_mesh(request: MeshRequest, response: &mut MeshResponse) {
        mesh::on_mesh(request, response)
    }

    fn on_event(event: PlatformEvent) {
        events::on_event(event)
    }

    fn on_irq(sources: tlsr8266_platform::api::ProductIrqSources) {
        if sources.is_tmr1() {
            crate::light::transition_step();
        }
    }

    fn on_pre_reboot(indication: RebootIndication) {
        events::on_pre_reboot(indication)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn profile_is_empty() {
        assert_eq!(LightProduct::PROFILE.len(), 0);
    }

    #[test]
    fn platform_shells_are_zero_sized() {
        assert_eq!(
            core::mem::size_of::<tlsr8266_platform::gatt::PlatformGatt<LightProduct>>(),
            0
        );
        assert_eq!(
            core::mem::size_of::<tlsr8266_platform::coex::PlatformRadio<LightProduct>>(),
            0
        );
    }
}
