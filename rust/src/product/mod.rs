//! Minimal light product composition shell.
//!
//! [`LightProduct`] is the whole product: one [`Product`] implementation, split
//! across one submodule per contract method family (`mesh`, `uart`, `gatt`,
//! `status`, `events`). The split is by *layer*, not by feature: the mesh adapter
//! names only the lamp decoder, the event adapter names only the indication and
//! pairing seams, and neither has to know how the other works. This module stays
//! the single place where the composition is declared and where the platform's
//! generic tasks are instantiated.

mod events;
mod gatt;
mod mesh;
mod status;
mod uart;

use core::convert::Infallible;

use tlsr8266_platform::api::{
    MeshRequest, MeshResponse, PlatformEvent, Product, ProductResult, RebootIndication,
    StatusRequest, StatusResponse, UartRequest, UartResponse,
};
use tlsr8266_platform::{GattReadOutcome, GattReadRequest, GattWriteOutcome, GattWriteRequest};

/// The one product: a CCT lamp with no product-specific GATT profile.
pub struct LightProduct;

impl Product for LightProduct {
    type GattId = Infallible;

    const PROFILE: &'static [tlsr8266_platform::CompiledAttr<
        tlsr8266_platform::gatt::AttrBinding<Self::GattId>,
    >] = &[];

    fn on_mesh(request: MeshRequest<'_>, response: &mut MeshResponse) -> ProductResult {
        mesh::on_mesh(request, response)
    }

    fn on_uart(request: UartRequest<'_>, response: &mut UartResponse) -> ProductResult {
        uart::on_uart(request, response)
    }

    /// `Infallible` is uninhabited, so no call can ever reach this body; it
    /// still states the contract's answer without forwarding the id argument,
    /// which would make the rest of the call unreachable.
    fn on_gatt_read(_id: Infallible, _request: GattReadRequest<'_>) -> GattReadOutcome {
        gatt::READ_OUTCOME
    }

    /// See [`Self::on_gatt_read`]: the id argument can never exist.
    fn on_gatt_write(_id: Infallible, _request: GattWriteRequest<'_>) -> GattWriteOutcome {
        gatt::WRITE_OUTCOME
    }

    fn on_status(request: StatusRequest, response: &mut StatusResponse) -> ProductResult {
        status::on_status(request, response)
    }

    fn on_event(event: PlatformEvent) {
        events::on_event(event)
    }

    fn on_pre_reboot(indication: RebootIndication) {
        events::on_pre_reboot(indication)
    }
}

pub type LightPlatform = tlsr8266_platform::api::Platform<LightProduct>;
pub type LightPlatformGatt = tlsr8266_platform::gatt::PlatformGatt<LightProduct>;
pub type LightPlatformRadio = tlsr8266_platform::coex::PlatformRadio<LightProduct>;

tlsr8266_platform::define_platform_tasks!(light_platform_tasks, LightProduct);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn profile_is_empty() {
        assert_eq!(LightProduct::PROFILE.len(), 0);
    }

    #[test]
    fn platform_shells_are_zero_sized() {
        assert_eq!(core::mem::size_of::<LightPlatformGatt>(), 0);
        assert_eq!(core::mem::size_of::<LightPlatformRadio>(), 0);
    }
}
