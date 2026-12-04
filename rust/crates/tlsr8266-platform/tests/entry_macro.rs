//! One `entry!` expansion, compiled on the host.
//!
//! The macro emits the panic handler (target-only), `main_entrypoint`,
//! `irq_handler`, the `tlsr8266_handle_system_interrupts` fan-out, the
//! out-of-line `handle_system_timer_irq` shim and the concrete task wrappers.
//! This test only proves the expansion is well-formed for a real product type;
//! it never calls the ABI entry points.

use tlsr8266_platform::api::{MeshRequest, MeshResponse, Product, ProductAttribute};
use tlsr8266_platform::runtime::Spawner;

/// The minimal product the expansion needs.
struct TestEntryProduct;

impl Product for TestEntryProduct {
    type GattId = core::convert::Infallible;

    const PROFILE: &'static [ProductAttribute<Self::GattId>] = &[];

    fn on_mesh(_request: MeshRequest, _response: &mut MeshResponse) {}
}

/// The product's root task, in the shape `entry!` spawns.
#[embassy_executor::task]
async fn test_main(_spawner: Spawner) {}

tlsr8266_platform::entry!(product = TestEntryProduct, main = test_main);

#[test]
fn entry_macro_expansion_compiles_on_host() {
    // Referencing the generated task module proves `define_platform_tasks!` ran
    // inside the expansion with the product type substituted.
    let _ = core::any::type_name_of_val(&__tlsr8266_platform_tasks::mesh_rx);
    let _ = core::any::type_name_of_val(&__tlsr8266_platform_tasks::uart_tx);
}
