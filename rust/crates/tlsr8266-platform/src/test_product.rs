//! The one product double shared by the platform host tests.
//!
//! Consolidating these copies is the biggest single win in F-17: nine modules
//! used to carry their own `impl Product` (a no-op with an event recorder in
//! `ota/test_product.rs`, plus a private copy per module that needed one), and
//! every contract change had to be repeated in all of them. One crate-level
//! double now records everything the tests observe — platform events,
//! pre-reboot indications and mesh dispatch count — so a test asserts product
//! behaviour through one recorder instead of growing another copy.
//!
//! The doubles that remain local genuinely need different behaviour: the
//! repair probe observes lock depth, the router and bridge record a request and
//! can return a canned reply, the GATT product owns attributes, and the UART
//! runtime product answers so the reply path is exercised. Each of those now
//! implements only the trait methods it uses.

use core::sync::atomic::{AtomicU32, Ordering};

use tlsr8266_hal::common::sync::CriticalSectionMutex;

use crate::api::{
    MeshRequest, MeshResponse, PlatformEvent, Product, ProductAttribute, RebootIndication,
};

/// A no-op product that records what the platform delivered to it.
pub(crate) struct TestProduct;

/// Every event the test product received since the last [`take_events`].
static EVENTS: CriticalSectionMutex<heapless::Vec<PlatformEvent, 16>> =
    CriticalSectionMutex::new(heapless::Vec::new());

/// Every pre-reboot indication the test product received since the last
/// [`take_reboots`].
static REBOOTS: CriticalSectionMutex<heapless::Vec<RebootIndication, 4>> =
    CriticalSectionMutex::new(heapless::Vec::new());

/// How many locally addressed mesh commands reached [`Product::on_mesh`].
static MESH_CALLS: AtomicU32 = AtomicU32::new(0);

/// Drain the events the test product received, oldest first.
pub(crate) fn take_events() -> heapless::Vec<PlatformEvent, 16> {
    core::mem::take(&mut *EVENTS.lock())
}

/// Drain the pre-reboot indications the test product received, oldest first.
pub(crate) fn take_reboots() -> heapless::Vec<RebootIndication, 4> {
    core::mem::take(&mut *REBOOTS.lock())
}

/// Snapshot the pre-reboot indications without draining them.
pub(crate) fn reboots() -> heapless::Vec<RebootIndication, 4> {
    REBOOTS.lock().clone()
}

/// How many mesh commands the test product received since the last [`reset`].
pub(crate) fn mesh_calls() -> u32 {
    MESH_CALLS.load(Ordering::Relaxed)
}

/// Clear every recorder.
pub(crate) fn reset() {
    let _ = take_events();
    let _ = take_reboots();
    MESH_CALLS.store(0, Ordering::Relaxed);
}

impl Product for TestProduct {
    type GattId = ();

    const PROFILE: &'static [ProductAttribute<Self::GattId>] = &[];

    fn on_mesh(_request: MeshRequest, _response: &mut MeshResponse) {
        MESH_CALLS.fetch_add(1, Ordering::Relaxed);
    }

    fn on_event(event: PlatformEvent) {
        let _ = EVENTS.lock().push(event);
    }

    fn on_pre_reboot(indication: RebootIndication) {
        let _ = REBOOTS.lock().push(indication);
    }
}
