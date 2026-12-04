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
use tlsr8266_radio::host_mmio::FakeMmio;

use crate::api::{
    MeshRequest, MeshResponse, PlatformEvent, Product, ProductAttribute, ProductIrqSources,
    RebootIndication,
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

/// Every product interrupt set the test product received since the last
/// [`take_irq_sources`].
static IRQ_SOURCES: CriticalSectionMutex<heapless::Vec<ProductIrqSources, 4>> =
    CriticalSectionMutex::new(heapless::Vec::new());

/// How many locally addressed mesh commands reached [`Product::on_mesh`].
static MESH_CALLS: AtomicU32 = AtomicU32::new(0);

/// How many times [`Product::on_irq`] ran since the last [`take_irq_calls`].
static IRQ_CALLS: AtomicU32 = AtomicU32::new(0);

/// The MMIO write count observed when [`Product::on_irq`] last ran.
///
/// A platform test can compare this with the index of the acknowledgement write
/// to prove the source was cleared *before* the product was called.
static IRQ_WRITE_MARK: AtomicU32 = AtomicU32::new(0);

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

/// Drain the product interrupt sets the test product received, oldest first.
pub(crate) fn take_irq_sources() -> heapless::Vec<ProductIrqSources, 4> {
    core::mem::take(&mut *IRQ_SOURCES.lock())
}

/// How many `on_irq` calls the test product received, and clear the counter.
pub(crate) fn take_irq_calls() -> u32 {
    IRQ_CALLS.swap(0, Ordering::Relaxed)
}

/// The MMIO write count observed at the last `on_irq` call.
pub(crate) fn irq_write_mark() -> u32 {
    IRQ_WRITE_MARK.load(Ordering::Relaxed)
}

/// Clear every recorder.
pub(crate) fn reset() {
    let _ = take_events();
    let _ = take_reboots();
    let _ = take_irq_sources();
    MESH_CALLS.store(0, Ordering::Relaxed);
    IRQ_CALLS.store(0, Ordering::Relaxed);
    IRQ_WRITE_MARK.store(0, Ordering::Relaxed);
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

    fn on_irq(sources: ProductIrqSources) {
        // Capture the log length first: the test compares it with the index of
        // the platform's acknowledgement write.
        IRQ_WRITE_MARK.store(FakeMmio::writes().len() as u32, Ordering::Relaxed);
        IRQ_CALLS.fetch_add(1, Ordering::Relaxed);
        let _ = IRQ_SOURCES.lock().push(sources);
    }

    fn on_pre_reboot(indication: RebootIndication) {
        let _ = REBOOTS.lock().push(indication);
    }
}
