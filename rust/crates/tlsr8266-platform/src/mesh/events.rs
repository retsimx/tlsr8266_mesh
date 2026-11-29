//! Pairing events on their way to the product.
//!
//! Pairing code that runs without a product type in scope (the GATT pair
//! protocol, the delete policy) records what happened with [`raise`]. The
//! seam that does know the product (`PlatformRadio<P>`, or a repair entry
//! point generic over `P`) delivers the records with [`deliver`] as soon as the
//! pairing call returns, so the product sees every event synchronously, in the
//! order it was raised, and in the same context (IRQ or task) the old
//! callback ran in.
//!
//! No registration and no function pointer: delivery is a monomorphised call
//! to `Product::on_event`, so `sdk/stack_analysis.py` follows it as a direct
//! edge.

use heapless::Deque;
use tlsr8266_hal::common::sync::CriticalSectionMutex;

use crate::api::{PairingEvent, PlatformEvent, Product};

/// More events than any one pairing call can raise (at most two).
const PENDING_CAPACITY: usize = 4;

static PENDING: CriticalSectionMutex<Deque<PairingEvent, PENDING_CAPACITY>> =
    CriticalSectionMutex::new(Deque::new());

/// Record an event for the next [`deliver`]. A full queue drops the new event;
/// that cannot happen while every pairing entry point delivers on return.
pub(crate) fn raise(event: PairingEvent) {
    let _ = PENDING.lock().push_back(event);
}

/// Hand every recorded event to the product, oldest first.
///
/// The queue lock is released before each callback: the product reacts by
/// touching the node table, the LED and flash.
pub(crate) fn deliver<P: Product>() {
    loop {
        let next = PENDING.lock().pop_front();
        match next {
            Some(event) => P::on_event(PlatformEvent::Pairing(event)),
            None => break,
        }
    }
}

/// Raise and deliver one event at exactly this point in the caller's sequence.
pub(crate) fn emit<P: Product>(event: PairingEvent) {
    raise(event);
    deliver::<P>();
}

/// Drop every undelivered event (host tests).
#[cfg(not(target_os = "none"))]
pub(crate) fn clear_for_test() {
    while PENDING.lock().pop_front().is_some() {}
}

/// Copy every undelivered event without consuming it (host tests).
#[cfg(test)]
pub(crate) fn peek_for_test() -> heapless::Vec<PairingEvent, PENDING_CAPACITY> {
    PENDING.lock().iter().copied().collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::api::{AdminAction, CredentialChange};
    use crate::ota::test_product::{take_events, TestProduct};

    fn fresh() {
        clear_for_test();
        let _ = take_events();
    }

    /// Events reach the product synchronously on delivery, oldest first, and
    /// only once.
    #[test]
    fn deliver_hands_raised_events_to_the_product_in_order() {
        fresh();
        raise(PairingEvent::AdminAction(AdminAction::PairingDeleted));
        raise(PairingEvent::CredentialsChanged(
            CredentialChange::Provisioned,
        ));
        assert!(
            take_events().is_empty(),
            "raise alone does not call the product"
        );

        deliver::<TestProduct>();

        assert_eq!(
            take_events().as_slice(),
            &[
                PlatformEvent::Pairing(PairingEvent::AdminAction(AdminAction::PairingDeleted)),
                PlatformEvent::Pairing(PairingEvent::CredentialsChanged(
                    CredentialChange::Provisioned
                )),
            ]
        );
        deliver::<TestProduct>();
        assert!(take_events().is_empty(), "an event is delivered once");
    }

    #[test]
    fn emit_delivers_at_once() {
        fresh();
        emit::<TestProduct>(PairingEvent::CredentialsChanged(CredentialChange::Reloaded));
        assert_eq!(
            take_events().as_slice(),
            &[PlatformEvent::Pairing(PairingEvent::CredentialsChanged(
                CredentialChange::Reloaded
            ))]
        );
    }

    #[test]
    fn a_full_queue_drops_new_events_instead_of_panicking() {
        fresh();
        for _ in 0..PENDING_CAPACITY + 3 {
            raise(PairingEvent::AdminAction(AdminAction::PairingDeleted));
        }
        deliver::<TestProduct>();
        assert_eq!(take_events().len(), PENDING_CAPACITY);
    }
}
