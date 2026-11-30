//! GATT ingress for the light product.
//!
//! The product contributes no attribute (`PROFILE` is empty), so no handle can
//! carry [`Infallible`] here: the platform's 28 handles all belong to it. Both
//! hooks still have to exist and stay total, and each reports the permission
//! error an unknown attribute would.
//!
//! [`Infallible`] is uninhabited, so the answer is a named constant the test can
//! check: the hooks cannot be *called* on the host, but the value they return
//! is still pinned.

use tlsr8266_platform::{AttError, GattReadOutcome, GattWriteOutcome};

/// What an unreachable product read reports.
///
/// `pub(super)` so the `Product` impl can answer with the constant directly:
/// forwarding the uninhabited id argument would make everything after it
/// unreachable and would need an `#[allow(unreachable_code)]` to compile.
pub(super) const READ_OUTCOME: GattReadOutcome = GattReadOutcome::Error(AttError::ReadNotPermitted);

/// What an unreachable product write reports.
pub(super) const WRITE_OUTCOME: GattWriteOutcome =
    GattWriteOutcome::Error(AttError::WriteNotPermitted);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gatt_read_and_write_are_not_permitted() {
        assert_eq!(
            READ_OUTCOME,
            GattReadOutcome::Error(AttError::ReadNotPermitted),
            "an empty product slice has no readable handle"
        );
        assert_eq!(
            WRITE_OUTCOME,
            GattWriteOutcome::Error(AttError::WriteNotPermitted),
            "an empty product slice has no writable handle"
        );
    }
}
