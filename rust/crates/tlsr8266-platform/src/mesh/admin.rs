//! Administrative pairing actions that end in a reboot: kick-out and factory
//! reset.
//!
//! The firmware owns the reset policy and the sector erase; the platform owns
//! the pairing record that a kick-out rewrites and tells the product how it
//! ended, so the product never calls a pairing flash function.

use crate::api::{FactoryResult, PairingEvent, Product};
use crate::mesh::events;
use crate::mesh::persistence::write_out_of_mesh_credentials;

/// Finish a kick-out after the configuration sectors were erased.
///
/// When `write_out_of_mesh` is set the out-of-mesh credentials are written into
/// the freshly erased pairing sector; otherwise the sector stays erased. The
/// product is then told how it went (and indicates it) through
/// [`FactoryResult::KickedOut`]. The caller reboots afterwards.
///
/// Order is fixed: erase (caller), credential write, indication, reboot
/// (caller). No lock is held across the flash writes or the indication.
pub fn complete_kick_out<P: Product>(write_out_of_mesh: bool) {
    let out_of_mesh_written = write_out_of_mesh && write_out_of_mesh_credentials();
    events::emit::<P>(PairingEvent::FactoryResult(FactoryResult::KickedOut {
        out_of_mesh_written,
    }));
}

/// Report a completed factory reset (the sectors were erased) to the product,
/// which indicates it. The caller reboots afterwards.
pub fn complete_factory_reset<P: Product>() {
    events::emit::<P>(PairingEvent::FactoryResult(FactoryResult::FactoryReset));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::api::PlatformEvent;
    use crate::ota::test_product::{take_events, TestProduct};
    use crate::reset_radio_state_for_test;
    use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;
    use tlsr8266_radio::radio_config;

    fn reset() {
        reset_radio_state_for_test();
        FakeFlash::reset();
        let _ = take_events();
    }

    fn pairing_flag_byte() -> u8 {
        let mut byte = [0u8; 1];
        FakeFlash::read_slice(radio_config().flash_adr_pairing, &mut byte);
        byte[0]
    }

    /// Out-of-mesh kick-out: the record is committed, then the product is told.
    #[test]
    fn kick_out_with_out_of_mesh_writes_the_record_and_reports_it() {
        reset();
        assert_ne!(pairing_flag_byte(), radio_config().pair_valid_flag);

        complete_kick_out::<TestProduct>(true);

        assert_eq!(pairing_flag_byte(), radio_config().pair_valid_flag);
        assert_eq!(
            take_events().as_slice(),
            &[PlatformEvent::Pairing(PairingEvent::FactoryResult(
                FactoryResult::KickedOut {
                    out_of_mesh_written: true
                }
            ))]
        );
    }

    /// A kick-out that only erases leaves the sector blank and says so.
    #[test]
    fn kick_out_without_out_of_mesh_leaves_the_sector_erased() {
        reset();

        complete_kick_out::<TestProduct>(false);

        assert_ne!(pairing_flag_byte(), radio_config().pair_valid_flag);
        assert_eq!(
            take_events().as_slice(),
            &[PlatformEvent::Pairing(PairingEvent::FactoryResult(
                FactoryResult::KickedOut {
                    out_of_mesh_written: false
                }
            ))]
        );
    }

    #[test]
    fn factory_reset_is_reported_without_touching_the_pairing_record() {
        reset();

        complete_factory_reset::<TestProduct>();

        assert_ne!(pairing_flag_byte(), radio_config().pair_valid_flag);
        assert_eq!(
            take_events().as_slice(),
            &[PlatformEvent::Pairing(PairingEvent::FactoryResult(
                FactoryResult::FactoryReset
            ))]
        );
    }
}
