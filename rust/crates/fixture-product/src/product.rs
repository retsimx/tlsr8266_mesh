//! The fixture product: a two-command switch.
//!
//! [`FixtureProduct`] is the whole product: one [`Product`] implementation and
//! nothing else. It owns no GATT attribute (`GattId = Infallible`, empty
//! profile), no UART opcode (the platform owns the reserved range) and no
//! lamp surface (no PWM, no transition, no vendor advertisement payload).
//!
//! ## Mesh command set
//!
//! The platform hands over the canonical payload `[op, params0..params15]`
//! (the router already masked the 6-bit operation byte). Two opcodes are ours:
//!
//! | Request | Result |
//! |---|---|
//! | [`OP_QUERY`] `0x3c` | reply command [`OP_STATUS`], one byte [`PRESENT`] |
//! | [`OP_TOGGLE`] `0x3d` | reply command [`OP_STATUS`], one byte of switch state |
//!
//! Every other opcode is [`ProductResult::Ignored`]: not this product's, so the
//! platform keeps ownership. The lamp's plan sketch named `0x40`/`0x41`, but the
//! deployed protocol reserves the 6-bit range `0x00..=0x3f` for product opcodes
//! (a command byte with the `0xc0` marker set carries a three-byte opcode), so
//! the fixture uses the top of that range instead of a byte outside it.

use core::convert::Infallible;
use core::sync::atomic::{AtomicBool, Ordering};

use tlsr8266_platform::api::{
    MeshRequest, MeshResponse, PlatformEvent, Product, ProductResult, RebootIndication,
    StatusRequest, StatusResponse, UartRequest, UartResponse,
};
use tlsr8266_platform::{AttError, GattReadOutcome, GattWriteOutcome};

/// Query the switch: answered with [`PRESENT`], never applied.
pub const OP_QUERY: u8 = 0x3c;
/// Toggle the switch: the new state is the reply payload.
pub const OP_TOGGLE: u8 = 0x3d;
/// Status reply selector: the platform stamps the vendor frame around it.
pub const OP_STATUS: u8 = 0x3e;

/// The one-byte answer to [`OP_QUERY`]: "a switch is here".
pub const PRESENT: u8 = 0x01;

/// The switch state. `AtomicBool` is load/store only — no read-modify-write,
/// which TC32 does not have.
static SWITCH_ON: AtomicBool = AtomicBool::new(false);

/// Whether the switch is currently on.
pub fn is_on() -> bool {
    SWITCH_ON.load(Ordering::Relaxed)
}

/// What an unreachable product read reports.
///
/// `Infallible` is uninhabited, so no call can ever reach [`FixtureProduct`]'s
/// GATT bodies; the constants state the contract's answer without forwarding
/// the id argument, which would make the rest of the call unreachable.
pub(super) const READ_OUTCOME: GattReadOutcome = GattReadOutcome::Error(AttError::ReadNotPermitted);

/// What an unreachable product write reports.
pub(super) const WRITE_OUTCOME: GattWriteOutcome =
    GattWriteOutcome::Error(AttError::WriteNotPermitted);

/// The one product: a switch with no product-specific GATT profile.
pub struct FixtureProduct;

impl Product for FixtureProduct {
    type GattId = Infallible;

    const PROFILE: &'static [tlsr8266_platform::api::ProductAttribute<Self::GattId>] = &[];

    fn on_mesh(request: MeshRequest<'_>, response: &mut MeshResponse) -> ProductResult {
        let Some((&op, _params)) = request.payload.split_first() else {
            return ProductResult::Ignored;
        };

        match op {
            // A query is answered, not applied: the switch state does not move.
            OP_QUERY => {
                response.command = [OP_STATUS, 0, 0];
                response.payload[0] = PRESENT;
                response.len = 1;
                ProductResult::Reply
            }
            OP_TOGGLE => {
                let next = !SWITCH_ON.load(Ordering::Relaxed);
                SWITCH_ON.store(next, Ordering::Relaxed);

                response.command = [OP_STATUS, 0, 0];
                response.payload[0] = u8::from(next);
                response.len = 1;
                ProductResult::Reply
            }
            // Not ours: the platform (or another product) owns this opcode.
            _ => ProductResult::Ignored,
        }
    }

    /// The bridge runs the platform opcodes itself and forwards only the
    /// reserved `0x80..=0xFE` range here; this product answers none of them.
    fn on_uart(_request: UartRequest<'_>, _response: &mut UartResponse) -> ProductResult {
        ProductResult::Unsupported
    }

    fn on_gatt_read(
        _id: Infallible,
        _request: tlsr8266_platform::GattReadRequest<'_>,
    ) -> GattReadOutcome {
        READ_OUTCOME
    }

    fn on_gatt_write(
        _id: Infallible,
        _request: tlsr8266_platform::GattWriteRequest<'_>,
    ) -> GattWriteOutcome {
        WRITE_OUTCOME
    }

    /// The opaque status record: one byte of switch state.
    fn on_status(_request: StatusRequest, response: &mut StatusResponse) -> ProductResult {
        response.payload[0] = u8::from(is_on());
        response.len = 1;
        ProductResult::Reply
    }

    /// The fixture has no acknowledgement to indicate; platform lifecycle
    /// events change nothing a two-command switch can express.
    fn on_event(_event: PlatformEvent) {}

    /// Likewise: no lamp to restore and no indication LED to drive.
    fn on_pre_reboot(_indication: RebootIndication) {}
}

pub type FixturePlatform = tlsr8266_platform::api::Platform<FixtureProduct>;
pub type FixturePlatformGatt = tlsr8266_platform::gatt::PlatformGatt<FixtureProduct>;
pub type FixturePlatformRadio = tlsr8266_platform::coex::PlatformRadio<FixtureProduct>;

tlsr8266_platform::define_platform_tasks!(fixture_platform_tasks, FixtureProduct);

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Mutex;

    /// The switch state is one process-wide static, so the tests that move it
    /// serialize on this lock instead of depending on `--test-threads=1`.
    static TEST_LOCK: Mutex<()> = Mutex::new(());

    /// A canonical router payload: operation byte plus sixteen parameter bytes.
    fn payload(op: u8, params: [u8; 16]) -> [u8; 17] {
        let mut payload = [0_u8; 17];
        payload[0] = op;
        payload[1..].copy_from_slice(&params);
        payload
    }

    #[test]
    fn query_replies_present_and_leaves_the_switch_alone() {
        let _guard = TEST_LOCK.lock();
        SWITCH_ON.store(false, Ordering::Relaxed);
        let mut response = MeshResponse::new();

        let result = FixtureProduct::on_mesh(
            MeshRequest::new(&payload(OP_QUERY, [0xff; 16])),
            &mut response,
        );

        assert_eq!(result, ProductResult::Reply);
        assert_eq!(response.command, [OP_STATUS, 0, 0]);
        assert_eq!(response.len, 1);
        assert_eq!(&response.payload[..1], &[PRESENT]);
        assert_eq!(
            &response.payload[1..],
            &[0u8; 31],
            "the reply carries no trailing bytes"
        );
        assert!(!is_on(), "a query must not apply anything");
    }

    #[test]
    fn toggle_flips_the_state_and_answers_with_it() {
        let _guard = TEST_LOCK.lock();
        SWITCH_ON.store(false, Ordering::Relaxed);
        let mut response = MeshResponse::new();

        let first = FixtureProduct::on_mesh(
            MeshRequest::new(&payload(OP_TOGGLE, [0; 16])),
            &mut response,
        );

        assert_eq!(first, ProductResult::Reply);
        assert_eq!(response.command, [OP_STATUS, 0, 0]);
        assert_eq!(response.len, 1);
        assert_eq!(&response.payload[..1], &[1], "off -> on");
        assert!(is_on());

        let mut second = MeshResponse::new();
        let result =
            FixtureProduct::on_mesh(MeshRequest::new(&payload(OP_TOGGLE, [0; 16])), &mut second);

        assert_eq!(result, ProductResult::Reply);
        assert_eq!(&second.payload[..1], &[0], "on -> off");
        assert!(!is_on());
    }

    #[test]
    fn foreign_opcodes_are_ignored() {
        let _guard = TEST_LOCK.lock();
        SWITCH_ON.store(false, Ordering::Relaxed);

        // The lamp's own on/off opcode, an administration opcode and the OTA
        // start opcode are all somebody else's.
        for op in [
            0x10u8, // LGT_CMD_LIGHT_ONOFF
            0x17,   // LGT_CMD_LIGHT_CONFIG_GRP
            0x24,   // LGT_CMD_START_OTA_REQ
            0x00,   // the platform's status-poll opcode
        ] {
            let mut response = MeshResponse::new();
            let result =
                FixtureProduct::on_mesh(MeshRequest::new(&payload(op, [0; 16])), &mut response);

            assert_eq!(result, ProductResult::Ignored, "op {op:#04x}");
            assert_eq!(response.len, 0, "op {op:#04x} must not answer");
        }
        assert!(!is_on(), "a foreign opcode must not move the state");
    }

    #[test]
    fn an_empty_payload_is_ignored() {
        let _guard = TEST_LOCK.lock();
        let mut response = MeshResponse::new();

        let result = FixtureProduct::on_mesh(MeshRequest::new(&[]), &mut response);

        assert_eq!(result, ProductResult::Ignored);
        assert_eq!(response.len, 0);
    }

    #[test]
    fn status_reports_the_switch_state() {
        let _guard = TEST_LOCK.lock();

        SWITCH_ON.store(true, Ordering::Relaxed);
        let mut response = StatusResponse::new();
        assert_eq!(
            FixtureProduct::on_status(StatusRequest::new(0), &mut response),
            ProductResult::Reply
        );
        assert_eq!(response.len, 1);
        assert_eq!(&response.payload[..1], &[1]);

        SWITCH_ON.store(false, Ordering::Relaxed);
        let mut response = StatusResponse::new();
        assert_eq!(
            FixtureProduct::on_status(StatusRequest::new(0), &mut response),
            ProductResult::Reply
        );
        assert_eq!(response.len, 1);
        assert_eq!(&response.payload[..1], &[0]);
        assert_eq!(
            &response.payload[1..],
            &[0u8; 31],
            "the status record is exactly one byte"
        );
    }

    #[test]
    fn uart_is_unsupported() {
        let _guard = TEST_LOCK.lock();
        let mut response = UartResponse::new();

        assert_eq!(
            FixtureProduct::on_uart(UartRequest::new(&[0x80]), &mut response),
            ProductResult::Unsupported
        );
    }

    #[test]
    fn profile_is_empty_and_gatt_answers_are_permission_errors() {
        let _guard = TEST_LOCK.lock();

        assert_eq!(FixtureProduct::PROFILE.len(), 0);
        assert_eq!(
            READ_OUTCOME,
            GattReadOutcome::Error(AttError::ReadNotPermitted)
        );
        assert_eq!(
            WRITE_OUTCOME,
            GattWriteOutcome::Error(AttError::WriteNotPermitted)
        );
        assert_eq!(core::mem::size_of::<FixturePlatformGatt>(), 0);
        assert_eq!(core::mem::size_of::<FixturePlatformRadio>(), 0);
    }
}
