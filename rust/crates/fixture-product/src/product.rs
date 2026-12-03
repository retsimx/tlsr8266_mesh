//! The fixture product: a two-command switch.
//!
//! [`FixtureProduct`] is the whole product: one [`Product`] implementation and
//! nothing else. It owns no GATT attribute (`GattId = Infallible`, empty
//! profile), no lamp surface (no PWM, no transition, no vendor advertisement
//! payload) and no command outside the tables below. Platform lifecycle events
//! and the pre-reboot hook keep their default empty bodies: a switch has no
//! acknowledgement to indicate, no lamp to restore and no indication LED to
//! drive.
//!
//! ## Mesh command set
//!
//! The platform hands over the [`MeshRequest`] it already decoded: the 6-bit
//! operation byte plus the zero-padded parameter block. Two opcodes are ours:
//!
//! | Request | Reply |
//! |---|---|
//! | [`OP_QUERY`] `0x3c` | command [`OP_STATUS`], one byte [`PRESENT`] |
//! | [`OP_TOGGLE`] `0x3d` | command [`OP_STATUS`], one byte of switch state |
//!
//! Every other opcode leaves the response empty, so the platform sends nothing
//! and keeps ownership of it. A toggle also publishes the new state through
//! [`tlsr8266_platform::mesh::node::update_local_status`], so the node record
//! this device advertises carries the real switch state.
//!
//! Both opcodes sit at the top of the 6-bit range: the lamp's plan sketch named
//! `0x40`/`0x41`, but `0x00..=0x3f` is the product command space (a command byte
//! with the `0xc0` marker set carries a three-byte opcode), minus the platform's
//! `RESERVED_MESH_OPS`. `0x3c`, `0x3d` and `0x3e` are free, so the fixture uses
//! the top of that range instead of a byte outside it. A reserved op is never
//! delivered to `on_mesh` and is refused as a reply.
//!
//! ## UART command set
//!
//! The bridge runs the platform opcodes itself and forwards only the reserved
//! `0x80..=0xFE` range here. One opcode is ours:
//!
//! | Request | Reply |
//! |---|---|
//! | [`OP_READ_STATE`] `0x80` | one byte: `1` when on, `0` when off |
//!
//! Every other opcode leaves the response empty (no reply). The platform frames
//! a reply with the request's own opcode, so the payload is the state byte and
//! nothing else.

use core::convert::Infallible;
use core::sync::atomic::{AtomicBool, Ordering};

use tlsr8266_platform::api::{MeshRequest, MeshResponse, Product, UartRequest, UartResponse};

/// Query the switch: answered with [`PRESENT`], never applied.
pub const OP_QUERY: u8 = 0x3c;
/// Toggle the switch: the new state is the reply payload.
pub const OP_TOGGLE: u8 = 0x3d;
/// Status reply selector: the platform stamps the vendor frame around it.
pub const OP_STATUS: u8 = 0x3e;

/// Read the switch state over UART: replies one byte, `1` for on.
pub const OP_READ_STATE: u8 = 0x80;

/// The one-byte answer to [`OP_QUERY`]: "a switch is here".
pub const PRESENT: u8 = 0x01;

/// The switch state. `AtomicBool` is load/store only — no read-modify-write,
/// which TC32 does not have.
static SWITCH_ON: AtomicBool = AtomicBool::new(false);

/// Whether the switch is currently on.
pub fn is_on() -> bool {
    SWITCH_ON.load(Ordering::Relaxed)
}

/// The one product: a switch with no product-specific GATT profile.
pub struct FixtureProduct;

impl Product for FixtureProduct {
    type GattId = Infallible;

    const PROFILE: &'static [tlsr8266_platform::api::ProductAttribute<Self::GattId>] = &[];

    fn on_mesh(request: MeshRequest, response: &mut MeshResponse) {
        match request.op {
            // A query is answered, not applied: the switch state does not move.
            OP_QUERY => {
                response.op = OP_STATUS;
                response.payload[0] = PRESENT;
                response.len = 1;
            }
            OP_TOGGLE => {
                let next = !SWITCH_ON.load(Ordering::Relaxed);
                SWITCH_ON.store(next, Ordering::Relaxed);
                tlsr8266_platform::mesh::node::update_local_status([u8::from(next), 0x00]);

                response.op = OP_STATUS;
                response.payload[0] = u8::from(next);
                response.len = 1;
            }
            // Not ours: the platform (or another product) owns this opcode.
            _ => {}
        }
    }

    fn on_uart(request: UartRequest<'_>, response: &mut UartResponse) {
        if request.op == OP_READ_STATE {
            response.payload[0] = u8::from(is_on());
            response.len = 1;
        }
    }
}

pub type FixturePlatformRadio = tlsr8266_platform::coex::PlatformRadio<FixtureProduct>;

tlsr8266_platform::define_platform_tasks!(fixture_platform_tasks, FixtureProduct);

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Mutex;
    use tlsr8266_platform::mesh::node;
    use tlsr8266_platform::mesh::observations;

    /// The switch state is one process-wide static, so the tests that move it
    /// serialize on this lock instead of depending on `--test-threads=1`.
    static TEST_LOCK: Mutex<()> = Mutex::new(());

    /// Put the process-wide node table and observation path back to their
    /// power-on state so the suite does not depend on test order.
    fn reset_published_status() {
        node::reset_for_test();
        observations::set_enabled(false);
    }

    /// The status pair the node table holds for this device (index 0): what the
    /// platform advertises, reports over BLE and forwards to the UART host.
    fn published_status() -> [u8; 2] {
        node::MESH_NODE_ST.lock()[0].val.par
    }

    fn mesh_response(op: u8) -> MeshResponse {
        let mut response = MeshResponse::new();
        FixtureProduct::on_mesh(
            MeshRequest {
                op,
                params: [0; 16],
            },
            &mut response,
        );
        response
    }

    #[test]
    fn query_replies_present_and_leaves_the_switch_alone() {
        let _guard = TEST_LOCK.lock();
        SWITCH_ON.store(false, Ordering::Relaxed);

        let response = mesh_response(OP_QUERY);

        assert_eq!(response.op, OP_STATUS);
        assert_eq!(response.len, 1);
        assert_eq!(&response.payload[..1], &[PRESENT]);
        assert_eq!(
            &response.payload[1..],
            &[0u8; 7],
            "the reply carries no trailing bytes"
        );
        assert!(!is_on(), "a query must not apply anything");
    }

    #[test]
    fn toggle_flips_the_state_and_answers_with_it() {
        let _guard = TEST_LOCK.lock();
        SWITCH_ON.store(false, Ordering::Relaxed);

        let first = mesh_response(OP_TOGGLE);

        assert_eq!(first.op, OP_STATUS);
        assert_eq!(first.len, 1);
        assert_eq!(&first.payload[..1], &[1], "off -> on");
        assert!(is_on());

        let second = mesh_response(OP_TOGGLE);

        assert_eq!(&second.payload[..1], &[0], "on -> off");
        assert!(!is_on());
    }

    /// The regression this migration exists for: the fixture must publish its
    /// state, not leave the node advertising `[0, 0]` forever.
    #[test]
    fn toggle_publishes_status_to_the_node_table() {
        let _guard = TEST_LOCK.lock();
        SWITCH_ON.store(false, Ordering::Relaxed);
        reset_published_status();
        assert_eq!(published_status(), [0, 0], "power-on record");

        mesh_response(OP_TOGGLE);
        assert_eq!(published_status(), [1, 0], "on");

        mesh_response(OP_TOGGLE);
        assert_eq!(published_status(), [0, 0], "off");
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
            let response = mesh_response(op);

            assert_eq!(response.len, 0, "op {op:#04x} must not answer");
        }
        assert!(!is_on(), "a foreign opcode must not move the state");
    }

    #[test]
    fn uart_read_state_replies_one_byte() {
        let _guard = TEST_LOCK.lock();

        SWITCH_ON.store(true, Ordering::Relaxed);
        let mut response = UartResponse::new();
        FixtureProduct::on_uart(
            UartRequest {
                op: OP_READ_STATE,
                payload: &[],
            },
            &mut response,
        );
        assert_eq!(response.len, 1);
        assert_eq!(&response.payload[..1], &[1]);

        SWITCH_ON.store(false, Ordering::Relaxed);
        let mut response = UartResponse::new();
        FixtureProduct::on_uart(
            UartRequest {
                op: OP_READ_STATE,
                payload: &[],
            },
            &mut response,
        );
        assert_eq!(response.len, 1);
        assert_eq!(&response.payload[..1], &[0]);
    }

    #[test]
    fn other_uart_opcodes_are_not_answered() {
        let _guard = TEST_LOCK.lock();
        SWITCH_ON.store(true, Ordering::Relaxed);

        for op in [0x81u8, 0xfe, 0x00] {
            let mut response = UartResponse::new();
            FixtureProduct::on_uart(UartRequest { op, payload: &[] }, &mut response);

            assert_eq!(response.len, 0, "op {op:#04x} must not answer");
        }
    }

    #[test]
    fn profile_is_empty() {
        assert_eq!(FixtureProduct::PROFILE.len(), 0);
    }
}
