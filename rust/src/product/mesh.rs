//! Mesh ingress for the light product.
//!
//! The platform hands over a [`MeshRequest`]: the vendor operation byte it
//! already masked to `0..=0x3f`, plus the sixteen zero-padded parameter bytes.
//! Only the lamp decodes it here. Administration opcodes (group tables, device
//! address, MAC, kick-out, pairing) belong to the composition root, so this
//! adapter never inspects one — a frame whose opcode is not a lamp opcode is
//! simply not ours.
//!
//! Decoding happens here; execution does not. The callback runs in the Embassy
//! `mesh_rx` task, in thread mode, so it is not an interrupt — but it still only
//! queues the batch for the lamp task, because that task is the sole owner of
//! the lamp lock and the PWM. Applying a batch from any other context would race
//! the transition controller and its persistence decision.
//!
//! The status query is the one request answered in place: its reply is an
//! operation selector plus six payload bytes read from the current lamp state,
//! and the platform envelopes and transmits it. This module never writes a
//! frame header, source, destination or sequence number.

use mesh_protocol::legacy::light::{LGT_CMD_LIGHT_READ_STATUS, LGT_CMD_LIGHT_STATUS};
use tlsr8266_platform::api::{MeshRequest, MeshResponse};

use crate::light;

pub(super) fn on_mesh(request: MeshRequest, response: &mut MeshResponse) {
    // The platform has already validated the frame and masked the operation;
    // the byte is used exactly as the lamp has always read it.
    let op = request.op;

    // A status query is answered, not applied: no lamp command is queued and no
    // transition starts.
    if op == LGT_CMD_LIGHT_READ_STATUS {
        build_status_reply(response);
        return;
    }

    // `None` is an opcode this product does not own, so nothing reaches the
    // queue and the response stays empty (`len == 0` is the platform's "no
    // reply"). `Some(batch)` is a lamp frame and is enqueued even when every slot
    // is `None`: a `SET_LIGHT` frame with no mask bit still re-applies the lamp
    // level in one transition, exactly as it always has.
    let Some(batch) = light::decode_light_command(op, &request.params) else {
        return;
    };

    light::send_light_commands(batch);
}

/// Fill the status answer from the lamp's current state.
///
/// The six payload bytes are the legacy `val[3..9]` body: little-endian
/// cool-white, warm-white and brightness, each the 16-bit fixed-point value.
/// `op` only selects the operation — the platform stamps the vendor frame,
/// source, destination, sequence, ACK and retry.
fn build_status_reply(response: &mut MeshResponse) {
    let state = light::transitions::get_current_light_state();

    response.op = LGT_CMD_LIGHT_STATUS;
    response.payload[0..2].copy_from_slice(&state.cw.to_num::<u16>().to_le_bytes());
    response.payload[2..4].copy_from_slice(&state.ww.to_num::<u16>().to_le_bytes());
    response.payload[4..6].copy_from_slice(&state.brightness.to_num::<u16>().to_le_bytes());
    response.len = 6;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::light::transitions::{is_light_off, light_onoff_hw};
    use mesh_protocol::legacy::light::{
        LGT_CMD_LIGHT_ONOFF, LGT_CMD_SET_LIGHT, LIGHT_ADD_GRP_PARAM, LIGHT_OFF_PARAM,
        LIGHT_ON_PARAM,
    };
    use mesh_protocol::legacy::platform::LGT_CMD_LIGHT_CONFIG_GRP;

    /// A request with `op` and a parameter block.
    fn request(op: u8, params: [u8; 16]) -> MeshRequest {
        MeshRequest { op, params }
    }

    /// How many lamp transitions the fake device saw started.
    ///
    /// `tmr1_start` zeroes the 32-bit TMR1 tick counter (0x634) once per
    /// `begin_transition_inner` / `light_onoff_inner`, so the count of those
    /// writes is the count of lamp transitions.
    fn transition_starts() -> usize {
        tlsr8266_pac::fake_mmio::FakeMmio::writes()
            .into_iter()
            .filter(|write| {
                write.addr == (0x634 | tlsr8266_pac::REG_BASE_ADDR)
                    && write.width == 4
                    && write.value == 0
            })
            .count()
    }

    /// A dark lamp answers with all three 16-bit fields zero. The reply is an
    /// operation plus payload only: no frame header, and no lamp command queued.
    #[test]
    fn mesh_answers_a_dark_lamp_status_query() {
        crate::light::reset_for_test();
        crate::light::transitions::begin_transition(0, 0, 0);
        let mut response = MeshResponse::new();

        super::on_mesh(request(LGT_CMD_LIGHT_READ_STATUS, [0u8; 16]), &mut response);

        assert_eq!(response.op, LGT_CMD_LIGHT_STATUS);
        assert_eq!(response.len, 6);
        assert_eq!(
            &response.payload[..6],
            &[0, 0, 0, 0, 0, 0],
            "cw, ww and brightness are zero"
        );
        assert_eq!(
            &response.payload[6..],
            &[0u8; 2],
            "the reply carries no trailing bytes"
        );
        assert!(
            crate::light::transitions::LIGHT_CMD_CHANNEL
                .try_receive()
                .is_err(),
            "a status query queues no lamp command"
        );
    }

    /// A lit, mixed-colour lamp reports the same little-endian `val[3..9]` body
    /// the legacy status builder wrote: cw, ww, then brightness.
    #[test]
    fn mesh_answers_a_mixed_lamp_status_query() {
        crate::light::reset_for_test();
        crate::light::transitions::begin_transition(8767, 24000, 16384);
        tlsr8266_pac::fake_mmio::FakeMmio::clear_writes();
        let mut response = MeshResponse::new();

        super::on_mesh(
            request(LGT_CMD_LIGHT_READ_STATUS, [0xffu8; 16]),
            &mut response,
        );

        assert_eq!(response.op, LGT_CMD_LIGHT_STATUS);
        assert_eq!(response.len, 6);
        assert_eq!(&response.payload[0..2], &8767u16.to_le_bytes(), "cw");
        assert_eq!(&response.payload[2..4], &24000u16.to_le_bytes(), "ww");
        assert_eq!(
            &response.payload[4..6],
            &16384u16.to_le_bytes(),
            "brightness"
        );
        assert_eq!(
            &response.payload[6..],
            &[0u8; 2],
            "the request parameters never leak into the reply"
        );
        assert_eq!(
            transition_starts(),
            0,
            "answering a status query must not drive the lamp"
        );
    }

    #[test]
    fn mesh_queues_the_lamp_command_without_applying_it() {
        crate::light::reset_for_test();
        let mut params = [0_u8; 16];
        params[0] = LIGHT_ON_PARAM;
        let mut response = MeshResponse::new();

        super::on_mesh(request(LGT_CMD_LIGHT_ONOFF, params), &mut response);

        assert_eq!(
            response.len, 0,
            "a lamp command is applied by the task, never answered"
        );
        assert_eq!(
            crate::light::transitions::LIGHT_CMD_CHANNEL
                .try_receive()
                .expect("the batch must be queued for the lamp task"),
            [Some(crate::light::LightCommand::OnOff(true)), None, None],
            "the decoded frame reaches the lamp queue"
        );
        assert!(
            is_light_off(),
            "the mesh callback only queues, so the lamp must not be driven here"
        );
    }

    /// A `SET_LIGHT` frame with mask `params[8] == 0` is still a lamp frame. It
    /// must be queued like any other and, when the lamp task applies it, start
    /// exactly one re-apply transition — the behaviour the byte path always had.
    #[test]
    fn mesh_queues_a_zero_mask_set_light_frame() {
        crate::light::reset_for_test();
        light_onoff_hw(true);
        tlsr8266_pac::fake_mmio::FakeMmio::clear_writes();

        // params[8] == 0: the frame sets no mask bit.
        super::on_mesh(
            request(LGT_CMD_SET_LIGHT, [0_u8; 16]),
            &mut MeshResponse::new(),
        );

        let batch = crate::light::transitions::LIGHT_CMD_CHANNEL
            .try_receive()
            .expect("a mask-0 lamp frame must be queued");
        assert_eq!(batch, [None, None, None], "no mask bit carries no command");
        assert!(
            crate::light::transitions::LIGHT_CMD_CHANNEL
                .try_receive()
                .is_err(),
            "exactly one batch is enqueued"
        );
        assert_eq!(transition_starts(), 0, "the mesh callback only enqueues");

        crate::light::apply(batch);

        assert_eq!(
            transition_starts(),
            1,
            "the lamp task starts one re-apply transition"
        );
    }

    /// An administration frame is not a lamp operation: it must decode to
    /// `None`, write no reply, enqueue nothing and start no transition.
    #[test]
    fn mesh_leaves_administration_opcodes_alone() {
        crate::light::reset_for_test();
        light_onoff_hw(true);
        let mut params = [0_u8; 16];
        params[0] = LIGHT_ADD_GRP_PARAM;
        params[1] = 0x34;
        params[2] = 0x12;
        tlsr8266_pac::fake_mmio::FakeMmio::clear_writes();
        let mut response = MeshResponse::new();

        super::on_mesh(request(LGT_CMD_LIGHT_CONFIG_GRP, params), &mut response);

        assert_eq!(response.len, 0, "a foreign opcode is not answered");
        assert_eq!(response.op, 0, "and no reply operation is selected");
        assert!(
            crate::light::transitions::LIGHT_CMD_CHANNEL
                .try_receive()
                .is_err(),
            "a foreign opcode must not be queued"
        );
        assert!(!is_light_off(), "the lamp keeps its on/off state");
        assert_eq!(transition_starts(), 0, "a foreign opcode changes nothing");
    }

    /// The adapter is the decoder, slot for slot: every lamp frame shape the
    /// wire can carry is enqueued exactly as `light::decode_light_command` reads
    /// it, so no ingress path can drift from the lamp's own arithmetic.
    #[test]
    fn mesh_queues_exactly_the_decoder_batch_for_every_lamp_frame_shape() {
        // Brightness only: mask bit 0, `params[0..2]`.
        let mut brightness = [0_u8; 16];
        brightness[0] = 0x10;
        brightness[1] = 0x30;
        brightness[8] = 0x01;

        // Temperature only: mask bit 1, `params[2..4]`.
        let mut temperature = [0_u8; 16];
        temperature[2] = 0x78;
        temperature[3] = 0x56;
        temperature[8] = 0x02;

        // Independent CW/WW only: mask bit 2, `params[2..6]`.
        let mut channels = [0_u8; 16];
        channels[2] = 0x11;
        channels[3] = 0x22;
        channels[4] = 0x33;
        channels[5] = 0x44;
        channels[8] = 0x04;

        // All three mask bits in one frame: one batch, three slots.
        let mut combined = [0_u8; 16];
        combined[0] = 0x55;
        combined[1] = 0x66;
        combined[2] = 0x77;
        combined[3] = 0x88;
        combined[4] = 0x99;
        combined[5] = 0xaa;
        combined[8] = 0x07;

        // On/off: the off polarity (the existing test pins the on polarity).
        let mut onoff = [0_u8; 16];
        onoff[0] = LIGHT_OFF_PARAM;

        let cases = [
            (LGT_CMD_LIGHT_ONOFF, onoff),
            (LGT_CMD_SET_LIGHT, brightness),
            (LGT_CMD_SET_LIGHT, temperature),
            (LGT_CMD_SET_LIGHT, channels),
            (LGT_CMD_SET_LIGHT, combined),
        ];

        for (op, params) in cases {
            let expected = crate::light::decode_light_command(op, &params)
                .expect("every case is a lamp frame");
            assert!(
                expected.iter().any(Option::is_some),
                "op {op:#04x} must carry at least one command"
            );

            crate::light::reset_for_test();
            super::on_mesh(request(op, params), &mut MeshResponse::new());

            let queued = crate::light::transitions::LIGHT_CMD_CHANNEL
                .try_receive()
                .expect("the adapter must enqueue the decoded batch");
            for slot in 0..3 {
                assert_eq!(
                    queued[slot], expected[slot],
                    "slot {slot} of op {op:#04x} must equal the decoder's batch"
                );
            }
            assert!(
                crate::light::transitions::LIGHT_CMD_CHANNEL
                    .try_receive()
                    .is_err(),
                "one frame is one batch"
            );
        }
    }
}
