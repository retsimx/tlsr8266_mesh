//! Mesh ingress for the light product.
//!
//! The platform hands over the canonical payload `[op, params0..params15]`: the
//! decoded operation byte followed by its sixteen parameters. Only the lamp
//! decodes it here. Administration opcodes (group tables, device address, MAC,
//! kick-out, pairing) belong to the composition root, so this adapter never
//! inspects one — a frame whose opcode is not a lamp opcode is simply not ours.
//!
//! Decoding happens here; execution does not. The mesh callback runs in IRQ
//! state, so the batch is queued for the lamp task, which is the only context
//! that takes the lamp lock and drives the PWM.

use tlsr8266_platform::api::{MeshRequest, MeshResponse, ProductResult};

use crate::light;

/// The canonical payload: one operation byte plus the 16 parameter bytes.
const PAYLOAD_LEN: usize = 17;

pub(super) fn on_mesh(request: MeshRequest<'_>, _response: &mut MeshResponse) -> ProductResult {
    if request.payload.len() < PAYLOAD_LEN {
        return ProductResult::Unsupported;
    }

    // The parser has already validated the frame; the low six bits are the
    // operation, exactly as the lamp has always read them.
    let op = request.payload[0] & 0x3f;
    let mut params = [0_u8; 16];
    params.copy_from_slice(&request.payload[1..PAYLOAD_LEN]);

    // `None` is an opcode this product does not own, so nothing reaches the
    // queue. `Some(batch)` is a lamp frame and is enqueued even when every slot
    // is `None`: a `SET_LIGHT` frame with no mask bit still re-applies the lamp
    // level in one transition, exactly as it always has.
    let Some(batch) = light::decode_light_command(op, &params) else {
        return ProductResult::Unsupported;
    };

    light::send_light_commands(batch);
    ProductResult::Handled
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::light::transitions::{is_light_off, light_onoff_hw};
    use mesh_protocol::mesh_types::{
        LGT_CMD_LIGHT_CONFIG_GRP, LGT_CMD_LIGHT_ONOFF, LGT_CMD_SET_LIGHT, LIGHT_ADD_GRP_PARAM,
        LIGHT_OFF_PARAM, LIGHT_ON_PARAM,
    };

    /// A canonical payload with `op` and a parameter block.
    fn payload(op: u8, params: [u8; 16]) -> [u8; 17] {
        let mut payload = [0_u8; 17];
        payload[0] = op;
        payload[1..].copy_from_slice(&params);
        payload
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

    #[test]
    fn mesh_rejects_short_payload() {
        let mut response = MeshResponse::new();
        let result = super::on_mesh(MeshRequest::new(&[0]), &mut response);

        assert_eq!(result, ProductResult::Unsupported);
    }

    #[test]
    fn mesh_queues_the_lamp_command_without_applying_it() {
        crate::light::reset_for_test();
        let mut params = [0_u8; 16];
        params[0] = LIGHT_ON_PARAM;

        let result = super::on_mesh(
            MeshRequest::new(&payload(LGT_CMD_LIGHT_ONOFF, params)),
            &mut MeshResponse::new(),
        );

        assert_eq!(result, ProductResult::Handled);
        assert_eq!(
            crate::light::transitions::LIGHT_CMD_CHANNEL
                .try_receive()
                .expect("the batch must be queued for the lamp task"),
            [Some(crate::light::LightCommand::OnOff(true)), None, None],
            "the decoded frame reaches the lamp queue"
        );
        assert!(
            is_light_off(),
            "decoding happens in IRQ state, so the lamp must not be driven here"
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
        let result = super::on_mesh(
            MeshRequest::new(&payload(LGT_CMD_SET_LIGHT, [0_u8; 16])),
            &mut MeshResponse::new(),
        );

        assert_eq!(result, ProductResult::Handled);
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
        assert_eq!(transition_starts(), 0, "the IRQ path only enqueues");

        crate::light::apply(batch);

        assert_eq!(
            transition_starts(),
            1,
            "the lamp task starts one re-apply transition"
        );
    }

    /// An administration frame is not a lamp operation: it must decode to
    /// `None`, report `Unsupported`, enqueue nothing and start no transition.
    #[test]
    fn mesh_leaves_administration_opcodes_alone() {
        crate::light::reset_for_test();
        light_onoff_hw(true);
        let mut params = [0_u8; 16];
        params[0] = LIGHT_ADD_GRP_PARAM;
        params[1] = 0x34;
        params[2] = 0x12;
        tlsr8266_pac::fake_mmio::FakeMmio::clear_writes();

        let result = super::on_mesh(
            MeshRequest::new(&payload(LGT_CMD_LIGHT_CONFIG_GRP, params)),
            &mut MeshResponse::new(),
        );

        assert_eq!(result, ProductResult::Unsupported);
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
            let result = super::on_mesh(
                MeshRequest::new(&payload(op, params)),
                &mut MeshResponse::new(),
            );
            assert_eq!(result, ProductResult::Handled);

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
