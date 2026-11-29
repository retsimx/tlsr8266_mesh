//! Building and queueing one mesh command frame.
//!
//! The re-pair broadcast has to put a packet on the mesh from inside the
//! platform, so the two helpers every sender shares live here: the frame
//! builder stamps the vendor id the radio was configured with, and the queue
//! step applies the delivery rule (local and/or transmit). Mesh routing,
//! relay and status stay in the firmware crate until F-11.

use heapless::Vec;

use mesh_protocol::packet_types::Packet;
use tlsr8266_hal::mcu::clock::clock_time;
use tlsr8266_radio::mesh_ll::node_status::{mesh_construct_packet, rf_link_match_group_mac};
use tlsr8266_radio::queues;
use tlsr8266_radio::types::INTERNAL_PAR_RETRANSMIT_COUNT;
use tlsr8266_radio::{device_address, radio_config};

/// Build a mesh frame from a 13-byte command (`cmd[3] + para[10]`) addressed to
/// `dst`.
///
/// The sequence number is seeded from the clock and the device address. The
/// first byte gets the `0xc0` command marker and bytes 1-2 are overwritten with
/// the configured vendor id.
pub fn slave_tx_command(
    command: &Vec<u8, 13>,
    dst: u16,
    retransmit_count: u8,
    send_ack: bool,
) -> Packet {
    let mut cmd_op_para: [u8; 13] = [0; 13];
    let cmd_sno = clock_time() + device_address() as u32;
    let vendor_id = radio_config().vendor_id;

    cmd_op_para[0..13].copy_from_slice(&command[0..13]);

    cmd_op_para[0] |= 0xc0;
    cmd_op_para[1] = (vendor_id & 0xFF) as u8;
    cmd_op_para[2] = (vendor_id >> 8) as u8;

    mesh_construct_packet(cmd_sno, dst, &cmd_op_para, retransmit_count, send_ack)
}

/// Queue one constructed packet for local delivery and/or transmission.
///
/// A packet this node matches itself is handed to the receive side as well, so a
/// locally generated command runs through the same decoder; the transmit half
/// is skipped only for a device-addressed packet, which has nowhere to go.
pub fn queue_mesh_packet(pkt: &Packet) {
    let (group_match, device_match) = rf_link_match_group_mac(pkt);
    if group_match || device_match {
        queues::enqueue_mesh_rx(pkt);
        if !device_match {
            queues::enqueue_mesh_tx(
                pkt,
                0,
                pkt.mesh().internal_par1[INTERNAL_PAR_RETRANSMIT_COUNT],
            );
        }
    } else {
        queues::enqueue_mesh_tx(
            pkt,
            0,
            pkt.mesh().internal_par1[INTERNAL_PAR_RETRANSMIT_COUNT],
        );
    }
}
