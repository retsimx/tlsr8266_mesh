//! Building and queueing one mesh command frame.
//!
//! The re-pair broadcast and the boot/panic reports have to put a packet on the
//! mesh from inside the platform, so the two helpers every sender shares live
//! here: the frame builder stamps the vendor id the radio was configured with,
//! and the queue step delegates to the platform queue's one delivery rule.
//! Mesh routing, relay and status stay in [`crate::mesh::queues`] and
//! [`crate::mesh::router`].

use heapless::Vec;

use mesh_protocol::packet_types::Packet;
use tlsr8266_hal::mcu::clock::clock_time;
use tlsr8266_radio::radio_config;

use crate::mesh::addressing::device_address;

use crate::mesh::codec::construct_packet;
use crate::mesh::queues;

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

    construct_packet(cmd_sno, dst, &cmd_op_para, retransmit_count, send_ack)
}

/// Queue one constructed packet for local delivery and/or transmission.
///
/// The delivery rule (a packet this node matches is also handed to the receive
/// side; a device-addressed packet is never transmitted) lives with the queues,
/// so every platform producer uses exactly one copy of it.
pub fn queue_mesh_packet(pkt: &Packet) {
    queues::queue_mesh_packet(pkt);
}

/// Build and queue one 13-byte command frame.
///
/// This is the one entry point every host/boot producer uses (UART host
/// command, power-on, panic report): the frame layout, vendor stamp and
/// delivery rule stay identical to the historical path.
///
/// Returns the sequence number stamped on the queued frame ([`0; 3`] when the
/// 13-byte build fails), so the host ACK can carry the sequence number of the
/// command it asked for.
pub fn send_message(data: &[u8; 13], dst: u16, retransmit: u8, send_ack: bool) -> [u8; 3] {
    match Vec::from_slice(data) {
        Ok(command) => {
            let pkt = slave_tx_command(&command, dst, retransmit, send_ack);
            queue_mesh_packet(&pkt);
            pkt.mesh().sno
        }
        Err(_) => [0; 3],
    }
}
