# UART Command Packet Reference

This document describes the UART communication protocol used by the TLSR8266 mesh firmware and the `flash_fw_uart.py` utility.

## Serial Connection

| Parameter | Value |
|-----------|-------|
| Baud rate | 115200 |
| Data bits | 8 |
| Stop bits | 1 |
| Parity    | None |
| Default port | `/dev/ttyUSB0` |

## Packet Structure

All UART packets are exactly **44 bytes** long and have the following layout:

| Offset | Length | Field | Description |
|--------|--------|-------|-------------|
| 0 | 1 | Counter | Rolling packet counter (mirrored by the ACK) |
| 1 | 1 | ACK marker | `0xFF` marks an ACK frame, `0x00` otherwise |
| 2 | 1 | Opcode | Command code (see [Command Codes](#command-codes)) |
| 3–41 | 39 | Payload | Command-specific data |
| 42–43 | 2 | CRC16 | CRC-16 checksum of bytes 0–41 (little-endian) |

An ACK frame sets `0xFF` in byte 1, and byte 0 mirrors the counter of the frame it
answers. Bytes 2–4 carry the 3-byte mesh sequence number the mesh assigned to a
`0x02` (mesh-bridge send), except that they are `00 00 00` when the frame never
reached a queue: the mesh transmit queue was full, or, for a frame addressed to
this device itself (its own address or `0`), the local receive queue was full. A
refused local copy of a group or broadcast frame that was transmitted still
carries its sequence number. For every other host frame the ACK carries a zero
sequence number. The remaining payload bytes are zero and the CRC is a normal
trailer, so an ACK is a well-formed 44-byte packet like any other.

## Command Codes

### Host → Device

| Code | Name | Description |
|------|------|-------------|
| `0x01` | `ENABLE_UART` | Enable UART reporting mode on the connected device |
| `0x02` | `LIGHT_CTRL` | Mesh-bridge send: relay one mesh command to a mesh node (or carry an OTA sub-command to it). The name is legacy — the firmware treats the opcode as a transport command, not as lamp semantics (see [LIGHT_CTRL Payload Layout](#light_ctrl-payload-layout)) |
| `0x03` | `LIGHT_STATUS` | Status-refresh request: ask the device to re-enable both report paths and re-send its initial node dump. The ACK for it carries a zero sequence number (`00 00 00`) |

### Device → Host

| Code | Name | Description |
|------|------|-------------|
| `0x03` | `LIGHT_STATUS` | Light state notification from a device |
| `0x04` | `MESH_MESSAGE` | Forwarded mesh network message |
| `0x05` | `PANIC_MESSAGE` | Firmware panic / error report |
| `0x06` | `PRINT_MESSAGE` | Debug print output from firmware |
| `0x07` | `NODE_STATUS` | Node liveness and on/off report: up to 13 `[node_id, online, on_off]` triples per packet, starting at payload offset 0 |
| `0xFF` | `ACK` | Acknowledgment of a received host frame (an ACK marker in byte 1, not an opcode) |

### Product-Local Range

| Code | Name | Description |
|------|------|-------------|
| `0x80`–`0xFE` | Product opcodes | Reserved for product-local commands |

Only this range is forwarded to a product handler: the firmware hands the product
the opcode it was sent (`UartRequest::op`) and the 39-byte payload, and frames
any reply with the same opcode. `0xFF` is the ACK code and stays outside the
range, as do the platform opcodes `0x01`–`0x07`. A product reports "no reply" by
leaving its response length at zero; there is no result enum to return and no
`Unsupported` outcome, because a frame outside this range never reaches the
product and is acknowledged with a zero sequence number instead.

A product reply is queued for the transmit task while the request's ACK takes the
direct path, so a reply may reach the host **before** the ACK for the same
request. Correlate them by opcode and by the ACK counter in byte 0, never by
arrival order. The fixture replies to `0x80` with one byte of switch state (`1`
when the switch is on); the lamp has no product UART opcode and does not reply,
so for the shipped image this is unobservable in practice.

The same range also runs the other way. A product can send an unsolicited
device-to-host frame with `uart::send_product(op, payload)`: `op` must be in
`0x80`–`0xFE`, the payload is at most 39 bytes, and the platform stamps the
counter and CRC. The frame waits in the same shared transmit channel as log and
observation frames, so `send_product` returns `QueueFull` and drops the frame
when that channel is full.

## OTA Sub-Commands

OTA update commands are transported inside `LIGHT_CTRL` (`0x02`) packets. The sub-command code is embedded in the payload along with the target mesh node address.

There is no UART OTA transport: these are the over-mesh OTA commands
relayed through the platform's mesh-OTA adapter and the `0x02` bridge.
`utilities/meshutils/flash_fw_uart.py` drives exactly this path, which is why a
distant node is reachable over the mesh from a serial host.

| Code | Name | Direction | Description |
|------|------|-----------|-------------|
| `0x24` | `OTA_START` | Host → Device | Initiates an OTA update on the target node |
| `0x25` | `OTA_START_RESP` | Device → Host | Response to `OTA_START`; contains current firmware version |
| `0x26` | `OTA_DATA` | Host → Device | Carries an 8-byte firmware data chunk with its packet index |
| `0x27` | `OTA_DATA_RESP` | Device → Host | Acknowledges receipt of a firmware data chunk |
| `0x28` | `OTA_END` | Host → Device | Signals the end of firmware transfer |

## LIGHT_CTRL Payload Layout

The legacy `LIGHT_CTRL` name is a wire artefact: on the platform the opcode means
"relay one mesh command", so the firmware never reads the payload as lamp state.
It forwards a fixed 13-byte slice to the mesh and records the transport fields
around it:

| Offset (within payload) | Length | Field | Description |
|-------------------------|--------|-------|-------------|
| 0–1 | 2 | Target address | Mesh node address (little-endian 16-bit) |
| 2–14 | 13 | Mesh payload | The 13 bytes relayed into the mesh, unchanged |
| 15 | 1 | Retransmit count | Mesh retransmission budget for the relayed command |
| 16 | 1 | ACK-request flag | Non-zero asks the mesh for an acknowledgement |

The ACK for this opcode carries the 3-byte mesh sequence number the mesh assigned
to the relayed command (see [Packet Structure](#packet-structure)). When the
frame never reached the queue that carries it — the mesh transmit queue was full,
or the local receive queue was full for a frame addressed to this device — those
bytes are `00 00 00`, so a host can tell "queued" from "dropped" without reading
any other field. In-repo host tools match ACKs by the counter byte in byte 0 only,
so nothing in `utilities/` reads the sequence and nothing there changes. For OTA,
the 13-byte mesh payload starts with the sub-command and its flags described
below.

## OTA Update Flow

The following sequence shows the complete exchange for a firmware update to mesh node `N`:

```
Host                                  Device (node N)
  |                                        |
  |-- LIGHT_CTRL [OTA_START, N] ---------> |
  |<- LIGHT_STATUS [OTA_START_RESP, N] --- |  (contains firmware version)
  |                                        |
  |-- LIGHT_CTRL [OTA_DATA, N, idx=0] ---> |  (8 bytes of firmware)
  |<- LIGHT_STATUS [OTA_DATA_RESP, N] ---- |
  |                                        |
  |  ... (repeat for each 8-byte chunk) ...|
  |                                        |
  |-- LIGHT_CTRL [OTA_END, N] -----------> |
  |                                        |
```

The host retries each packet up to 100 times if no acknowledgment is received within 0.5 seconds.
