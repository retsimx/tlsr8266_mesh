//! Static product dispatch contracts.

use mesh_protocol::uart::UART_PAYLOAD_MAX_SIZE;
use tlsr8266_radio::{
    AttError, GattReadOutcome, GattReadRequest, GattWriteOutcome, GattWriteRequest,
};

use crate::gatt::AttrBinding;

pub use tlsr8266_hal::mcu::irq_i::ProductIrqSources;

/// One product-facing send failure.
///
/// A port either accepts the send or returns one of these; no port blocks.
///
/// # Contract
///
/// - **Owner**: platform; returned by the product ports, never raised by the product.
/// - **Context**: any; a plain `Copy` value.
/// - **Blocking**: n/a — a value; no port that returns it blocks.
/// - **Allocation**: none; a one-byte enum, nothing retained.
/// - **Errors**: `mesh::send` and `uart::send_product` return `ReservedOpcode`, `TooLong` or
///   `QueueFull`; `gatt::notify` returns `TooLong`, `NotConnected`, `UnknownAttribute` or
///   `QueueFull`. `mesh::node::update_local_status` returns nothing.
/// - **Mutates**: nothing; on an error nothing was queued, transmitted or delivered
///   locally.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlatformError {
    /// The queue or mailbox the send needed was full; nothing was sent.
    ///
    /// For `mesh::send` this means nothing was transmitted and nothing was
    /// delivered locally: a group or broadcast frame this node matches gets its
    /// local copy only after the frame is queued for transmission.
    QueueFull,
    /// The payload is longer than the port carries.
    TooLong,
    /// The opcode is outside the product range or reserved by the platform.
    ReservedOpcode,
    /// No BLE central is connected; GATT notify only.
    NotConnected,
    /// `id` is not a product characteristic value with the NOTIFY property.
    UnknownAttribute,
}

/// A compiled product attribute binding.
///
/// A product's profile is a slice of these. The slice starts at
/// [`crate::gatt::PRODUCT_FIRST_HANDLE`] (29), directly after the 28 platform
/// handles, and must pass the profile validator: an invalid profile fails the
/// build when the product is served, instead of mis-serving an attribute at run
/// time.
///
/// Each product row's [`AttrBinding::Product`] declares `read` and `write`
/// access; [`crate::gatt::Access::LoginRequired`] is the default, and a refused
/// access is answered without calling the product.
///
/// `len` and `max_len` are not enforced by the server; the validator only
/// checks their relationship (`len <= max_len <= 20`).
///
/// A product callback runs in the RF interrupt, after the receive window of
/// the connection event has closed: no flash, no blocking, no logging.
///
/// # Contract
///
/// - **Owner**: the product declares the rows (`Product::PROFILE`); the platform validates
///   them and the radio's ATT server serves them.
/// - **Context**: compile time (const data); read by the ATT server in the RF interrupt
///   (receive window closed).
/// - **Blocking**: n/a — const data.
/// - **Allocation**: none; a `'static` const slice, and `ConstValue` bytes are `&'static`.
/// - **Errors**: an invalid profile fails the build (`gatt::product_profile_is_valid`); no
///   run-time error.
/// - **Mutates**: nothing at run time; mutable values live behind `AttrBinding::Product`
///   callbacks in product-owned statics.
pub type ProductAttribute<Id> = tlsr8266_radio::CompiledAttr<AttrBinding<Id>>;

/// One locally addressed mesh command handed to the product.
///
/// `op` is the vendor opcode the platform already masked to `0..=0x3f` and
/// `params` is its zero-padded parameter block. The product never sees a
/// decoded legacy administration command and never builds the RF envelope;
/// reserved opcodes never reach it.
///
/// # Contract
///
/// - **Owner**: platform builds it; the product receives it in `Product::on_mesh`.
/// - **Context**: the `mesh_rx` Embassy task.
/// - **Blocking**: n/a — a plain value.
/// - **Allocation**: none; passed by value (a copy of the frame's op and parameters).
/// - **Errors**: n/a — reserved opcodes and decoded administration commands never
///   produce one.
/// - **Mutates**: the product owns its copy; changing it affects nothing else.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MeshRequest {
    /// Vendor opcode, already masked to `0..=0x3f`.
    pub op: u8,
    /// Zero-padded request parameters.
    pub params: [u8; 16],
}

/// Fixed-size mesh dispatch response.
///
/// A product answers a locally addressed mesh request by filling this. `op`
/// selects the reply's operation (at most `0x3f`) and `payload[..len]` carries
/// its bytes; `len == 0` means "no reply", so a product that only wants to
/// handle the request fills nothing. A reserved opcode
/// (`legacy::platform::RESERVED_MESH_OPS`) is refused: no frame is sent on RF
/// and nothing reaches the phone.
///
/// The platform replies iff `len != 0`. The payload cap is 8 bytes for every
/// reply origin: the RF envelope reserves `val[13..18]` for TTC, hop count,
/// response type, link interval and relay timing, and a bridged reply loses two
/// more bytes to the BLE status framing.
///
/// The product never stamps the envelope: source, destination, vendor id,
/// sequence, ACK and retry are platform policy, applied when the platform
/// envelopes the reply for transmission.
///
/// # Contract
///
/// - **Owner**: platform creates a zeroed one per request; the product fills it in
///   `Product::on_mesh`.
/// - **Context**: the `mesh_rx` task; read by the platform after `on_mesh` returns.
/// - **Blocking**: n/a — a plain value.
/// - **Allocation**: none; on the `mesh_rx` stack; the platform copies `payload[..len]` into
///   its reply packet.
/// - **Errors**: refused silently (no reply, nothing reported): `len > 8`, `op > 0x3f` or a
///   reserved `op`; an RF reply is dropped when the 8-slot mesh TX queue is full.
/// - **Mutates**: the product may set `op`, `payload` and `len`; nothing else.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MeshResponse {
    /// Reply operation; the platform stamps the vendor frame around it.
    pub op: u8,
    /// Reply payload bytes; `payload[..len]` is transmitted.
    pub payload: [u8; 8],
    /// Number of payload bytes to send; `0` means "no reply".
    pub len: u8,
}

impl MeshResponse {
    pub const fn new() -> Self {
        Self {
            op: 0,
            payload: [0; 8],
            len: 0,
        }
    }
}

impl Default for MeshResponse {
    fn default() -> Self {
        Self::new()
    }
}

/// One product-owned host frame handed to the product.
///
/// The platform only routes opcodes in `0x80..=0xFE` here; `payload` is the
/// frame's payload region.
///
/// # Contract
///
/// - **Owner**: platform builds it; the product receives it in `Product::on_uart`.
/// - **Context**: the `uart_rx` Embassy task, for CRC-checked frames with op `0x80..=0xFE`.
/// - **Blocking**: n/a — a plain value.
/// - **Allocation**: none; `payload` borrows the received frame's whole 39-byte payload
///   region for the call only — copy what must outlive it.
/// - **Errors**: n/a — a frame that fails its CRC or carries a platform opcode never reaches
///   the product.
/// - **Mutates**: nothing; the borrow is read-only.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UartRequest<'a> {
    /// Product opcode the host sent.
    pub op: u8,
    /// Frame payload bytes.
    pub payload: &'a [u8],
}

/// Fixed-size UART dispatch response.
///
/// # Contract
///
/// - **Owner**: platform creates a zeroed one per frame; the product fills it in
///   `Product::on_uart`.
/// - **Context**: the `uart_rx` task; read by the platform after `on_uart` returns.
/// - **Blocking**: n/a — a plain value.
/// - **Allocation**: none; on the `uart_rx` stack; `payload[..len]` is copied into one frame
///   carrying the request's op.
/// - **Errors**: `len` is clamped to 39; the reply joins the shared 12-slot UART TX channel
///   and is dropped (counted) when it is full — nothing is reported to the product.
/// - **Mutates**: the product may set `payload` and `len`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UartResponse {
    pub payload: [u8; UART_PAYLOAD_MAX_SIZE],
    pub len: u8,
}

impl UartResponse {
    pub const fn new() -> Self {
        Self {
            payload: [0; UART_PAYLOAD_MAX_SIZE],
            len: 0,
        }
    }
}

impl Default for UartResponse {
    fn default() -> Self {
        Self::new()
    }
}

/// Where the re-pair protocol stands, as far as a product indication cares.
///
/// # Contract
///
/// - **Owner**: platform raises it inside `PairingEvent::StateChanged`; the product only reacts.
/// - **Context**: the main task: the re-pair state machine runs from `runtime::main_loop_iteration`.
/// - **Blocking**: n/a — a plain value.
/// - **Allocation**: none; passed by value.
/// - **Errors**: n/a — an indication, not a request.
/// - **Mutates**: nothing; the platform already restored the stored credentials.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PairingPhase {
    /// A re-pair window opened and expired before the new network was
    /// switched to; the stored credentials were restored.
    TimedOut,
}

/// Why the mesh credentials in force changed.
///
/// # Contract
///
/// - **Owner**: platform raises it inside `PairingEvent::CredentialsChanged`; the product
///   only indicates it.
/// - **Context**: the main task (re-pair switch or reload from the main loop), or the RF
///   interrupt, receive window closed (GATT pair write) for a phone-provisioned network.
/// - **Blocking**: n/a — a plain value.
/// - **Allocation**: none; passed by value.
/// - **Errors**: n/a — an indication, not a request.
/// - **Mutates**: nothing; credentials, node table and self record are already updated.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CredentialChange {
    /// A new network was provisioned or switched to and persisted. The node
    /// table is already rebuilt and self republished; the device should
    /// indicate the change.
    Provisioned,
    /// The stored credentials were re-read after an abandoned switch. The
    /// node table is already rebuilt and self republished; the product only
    /// indicates the change.
    Reloaded,
}

/// An administrative pairing action the device should indicate to the user.
///
/// # Contract
///
/// - **Owner**: platform raises it inside `PairingEvent::AdminAction`; the product only
///   indicates it.
/// - **Context**: `PairingDeleted` is raised by the GATT pair protocol (SYSTEM_TIMER interrupt).
/// - **Blocking**: n/a — a plain value.
/// - **Allocation**: none; passed by value.
/// - **Errors**: n/a — an indication, not a request.
/// - **Mutates**: nothing; the pairing data is already deleted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AdminAction {
    /// A peer deleted the stored pairing.
    PairingDeleted,
}

/// How a factory reset or a kick-out finished.
///
/// Delivered with interrupts masked immediately before the platform reboots.
///
/// # Contract
///
/// - **Owner**: platform raises it inside `PairingEvent::FactoryResult`; the product only
///   indicates it.
/// - **Context**: interrupts masked: `KickedOut` from the `mesh_rx` task, `FactoryReset`
///   from the boot sequence inside `runtime::start`; the device reboots after `on_event`.
/// - **Blocking**: n/a — a plain value; the handler may only busy-wait (no interrupts run).
/// - **Allocation**: none; passed by value.
/// - **Errors**: `KickedOut { out_of_mesh_written: false }` when the credential write was
///   not requested or failed.
/// - **Mutates**: nothing; the configuration sectors (including the product sector) are
///   already erased.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FactoryResult {
    /// The configuration sectors were erased by a factory-reset sequence.
    FactoryReset,
    /// The device was kicked out of its mesh. `out_of_mesh_written` is `true`
    /// when the out-of-mesh credentials were committed, `false` when the
    /// pairing sector was left erased or a write failed.
    KickedOut { out_of_mesh_written: bool },
}

/// Pairing and credential events the platform hands to the product.
///
/// The product never reads pairing state or calls pairing flash functions: it
/// reacts to these and nothing else.
///
/// # Contract
///
/// - **Owner**: platform; delivered as `PlatformEvent::Pairing` to `Product::on_event`.
/// - **Context**: the context of the raising platform path; see each payload type and
///   `Product::on_event`.
/// - **Blocking**: n/a — a plain value.
/// - **Allocation**: none; queued by value (at most four pending) and delivered synchronously
///   when the raising pairing call returns.
/// - **Errors**: n/a — an indication, not a request.
/// - **Mutates**: nothing; the product only indicates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PairingEvent {
    StateChanged(PairingPhase),
    CredentialsChanged(CredentialChange),
    AdminAction(AdminAction),
    FactoryResult(FactoryResult),
}

/// Product-visible platform lifecycle events.
///
/// # Contract
///
/// - **Owner**: platform; delivered to `Product::on_event`, never constructed by the product.
/// - **Context**: `mesh_rx` task (`GroupChanged`, `AddressAssigned`, mesh `OtaStarted`), RF
///   interrupt, receive window closed (GATT `OtaStarted`), or the `Pairing` payload's context.
/// - **Blocking**: n/a — a plain value; the handler must be bounded and non-blocking.
/// - **Allocation**: none; passed by value.
/// - **Errors**: n/a — an indication; a rejected OTA start emits nothing.
/// - **Mutates**: nothing; the platform state change has already happened.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlatformEvent {
    /// A mesh OTA session was claimed. Emitted once, after the window claim
    /// succeeded; a rejected start emits nothing.
    ///
    /// Legacy gap kept on purpose: a mesh OTA that times out in the `Continue`
    /// state reboots with no event and no [`Product::on_pre_reboot`] call.
    OtaStarted,
    Pairing(PairingEvent),
    /// A group was added to (`added`) or removed from this node's group table.
    GroupChanged {
        added: bool,
        group: u16,
    },
    /// A new device address was assigned and validated.
    AddressAssigned {
        addr: u16,
    },
}

/// Completion indication immediately before reboot.
///
/// # Contract
///
/// - **Owner**: platform; delivered to `Product::on_pre_reboot` only.
/// - **Context**: the TMR0 or SYSTEM_TIMER interrupt, immediately before the reset is latched.
/// - **Blocking**: n/a — a plain value; the handler may busy-wait (bounded, feed the watchdog).
/// - **Allocation**: none; passed by value.
/// - **Errors**: n/a — only OTA success or failure; a mesh OTA that times out in `Continue`
///   reboots with no indication.
/// - **Mutates**: nothing; the device reboots when the handler returns.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RebootIndication {
    OtaSuccess,
    OtaFailure,
}

/// A product implemented as a static zero-sized type.
///
/// # Contract
///
/// - **Owner**: the product implements it on one zero-sized type; only the platform calls it.
/// - **Context**: per item: `PROFILE` compile time, `on_mesh` `mesh_rx` task, `on_uart` `uart_rx`
///   task, `on_gatt_*` RF IRQ (receive window closed), `on_irq`/`on_pre_reboot`/`on_event`
///   as documented.
/// - **Blocking**: no method may block or await; `on_pre_reboot` (and `on_event` with
///   interrupts masked) may only busy-wait, bounded.
/// - **Allocation**: no heap; a ZST, so state lives in product statics behind interior
///   mutability — the callbacks preempt one another.
/// - **Errors**: methods return no error: replies use `len == 0` for none, GATT callbacks return
///   an outcome, and refused accesses never reach the product.
/// - **Mutates**: its own statics and the response it is handed; it may call the outbound ports
///   (`mesh::send`, `uart::send_product`, `gatt::notify`, `update_local_status`).
pub trait Product: 'static {
    type GattId: Copy + PartialEq + 'static;

    /// The product's own attributes, served from handle 29 onwards.
    ///
    /// A slice of [`ProductAttribute`]s placed directly after the platform's 28
    /// handles. It must pass the profile validator: an invalid profile fails the
    /// build when the product is served.
    const PROFILE: &'static [ProductAttribute<Self::GattId>];

    /// Handle one locally addressed mesh command.
    ///
    /// Runs in the Embassy `mesh_rx` task, in thread mode. The RF,
    /// SYSTEM_TIMER and TMR0 interrupts may preempt this call and invoke
    /// [`Self::on_gatt_read`], [`Self::on_gatt_write`] or [`Self::on_event`] on
    /// the same product, so shared state needs interior mutability or a
    /// critical section. Must not block or await.
    ///
    /// `request.op` is already masked to `0..=0x3f` and `request.params` is
    /// zero padded. Leave `response.len` at zero for no reply; the platform
    /// replies iff `response.len != 0` after this returns.
    ///
    /// The platform owns the reserved mesh opcode namespace
    /// (`mesh_protocol::legacy::platform::RESERVED_MESH_OPS`), so `on_mesh`
    /// never receives one of those opcodes. Product opcodes therefore live in
    /// the free ranges `0x01`, `0x03..=0x08`, `0x0b..=0x13`, `0x18..=0x1c`,
    /// `0x1e`, `0x1f`, `0x22`, `0x2c..=0x30`, `0x33` and `0x36..=0x3f`;
    /// `0x1a` and `0x1b` stay product opcodes. Use different opcodes for a
    /// request and its reply.
    fn on_mesh(request: MeshRequest, response: &mut MeshResponse);

    /// Handle one product-owned UART frame.
    ///
    /// Runs in the Embassy `uart_rx` task. Only opcodes `0x80..=0xFE` reach it.
    /// Must not block. The platform replies iff `response.len != 0` after this
    /// returns, framing the payload with the request's own opcode. The default
    /// sends no reply.
    fn on_uart(_request: UartRequest<'_>, _response: &mut UartResponse) {}

    /// Read one product GATT attribute.
    ///
    /// Runs in the RF interrupt, after the radio has closed the receive window
    /// of the connection event the request arrived in (the transceiver is
    /// stopped, so the callback delays no acknowledgement). No flash work, no
    /// blocking and no logging:
    /// this executes on the IRQ stack, which the stack gate measures. The read
    /// has already been refused with [`AttError::InsufficientAuthorization`] if
    /// the row declares [`crate::gatt::Access::LoginRequired`] and no session is
    /// authenticated. A returned [`GattReadOutcome::Deferred`] is answered as
    /// [`AttError::ReadNotPermitted`]: a product cannot complete a deferred
    /// read. The default refuses the read with [`AttError::ReadNotPermitted`].
    fn on_gatt_read(_id: Self::GattId, _request: GattReadRequest<'_>) -> GattReadOutcome {
        GattReadOutcome::Error(AttError::ReadNotPermitted)
    }

    /// Write one product GATT attribute.
    ///
    /// Runs in the RF interrupt, after the radio has closed the receive window
    /// of the connection event the write arrived in: every write of that
    /// event is delivered, in arrival order, before the platform services the
    /// connection slot. No flash work, no blocking and no logging:
    /// this executes on the IRQ stack, which the stack gate measures. The write
    /// has already been refused with [`AttError::InsufficientAuthorization`] if
    /// the row declares [`crate::gatt::Access::LoginRequired`] and no session is
    /// authenticated. The default refuses the write with
    /// [`AttError::WriteNotPermitted`].
    fn on_gatt_write(_id: Self::GattId, _request: GattWriteRequest<'_>) -> GattWriteOutcome {
        GattWriteOutcome::Error(AttError::WriteNotPermitted)
    }

    /// React to a product-visible platform event.
    ///
    /// Runs in the context of the platform code that raised the event: the
    /// `mesh_rx` task (`GroupChanged`, `AddressAssigned`, mesh `OtaStarted`),
    /// the RF interrupt with the receive window closed, as for `on_gatt_*`
    /// (GATT `OtaStarted`, `CredentialsChanged` from a GATT pair write), the
    /// SYSTEM_TIMER interrupt (`AdminAction::PairingDeleted`,
    /// raised by the deferred GATT pair reply), the main task (`StateChanged`
    /// and `CredentialsChanged` from the re-pair switch in the main loop), or
    /// with interrupts masked immediately before a reboot (`FactoryResult`:
    /// `KickedOut` from the `mesh_rx` task, `FactoryReset` from the boot
    /// sequence). Must be bounded and non-blocking; under masked interrupts
    /// only a busy-wait indication works. The default does nothing.
    fn on_event(_event: PlatformEvent) {}

    /// Service the product-owned interrupt sources.
    ///
    /// Runs on the shared IRQ stack after the platform acknowledged each pending
    /// product source; `sources` is the masked pending set (TMR1 and/or GPIO)
    /// and never contains a platform or radio bit.
    ///
    /// Must be bounded and non-blocking: no flash work, no logging, no waiting.
    /// Real work is latched here and deferred to a task or the main loop. The
    /// default does nothing.
    fn on_irq(_sources: ProductIrqSources) {}

    /// Run the final indication immediately before the platform reboots.
    ///
    /// Runs in the TMR0 or SYSTEM_TIMER interrupt, immediately before the
    /// platform latches the reset. Only bounded busy-wait work is allowed; feed
    /// the watchdog (`wd_clear`) in any loop. The device reboots when this
    /// returns. Fires only for OTA success or failure. Legacy gap kept on
    /// purpose: a mesh OTA that times out in the `Continue` state reboots with
    /// no event and no call to this method. The default does nothing.
    fn on_pre_reboot(_indication: RebootIndication) {}
}
