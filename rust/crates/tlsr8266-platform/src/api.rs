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
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlatformError {
    /// The queue or mailbox the send needed was full; nothing was sent.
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
/// A product callback runs in the RF RX interrupt: no flash, no blocking, no
/// logging.
pub type ProductAttribute<Id> = tlsr8266_radio::CompiledAttr<AttrBinding<Id>>;

/// One locally addressed mesh command handed to the product.
///
/// `op` is the vendor opcode the platform already masked to `0..=0x3f` and
/// `params` is its zero-padded parameter block. The product never sees a
/// decoded legacy administration command and never builds the RF envelope;
/// reserved opcodes never reach it.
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
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UartRequest<'a> {
    /// Product opcode the host sent.
    pub op: u8,
    /// Frame payload bytes.
    pub payload: &'a [u8],
}

/// Fixed-size UART dispatch response.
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
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PairingPhase {
    /// A re-pair window opened and expired before the new network was
    /// switched to; the stored credentials were restored.
    TimedOut,
}

/// Why the mesh credentials in force changed.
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
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AdminAction {
    /// A peer deleted the stored pairing.
    PairingDeleted,
}

/// How a factory reset or a kick-out finished.
///
/// Delivered with interrupts masked immediately before the platform reboots.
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
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PairingEvent {
    StateChanged(PairingPhase),
    CredentialsChanged(CredentialChange),
    AdminAction(AdminAction),
    FactoryResult(FactoryResult),
}

/// Product-visible platform lifecycle events.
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
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RebootIndication {
    OtaSuccess,
    OtaFailure,
}

/// A product implemented as a static zero-sized type.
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
    /// Runs in the RF RX interrupt. No flash work, no blocking and no logging:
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
    /// Runs in the RF RX interrupt. No flash work, no blocking and no logging:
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
    /// `mesh_rx` task (`GroupChanged`, `AddressAssigned`, mesh `OtaStarted` and
    /// admin pairing events), the RF RX interrupt (GATT `OtaStarted` and GATT
    /// pair writes), the SYSTEM_TIMER interrupt (deferred pairing replies), the
    /// main task (the re-pair switch from the main loop), or with interrupts
    /// masked immediately before a reboot (`FactoryResult` from a kick-out or
    /// factory reset). Must be bounded and non-blocking; under masked interrupts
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
