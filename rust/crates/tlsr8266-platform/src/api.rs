//! Static product dispatch contracts.

use core::marker::PhantomData;

use tlsr8266_radio::{GattReadOutcome, GattReadRequest, GattWriteOutcome, GattWriteRequest};

use crate::gatt::AttrBinding;

/// A compiled product attribute binding.
pub type ProductAttribute<Id> = tlsr8266_radio::CompiledAttr<AttrBinding<Id>>;

/// Fixed result of a product dispatch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProductResult {
    Handled,
    Reply,
    Ignored,
    Unsupported,
}

/// Borrowed mesh dispatch input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MeshRequest<'a> {
    pub payload: &'a [u8],
}

impl<'a> MeshRequest<'a> {
    pub const fn new(payload: &'a [u8]) -> Self {
        Self { payload }
    }
}

/// Fixed-size mesh dispatch response.
///
/// A product answers a locally addressed mesh request by filling this and
/// returning [`ProductResult::Reply`]. `command` selects the reply's operation
/// and `payload[..len]` carries its bytes; `len == 0` means "no reply", so a
/// product that only wants to handle the request fills nothing.
///
/// The product never stamps the envelope: source, destination, vendor id,
/// sequence, ACK and retry are platform policy, applied when the platform
/// envelopes the reply for transmission.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MeshResponse {
    /// Reply operation selector; the platform stamps the vendor frame around it.
    pub command: [u8; 3],
    pub payload: [u8; 32],
    pub len: u8,
}

impl MeshResponse {
    pub const fn new() -> Self {
        Self {
            command: [0; 3],
            payload: [0; 32],
            len: 0,
        }
    }
}

impl Default for MeshResponse {
    fn default() -> Self {
        Self::new()
    }
}

/// Borrowed UART dispatch input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UartRequest<'a> {
    pub payload: &'a [u8],
}

impl<'a> UartRequest<'a> {
    pub const fn new(payload: &'a [u8]) -> Self {
        Self { payload }
    }
}

/// Fixed-size UART dispatch response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UartResponse {
    pub payload: [u8; 32],
    pub len: u8,
}

impl UartResponse {
    pub const fn new() -> Self {
        Self {
            payload: [0; 32],
            len: 0,
        }
    }
}

impl Default for UartResponse {
    fn default() -> Self {
        Self::new()
    }
}

/// Status dispatch input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StatusRequest {
    pub tick: u32,
}

impl StatusRequest {
    pub const fn new(tick: u32) -> Self {
        Self { tick }
    }
}

/// Fixed-size status dispatch response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StatusResponse {
    pub payload: [u8; 32],
    pub len: u8,
}

impl StatusResponse {
    pub const fn new() -> Self {
        Self {
            payload: [0; 32],
            len: 0,
        }
    }
}

impl Default for StatusResponse {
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
    /// table is stale and the device should indicate the change.
    Provisioned,
    /// The stored credentials were re-read after an abandoned switch. The
    /// node table is already rebuilt; the product only republishes its status.
    Reloaded,
}

/// An administrative pairing action the device should indicate to the user.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AdminAction {
    /// A peer deleted the stored pairing.
    PairingDeleted,
}

/// How a factory reset or a kick-out finished.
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
    Connected,
    Disconnected,
    OtaStarted,
    OtaCompleted,
    OtaFailed,
    AuthWindowExpired,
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
    UserReset,
}

/// A product implemented as a static zero-sized type.
pub trait Product: 'static {
    type GattId: Copy + 'static;

    const PROFILE: &'static [ProductAttribute<Self::GattId>];

    fn on_mesh(request: MeshRequest<'_>, response: &mut MeshResponse) -> ProductResult;
    fn on_uart(request: UartRequest<'_>, response: &mut UartResponse) -> ProductResult;
    fn on_gatt_read(id: Self::GattId, request: GattReadRequest<'_>) -> GattReadOutcome;
    fn on_gatt_write(id: Self::GattId, request: GattWriteRequest<'_>) -> GattWriteOutcome;
    fn on_status(request: StatusRequest, response: &mut StatusResponse) -> ProductResult;
    fn on_event(event: PlatformEvent);
    fn on_pre_reboot(indication: RebootIndication);
}

/// Zero-sized monomorphized dispatch shell for one product.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Platform<P: Product>(PhantomData<P>);

impl<P: Product> Platform<P> {
    pub const fn new() -> Self {
        Self(PhantomData)
    }

    pub fn on_mesh(request: MeshRequest<'_>, response: &mut MeshResponse) -> ProductResult {
        P::on_mesh(request, response)
    }

    pub fn on_uart(request: UartRequest<'_>, response: &mut UartResponse) -> ProductResult {
        P::on_uart(request, response)
    }

    pub fn on_gatt_read(id: P::GattId, request: GattReadRequest<'_>) -> GattReadOutcome {
        P::on_gatt_read(id, request)
    }

    pub fn on_gatt_write(id: P::GattId, request: GattWriteRequest<'_>) -> GattWriteOutcome {
        P::on_gatt_write(id, request)
    }

    pub fn on_status(request: StatusRequest, response: &mut StatusResponse) -> ProductResult {
        P::on_status(request, response)
    }

    pub fn on_event(event: PlatformEvent) {
        P::on_event(event)
    }

    pub fn on_pre_reboot(indication: RebootIndication) {
        P::on_pre_reboot(indication)
    }
}

impl<P: Product> Default for Platform<P> {
    fn default() -> Self {
        Self::new()
    }
}
