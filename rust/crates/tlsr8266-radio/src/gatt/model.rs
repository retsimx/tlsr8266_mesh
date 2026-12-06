//! Profile-agnostic GATT model: compiled attributes, the backend seam and the
//! read/write request and outcome types.
//!
//! Nothing here knows a UUID, a handle or a value. The platform compiles the
//! deployed table out of these types and supplies the backend.

pub(crate) type ValueLength = u8;

/// An ATT error code; the discriminant is the byte sent to the central.
///
/// # Contract
///
/// - **Owner**: radio crate; re-exported by `tlsr8266-platform` for products; a product
///   returns it from `on_gatt_*`.
/// - **Context**: any; a plain value (product use: the RF interrupt, receive window closed).
/// - **Blocking**: n/a — a value.
/// - **Allocation**: n/a — a one-byte value.
/// - **Errors**: it is the error: the discriminant is the ATT error code on the wire.
/// - **Mutates**: n/a — a value.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum AttError {
    AttributeNotFound = 0x0a,
    InvalidHandle = 0x01,
    ReadNotPermitted = 0x02,
    WriteNotPermitted = 0x03,
    /// The application refuses this access, e.g. a missing mesh login. Stock
    /// centrals treat `0x05`/`0x0f` as "raise link security and retry"; `0x08`
    /// means "the application said no".
    InsufficientAuthorization = 0x08,
    InvalidAttributeValueLength = 0x0d,
}

/// Which ATT request is reading the attribute.
///
/// # Contract
///
/// - **Owner**: radio crate; re-exported by `tlsr8266-platform` (`gatt::GattReadKind`); set by
///   the ATT server.
/// - **Context**: the RF interrupt (receive window closed), inside `GattReadRequest`.
/// - **Blocking**: n/a — a value.
/// - **Allocation**: n/a — a value.
/// - **Errors**: n/a — a tag.
/// - **Mutates**: n/a — `ReadByType` covers Read By Type and Find By Type Value lookups.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum GattReadKind {
    Read,
    ReadByType,
}

/// One read of an attribute value, handed to the attribute's backend.
///
/// # Contract
///
/// - **Owner**: radio crate; re-exported by `tlsr8266-platform`; the ATT server builds it and
///   the platform hands it to `Product::on_gatt_read` after the access check.
/// - **Context**: the RF interrupt (receive window closed).
/// - **Blocking**: n/a — a value; the callback must not block.
/// - **Allocation**: none; `out` borrows the server's stack buffer for the call (22 bytes for
///   Read and Find By Type Value, 19 for Read By Type).
/// - **Errors**: n/a — see `GattReadOutcome`.
/// - **Mutates**: the product writes the value into `out[..n]` and returns `Value(n)`.
pub struct GattReadRequest<'a> {
    pub handle: u16,
    pub kind: GattReadKind,
    pub out: &'a mut [u8],
}

/// What a backend did with a read.
///
/// # Contract
///
/// - **Owner**: radio crate; re-exported by `tlsr8266-platform`; a product returns it from
///   `on_gatt_read`.
/// - **Context**: the RF interrupt (receive window closed).
/// - **Blocking**: n/a — a value.
/// - **Allocation**: n/a — a value.
/// - **Errors**: `Error(e)` answers a Read with `e` and skips the row in a by-type lookup;
///   `Value(n)` past `out.len()` likewise; a product's `Deferred` becomes `ReadNotPermitted`.
/// - **Mutates**: n/a — a value.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum GattReadOutcome {
    Value(ValueLength),
    Deferred,
    Error(AttError),
}

/// Write Request (`0x12`, answered) or Write Command (`0x52`, unanswered).
///
/// # Contract
///
/// - **Owner**: radio crate; re-exported by `tlsr8266-platform` (`gatt::GattWriteKind`); set by
///   the ATT server.
/// - **Context**: the RF interrupt (receive window closed), inside `GattWriteRequest`.
/// - **Blocking**: n/a — a value.
/// - **Allocation**: n/a — a value.
/// - **Errors**: n/a — a tag; a `Command` never gets a response, error or not.
/// - **Mutates**: n/a — a value.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum GattWriteKind {
    Request,
    Command,
}

/// One write to an attribute value, handed to the attribute's backend.
///
/// # Contract
///
/// - **Owner**: radio crate; re-exported by `tlsr8266-platform`; the ATT server builds it and
///   the platform hands it to `Product::on_gatt_write` after the access check.
/// - **Context**: the RF interrupt (receive window closed).
/// - **Blocking**: n/a — a value; the callback must not block.
/// - **Allocation**: none; `payload` borrows the received packet for the call only — copy what
///   must outlive it.
/// - **Errors**: n/a — see `GattWriteOutcome`.
/// - **Mutates**: nothing; the request is read-only.
pub struct GattWriteRequest<'a> {
    pub handle: u16,
    pub kind: GattWriteKind,
    pub l2cap_len: u16,
    pub payload: &'a [u8],
}

/// What a backend did with a write.
///
/// # Contract
///
/// - **Owner**: radio crate; re-exported by `tlsr8266-platform`; a product returns it from
///   `on_gatt_write`.
/// - **Context**: the RF interrupt (receive window closed).
/// - **Blocking**: n/a — a value.
/// - **Allocation**: n/a — a value.
/// - **Errors**: `Error(e)` answers a Write Request with `e`; a Write Command gets no response
///   either way.
/// - **Mutates**: n/a — a value.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum GattWriteOutcome {
    Accepted,
    Error(AttError),
}

pub trait GattBackend {
    type Binding: Copy + 'static;

    fn read(binding: Self::Binding, request: GattReadRequest<'_>) -> GattReadOutcome;
    fn write(binding: Self::Binding, request: GattWriteRequest<'_>) -> GattWriteOutcome;
}

/// An attribute type: a 16-bit or a 128-bit UUID.
///
/// # Contract
///
/// - **Owner**: radio crate; re-exported by `tlsr8266-platform` (`gatt::AttrUuid`); a product
///   uses it in `Product::PROFILE`.
/// - **Context**: compile time (const profile data).
/// - **Blocking**: n/a — a value.
/// - **Allocation**: none; `Uuid128` borrows `'static` bytes.
/// - **Errors**: n/a — Find By Type Value matches 16-bit UUIDs only.
/// - **Mutates**: n/a — const data.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum AttrUuid {
    Uuid16(u16),
    Uuid128(&'static [u8; 16]),
}

/// Which ATT accesses a value or descriptor row accepts.
///
/// # Contract
///
/// - **Owner**: radio crate; re-exported by `tlsr8266-platform` (`gatt::AttrPermissions`); a
///   product sets it on its value and descriptor rows.
/// - **Context**: compile time; checked by the ATT server in the RF interrupt (receive window
///   closed).
/// - **Blocking**: n/a — a value.
/// - **Allocation**: n/a — a value.
/// - **Errors**: a refused read is `ReadNotPermitted`; a refused Write Request is still
///   acknowledged (legacy) and a refused Command dropped — the product is not called.
/// - **Mutates**: n/a — const data; must agree with the declaration's properties (rule 4).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct AttrPermissions {
    pub read: bool,
    pub write: bool,
    pub write_without_rsp: bool,
}

impl AttrPermissions {
    pub const fn allows(&self, kind: GattWriteKind) -> bool {
        match kind {
            // The deployed firmware had a single "writable" notion: a Write
            // Request to an attribute that accepts write-without-response was
            // still executed and acknowledged. Narrowing this to the `write`
            // property would silently discard (and falsely ACK) a 0x12 write to
            // the OTA or status characteristic, which declare only
            // write-without-response. Migration must preserve the legacy
            // response, not tighten it.
            GattWriteKind::Request => self.write || self.write_without_rsp,
            GattWriteKind::Command => self.write_without_rsp,
        }
    }
}

/// What one attribute row is: service, characteristic declaration, value or descriptor.
///
/// # Contract
///
/// - **Owner**: radio crate; re-exported by `tlsr8266-platform` (`gatt::AttrRole`); a product
///   uses it in `Product::PROFILE`.
/// - **Context**: compile time (const profile data).
/// - **Blocking**: n/a — a value.
/// - **Allocation**: n/a — a value.
/// - **Errors**: a malformed role sequence fails the build (validator rules 1-5).
/// - **Mutates**: n/a — const data.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum AttrRole {
    PrimaryService { end_handle: u16 },
    CharacteristicDecl { properties: u8, value_handle: u16 },
    CharacteristicValue { permissions: AttrPermissions },
    Descriptor { permissions: AttrPermissions },
}

#[derive(Clone, Copy)]
pub struct CompiledAttr<B: 'static> {
    pub role: AttrRole,
    pub uuid: AttrUuid,
    pub len: u8,
    pub max_len: u8,
    pub binding: B,
}

#[derive(Clone, Copy)]
pub struct ProfileView<B: 'static> {
    pub platform: &'static [CompiledAttr<B>],
    pub product: &'static [CompiledAttr<B>],
}

impl<B: 'static> ProfileView<B> {
    pub fn total_handles(&self) -> usize {
        self.platform.len() + self.product.len()
    }

    pub fn get(&self, handle: u16) -> Option<&'static CompiledAttr<B>> {
        if handle == 0 {
            return None;
        }
        let index = handle as usize - 1;
        if index < self.platform.len() {
            Some(&self.platform[index])
        } else {
            let product_index = index - self.platform.len();
            self.product.get(product_index)
        }
    }
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;

    const READ_ONLY: AttrPermissions = AttrPermissions {
        read: true,
        write: false,
        write_without_rsp: false,
    };

    static PLATFORM_ATTRS: [CompiledAttr<u8>; 2] = [
        CompiledAttr {
            role: AttrRole::PrimaryService { end_handle: 2 },
            uuid: AttrUuid::Uuid16(0x2800),
            len: 2,
            max_len: 2,
            binding: 0,
        },
        CompiledAttr {
            role: AttrRole::CharacteristicValue {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2a00),
            len: 2,
            max_len: 2,
            binding: 1,
        },
    ];

    static PRODUCT_ATTRS: [CompiledAttr<u8>; 1] = [CompiledAttr {
        role: AttrRole::CharacteristicValue {
            permissions: READ_ONLY,
        },
        uuid: AttrUuid::Uuid16(0x2a56),
        len: 1,
        max_len: 1,
        binding: 2,
    }];

    #[test]
    fn profile_view_indexes_platform_then_product() {
        let profile = ProfileView {
            platform: &PLATFORM_ATTRS,
            product: &PRODUCT_ATTRS,
        };

        assert_eq!(profile.total_handles(), 3);
        assert!(profile.get(0).is_none(), "handle 0 is never an attribute");
        assert_eq!(profile.get(1).unwrap().binding, 0);
        assert_eq!(profile.get(2).unwrap().binding, 1);
        assert_eq!(
            profile.get(3).unwrap().binding,
            2,
            "the product slice starts after the platform slice"
        );
        assert!(profile.get(4).is_none(), "past the end is empty");

        let platform_only = ProfileView {
            platform: &PLATFORM_ATTRS,
            product: &[],
        };
        assert!(platform_only.get(3).is_none());
    }

    /// Regression (epic #111 audit, F-4/#115): the typed permission gate must
    /// not narrow the deployed behaviour. A characteristic that declares only
    /// write-without-response still executed a 0x12 Write Request and answered
    /// 0x13; requiring the `write` property acknowledged the packet and then
    /// dropped it, so a write-with-response client silently lost the whole
    /// stream.
    #[test]
    fn write_without_response_attributes_still_execute_write_requests() {
        let write_command_only = AttrPermissions {
            read: true,
            write: false,
            write_without_rsp: true,
        };
        assert!(
            write_command_only.allows(GattWriteKind::Request),
            "a 0x12 Write Request to a write-without-response attribute must be \
             executed, not ACKed and dropped"
        );
        assert!(write_command_only.allows(GattWriteKind::Command));

        let writable = AttrPermissions {
            read: true,
            write: true,
            write_without_rsp: false,
        };
        assert!(writable.allows(GattWriteKind::Request));
        assert!(
            !writable.allows(GattWriteKind::Command),
            "a write-only characteristic does not accept a Write Command"
        );

        assert!(!READ_ONLY.allows(GattWriteKind::Request));
        assert!(!READ_ONLY.allows(GattWriteKind::Command));
    }

    /// A central treats 0x08 as an application refusal, unlike 0x05/0x0f, which
    /// it answers by raising link security (SMP pairing) and retrying.
    #[test]
    fn insufficient_authorization_is_the_application_refusal_byte() {
        assert_eq!(AttError::InsufficientAuthorization as u8, 0x08);
    }
}
