//! Profile-agnostic GATT model: compiled attributes, the backend seam and the
//! read/write request and outcome types.
//!
//! Nothing here knows a UUID, a handle or a value. The platform compiles the
//! deployed table out of these types and supplies the backend.

pub(crate) type ValueLength = u8;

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

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum GattReadKind {
    Read,
    ReadByType,
}

pub struct GattReadRequest<'a> {
    pub handle: u16,
    pub kind: GattReadKind,
    pub out: &'a mut [u8],
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum GattReadOutcome {
    Value(ValueLength),
    Deferred,
    Error(AttError),
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum GattWriteKind {
    Request,
    Command,
}

pub struct GattWriteRequest<'a> {
    pub handle: u16,
    pub kind: GattWriteKind,
    pub l2cap_len: u16,
    pub payload: &'a [u8],
}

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

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum AttrUuid {
    Uuid16(u16),
    Uuid128(&'static [u8; 16]),
}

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
