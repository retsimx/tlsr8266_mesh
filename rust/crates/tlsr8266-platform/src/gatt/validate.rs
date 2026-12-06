//! Compile-time validation of a product's GATT profile.

use super::{
    AttrBinding, AttrRole, AttrUuid, CHAR_PROP_NOTIFY, CHAR_PROP_READ, CHAR_PROP_WRITE,
    CHAR_PROP_WRITE_WITHOUT_RSP, GATT_UUID_CHARACTER, GATT_UUID_CLIENT_CHAR_CFG,
    GATT_UUID_PRIMARY_SERVICE, PRODUCT_FIRST_HANDLE,
};
use crate::api::ProductAttribute;

/// Whether a product profile satisfies the platform's GATT contract.
///
/// Handles are positional: row `i` is served at [`PRODUCT_FIRST_HANDLE`] + `i`.
/// The profile is valid iff all of:
///
/// 1. it is empty, or row 0 is a [`AttrRole::PrimaryService`];
/// 2. every service's `end_handle` is the handle before the next service, or
///    the last handle of the slice for the final service;
/// 3. every [`AttrRole::CharacteristicDecl`] at index `i` declares
///    `value_handle` = row `i + 1`, and that row is a
///    [`AttrRole::CharacteristicValue`]; every value row is directly preceded
///    by its declaration;
/// 4. `properties` uses only [`CHAR_PROP_READ`], [`CHAR_PROP_WRITE`],
///    [`CHAR_PROP_WRITE_WITHOUT_RSP`] and [`CHAR_PROP_NOTIFY`], and the read,
///    write and write-without-response bits agree exactly with the value row's
///    [`AttrPermissions`](tlsr8266_radio::AttrPermissions);
/// 5. a characteristic declaring [`CHAR_PROP_NOTIFY`] has a descriptor with
///    UUID [`GATT_UUID_CLIENT_CHAR_CFG`] bound to
///    [`AttrBinding::Product`] between its value row and the next declaration
///    or service;
/// 6. a service carries UUID [`GATT_UUID_PRIMARY_SERVICE`] and a 2- or 16-byte
///    [`AttrBinding::ConstValue`]; a declaration carries UUID
///    [`GATT_UUID_CHARACTER`] and [`AttrBinding::Static`]; a value or
///    descriptor carries [`AttrBinding::ConstValue`] or
///    [`AttrBinding::Product`] only — never [`AttrBinding::Cccd`] or
///    [`AttrBinding::Platform`], which would alias platform state;
/// 7. `len <= max_len <= 20` on every row.
///
/// This function is used by the associated-const assert on
/// [`PlatformGatt<P>`](super::PlatformGatt), which
/// [`PlatformGatt::legacy_profile`](super::PlatformGatt::legacy_profile)
/// references. A malformed `P::PROFILE` therefore **fails the build**, not
/// merely `cargo check`: the assert is evaluated after monomorphisation, so it
/// fires on `cargo build`, `cargo test`, the firmware build and `compile_fail`
/// doctests, but not on a check-only pass that collects no monomorphisations.
///
/// `len` and `max_len` are still not enforced by the ATT server; rule 7 only
/// keeps a row's declared bounds self-consistent.
///
/// ```compile_fail,E0080
/// use tlsr8266_platform::api::{MeshRequest, MeshResponse, Product, ProductAttribute};
/// use tlsr8266_platform::gatt::{
///     AttrBinding, AttrRole, AttrUuid, PlatformGatt, PRODUCT_FIRST_HANDLE,
/// };
///
/// struct BadProduct;
///
/// impl Product for BadProduct {
///     type GattId = u8;
///     // Rule 6: a service row must carry UUID 0x2800, not 0x2801.
///     const PROFILE: &'static [ProductAttribute<u8>] = &[ProductAttribute {
///         role: AttrRole::PrimaryService {
///             end_handle: PRODUCT_FIRST_HANDLE,
///         },
///         uuid: AttrUuid::Uuid16(0x2801),
///         len: 16,
///         max_len: 16,
///         binding: AttrBinding::ConstValue(&[0u8; 16]),
///     }];
///
///     fn on_mesh(_request: MeshRequest, _response: &mut MeshResponse) {}
/// }
///
/// fn main() {
///     // Monomorphises `legacy_profile`, which reads the assert.
///     let _ = PlatformGatt::<BadProduct>::legacy_profile();
/// }
/// ```
///
/// # Contract
///
/// - **Owner**: platform; asserted by the platform for every served product, and a product may
///   call it in its own `const` assert.
/// - **Context**: compile time (`const fn`); also callable at run time.
/// - **Blocking**: n/a — a bounded loop over the slice.
/// - **Allocation**: none.
/// - **Errors**: returns `false` for a rule violation; the platform's assert then fails
///   `cargo build`/`cargo test`, not `cargo check`/clippy.
/// - **Mutates**: nothing.
pub const fn product_profile_is_valid<Id: Copy>(attrs: &[ProductAttribute<Id>]) -> bool {
    let count = attrs.len();
    let mut i = 0;

    // Rule 1: an empty profile is valid; otherwise row 0 opens the slice.
    if count != 0 {
        match attrs[0].role {
            AttrRole::PrimaryService { .. } => {}
            _ => return false,
        }
    }

    while i < count {
        let attr = &attrs[i];
        let handle = PRODUCT_FIRST_HANDLE + i as u16;

        // Rule 7.
        if attr.len > attr.max_len || attr.max_len > 20 {
            return false;
        }

        // Rules 3, 4, 5 and the per-role half of rule 6.
        match attr.role {
            AttrRole::PrimaryService { .. } => {
                let uuid_ok = match attr.uuid {
                    AttrUuid::Uuid16(uuid) => uuid == GATT_UUID_PRIMARY_SERVICE,
                    AttrUuid::Uuid128(_) => false,
                };
                if !uuid_ok {
                    return false;
                }
                match &attr.binding {
                    AttrBinding::ConstValue(value) => {
                        if value.len() != 2 && value.len() != 16 {
                            return false;
                        }
                    }
                    _ => return false,
                }
            }
            AttrRole::CharacteristicDecl {
                properties,
                value_handle,
            } => {
                let uuid_ok = match attr.uuid {
                    AttrUuid::Uuid16(uuid) => uuid == GATT_UUID_CHARACTER,
                    AttrUuid::Uuid128(_) => false,
                };
                if !uuid_ok {
                    return false;
                }
                match &attr.binding {
                    AttrBinding::Static => {}
                    _ => return false,
                }
                // Rule 3: the value row is the very next row.
                if value_handle != handle + 1 || i + 1 >= count {
                    return false;
                }
                match attrs[i + 1].role {
                    AttrRole::CharacteristicValue { permissions } => {
                        // Rule 4: no unknown property bits, and each property
                        // bit is exactly the value row's permission.
                        let allowed = CHAR_PROP_READ
                            | CHAR_PROP_WRITE
                            | CHAR_PROP_WRITE_WITHOUT_RSP
                            | CHAR_PROP_NOTIFY;
                        if properties & !allowed != 0 {
                            return false;
                        }
                        if (properties & CHAR_PROP_READ != 0) != permissions.read
                            || (properties & CHAR_PROP_WRITE != 0) != permissions.write
                            || (properties & CHAR_PROP_WRITE_WITHOUT_RSP != 0)
                                != permissions.write_without_rsp
                        {
                            return false;
                        }
                        // Rule 5: NOTIFY needs a product-owned CCCD before the
                        // next declaration or service.
                        if properties & CHAR_PROP_NOTIFY != 0 {
                            let mut next = i + 2;
                            let mut found = false;
                            while next < count {
                                match attrs[next].role {
                                    AttrRole::CharacteristicDecl { .. }
                                    | AttrRole::PrimaryService { .. } => break,
                                    AttrRole::Descriptor { .. } => {
                                        let is_cccd = match attrs[next].uuid {
                                            AttrUuid::Uuid16(uuid) => {
                                                uuid == GATT_UUID_CLIENT_CHAR_CFG
                                            }
                                            AttrUuid::Uuid128(_) => false,
                                        };
                                        if is_cccd {
                                            if let AttrBinding::Product { .. } =
                                                &attrs[next].binding
                                            {
                                                found = true;
                                                break;
                                            }
                                        }
                                    }
                                    AttrRole::CharacteristicValue { .. } => {}
                                }
                                next += 1;
                            }
                            if !found {
                                return false;
                            }
                        }
                    }
                    _ => return false,
                }
            }
            AttrRole::CharacteristicValue { .. } => {
                // Rule 3: a value row belongs to the declaration above it.
                if i == 0 {
                    return false;
                }
                match attrs[i - 1].role {
                    AttrRole::CharacteristicDecl { .. } => {}
                    _ => return false,
                }
                match &attr.binding {
                    AttrBinding::ConstValue(_) | AttrBinding::Product { .. } => {}
                    _ => return false,
                }
            }
            AttrRole::Descriptor { .. } => match &attr.binding {
                AttrBinding::ConstValue(_) | AttrBinding::Product { .. } => {}
                _ => return false,
            },
        }

        i += 1;
    }

    // Rule 2: a service ends on the handle before the next service, or on the
    // slice's last handle.
    i = 0;
    while i < count {
        if let AttrRole::PrimaryService { end_handle } = attrs[i].role {
            let mut next = i + 1;
            while next < count {
                match attrs[next].role {
                    AttrRole::PrimaryService { .. } => break,
                    _ => next += 1,
                }
            }
            let expected = if next < count {
                PRODUCT_FIRST_HANDLE + next as u16 - 1
            } else {
                PRODUCT_FIRST_HANDLE + count as u16 - 1
            };
            if end_handle != expected {
                return false;
            }
        }
        i += 1;
    }

    true
}
