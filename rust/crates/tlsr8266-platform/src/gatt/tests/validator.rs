//! The product profile validator matrix: rules 1–7, one failing profile per
//! clause, plus the security default on [`Access`].
//!
//! The four-row fixture service these profiles are built from lives in
//! [`super::product_service`].

use super::product_service::{
    FixtureGattId, FIXTURE_PROFILE, FIXTURE_SERVICE_UUID, FIXTURE_STATE_UUID, READ_ONLY, READ_WRITE,
};
use crate::api::ProductAttribute;
use crate::gatt::{
    product_profile_is_valid, Access, AttrBinding, AttrRole, AttrUuid, PlatformAttrId,
};

/// The security-relevant default: a product row that omits the declaration
/// gets the gated variant, never `Open`.
#[test]
fn access_default_is_login_required() {
    assert_eq!(Access::default(), Access::LoginRequired);
}

#[test]
fn product_profile_is_valid_accepts_the_fixture_and_an_empty_slice() {
    assert!(
        product_profile_is_valid::<FixtureGattId>(&[]),
        "an empty product slice is the valid no-product case"
    );
    assert!(
        product_profile_is_valid(&FIXTURE_PROFILE),
        "the four-row fixture service must satisfy every rule"
    );
}

#[test]
fn product_profile_is_valid_rejects_one_profile_per_rule() {
    // Rule 1: the slice must open with a primary service.
    const RULE_1: [ProductAttribute<FixtureGattId>; 1] = [ProductAttribute {
        role: AttrRole::CharacteristicValue {
            permissions: READ_ONLY,
        },
        uuid: AttrUuid::Uuid128(&FIXTURE_STATE_UUID),
        len: 1,
        max_len: 1,
        binding: AttrBinding::ConstValue(&[0x00]),
    }];
    assert!(
        !product_profile_is_valid(&RULE_1),
        "rule 1: a value row before any service"
    );

    // Rule 2: the service end handle must be the last handle it covers (31).
    const RULE_2: [ProductAttribute<FixtureGattId>; 3] = [
        ProductAttribute {
            role: AttrRole::PrimaryService { end_handle: 30 },
            uuid: AttrUuid::Uuid16(0x2800),
            len: 16,
            max_len: 16,
            binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
        },
        ProductAttribute {
            role: AttrRole::CharacteristicDecl {
                properties: 0x02,
                value_handle: 31,
            },
            uuid: AttrUuid::Uuid16(0x2803),
            len: 1,
            max_len: 1,
            binding: AttrBinding::Static,
        },
        ProductAttribute {
            role: AttrRole::CharacteristicValue {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2a00),
            len: 1,
            max_len: 1,
            binding: AttrBinding::ConstValue(&[0x00]),
        },
    ];
    assert!(
        !product_profile_is_valid(&RULE_2),
        "rule 2: end_handle 30 does not cover the value at 31"
    );

    // Rule 3: a declaration must point at the very next row.
    const RULE_3: [ProductAttribute<FixtureGattId>; 3] = [
        ProductAttribute {
            role: AttrRole::PrimaryService { end_handle: 31 },
            uuid: AttrUuid::Uuid16(0x2800),
            len: 16,
            max_len: 16,
            binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
        },
        ProductAttribute {
            role: AttrRole::CharacteristicDecl {
                properties: 0x02,
                value_handle: 32,
            },
            uuid: AttrUuid::Uuid16(0x2803),
            len: 1,
            max_len: 1,
            binding: AttrBinding::Static,
        },
        ProductAttribute {
            role: AttrRole::CharacteristicValue {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2a00),
            len: 1,
            max_len: 1,
            binding: AttrBinding::ConstValue(&[0x00]),
        },
    ];
    assert!(
        !product_profile_is_valid(&RULE_3),
        "rule 3: value_handle 32 skips the value row at 31"
    );

    // Rule 4: the property bits must agree with the value row's permissions.
    const RULE_4: [ProductAttribute<FixtureGattId>; 3] = [
        ProductAttribute {
            role: AttrRole::PrimaryService { end_handle: 31 },
            uuid: AttrUuid::Uuid16(0x2800),
            len: 16,
            max_len: 16,
            binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
        },
        ProductAttribute {
            role: AttrRole::CharacteristicDecl {
                properties: 0x02,
                value_handle: 31,
            },
            uuid: AttrUuid::Uuid16(0x2803),
            len: 1,
            max_len: 1,
            binding: AttrBinding::Static,
        },
        ProductAttribute {
            role: AttrRole::CharacteristicValue {
                permissions: READ_WRITE,
            },
            uuid: AttrUuid::Uuid16(0x2a00),
            len: 1,
            max_len: 1,
            binding: AttrBinding::ConstValue(&[0x00]),
        },
    ];
    assert!(
        !product_profile_is_valid(&RULE_4),
        "rule 4: the declaration does not declare WRITE"
    );

    // Rule 5: NOTIFY requires a product-bound 0x2902 descriptor.
    const RULE_5: [ProductAttribute<FixtureGattId>; 3] = [
        ProductAttribute {
            role: AttrRole::PrimaryService { end_handle: 31 },
            uuid: AttrUuid::Uuid16(0x2800),
            len: 16,
            max_len: 16,
            binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
        },
        ProductAttribute {
            role: AttrRole::CharacteristicDecl {
                properties: 0x12,
                value_handle: 31,
            },
            uuid: AttrUuid::Uuid16(0x2803),
            len: 1,
            max_len: 1,
            binding: AttrBinding::Static,
        },
        ProductAttribute {
            role: AttrRole::CharacteristicValue {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2a00),
            len: 1,
            max_len: 1,
            binding: AttrBinding::ConstValue(&[0x00]),
        },
    ];
    assert!(
        !product_profile_is_valid(&RULE_5),
        "rule 5: NOTIFY without a CCCD"
    );

    // Rule 6a: a service row must carry UUID 0x2800.
    const RULE_6_SERVICE_UUID: [ProductAttribute<FixtureGattId>; 1] = [ProductAttribute {
        role: AttrRole::PrimaryService { end_handle: 29 },
        uuid: AttrUuid::Uuid16(0x2801),
        len: 16,
        max_len: 16,
        binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
    }];
    assert!(
        !product_profile_is_valid(&RULE_6_SERVICE_UUID),
        "rule 6: service UUID 0x2801 is not a primary service"
    );

    // Rule 6b: a declaration row must carry UUID 0x2803.
    const RULE_6_DECL_UUID: [ProductAttribute<FixtureGattId>; 3] = [
        ProductAttribute {
            role: AttrRole::PrimaryService { end_handle: 31 },
            uuid: AttrUuid::Uuid16(0x2800),
            len: 16,
            max_len: 16,
            binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
        },
        ProductAttribute {
            role: AttrRole::CharacteristicDecl {
                properties: 0x02,
                value_handle: 31,
            },
            uuid: AttrUuid::Uuid16(0x2802),
            len: 1,
            max_len: 1,
            binding: AttrBinding::Static,
        },
        ProductAttribute {
            role: AttrRole::CharacteristicValue {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2a00),
            len: 1,
            max_len: 1,
            binding: AttrBinding::ConstValue(&[0x00]),
        },
    ];
    assert!(
        !product_profile_is_valid(&RULE_6_DECL_UUID),
        "rule 6: declaration UUID 0x2802 is not a characteristic declaration"
    );

    // Rule 7: len <= max_len <= 20 on every row.
    const RULE_7: [ProductAttribute<FixtureGattId>; 1] = [ProductAttribute {
        role: AttrRole::PrimaryService { end_handle: 29 },
        uuid: AttrUuid::Uuid16(0x2800),
        len: 5,
        max_len: 4,
        binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
    }];
    assert!(
        !product_profile_is_valid(&RULE_7),
        "rule 7: len 5 exceeds max_len 4"
    );
}

/// The remaining clauses inside rules 4, 5, 6 and 7: unknown property bits, the
/// write-without-response equivalence, the CCCD's binding and ownership, a
/// value's forbidden platform binding, and the upper bound on `max_len`.
#[test]
fn product_profile_is_valid_rejects_the_remaining_rule_clauses() {
    // Rule 4: an unknown property bit is refused even when every known bit
    // agrees with the value row.
    const UNKNOWN_PROPERTY_BIT: [ProductAttribute<FixtureGattId>; 3] = [
        ProductAttribute {
            role: AttrRole::PrimaryService { end_handle: 31 },
            uuid: AttrUuid::Uuid16(0x2800),
            len: 16,
            max_len: 16,
            binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
        },
        ProductAttribute {
            role: AttrRole::CharacteristicDecl {
                properties: 0x22, // READ | 0x20, which is not an allowed bit.
                value_handle: 31,
            },
            uuid: AttrUuid::Uuid16(0x2803),
            len: 1,
            max_len: 1,
            binding: AttrBinding::Static,
        },
        ProductAttribute {
            role: AttrRole::CharacteristicValue {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2a00),
            len: 1,
            max_len: 1,
            binding: AttrBinding::ConstValue(&[0x00]),
        },
    ];
    assert!(
        !product_profile_is_valid(&UNKNOWN_PROPERTY_BIT),
        "rule 4: 0x20 is not an allowed property bit"
    );

    // Rule 4: write-without-response is its own equivalence, not a second
    // spelling of WRITE — declaring it without enabling it on the value is
    // rejected.
    const WRITE_WITHOUT_RSP_UNDECLARED: [ProductAttribute<FixtureGattId>; 3] = [
        ProductAttribute {
            role: AttrRole::PrimaryService { end_handle: 31 },
            uuid: AttrUuid::Uuid16(0x2800),
            len: 16,
            max_len: 16,
            binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
        },
        ProductAttribute {
            role: AttrRole::CharacteristicDecl {
                properties: 0x06, // READ | WRITE_WITHOUT_RSP
                value_handle: 31,
            },
            uuid: AttrUuid::Uuid16(0x2803),
            len: 1,
            max_len: 1,
            binding: AttrBinding::Static,
        },
        ProductAttribute {
            role: AttrRole::CharacteristicValue {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2a00),
            len: 1,
            max_len: 1,
            binding: AttrBinding::ConstValue(&[0x00]),
        },
    ];
    assert!(
        !product_profile_is_valid(&WRITE_WITHOUT_RSP_UNDECLARED),
        "rule 4: the declaration claims write-without-response, the value refuses it"
    );

    // Rule 5: a 0x2902 descriptor is not enough — it must be product-bound, not
    // a fixed value, or the product cannot own its subscription state.
    const NOTIFY_WITH_CONSTVALUE_CCCD: [ProductAttribute<FixtureGattId>; 4] = [
        ProductAttribute {
            role: AttrRole::PrimaryService { end_handle: 32 },
            uuid: AttrUuid::Uuid16(0x2800),
            len: 16,
            max_len: 16,
            binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
        },
        ProductAttribute {
            role: AttrRole::CharacteristicDecl {
                properties: 0x12, // READ | NOTIFY
                value_handle: 31,
            },
            uuid: AttrUuid::Uuid16(0x2803),
            len: 1,
            max_len: 1,
            binding: AttrBinding::Static,
        },
        ProductAttribute {
            role: AttrRole::CharacteristicValue {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2a00),
            len: 1,
            max_len: 1,
            binding: AttrBinding::ConstValue(&[0x00]),
        },
        ProductAttribute {
            role: AttrRole::Descriptor {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2902),
            len: 2,
            max_len: 2,
            binding: AttrBinding::ConstValue(&[0x00, 0x00]),
        },
    ];
    assert!(
        !product_profile_is_valid(&NOTIFY_WITH_CONSTVALUE_CCCD),
        "rule 5: NOTIFY needs a product-bound CCCD, not a fixed value"
    );

    // Rule 6: a value row may not alias the platform's CCCD.
    const VALUE_BOUND_TO_CCCD: [ProductAttribute<FixtureGattId>; 3] = [
        ProductAttribute {
            role: AttrRole::PrimaryService { end_handle: 31 },
            uuid: AttrUuid::Uuid16(0x2800),
            len: 16,
            max_len: 16,
            binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
        },
        ProductAttribute {
            role: AttrRole::CharacteristicDecl {
                properties: 0x02,
                value_handle: 31,
            },
            uuid: AttrUuid::Uuid16(0x2803),
            len: 1,
            max_len: 1,
            binding: AttrBinding::Static,
        },
        ProductAttribute {
            role: AttrRole::CharacteristicValue {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2a00),
            len: 1,
            max_len: 1,
            binding: AttrBinding::Cccd,
        },
    ];
    assert!(
        !product_profile_is_valid(&VALUE_BOUND_TO_CCCD),
        "rule 6: a product value may not alias the platform CCCD"
    );

    // Rule 6: a descriptor may not alias a platform attribute either.
    const DESCRIPTOR_BOUND_TO_PLATFORM: [ProductAttribute<FixtureGattId>; 4] = [
        ProductAttribute {
            role: AttrRole::PrimaryService { end_handle: 32 },
            uuid: AttrUuid::Uuid16(0x2800),
            len: 16,
            max_len: 16,
            binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
        },
        ProductAttribute {
            role: AttrRole::CharacteristicDecl {
                properties: 0x02,
                value_handle: 31,
            },
            uuid: AttrUuid::Uuid16(0x2803),
            len: 1,
            max_len: 1,
            binding: AttrBinding::Static,
        },
        ProductAttribute {
            role: AttrRole::CharacteristicValue {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2a00),
            len: 1,
            max_len: 1,
            binding: AttrBinding::ConstValue(&[0x00]),
        },
        ProductAttribute {
            role: AttrRole::Descriptor {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2902),
            len: 2,
            max_len: 2,
            binding: AttrBinding::Platform(PlatformAttrId::DeviceName),
        },
    ];
    assert!(
        !product_profile_is_valid(&DESCRIPTOR_BOUND_TO_PLATFORM),
        "rule 6: a product descriptor may not alias a platform attribute"
    );

    // Rule 7: the upper bound is 20 bytes, not just `len <= max_len`.
    const MAX_LEN_OVER_20: [ProductAttribute<FixtureGattId>; 1] = [ProductAttribute {
        role: AttrRole::PrimaryService { end_handle: 29 },
        uuid: AttrUuid::Uuid16(0x2800),
        len: 16,
        max_len: 21,
        binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
    }];
    assert!(
        !product_profile_is_valid(&MAX_LEN_OVER_20),
        "rule 7: max_len 21 exceeds the 20-byte ATT limit"
    );
}
