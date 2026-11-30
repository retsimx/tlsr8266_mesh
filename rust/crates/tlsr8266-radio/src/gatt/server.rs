//! The profile-agnostic GATT server: discovery, reads, writes and the
//! best-effort response policy.
//!
//! The server is generic over [`GattBackend`], so it serves whatever compiled
//! profile it is handed. Discovery handlers stamp
//! [`GATT_SERVICE_DISCOVERY_TIMEOUT_TIMESTAMP`] exactly as the deployed firmware
//! did, and every handler returns a typed [`AttResponse`] that the codec turns
//! into a frame (or nothing, for a deferred or silent reply).

use core::marker::PhantomData;

use mesh_protocol::packet_types::Packet;
use tlsr8266_hal::common::sync::SimplifyLS;
use tlsr8266_pac::read_reg_system_tick;

use crate::ble::connection::GATT_SERVICE_DISCOVERY_TIMEOUT_TIMESTAMP;
use crate::gatt::codec::{encode_att_response, AttRequest, AttResponse};
use crate::gatt::model::{
    AttError, AttrRole, AttrUuid, GattBackend, GattReadKind, GattReadOutcome, GattReadRequest,
    GattWriteKind, GattWriteOutcome, GattWriteRequest, ProfileView,
};

pub struct GattServer<B: GattBackend> {
    profile: ProfileView<B::Binding>,
    _backend: PhantomData<B>,
}

impl<B: GattBackend> GattServer<B> {
    pub const fn new(profile: ProfileView<B::Binding>) -> Self {
        Self {
            profile,
            _backend: PhantomData,
        }
    }

    #[inline(never)]
    pub fn handle_packet(&self, packet: &Packet) -> Option<Packet> {
        let request = AttRequest::parse(packet)?;
        let response = match request {
            AttRequest::ExchangeMtu => self.handle_exchange_mtu(),
            AttRequest::FindInfo { start, end } => self.handle_find_info(start, end),
            AttRequest::FindByTypeValue {
                start,
                end,
                uuid,
                target_value,
            } => self.handle_find_by_type_value(start, end, uuid, target_value),
            AttRequest::ReadByType {
                start,
                end,
                uuid,
                uuid128,
            } => self.handle_read_by_type(start, end, uuid, uuid128),
            AttRequest::Read { handle } => self.handle_read(handle),
            AttRequest::ReadByGroupType { start, end, uuid } => {
                self.handle_read_by_group_type(start, end, uuid)
            }
            AttRequest::Write {
                handle,
                kind,
                l2cap_len,
                payload,
            } => self.handle_write(handle, kind, l2cap_len, payload),
        };
        encode_att_response(response)
    }

    #[inline(never)]
    fn handle_exchange_mtu(&self) -> AttResponse {
        AttResponse::ExchangeMtu
    }

    #[inline(never)]
    fn handle_find_info(&self, start: u16, end: u16) -> AttResponse {
        GATT_SERVICE_DISCOVERY_TIMEOUT_TIMESTAMP.set(read_reg_system_tick() | 1);
        if start == 0 || start > end {
            return AttResponse::Error {
                request_opcode: 0x04,
                handle: start,
                error: AttError::AttributeNotFound,
            };
        }

        let mut payload = [0u8; 22];
        let mut format = 0u8;
        let mut payload_len = 1usize;
        let clamped_end = end.min(self.profile.total_handles() as u16);

        if start > clamped_end {
            return AttResponse::Error {
                request_opcode: 0x04,
                handle: start,
                error: AttError::AttributeNotFound,
            };
        }

        for handle in start..=clamped_end {
            let Some(attr) = self.profile.get(handle) else {
                continue;
            };
            let (uuid_format, uuid_len) = match attr.uuid {
                AttrUuid::Uuid16(_) => (1u8, 2usize),
                AttrUuid::Uuid128(_) => (2u8, 16usize),
            };

            if format == 0 {
                format = uuid_format;
                payload[0] = uuid_format;
            } else if format != uuid_format {
                break;
            }

            let entry_len = 2 + uuid_len;
            if payload_len + entry_len > payload.len() {
                break;
            }
            payload[payload_len] = handle as u8;
            payload[payload_len + 1] = (handle >> 8) as u8;
            match attr.uuid {
                AttrUuid::Uuid16(uuid) => {
                    payload[payload_len + 2..payload_len + 4].copy_from_slice(&uuid.to_le_bytes());
                }
                AttrUuid::Uuid128(uuid) => {
                    payload[payload_len + 2..payload_len + 18].copy_from_slice(uuid);
                }
            }
            payload_len += entry_len;
        }

        if payload_len == 1 {
            AttResponse::Error {
                request_opcode: 0x04,
                handle: start,
                error: AttError::AttributeNotFound,
            }
        } else {
            AttResponse::FindInfo {
                payload,
                payload_len: payload_len as u8,
            }
        }
    }

    #[inline(never)]
    fn handle_find_by_type_value(
        &self,
        start: u16,
        end: u16,
        uuid: [u8; 2],
        target_value: u16,
    ) -> AttResponse {
        GATT_SERVICE_DISCOVERY_TIMEOUT_TIMESTAMP.set(read_reg_system_tick() | 1);
        if start == 0 || start > end {
            return AttResponse::Error {
                request_opcode: 0x06,
                handle: start,
                error: AttError::AttributeNotFound,
            };
        }

        let mut payload = [0u8; 22];
        let mut payload_len = 0usize;
        let clamped_end = end.min(self.profile.total_handles() as u16);
        for handle in start..=clamped_end {
            let Some(attr) = self.profile.get(handle) else {
                continue;
            };
            let matches_uuid = match attr.uuid {
                AttrUuid::Uuid16(value) => value.to_le_bytes() == uuid,
                AttrUuid::Uuid128(_) => false,
            };
            if !matches_uuid {
                continue;
            }

            let mut value = [0u8; 22];
            let outcome = B::read(
                attr.binding,
                GattReadRequest {
                    handle,
                    kind: GattReadKind::ReadByType,
                    out: &mut value,
                },
            );
            let GattReadOutcome::Value(value_len) = outcome else {
                continue;
            };
            if value_len < 2 || u16::from_le_bytes([value[0], value[1]]) != target_value {
                continue;
            }

            if payload_len + 4 > payload.len() {
                break;
            }
            payload[payload_len] = handle as u8;
            payload[payload_len + 1] = (handle >> 8) as u8;
            let end_handle = match attr.role {
                AttrRole::PrimaryService { end_handle } => end_handle,
                _ => handle,
            };
            payload[payload_len + 2] = end_handle as u8;
            payload[payload_len + 3] = (end_handle >> 8) as u8;
            payload_len += 4;
        }

        if payload_len == 0 {
            AttResponse::Error {
                request_opcode: 0x06,
                handle: start,
                error: AttError::AttributeNotFound,
            }
        } else {
            AttResponse::FindByTypeValue {
                payload,
                payload_len: payload_len as u8,
            }
        }
    }

    #[inline(never)]
    fn handle_read_by_type(&self, start: u16, end: u16, uuid: &[u8], uuid128: bool) -> AttResponse {
        GATT_SERVICE_DISCOVERY_TIMEOUT_TIMESTAMP.set(read_reg_system_tick() | 1);
        if start == 0 || start > end {
            return AttResponse::Error {
                request_opcode: 0x08,
                handle: start,
                error: AttError::AttributeNotFound,
            };
        }

        let mut payload = [0u8; 22];
        let mut payload_len = 0usize;
        let clamped_end = end.min(self.profile.total_handles() as u16);

        if !uuid128 && uuid.len() == 2 {
            let requested = u16::from_le_bytes([uuid[0], uuid[1]]);
            if requested == 0x2803 {
                let mut entry_len = 0usize;
                for handle in start..=clamped_end {
                    let Some(attr) = self.profile.get(handle) else {
                        continue;
                    };
                    let AttrRole::CharacteristicDecl {
                        properties,
                        value_handle,
                    } = attr.role
                    else {
                        continue;
                    };
                    let Some(value_attr) = self.profile.get(value_handle) else {
                        continue;
                    };
                    let uuid_len = match value_attr.uuid {
                        AttrUuid::Uuid16(_) => 2usize,
                        AttrUuid::Uuid128(_) => 16usize,
                    };
                    let this_entry_len = 5 + uuid_len;
                    if entry_len != 0 && entry_len != this_entry_len {
                        break;
                    }
                    let offset = 1 + payload_len;
                    if offset + this_entry_len > payload.len() {
                        break;
                    }
                    payload[offset] = handle as u8;
                    payload[offset + 1] = (handle >> 8) as u8;
                    payload[offset + 2] = properties;
                    payload[offset + 3] = value_handle as u8;
                    payload[offset + 4] = (value_handle >> 8) as u8;
                    match value_attr.uuid {
                        AttrUuid::Uuid16(value) => {
                            payload[offset + 5..offset + 7].copy_from_slice(&value.to_le_bytes());
                        }
                        AttrUuid::Uuid128(value) => {
                            payload[offset + 5..offset + 21].copy_from_slice(value);
                        }
                    }
                    payload_len += this_entry_len;
                    entry_len = this_entry_len;
                }

                if payload_len != 0 {
                    payload[0] = entry_len as u8;
                    let total = 1 + payload_len;
                    return AttResponse::ReadByType {
                        payload,
                        payload_len: total as u8,
                    };
                }
            } else {
                for handle in start..=clamped_end {
                    let Some(attr) = self.profile.get(handle) else {
                        continue;
                    };
                    let AttrUuid::Uuid16(attr_uuid) = attr.uuid else {
                        continue;
                    };
                    if attr_uuid.to_le_bytes() != uuid {
                        continue;
                    }
                    let mut value = [0u8; 19];
                    let outcome = B::read(
                        attr.binding,
                        GattReadRequest {
                            handle,
                            kind: GattReadKind::ReadByType,
                            out: &mut value,
                        },
                    );
                    let GattReadOutcome::Value(value_len) = outcome else {
                        continue;
                    };
                    let value_len = value_len as usize;
                    if value_len > value.len() || 3 + value_len > payload.len() {
                        continue;
                    }
                    payload[0] = (2 + value_len) as u8;
                    payload[1] = handle as u8;
                    payload[2] = (handle >> 8) as u8;
                    payload[3..3 + value_len].copy_from_slice(&value[..value_len]);
                    return AttResponse::ReadByType {
                        payload,
                        payload_len: (3 + value_len) as u8,
                    };
                }
            }
        } else if uuid128 && uuid.len() == 16 {
            for handle in start..=clamped_end {
                let Some(attr) = self.profile.get(handle) else {
                    continue;
                };
                let AttrUuid::Uuid128(attr_uuid) = attr.uuid else {
                    continue;
                };
                if attr_uuid != uuid {
                    continue;
                }
                let mut value = [0u8; 19];
                let outcome = B::read(
                    attr.binding,
                    GattReadRequest {
                        handle,
                        kind: GattReadKind::ReadByType,
                        out: &mut value,
                    },
                );
                let GattReadOutcome::Value(value_len) = outcome else {
                    continue;
                };
                let value_len = value_len as usize;
                if value_len > value.len() || 3 + value_len > payload.len() {
                    continue;
                }
                payload[0] = (2 + value_len) as u8;
                payload[1] = handle as u8;
                payload[2] = (handle >> 8) as u8;
                payload[3..3 + value_len].copy_from_slice(&value[..value_len]);
                return AttResponse::ReadByType {
                    payload,
                    payload_len: (3 + value_len) as u8,
                };
            }
        }

        AttResponse::Error {
            request_opcode: 0x08,
            handle: start,
            error: AttError::AttributeNotFound,
        }
    }

    #[inline(never)]
    fn handle_read(&self, handle: u16) -> AttResponse {
        if handle == 0 || handle >> 8 != 0 {
            return AttResponse::Silent;
        }
        let Some(attr) = self.profile.get(handle) else {
            return AttResponse::Silent;
        };

        let permissions = match attr.role {
            AttrRole::PrimaryService { .. } => None,
            AttrRole::CharacteristicDecl { .. } => None,
            AttrRole::CharacteristicValue { permissions } => Some(permissions),
            AttrRole::Descriptor { permissions } => Some(permissions),
        };
        if let Some(permissions) = permissions {
            if !permissions.read {
                return AttResponse::Error {
                    request_opcode: 0x0a,
                    handle,
                    error: AttError::ReadNotPermitted,
                };
            }
        }

        let mut payload = [0u8; 22];
        let payload_len = match attr.role {
            AttrRole::CharacteristicDecl { properties, .. } => {
                payload[0] = properties;
                1
            }
            _ => {
                let outcome = B::read(
                    attr.binding,
                    GattReadRequest {
                        handle,
                        kind: GattReadKind::Read,
                        out: &mut payload,
                    },
                );
                match outcome {
                    GattReadOutcome::Value(value_len) => {
                        let value_len = value_len as usize;
                        if value_len > payload.len() {
                            return AttResponse::Error {
                                request_opcode: 0x0a,
                                handle,
                                error: AttError::InvalidAttributeValueLength,
                            };
                        }
                        value_len
                    }
                    GattReadOutcome::Deferred => return AttResponse::Deferred,
                    GattReadOutcome::Error(error) => {
                        return AttResponse::Error {
                            request_opcode: 0x0a,
                            handle,
                            error,
                        };
                    }
                }
            }
        };

        AttResponse::Read {
            payload,
            payload_len: payload_len as u8,
        }
    }

    #[inline(never)]
    fn handle_read_by_group_type(&self, start: u16, end: u16, uuid: [u8; 2]) -> AttResponse {
        GATT_SERVICE_DISCOVERY_TIMEOUT_TIMESTAMP.set(read_reg_system_tick() | 1);
        if start == 0 || start > end {
            return AttResponse::Error {
                request_opcode: 0x10,
                handle: start,
                error: AttError::AttributeNotFound,
            };
        }

        let mut payload = [0u8; 22];
        let mut written = 0usize;
        let mut format_len = 0usize;
        let clamped_end = end.min(self.profile.total_handles() as u16);

        for handle in start..=clamped_end {
            let Some(attr) = self.profile.get(handle) else {
                continue;
            };
            let AttrRole::PrimaryService { end_handle } = attr.role else {
                continue;
            };
            let AttrUuid::Uuid16(attr_uuid) = attr.uuid else {
                continue;
            };
            if attr_uuid.to_le_bytes() != uuid {
                continue;
            }

            let mut value = [0u8; 22];
            let outcome = B::read(
                attr.binding,
                GattReadRequest {
                    handle,
                    kind: GattReadKind::ReadByType,
                    out: &mut value,
                },
            );
            let GattReadOutcome::Value(value_len) = outcome else {
                continue;
            };
            let value_len = value_len as usize;
            if format_len != 0 && format_len != value_len {
                break;
            }
            let entry_start = 1 + written;
            if entry_start + 4 + value_len > payload.len() {
                break;
            }
            if format_len == 0 {
                format_len = value_len;
            }
            payload[entry_start] = handle as u8;
            payload[entry_start + 1] = (handle >> 8) as u8;
            payload[entry_start + 2] = end_handle as u8;
            payload[entry_start + 3] = (end_handle >> 8) as u8;
            payload[entry_start + 4..entry_start + 4 + value_len]
                .copy_from_slice(&value[..value_len]);
            written += 4 + value_len;
        }

        if written == 0 {
            return AttResponse::Error {
                request_opcode: 0x10,
                handle: start,
                error: AttError::AttributeNotFound,
            };
        }

        payload[0] = (format_len as u8).saturating_add(4);
        AttResponse::ReadByGroupType {
            payload,
            payload_len: (1 + written) as u8,
        }
    }

    #[inline(never)]
    fn handle_write(
        &self,
        handle: u16,
        kind: GattWriteKind,
        l2cap_len: u16,
        payload: &[u8],
    ) -> AttResponse {
        if handle == 0 || handle == 1 || handle >> 8 != 0 {
            return AttResponse::Silent;
        }
        let Some(attr) = self.profile.get(handle) else {
            return AttResponse::Silent;
        };

        let permissions = match attr.role {
            AttrRole::CharacteristicValue { permissions } => Some(permissions),
            AttrRole::Descriptor { permissions } => Some(permissions),
            AttrRole::PrimaryService { .. } | AttrRole::CharacteristicDecl { .. } => None,
        };
        let Some(permissions) = permissions else {
            return if kind == GattWriteKind::Request {
                AttResponse::Write
            } else {
                AttResponse::Silent
            };
        };
        if !permissions.allows(kind) {
            return if kind == GattWriteKind::Request {
                AttResponse::Write
            } else {
                AttResponse::Silent
            };
        }

        let outcome = B::write(
            attr.binding,
            GattWriteRequest {
                handle,
                kind,
                l2cap_len,
                payload,
            },
        );
        match outcome {
            GattWriteOutcome::Accepted => {
                if kind == GattWriteKind::Request {
                    AttResponse::Write
                } else {
                    AttResponse::Silent
                }
            }
            GattWriteOutcome::NoWriteResponse => AttResponse::Silent,
            GattWriteOutcome::Error(error) => {
                if kind == GattWriteKind::Request {
                    AttResponse::Error {
                        request_opcode: 0x12,
                        handle,
                        error,
                    }
                } else {
                    AttResponse::Silent
                }
            }
        }
    }
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use core::sync::atomic::{AtomicUsize, Ordering};
    use mesh_protocol::packet_types::{PacketAttRawValue, PacketL2capHead};

    use crate::gatt::model::{AttrPermissions, CompiledAttr, ValueLength};

    const READ_ONLY: AttrPermissions = AttrPermissions {
        read: true,
        write: false,
        write_without_rsp: false,
    };

    fn att_packet(opcode: u8, l2cap_len: u16, handle: u16, value: &[u8]) -> Packet {
        let mut raw = [0u8; 30];
        let copy_len = value.len().min(raw.len());
        raw[..copy_len].copy_from_slice(&value[..copy_len]);
        Packet {
            att_val: PacketAttRawValue {
                head: PacketL2capHead {
                    dma_len: 0,
                    _type: 2,
                    rf_len: 0,
                    l2cap_len,
                    chan_id: 4,
                },
                opcode,
                handle: handle as u8,
                handle1: (handle >> 8) as u8,
                value: raw,
            },
        }
    }

    #[derive(Clone, Copy)]
    enum TestBinding {
        Bytes(&'static [u8]),
        Deferred,
        Error(AttError),
        Overlong(ValueLength),
    }

    /// Backend writes that actually reached the binding. The permission gate
    /// answers without calling the backend, so the counter proves it.
    static BACKEND_WRITES: AtomicUsize = AtomicUsize::new(0);

    struct TestBackend;

    impl GattBackend for TestBackend {
        type Binding = TestBinding;

        fn read(binding: Self::Binding, request: GattReadRequest<'_>) -> GattReadOutcome {
            match binding {
                TestBinding::Bytes(value) => {
                    let len = value.len().min(request.out.len()) as u8;
                    request.out[..len as usize].copy_from_slice(&value[..len as usize]);
                    GattReadOutcome::Value(len)
                }
                TestBinding::Deferred => GattReadOutcome::Deferred,
                TestBinding::Error(error) => GattReadOutcome::Error(error),
                TestBinding::Overlong(len) => GattReadOutcome::Value(len),
            }
        }

        fn write(_binding: Self::Binding, _request: GattWriteRequest<'_>) -> GattWriteOutcome {
            BACKEND_WRITES.fetch_add(1, Ordering::Relaxed);
            GattWriteOutcome::Accepted
        }
    }

    fn server(attrs: &'static [CompiledAttr<TestBinding>]) -> GattServer<TestBackend> {
        GattServer::new(ProfileView {
            platform: attrs,
            product: &[],
        })
    }

    fn reset_backend_writes() {
        BACKEND_WRITES.store(0, Ordering::Relaxed);
    }

    fn backend_writes() -> usize {
        BACKEND_WRITES.load(Ordering::Relaxed)
    }

    static PROFILE_A_ATTRS: [CompiledAttr<TestBinding>; 2] = [
        CompiledAttr {
            role: AttrRole::PrimaryService { end_handle: 2 },
            uuid: AttrUuid::Uuid16(0x2800),
            len: 2,
            max_len: 2,
            binding: TestBinding::Bytes(&[0x00, 0x18]),
        },
        CompiledAttr {
            role: AttrRole::CharacteristicValue {
                permissions: AttrPermissions {
                    read: true,
                    write: true,
                    write_without_rsp: true,
                },
            },
            uuid: AttrUuid::Uuid16(0x2a00),
            len: 2,
            max_len: 2,
            binding: TestBinding::Bytes(&[0xaa, 0xbb]),
        },
    ];

    static PROFILE_B_ATTRS: [CompiledAttr<TestBinding>; 2] = [
        CompiledAttr {
            role: AttrRole::PrimaryService { end_handle: 2 },
            uuid: AttrUuid::Uuid16(0x2800),
            len: 2,
            max_len: 2,
            binding: TestBinding::Bytes(&[0x0a, 0x18]),
        },
        CompiledAttr {
            role: AttrRole::CharacteristicValue {
                permissions: AttrPermissions {
                    read: true,
                    write: true,
                    write_without_rsp: false,
                },
            },
            uuid: AttrUuid::Uuid16(0x2a01),
            len: 2,
            max_len: 2,
            binding: TestBinding::Bytes(&[0xcc, 0xdd]),
        },
    ];

    /// Two services in one profile, so the group encoder emits more than one row.
    static GROUPED_ATTRS: [CompiledAttr<TestBinding>; 3] = [
        CompiledAttr {
            role: AttrRole::PrimaryService { end_handle: 2 },
            uuid: AttrUuid::Uuid16(0x2800),
            len: 2,
            max_len: 2,
            binding: TestBinding::Bytes(&[0x00, 0x18]),
        },
        CompiledAttr {
            role: AttrRole::CharacteristicValue {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2a00),
            len: 2,
            max_len: 2,
            binding: TestBinding::Bytes(&[0xaa, 0xbb]),
        },
        CompiledAttr {
            role: AttrRole::PrimaryService { end_handle: 3 },
            uuid: AttrUuid::Uuid16(0x2800),
            len: 2,
            max_len: 2,
            binding: TestBinding::Bytes(&[0x0a, 0x18]),
        },
    ];

    static DECL_ATTRS: [CompiledAttr<TestBinding>; 2] = [
        CompiledAttr {
            role: AttrRole::CharacteristicDecl {
                properties: 0x1a,
                value_handle: 2,
            },
            uuid: AttrUuid::Uuid16(0x2803),
            len: 1,
            max_len: 1,
            binding: TestBinding::Bytes(&[]),
        },
        CompiledAttr {
            role: AttrRole::CharacteristicValue {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2a00),
            len: 1,
            max_len: 1,
            binding: TestBinding::Bytes(&[0xaa]),
        },
    ];

    static UUID_128: [u8; 16] = [
        0xa3, 0x8b, 0x10, 0x20, 0x0a, 0x1e, 0x4a, 0x71, 0x8d, 0xf6, 0x2b, 0x6d, 0x3d, 0x3c, 0x27,
        0x21,
    ];

    static UUID_128_ATTRS: [CompiledAttr<TestBinding>; 1] = [CompiledAttr {
        role: AttrRole::CharacteristicValue {
            permissions: READ_ONLY,
        },
        uuid: AttrUuid::Uuid128(&UUID_128),
        len: 3,
        max_len: 3,
        binding: TestBinding::Bytes(&[1, 2, 3]),
    }];

    static GATED_ATTRS: [CompiledAttr<TestBinding>; 4] = [
        CompiledAttr {
            role: AttrRole::PrimaryService { end_handle: 4 },
            uuid: AttrUuid::Uuid16(0x2800),
            len: 2,
            max_len: 2,
            binding: TestBinding::Bytes(&[0x00, 0x18]),
        },
        CompiledAttr {
            role: AttrRole::CharacteristicValue {
                permissions: AttrPermissions {
                    read: false,
                    write: true,
                    write_without_rsp: false,
                },
            },
            uuid: AttrUuid::Uuid16(0x2a00),
            len: 1,
            max_len: 1,
            binding: TestBinding::Bytes(&[0xaa]),
        },
        CompiledAttr {
            role: AttrRole::Descriptor {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2901),
            len: 1,
            max_len: 1,
            binding: TestBinding::Bytes(&[0xbb]),
        },
        CompiledAttr {
            role: AttrRole::CharacteristicDecl {
                properties: 0x02,
                value_handle: 2,
            },
            uuid: AttrUuid::Uuid16(0x2803),
            len: 1,
            max_len: 1,
            binding: TestBinding::Bytes(&[]),
        },
    ];

    static OUTCOME_ATTRS: [CompiledAttr<TestBinding>; 3] = [
        CompiledAttr {
            role: AttrRole::CharacteristicValue {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2a00),
            len: 0,
            max_len: 0,
            binding: TestBinding::Deferred,
        },
        CompiledAttr {
            role: AttrRole::CharacteristicValue {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2a01),
            len: 0,
            max_len: 0,
            binding: TestBinding::Error(AttError::InvalidAttributeValueLength),
        },
        CompiledAttr {
            role: AttrRole::CharacteristicValue {
                permissions: READ_ONLY,
            },
            uuid: AttrUuid::Uuid16(0x2a02),
            len: 0,
            max_len: 0,
            binding: TestBinding::Overlong(23),
        },
    ];

    #[test]
    fn independent_test_backends_do_not_share_profile_state() {
        let server_a = server(&PROFILE_A_ATTRS);
        let server_b = server(&PROFILE_B_ATTRS);

        let read_a = att_packet(0x0a, 3, 2, &[]);
        let read_b = att_packet(0x0a, 3, 2, &[]);
        let response_a = server_a.handle_packet(&read_a).unwrap();
        let response_b = server_b.handle_packet(&read_b).unwrap();
        assert_eq!(&response_a.att_read_rsp().value[..2], &[0xaa, 0xbb]);
        assert_eq!(&response_b.att_read_rsp().value[..2], &[0xcc, 0xdd]);

        let find_a = att_packet(0x06, 9, 1, &[2, 0, 0, 0x28, 0, 0x18]);
        let find_b = att_packet(0x06, 9, 1, &[2, 0, 0, 0x28, 0x0a, 0x18]);
        assert!(server_a.handle_packet(&find_a).is_some());
        assert!(server_b.handle_packet(&find_b).is_some());
    }

    /// Every ATT opcode the server accepts must reach its handler and answer
    /// with the deployed response opcode.
    #[test]
    fn att_opcode_matrix_reaches_every_dispatch_arm() {
        let server = server(&PROFILE_A_ATTRS);

        // MTU exchange -> Exchange MTU Response (MTU 23).
        let mtu = server
            .handle_packet(&att_packet(0x02, 3, 0, &[]))
            .expect("mtu response");
        assert_eq!(mtu.att_mtu().opcode, 0x03);
        assert_eq!(mtu.att_mtu().mtu, [0x17, 0x00]);

        // Read -> Read Response.
        let read = server
            .handle_packet(&att_packet(0x0a, 3, 2, &[]))
            .expect("read response");
        assert_eq!(read.att_read_rsp().opcode, 0x0b);
        assert_eq!(&read.att_read_rsp().value[..2], &[0xaa, 0xbb]);

        // Read By Type -> Read By Type Response.
        let mut by_type = [0u8; 4];
        by_type[0..2].copy_from_slice(&2u16.to_le_bytes());
        by_type[2..4].copy_from_slice(&0x2a00u16.to_le_bytes());
        let found = server
            .handle_packet(&att_packet(0x08, 7, 1, &by_type))
            .expect("read by type");
        assert_eq!(found.att_read_rsp().opcode, 0x09);
        assert_eq!(found.att_read_rsp().value[0], 4);

        // Find Information -> Find Information Response.
        let mut info = [0u8; 2];
        info[0..2].copy_from_slice(&2u16.to_le_bytes());
        let entries = server
            .handle_packet(&att_packet(0x04, 5, 1, &info))
            .expect("find info");
        assert_eq!(entries.att_read_rsp().opcode, 0x05);

        // Find By Type Value -> Find By Type Value Response.
        let mut find = [0u8; 6];
        find[0..2].copy_from_slice(&2u16.to_le_bytes());
        find[2..4].copy_from_slice(&0x2800u16.to_le_bytes());
        find[4..6].copy_from_slice(&0x1800u16.to_le_bytes());
        let found = server
            .handle_packet(&att_packet(0x06, 9, 1, &find))
            .expect("find by type");
        assert_eq!(found.att_read_rsp().opcode, 0x07);

        // Read By Group Type -> Read By Group Type Response.
        let mut group = [0u8; 4];
        group[0..2].copy_from_slice(&2u16.to_le_bytes());
        group[2..4].copy_from_slice(&0x2800u16.to_le_bytes());
        let services = server
            .handle_packet(&att_packet(0x10, 7, 1, &group))
            .expect("read by group");
        assert_eq!(services.att_read_rsp().opcode, 0x11);

        // Write Request to a writable characteristic -> Write Response.
        let acked = server
            .handle_packet(&att_packet(0x12, 5, 2, &[0x01, 0x00]))
            .expect("write response");
        assert_eq!(acked.att_write_rsp().opcode, 0x13);

        // Write Command -> never a response.
        assert!(server
            .handle_packet(&att_packet(0x52, 5, 2, &[0x01, 0x00]))
            .is_none());

        // An opcode the server does not implement is silent, not a panic.
        assert!(server.handle_packet(&att_packet(0x1e, 3, 0, &[])).is_none());

        // A truncated Write Request carries no payload to parse.
        assert!(server.handle_packet(&att_packet(0x12, 2, 2, &[])).is_none());
    }

    /// The Read By Group Type encoder must lay out real service rows, not just
    /// report a length.
    #[test]
    fn read_by_group_type_encodes_service_rows() {
        let mut req = [0u8; 4];
        req[0..2].copy_from_slice(&0xffffu16.to_le_bytes());
        req[2..4].copy_from_slice(&0x2800u16.to_le_bytes());

        let response = server(&GROUPED_ATTRS)
            .handle_packet(&att_packet(0x10, 7, 1, &req))
            .expect("group response");
        assert_eq!(response.att_read_rsp().opcode, 0x11);
        let value = &response.att_read_rsp().value;

        // Entry length: start(2) + end(2) + uuid16(2).
        assert_eq!(value[0], 6, "entry length byte must describe the entry");

        // First entry: handles 1..=2 with uuid 0x1800.
        assert_eq!(u16::from_le_bytes([value[1], value[2]]), 1);
        assert_eq!(u16::from_le_bytes([value[3], value[4]]), 2);
        assert_eq!(u16::from_le_bytes([value[5], value[6]]), 0x1800);

        // Second entry: handle 3 with uuid 0x180a.
        assert_eq!(u16::from_le_bytes([value[7], value[8]]), 3);
        assert_eq!(u16::from_le_bytes([value[9], value[10]]), 3);
        assert_eq!(u16::from_le_bytes([value[11], value[12]]), 0x180a);
    }

    /// The Find Information encoder must emit handle/uuid pairs.
    #[test]
    fn find_information_encodes_handle_uuid_pairs() {
        let mut req = [0u8; 2];
        req[0..2].copy_from_slice(&2u16.to_le_bytes());

        let response = server(&PROFILE_A_ATTRS)
            .handle_packet(&att_packet(0x04, 5, 1, &req))
            .expect("find info response");
        assert_eq!(response.att_read_rsp().opcode, 0x05);
        let value = &response.att_read_rsp().value;

        // Format 0x01 selects 16-bit UUIDs; entries are bare handle/uuid pairs
        // with no per-entry length byte.
        assert_eq!(value[0], 1, "format byte selects 16-bit UUIDs");
        assert_eq!(u16::from_le_bytes([value[1], value[2]]), 1);
        assert_eq!(u16::from_le_bytes([value[3], value[4]]), 0x2800);
        assert_eq!(u16::from_le_bytes([value[5], value[6]]), 2);
        assert_eq!(u16::from_le_bytes([value[7], value[8]]), 0x2a00);
    }

    /// A characteristic-declaration discovery row carries the property byte and
    /// the value handle, and a plain read of the declaration serves the
    /// property byte alone.
    #[test]
    fn characteristic_declaration_discovery_and_read() {
        let server = server(&DECL_ATTRS);
        let mut req = [0u8; 4];
        req[0..2].copy_from_slice(&2u16.to_le_bytes());
        req[2..4].copy_from_slice(&0x2803u16.to_le_bytes());

        let response = server
            .handle_packet(&att_packet(0x08, 7, 1, &req))
            .expect("declaration discovery");
        let value = &response.att_read_rsp().value;
        assert_eq!(value[0], 7, "entry length: props + value handle + uuid16");
        assert_eq!(value[1], 1, "declaration handle");
        assert_eq!(value[3], 0x1a, "properties");
        assert_eq!(u16::from_le_bytes([value[4], value[5]]), 2);
        assert_eq!(u16::from_le_bytes([value[6], value[7]]), 0x2a00);

        let read = server
            .handle_packet(&att_packet(0x0a, 3, 1, &[]))
            .expect("declaration read");
        assert_eq!(read.att_read_rsp().opcode, 0x0b);
        assert_eq!(&read.att_read_rsp().value[..1], &[0x1a]);
    }

    #[test]
    fn read_by_type_serves_a_128_bit_uuid() {
        let mut req = [0u8; 18];
        req[0..2].copy_from_slice(&1u16.to_le_bytes());
        req[2..18].copy_from_slice(&UUID_128);

        let response = server(&UUID_128_ATTRS)
            .handle_packet(&att_packet(0x08, 21, 1, &req))
            .expect("128-bit read by type");
        let value = &response.att_read_rsp().value;
        assert_eq!(value[0], 5, "entry length: handle + three value bytes");
        assert_eq!(u16::from_le_bytes([value[1], value[2]]), 1);
        assert_eq!(&value[3..6], &[1, 2, 3]);
    }

    #[test]
    fn discovery_rejects_invalid_ranges_and_unmatched_uuids() {
        let server = server(&PROFILE_A_ATTRS);

        assert_att_error(server.handle_packet(&att_packet(0x04, 5, 0, &[2, 0])), 0x04);
        assert_att_error(server.handle_packet(&att_packet(0x04, 5, 2, &[1, 0])), 0x04);
        assert_att_error(server.handle_packet(&att_packet(0x04, 5, 5, &[9, 0])), 0x04);

        assert_att_error(
            server.handle_packet(&att_packet(0x06, 9, 0, &[2, 0, 0x00, 0x28, 0, 0x18])),
            0x06,
        );
        // No service value matches 0x180a in this profile.
        assert_att_error(
            server.handle_packet(&att_packet(0x06, 9, 1, &[2, 0, 0x00, 0x28, 0x0a, 0x18])),
            0x06,
        );

        assert_att_error(
            server.handle_packet(&att_packet(0x08, 7, 0, &[2, 0, 0, 0x28])),
            0x08,
        );
        assert_att_error(
            server.handle_packet(&att_packet(0x08, 7, 3, &[2, 0, 0, 0x28])),
            0x08,
        );
        assert_att_error(
            server.handle_packet(&att_packet(0x08, 7, 1, &[2, 0, 0x34, 0x12])),
            0x08,
        );

        assert_att_error(
            server.handle_packet(&att_packet(0x10, 7, 0, &[2, 0, 0, 0x28])),
            0x10,
        );
        assert_att_error(
            server.handle_packet(&att_packet(0x10, 7, 1, &[2, 0, 0x34, 0x12])),
            0x10,
        );
    }

    fn assert_att_error(response: Option<Packet>, request_opcode: u8) {
        let packet = response.expect("an ATT error response");
        assert_eq!(packet.att_err_rsp().opcode, 0x01);
        assert_eq!(packet.att_err_rsp().err_opcode, request_opcode);
        assert_eq!(
            packet.att_err_rsp().err_reason,
            AttError::AttributeNotFound as u8
        );
    }

    #[test]
    fn permission_gates_refuse_reads_and_ack_writes_without_reaching_the_backend() {
        reset_backend_writes();
        let server = server(&GATED_ATTRS);

        // A write-only characteristic refuses a read.
        let denied = server
            .handle_packet(&att_packet(0x0a, 3, 2, &[]))
            .expect("read-not-permitted error");
        assert_eq!(denied.att_err_rsp().opcode, 0x01);
        assert_eq!(denied.att_err_rsp().err_opcode, 0x0a);
        assert_eq!(
            denied.att_err_rsp().err_reason,
            AttError::ReadNotPermitted as u8
        );

        // A read-only descriptor still answers a Write Request, but the write
        // is dropped before the backend (the deployed legacy response).
        let acked = server
            .handle_packet(&att_packet(0x12, 5, 3, &[0x01, 0x00]))
            .expect("write response");
        assert_eq!(acked.att_write_rsp().opcode, 0x13);
        assert_eq!(backend_writes(), 0, "the gate drops the write");

        // The same write as a command is silent, as deployed.
        assert!(server
            .handle_packet(&att_packet(0x52, 5, 3, &[0x01, 0x00]))
            .is_none());
        assert_eq!(backend_writes(), 0);

        // A characteristic declaration has no permissions: ACK a request,
        // silence a command, and never reach the backend.
        assert_eq!(
            server
                .handle_packet(&att_packet(0x12, 4, 4, &[0x01]))
                .expect("declaration write ack")
                .att_write_rsp()
                .opcode,
            0x13
        );
        assert!(server
            .handle_packet(&att_packet(0x52, 4, 4, &[0x01]))
            .is_none());
        assert_eq!(backend_writes(), 0);

        // A writable value does reach the backend and is acknowledged.
        assert!(server
            .handle_packet(&att_packet(0x12, 4, 2, &[0x01]))
            .is_some());
        assert_eq!(backend_writes(), 1);

        // Services read their binding value, not a synthesised declaration.
        let service = server
            .handle_packet(&att_packet(0x0a, 3, 1, &[]))
            .expect("service read");
        assert_eq!(&service.att_read_rsp().value[..2], &[0x00, 0x18]);
    }

    #[test]
    fn read_silence_for_handle_zero_out_of_range_and_high_byte() {
        let server = server(&PROFILE_A_ATTRS);

        assert!(
            server.handle_packet(&att_packet(0x0a, 3, 0, &[])).is_none(),
            "handle 0 is never readable"
        );
        assert!(
            server
                .handle_packet(&att_packet(0x0a, 3, 29, &[]))
                .is_none(),
            "past the end is silent"
        );
        assert!(
            server
                .handle_packet(&att_packet(0x0a, 3, 0x0102, &[]))
                .is_none(),
            "a high handle byte is silent"
        );

        assert!(
            server.handle_packet(&att_packet(0x12, 3, 0, &[])).is_none(),
            "handle 0 is never writable"
        );
        assert!(
            server.handle_packet(&att_packet(0x12, 3, 1, &[])).is_none(),
            "the primary-service declaration is never writable"
        );
        assert!(
            server
                .handle_packet(&att_packet(0x12, 3, 29, &[]))
                .is_none(),
            "past the end is silent"
        );
        assert!(
            server
                .handle_packet(&att_packet(0x12, 3, 0x0102, &[]))
                .is_none(),
            "a high handle byte is silent"
        );
    }

    #[test]
    fn read_backend_deferred_error_and_overlong_outcomes() {
        let server = server(&OUTCOME_ATTRS);

        assert!(
            server.handle_packet(&att_packet(0x0a, 3, 1, &[])).is_none(),
            "a deferred read answers nothing"
        );

        let failed = server
            .handle_packet(&att_packet(0x0a, 3, 2, &[]))
            .expect("backend error");
        assert_eq!(failed.att_err_rsp().opcode, 0x01);
        assert_eq!(
            failed.att_err_rsp().err_reason,
            AttError::InvalidAttributeValueLength as u8
        );

        let overlong = server
            .handle_packet(&att_packet(0x0a, 3, 3, &[]))
            .expect("overlong value error");
        assert_eq!(
            overlong.att_err_rsp().err_reason,
            AttError::InvalidAttributeValueLength as u8
        );
    }

    #[test]
    fn discovery_requests_stamp_the_service_discovery_timeout() {
        use tlsr8266_hal::mcu::clock::fake_clock;

        fake_clock::reset();
        GATT_SERVICE_DISCOVERY_TIMEOUT_TIMESTAMP.set(0);
        fake_clock::set_ticks(0x1234);

        let server = server(&PROFILE_A_ATTRS);
        let _ = server.handle_packet(&att_packet(0x04, 5, 1, &[2, 0]));
        assert_eq!(
            GATT_SERVICE_DISCOVERY_TIMEOUT_TIMESTAMP.get(),
            0x1234 | 1,
            "a discovery request arms the connection-parameter window"
        );

        GATT_SERVICE_DISCOVERY_TIMEOUT_TIMESTAMP.set(0);
        let _ = server.handle_packet(&att_packet(0x0a, 3, 2, &[]));
        assert_eq!(
            GATT_SERVICE_DISCOVERY_TIMEOUT_TIMESTAMP.get(),
            0,
            "a plain read does not re-arm discovery"
        );

        GATT_SERVICE_DISCOVERY_TIMEOUT_TIMESTAMP.set(0);
        fake_clock::reset();
    }
}
