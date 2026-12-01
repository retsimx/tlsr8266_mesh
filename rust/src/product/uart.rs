//! UART ingress for the light product.
//!
//! The lamp owns no product opcode: the bridge runs the platform opcodes
//! (`0x02`/`0x03` included) itself and forwards only the reserved `0x80..=0xFE`
//! range here. The method is therefore reachable but always returns
//! `Unsupported`, the same shape the empty GATT profile has.

use tlsr8266_platform::api::{ProductResult, UartRequest, UartResponse};

pub(super) fn on_uart(_request: UartRequest<'_>, _response: &mut UartResponse) -> ProductResult {
    ProductResult::Unsupported
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uart_is_unsupported() {
        let mut response = UartResponse::new();
        assert_eq!(
            super::on_uart(UartRequest::new(&[0]), &mut response),
            ProductResult::Unsupported
        );
    }
}
