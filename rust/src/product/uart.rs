//! UART ingress for the light product.
//!
//! The product has no UART opcode of its own: the bridge owns its frames (the
//! `0x02`/`0x03` light-control and status ones included) and executes them
//! above this adapter. The method is therefore total, panic-free and
//! unreachable in production — the same shape the empty GATT profile has.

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
