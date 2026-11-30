//! The opaque legacy status record.
//!
//! Two bytes, `[on, 0xff]`, are what the platform publishes to the mesh node
//! table. The lamp owns the on/off decision; the trailing byte is the fixed
//! marker the record has always carried.

use tlsr8266_platform::api::{ProductResult, StatusRequest, StatusResponse};

pub(super) fn on_status(_request: StatusRequest, response: &mut StatusResponse) -> ProductResult {
    let on = if crate::light::transitions::is_light_off() {
        0
    } else {
        1
    };
    response.payload[0] = on;
    response.payload[1] = 0xff;
    response.len = 2;
    ProductResult::Reply
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::light::transitions::light_onoff_hw;

    #[test]
    fn status_reports_a_dark_lamp_as_off() {
        crate::light::reset_for_test();
        let mut response = StatusResponse::new();

        let result = super::on_status(StatusRequest::new(0), &mut response);

        assert_eq!(result, ProductResult::Reply);
        assert_eq!(response.len, 2);
        assert_eq!(&response.payload[..2], &[0, 0xff]);
    }

    #[test]
    fn status_reports_a_lit_lamp_as_on() {
        crate::light::reset_for_test();
        light_onoff_hw(true);
        let mut response = StatusResponse::new();

        let result = super::on_status(StatusRequest::new(0), &mut response);

        assert_eq!(result, ProductResult::Reply);
        assert_eq!(response.len, 2);
        assert_eq!(&response.payload[..2], &[1, 0xff]);
    }
}
