//! 板载 LED 控制，对应 led.ino。

use esp_idf_hal::gpio::{AnyOutputPin, Output, PinDriver};

pub struct Led<'d> {
    pin: PinDriver<'d, Output>,
    state: bool,
}

impl<'d> Led<'d> {
    pub fn new(pin: AnyOutputPin<'d>) -> Result<Self, esp_idf_sys::EspError> {
        let pin = PinDriver::output(pin)?;
        Ok(Led { pin, state: false })
    }

    pub fn set(&mut self, on: bool) -> Result<(), esp_idf_sys::EspError> {
        if on == self.state {
            return Ok(());
        }
        if on {
            self.pin.set_high()?;
        } else {
            self.pin.set_low()?;
        }
        self.state = on;
        Ok(())
    }
}
