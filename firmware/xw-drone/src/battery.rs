//! 电池电压采样（ADC），对应 battery.ino。

use esp_idf_hal::adc::attenuation::DB_12;
use esp_idf_hal::adc::oneshot::config::AdcChannelConfig;
use esp_idf_hal::adc::oneshot::{AdcChannelDriver, AdcDriver};
use esp_idf_hal::adc::{ADCCH0, ADCU1, ADC1};
use esp_idf_hal::gpio::Gpio36;
use esp_idf_sys::EspError;

use crate::board::{VBAT_ADC_SAMPLES, VBAT_DIVIDER};

pub struct Battery<'d> {
    channel: AdcChannelDriver<'d, ADCCH0<ADCU1>, AdcDriver<'d, ADCU1>>,
}

impl<'d> Battery<'d> {
    pub fn new(adc1: ADC1<'d>, pin: Gpio36<'d>) -> Result<Self, EspError> {
        let adc = AdcDriver::new(adc1)?;
        // 11dB 衰减：输入量程约 0-3.6V
        let config = AdcChannelConfig {
            attenuation: DB_12,
            ..Default::default()
        };
        let channel = AdcChannelDriver::new(adc, pin, &config)?;
        Ok(Battery { channel })
    }

    /// 读取电池电压（V），多次采样取均值。
    pub fn read_voltage(&mut self) -> Result<f32, EspError> {
        let mut sum: u32 = 0;
        for _ in 0..VBAT_ADC_SAMPLES {
            sum += self.channel.read_raw()? as u32;
        }
        let adc_v = (sum as f32) / (VBAT_ADC_SAMPLES as f32) / 4095.0 * 3.3;
        Ok(adc_v * VBAT_DIVIDER)
    }
}
