//! 电机输出（LEDC PWM，MOSFET 直驱），对应 motors.ino。

use esp_idf_hal::gpio::OutputPin;
use esp_idf_hal::ledc::config::{Resolution, TimerConfig};
use esp_idf_hal::ledc::{LedcDriver, LedcTimerDriver, LowSpeed, LEDC};
use esp_idf_hal::units::Hertz;
use esp_idf_sys::EspError;

use crate::board::PWM_FREQUENCY;
use crate::math::{constrain, mapf};
use crate::App;

pub struct Motors<'d> {
    channels: [LedcDriver<'d>; 4],
}

impl<'d> Motors<'d> {
    pub fn new<P: OutputPin + 'd>(
        ledc: LEDC,
        pins: [P; 4],
    ) -> Result<Self, EspError> {
        let timer_config = TimerConfig::new()
            .frequency(Hertz(PWM_FREQUENCY))
            .resolution(Resolution::Bits10);
        // 泄漏定时器以获得 'd 引用，避免自引用结构体（LedcTimerDriver 析构会复位定时器）。
        let timer: &'d LedcTimerDriver<'d, LowSpeed> = Box::leak(Box::new(LedcTimerDriver::new(
            ledc.timer0,
            &timer_config,
        )?));
        let [p0, p1, p2, p3] = pins;
        let channels = [
            LedcDriver::new(ledc.channel0, timer, p0)?,
            LedcDriver::new(ledc.channel1, timer, p1)?,
            LedcDriver::new(ledc.channel2, timer, p2)?,
            LedcDriver::new(ledc.channel3, timer, p3)?,
        ];
        Ok(Motors { channels })
    }

    /// 对应 sendMotors()：把 app.motors 归一化推力写入 PWM。
    pub fn send(&mut self, app: &App) -> Result<(), EspError> {
        for i in 0..4 {
            self.channels[i].set_duty(get_duty_cycle(app, app.motors[i]))?;
        }
        Ok(())
    }
}

/// 对应 getDutyCycle()：把归一化推力转换为 PWM 占空比。
pub fn get_duty_cycle(app: &App, value: f32) -> u32 {
    let value = constrain(value, 0.0, 1.0);
    if app.pwm_max >= 0 {
        // pwm 时间模式（接 ESC 用）
        let mut pwm = mapf(value, 0.0, 1.0, app.pwm_min as f32, app.pwm_max as f32);
        if value == 0.0 {
            pwm = app.pwm_stop as f32;
        }
        let duty = mapf(
            pwm,
            0.0,
            1_000_000.0 / app.pwm_frequency as f32,
            0.0,
            ((1 << app.pwm_resolution) - 1) as f32,
        );
        duty.round() as u32
    } else {
        // 纯占空比模式（接 MOSFET 直驱用）
        (value * ((1 << app.pwm_resolution) - 1) as f32).round() as u32
    }
}

/// 对应 motorsActive()：是否有电机在运转。
pub fn motors_active(app: &App) -> bool {
    app.motors[0] != 0.0 || app.motors[1] != 0.0 || app.motors[2] != 0.0 || app.motors[3] != 0.0
}
