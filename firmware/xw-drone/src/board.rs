//! 板级硬件配置（ESP32 分支，与 board_config.h 一致）。

// ---- 电机引脚（数组顺序：RL, RR, FR, FL）----
pub const MOTOR_PINS: [i32; 4] = [12, 13, 15, 14]; // RL=12, RR=13, FR=15, FL=14

// ---- 电池 ADC ----
pub const VBAT_ADC_PIN: i32 = 36;

// ---- RC 串口（SBUS）----
pub const RC_RX_PIN: i32 = 16;

// ---- IMU SPI ----
pub const SPI_SCK: i32 = 18;
pub const SPI_MISO: i32 = 19;
pub const SPI_MOSI: i32 = 23;
pub const SPI_CS: i32 = 5;

// ---- LED ----
pub const LED_PIN: i32 = 2;

// ---- 电机索引（motors.ino）----
pub const MOTOR_REAR_LEFT: usize = 0;
pub const MOTOR_REAR_RIGHT: usize = 1;
pub const MOTOR_FRONT_RIGHT: usize = 2;
pub const MOTOR_FRONT_LEFT: usize = 3;

// ---- 电机 PWM（MOSFET 直驱）----
pub const PWM_FREQUENCY: u32 = 78000;
pub const PWM_RESOLUTION: u32 = 10;

// ---- 电池采样 ----
pub const VBAT_DIVIDER: f32 = 43.0 / 33.0;
pub const VBAT_WARN_THRESHOLD: f32 = 3.5;
pub const VBAT_LOW_THRESHOLD: f32 = 3.3;
pub const VBAT_CRITICAL_THRESHOLD: f32 = 3.0;
pub const VBAT_ABSENT_THRESHOLD: f32 = 0.5;
pub const VBAT_ADC_SAMPLES: usize = 16;

// ---- 飞行模式 ----
pub const RAW: i32 = 0;
pub const ACRO: i32 = 1;
pub const STAB: i32 = 2;
pub const ALTHOLD: i32 = 3;
pub const AUTO: i32 = 4;

// ---- 限制与常量 ----
pub const ARM_THROTTLE_LIMIT: f32 = 0.05;
pub const RATES_D_LPF_ALPHA: f32 = 0.2;

// ---- 电池分级保护（battery.ino）----
pub const BATTERY_FLYING_THRUST_MIN: f32 = 0.15; // 推力≥此值视为飞行中
pub const BATTERY_ACTION_DEBOUNCE_TIME: f32 = 0.9; // 低压连续判定防抖时间（秒）

// ---- 倒置保护（safety.ino）----
pub const INVERTED_COS_THRESHOLD: f32 = -0.7; // cos(134°)，倾角超过 134° 视为倒置
pub const INVERTED_TIMEOUT: f32 = 1.5; // 持续倒置超过 1.5 秒停机

// ---- Web RC 失联超时（safety.ino / web_rc.ino）----
pub const WEB_RC_LOSS_TIMEOUT_MS: u64 = 8000; // Web 遥控失联阈值（必须大于心跳间隔 2000ms）
pub const WEB_RC_TIMEOUT_MS: u64 = 10000; // Web RC 连接有效判定超时

// ---- LED 闪烁周期（led.ino，微秒）----
pub const BLINK_PERIOD_US: u64 = 500_000; // 慢闪：1 Hz
pub const BLINK_FAST_PERIOD_US: u64 = 62_500; // 快闪：8 Hz
