//! # drone-driver
//!
//! 欣薇_Z1_V2.0 四轴无人机（ESP32 + MPU6500）的 Rust 驱动 SDK。
//!
//! 目标平台为 Windows 桌面（`std`），通过 **USB 串口（CH340，UART）** 与
//! 飞控通信。
//!
//! ## 硬件接口（摘自原理图 SCH_XW_Z1_V2.0）
//!
//! - 主控：ESP32 开发板。
//! - 姿态：MPU6500（SPI 接口）。
//! - 电机：4 × 8520 空心杯电机，由 AO3416 MOSFET 经 PWM1~PWM4 驱动。
//! - 上位机接入：CH340 USB 转串口。
//!
//! ## 通信协议
//!
//! 文档未提供官方串口协议，本 SDK 采用自定义二进制帧协议（小端字节序）：
//!
//! ```text
//! SOF1(0xA5) SOF2(0x5A) TYPE(u8) LEN(u8) SEQ(u8) PAYLOAD(LEN) CRC16(u16 LE)
//! ```
//!
//! CRC16-CCITT-FALSE 覆盖 `TYPE..=PAYLOAD`。
//!
//! 消息类型（详见 [`message::msg_id`]）：
//!
//! | 方向 | 类型 | 说明 |
//! |------|------|------|
//! | 飞控→上位机 | `0x01` | HEARTBEAT：解锁状态、油门、电池 |
//! | 飞控→上位机 | `0x02` | ATTITUDE：roll/pitch/yaw |
//! | 飞控→上位机 | `0x03` | IMU：角速度 + 加速度 |
//! | 上位机→飞控 | `0x10` | ARM：解锁 |
//! | 上位机→飞控 | `0x11` | DISARM：上锁 |
//! | 上位机→飞控 | `0x12` | SET_THROTTLE：油门 |
//! | 上位机→飞控 | `0x13` | SET_ATTITUDE：目标姿态 + 油门 |
//! | 上位机→飞控 | `0x14` | SET_RATE：目标角速率 + 油门 |
//!
//! > 注意：飞控端固件需按上述帧格式与消息定义实现收发逻辑。
//!
//! ## 快速开始
//!
//! ```no_run
//! use drone_driver::Drone;
//!
//! fn main() -> drone_driver::Result<()> {
//!     let mut drone = Drone::connect("COM3", 115200)?;
//!
//!     drone.arm()?;
//!     drone.set_attitude(0.0, 0.0, 0.0, 0.5)?; // 保持水平、油门 50%
//!
//!     loop {
//!         if let Some(t) = drone.poll()? {
//!             println!(
//!                 "姿态 roll={:.2} pitch={:.2} yaw={:.2} | 电池 {:.2}V ({:.0}%)",
//!                 t.attitude.roll,
//!                 t.attitude.pitch,
//!                 t.attitude.yaw,
//!                 t.battery_voltage,
//!                 t.battery_percent * 100.0
//!             );
//!         }
//!         std::thread::sleep(std::time::Duration::from_millis(20));
//!     }
//! }
//! ```

pub mod driver;
pub mod error;
pub mod link;
pub mod message;
pub mod protocol;
pub mod types;

pub use driver::Drone;
pub use error::{DriverError, Result};
pub use link::serial::SerialLink;
pub use link::Link;
pub use protocol::frame::Frame;
pub use types::{AttitudeCommand, EulerAngles, RateCommand, Telemetry, Vec3};
