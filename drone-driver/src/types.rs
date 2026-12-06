//! 基础数据类型：姿态、向量与遥测汇总。

use serde::Serialize;

/// 三维向量，用于角速度、加速度等物理量。
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vec3 {
    pub fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }
}

/// 欧拉角（单位：弧度）。
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize)]
pub struct EulerAngles {
    /// 横滚角，绕 X 轴。
    pub roll: f32,
    /// 俯仰角，绕 Y 轴。
    pub pitch: f32,
    /// 偏航角，绕 Z 轴。
    pub yaw: f32,
}

impl EulerAngles {
    pub fn new(roll: f32, pitch: f32, yaw: f32) -> Self {
        Self { roll, pitch, yaw }
    }
}

/// 汇总后的实时遥测数据。
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct Telemetry {
    /// 姿态角（弧度）。
    pub attitude: EulerAngles,
    /// 机体角速度（弧度/秒）。
    pub angular_rate: Vec3,
    /// 机体线加速度（米/秒²）。
    pub acceleration: Vec3,
    /// 电池电压（伏）。
    pub battery_voltage: f32,
    /// 电池电量百分比（0.0 ~ 1.0）。
    pub battery_percent: f32,
    /// 是否已解锁（电机是否允许转动）。
    pub armed: bool,
    /// 当前油门（0.0 ~ 1.0）。
    pub throttle: f32,
    /// 飞行模式（0=直控、1=ACRO、2=STAB自稳、3=ALTHOLD定高、4=自动）。
    pub mode: u8,
}

/// 飞行控制指令（目标姿态 + 油门），用于 `set_attitude` 类控制。
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AttitudeCommand {
    /// 目标横滚角（弧度）。
    pub roll: f32,
    /// 目标俯仰角（弧度）。
    pub pitch: f32,
    /// 目标偏航角（弧度）。
    pub yaw: f32,
    /// 油门（0.0 ~ 1.0）。
    pub throttle: f32,
}

/// 角速率控制指令（目标角速度 + 油门），用于 `set_rate` 类控制。
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RateCommand {
    /// 目标横滚角速度（弧度/秒）。
    pub roll_rate: f32,
    /// 目标俯仰角速度（弧度/秒）。
    pub pitch_rate: f32,
    /// 目标偏航角速度（弧度/秒）。
    pub yaw_rate: f32,
    /// 油门（0.0 ~ 1.0）。
    pub throttle: f32,
}
