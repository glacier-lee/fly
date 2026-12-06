//! 消息定义：消息类型 ID、遥测解析与指令封装。

pub mod command;
pub mod telemetry;

/// 帧 `TYPE` 字段的取值。
pub mod msg_id {
    // ── 飞控 → 上位机（遥测） ──────────────────────────────
    /// 心跳：解锁状态、油门、电池电压与电量。
    pub const HEARTBEAT: u8 = 0x01;
    /// 姿态角（roll/pitch/yaw）。
    pub const ATTITUDE: u8 = 0x02;
    /// 原始 IMU 数据（角速度 + 加速度）。
    pub const IMU: u8 = 0x03;

    // ── 上位机 → 飞控（指令） ──────────────────────────────
    /// 解锁（启动电机）。
    pub const ARM: u8 = 0x10;
    /// 上锁（停止电机）。
    pub const DISARM: u8 = 0x11;
    /// 设置油门（无姿态控制）。
    pub const SET_THROTTLE: u8 = 0x12;
    /// 设置目标姿态 + 油门。
    pub const SET_ATTITUDE: u8 = 0x13;
    /// 设置目标角速率 + 油门。
    pub const SET_RATE: u8 = 0x14;
}

/// 从 payload 指定偏移处读取一个 `f32`（小端字节序）。
fn read_f32(payload: &[u8], offset: usize) -> crate::error::Result<f32> {
    use crate::error::DriverError;
    let end = offset + 4;
    if end > payload.len() {
        return Err(DriverError::FrameIncomplete {
            expected: end,
            actual: payload.len(),
        });
    }
    let mut b = [0u8; 4];
    b.copy_from_slice(&payload[offset..end]);
    Ok(f32::from_le_bytes(b))
}
