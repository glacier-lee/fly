//! 控制指令封装：将高层操作转换为待发送的 [`Frame`]。

use crate::error::Result;
use crate::message::msg_id;
use crate::protocol::frame::Frame;

fn push_f32(v: &mut Vec<u8>, x: f32) {
    v.extend_from_slice(&x.to_le_bytes());
}

/// 控制指令构造器。
///
/// 所有方法返回编码前的 [`Frame`]，由 [`crate::driver::Drone::send_frame`]
/// 统一负责编码与发送。
pub struct Command;

impl Command {
    /// 解锁：允许电机转动。
    pub fn arm(seq: u8) -> Result<Frame> {
        Frame::new(msg_id::ARM, seq, Vec::new())
    }

    /// 上锁：立即停止电机。
    pub fn disarm(seq: u8) -> Result<Frame> {
        Frame::new(msg_id::DISARM, seq, Vec::new())
    }

    /// 设置油门（0.0 ~ 1.0），不带姿态控制。
    pub fn set_throttle(seq: u8, throttle: f32) -> Result<Frame> {
        let mut payload = Vec::with_capacity(4);
        push_f32(&mut payload, throttle.clamp(0.0, 1.0));
        Frame::new(msg_id::SET_THROTTLE, seq, payload)
    }

    /// 设置目标姿态角（弧度）与油门（0.0 ~ 1.0）。
    pub fn set_attitude(seq: u8, roll: f32, pitch: f32, yaw: f32, throttle: f32) -> Result<Frame> {
        let mut payload = Vec::with_capacity(16);
        push_f32(&mut payload, roll);
        push_f32(&mut payload, pitch);
        push_f32(&mut payload, yaw);
        push_f32(&mut payload, throttle.clamp(0.0, 1.0));
        Frame::new(msg_id::SET_ATTITUDE, seq, payload)
    }

    /// 设置目标角速度（弧度/秒）与油门（0.0 ~ 1.0）。
    pub fn set_rate(
        seq: u8,
        roll_rate: f32,
        pitch_rate: f32,
        yaw_rate: f32,
        throttle: f32,
    ) -> Result<Frame> {
        let mut payload = Vec::with_capacity(16);
        push_f32(&mut payload, roll_rate);
        push_f32(&mut payload, pitch_rate);
        push_f32(&mut payload, yaw_rate);
        push_f32(&mut payload, throttle.clamp(0.0, 1.0));
        Frame::new(msg_id::SET_RATE, seq, payload)
    }
}
