//! 遥测帧解析：将飞控上报的帧转换为 [`Telemetry`] 结构。

use crate::error::{DriverError, Result};
use crate::message::{msg_id, read_f32};
use crate::protocol::frame::Frame;
use crate::types::{EulerAngles, Telemetry, Vec3};

/// 根据消息类型解析遥测帧，将结果合并进 `telemetry`。
///
/// 非遥测类型（即指令类型）会被忽略并返回 `Ok`。
pub fn parse(frame: &Frame, telemetry: &mut Telemetry) -> Result<()> {
    match frame.msg_type {
        msg_id::HEARTBEAT => parse_heartbeat(frame, telemetry),
        msg_id::ATTITUDE => parse_attitude(frame, telemetry),
        msg_id::IMU => parse_imu(frame, telemetry),
        // 忽略未知/指令类型，不报错以保证链路健壮。
        _ => Ok(()),
    }
}

/// HEARTBEAT payload：
/// `[armed:u8][throttle:f32][battery_voltage:f32][battery_percent:f32]`
fn parse_heartbeat(frame: &Frame, t: &mut Telemetry) -> Result<()> {
    let p = &frame.payload;
    if p.len() < 13 {
        return Err(DriverError::FrameIncomplete {
            expected: 13,
            actual: p.len(),
        });
    }
    t.armed = p[0] != 0;
    t.throttle = read_f32(p, 1)?;
    t.battery_voltage = read_f32(p, 5)?;
    t.battery_percent = read_f32(p, 9)?;
    Ok(())
}

/// ATTITUDE payload：
/// `[roll:f32][pitch:f32][yaw:f32]`
fn parse_attitude(frame: &Frame, t: &mut Telemetry) -> Result<()> {
    let p = &frame.payload;
    t.attitude = EulerAngles::new(read_f32(p, 0)?, read_f32(p, 4)?, read_f32(p, 8)?);
    Ok(())
}

/// IMU payload：
/// `[gx:f32][gy:f32][gz:f32][ax:f32][ay:f32][az:f32]`
fn parse_imu(frame: &Frame, t: &mut Telemetry) -> Result<()> {
    let p = &frame.payload;
    t.angular_rate = Vec3::new(read_f32(p, 0)?, read_f32(p, 4)?, read_f32(p, 8)?);
    t.acceleration = Vec3::new(read_f32(p, 12)?, read_f32(p, 16)?, read_f32(p, 20)?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn push_f32(v: &mut Vec<u8>, x: f32) {
        v.extend_from_slice(&x.to_le_bytes());
    }

    #[test]
    fn parse_full_heartbeat() {
        let mut payload = vec![1u8];
        push_f32(&mut payload, 0.5);
        push_f32(&mut payload, 3.7);
        push_f32(&mut payload, 0.82);

        let frame = Frame::new(msg_id::HEARTBEAT, 0, payload).unwrap();
        let mut t = Telemetry::default();
        parse(&frame, &mut t).unwrap();

        assert!(t.armed);
        assert!((t.throttle - 0.5).abs() < 1e-6);
        assert!((t.battery_voltage - 3.7).abs() < 1e-6);
        assert!((t.battery_percent - 0.82).abs() < 1e-6);
    }

    #[test]
    fn parse_attitude_and_imu() {
        let mut att = Vec::new();
        push_f32(&mut att, 0.1);
        push_f32(&mut att, -0.2);
        push_f32(&mut att, 1.5);

        let mut imu = Vec::new();
        for i in 0..6 {
            push_f32(&mut imu, i as f32);
        }

        let mut t = Telemetry::default();
        parse(&Frame::new(msg_id::ATTITUDE, 0, att).unwrap(), &mut t).unwrap();
        assert!((t.attitude.roll - 0.1).abs() < 1e-6);
        assert!((t.attitude.pitch + 0.2).abs() < 1e-6);
        assert!((t.attitude.yaw - 1.5).abs() < 1e-6);

        parse(&Frame::new(msg_id::IMU, 0, imu).unwrap(), &mut t).unwrap();
        assert!((t.angular_rate.z - 2.0).abs() < 1e-6);
        assert!((t.acceleration.z - 5.0).abs() < 1e-6);
    }

    #[test]
    fn ignores_unknown_type() {
        let mut t = Telemetry::default();
        parse(&Frame::new(0xFF, 0, vec![1, 2]).unwrap(), &mut t).unwrap();
    }
}
