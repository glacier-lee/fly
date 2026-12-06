//! MAVLink 通信（UDP），对应 mavlink.ino。
//!
//! 使用 `mavlink` crate 的 common 方言：发送用 `write_v2_msg`，接收用 `MavlinkReader`
//! 逐数据报解析。坐标系按出厂固件转为 FRD（俯仰/偏航取反）。

use std::io::Cursor;

use mavlink::dialects::common::{
    ACTUATOR_CONTROL_TARGET_DATA, ATTITUDE_QUATERNION_DATA, COMMAND_ACK_DATA, EXTENDED_SYS_STATE_DATA,
    HEARTBEAT_DATA, MavAutopilot, MavCmd, MavLandedState, MavMessage, MavModeFlag, MavParamType,
    MavResult, MavState, MavType, MavVtolState, PARAM_VALUE_DATA, RC_CHANNELS_RAW_DATA,
    SCALED_IMU_DATA, SERIAL_CONTROL_DATA, SerialControlDev, SerialControlFlag,
};
use mavlink::{MavHeader, MavlinkReader, write_v2_msg};
use std::net::UdpSocket;

use crate::board::{AUTO, STAB};
use crate::App;

/// MAVLink 组件 ID（自驾仪）。
const MAV_COMP_ID_AUTOPILOT1: u8 = 1;
/// 发送缓冲上限。
const MAV_SEND_BUFFER_LEN: usize = 256;
/// SERIAL_CONTROL 单包数据长度（与 C++ MAVLINK_MSG_SERIAL_CONTROL_FIELD_DATA_LEN 一致）。
const SERIAL_CONTROL_DATA_LEN: usize = 70;

fn make_header(app: &App) -> MavHeader {
    MavHeader {
        system_id: app.mavlink_sys_id as u8,
        component_id: MAV_COMP_ID_AUTOPILOT1,
        sequence: 0,
    }
}

/// 序列化并发送一条消息，对应 sendMessage()。
pub fn send_message(app: &App, udp: &UdpSocket, msg: &MavMessage) {
    let header = make_header(app);
    let mut buf = Vec::with_capacity(MAV_SEND_BUFFER_LEN);
    if write_v2_msg(&mut buf, header, msg).is_ok() {
        crate::wifi::send_wifi(udp, &app.udp_remote_ip, app.udp_remote_port as u16, &buf);
    }
}

/// 对应 sendMavlink()：按速率发送遥测 + 打印缓冲。
pub fn send_mavlink(app: &mut App, udp: &UdpSocket) {
    send_mavlink_print(app, udp);

    if app.telemetry_slow.ready(app.t) {
        send_heartbeat(app, udp);
        if !app.mavlink_connected {
            return; // 未连接前只发心跳
        }
        send_extended_sys_state(app, udp);
    }

    if app.telemetry_fast.ready(app.t) && app.mavlink_connected {
        send_attitude_quaternion(app, udp);
        send_rc_channels_raw(app, udp);
        send_actuator_control_target(app, udp);
        send_scaled_imu(app, udp);
    }
}

pub fn send_heartbeat(app: &App, udp: &UdpSocket) {
    let mut base_mode = if app.armed {
        MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED
    } else {
        MavModeFlag::empty()
    };
    base_mode |= if app.mode == STAB {
        MavModeFlag::MAV_MODE_FLAG_STABILIZE_ENABLED
    } else {
        MavModeFlag::empty()
    };
    base_mode |= if app.mode == AUTO {
        MavModeFlag::MAV_MODE_FLAG_AUTO_ENABLED
    } else {
        MavModeFlag::MAV_MODE_FLAG_MANUAL_INPUT_ENABLED
    };
    let msg = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        mavtype: MavType::MAV_TYPE_QUADROTOR,
        autopilot: MavAutopilot::MAV_AUTOPILOT_GENERIC,
        base_mode,
        custom_mode: app.mode as u32,
        system_status: MavState::MAV_STATE_STANDBY,
        mavlink_version: 3,
    });
    send_message(app, udp, &msg);
}

pub fn send_extended_sys_state(app: &App, udp: &UdpSocket) {
    let msg = MavMessage::EXTENDED_SYS_STATE(EXTENDED_SYS_STATE_DATA {
        vtol_state: MavVtolState::MAV_VTOL_STATE_UNDEFINED,
        landed_state: if app.landed {
            MavLandedState::MAV_LANDED_STATE_ON_GROUND
        } else {
            MavLandedState::MAV_LANDED_STATE_IN_AIR
        },
    });
    send_message(app, udp, &msg);
}

pub fn send_attitude_quaternion(app: &App, udp: &UdpSocket) {
    let q = &app.attitude;
    // 转 FRD：y、z 取反
    let msg = MavMessage::ATTITUDE_QUATERNION(ATTITUDE_QUATERNION_DATA {
        time_boot_ms: (app.t * 1000.0) as u32,
        q1: q.w,
        q2: q.x,
        q3: -q.y,
        q4: -q.z,
        rollspeed: app.rates.x,
        pitchspeed: -app.rates.y,
        yawspeed: -app.rates.z,
        repr_offset_q: [0.0; 4],
    });
    send_message(app, udp, &msg);
}

pub fn send_scaled_imu(app: &App, udp: &UdpSocket) {
    let msg = MavMessage::SCALED_IMU(SCALED_IMU_DATA {
        time_boot_ms: (app.t * 1000.0) as u32,
        xacc: (app.acc.x / crate::math::ONE_G * 1000.0) as i16,
        yacc: (-app.acc.y / crate::math::ONE_G * 1000.0) as i16,
        zacc: (-app.acc.z / crate::math::ONE_G * 1000.0) as i16,
        xgyro: (app.gyro.x * 1000.0) as i16,
        ygyro: (-app.gyro.y * 1000.0) as i16,
        zgyro: (-app.gyro.z * 1000.0) as i16,
        xmag: 0,
        ymag: 0,
        zmag: 0,
        temperature: 0,
    });
    send_message(app, udp, &msg);
}

pub fn send_rc_channels_raw(app: &App, udp: &UdpSocket) {
    if app.channels[0] == 0 {
        return; // 0 表示无遥控输入
    }
    let c = &app.channels;
    let msg = MavMessage::RC_CHANNELS_RAW(RC_CHANNELS_RAW_DATA {
        time_boot_ms: (app.control_time * 1000.0) as u32,
        port: 0,
        chan1_raw: c[0],
        chan2_raw: c[1],
        chan3_raw: c[2],
        chan4_raw: c[3],
        chan5_raw: c[4],
        chan6_raw: c[5],
        chan7_raw: c[6],
        chan8_raw: c[7],
        rssi: u8::MAX,
    });
    send_message(app, udp, &msg);
}

pub fn send_actuator_control_target(app: &App, udp: &UdpSocket) {
    let msg = MavMessage::ACTUATOR_CONTROL_TARGET(ACTUATOR_CONTROL_TARGET_DATA {
        time_usec: (app.t * 1000.0) as u64,
        group_mlx: 0,
        controls: [
            app.motors[0],
            app.motors[1],
            app.motors[2],
            app.motors[3],
            0.0,
            0.0,
            0.0,
            0.0,
        ],
    });
    send_message(app, udp, &msg);
}

pub fn send_mavlink_print(app: &App, udp: &UdpSocket) {
    let text = {
        let mut g = crate::state::SHARED.lock().unwrap();
        if g.mavlink_print.is_empty() {
            return;
        }
        let t = g.mavlink_print.clone();
        g.mavlink_print.clear();
        t
    };

    for (i, chunk) in text.as_bytes().chunks(SERIAL_CONTROL_DATA_LEN).enumerate() {
        let mut data = [0u8; SERIAL_CONTROL_DATA_LEN];
        data[..chunk.len()].copy_from_slice(chunk);
        let more = (i + 1) * SERIAL_CONTROL_DATA_LEN < text.len();
        let msg = MavMessage::SERIAL_CONTROL(SERIAL_CONTROL_DATA {
            device: SerialControlDev::SERIAL_CONTROL_DEV_SHELL,
            flags: if more {
                SerialControlFlag::SERIAL_CONTROL_FLAG_MULTI
            } else {
                SerialControlFlag::empty()
            },
            timeout: 0,
            baudrate: 0,
            count: chunk.len() as u8,
            data,
            target_system: 0,
            target_component: 0,
        });
        send_message(app, udp, &msg);
    }
}

pub fn send_parameter(app: &App, udp: &UdpSocket, name: &str, value: f32, count: u16, index: u16) {
    let msg = MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
        param_id: name.into(),
        param_value: value,
        param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
        param_count: count,
        param_index: index,
    });
    send_message(app, udp, &msg);
}

pub fn send_command_ack(app: &App, udp: &UdpSocket, command: MavCmd, result: MavResult) {
    let msg = MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
        command,
        result,
        progress: 0,
        result_param2: 0,
        target_system: 0,
        target_component: 0,
    });
    send_message(app, udp, &msg);
}

/// 对应 receiveMavlink()：接收并处理当前可用数据报。
/// 返回需要主循环执行的 CLI 命令（来自 SERIAL_CONTROL）。
pub fn receive_mavlink(app: &mut App, udp: &UdpSocket) -> Vec<String> {
    let mut buf = [0u8; 280];
    let n = crate::wifi::receive_wifi(udp, &mut app.udp_remote_ip, &mut buf);
    if n == 0 {
        return Vec::new();
    }
    app.mavlink_connected = true;

    let mut commands = Vec::new();
    let mut reader = MavlinkReader::new(Cursor::new(&buf[..n]));
    loop {
        match reader.read_any_message::<MavMessage>() {
            Ok((_header, msg)) => {
                if let Some(cmd) = handle_message(app, udp, msg) {
                    commands.push(cmd);
                }
            }
            Err(_) => break, // 数据报内无更多完整帧
        }
    }
    commands
}

/// 处理一条收到的消息，对应 handleMessage()。
/// SERIAL_CONTROL 返回待执行的 CLI 命令（echo 模式）。
pub fn handle_message(app: &mut App, udp: &UdpSocket, msg: MavMessage) -> Option<String> {
    match msg {
        MavMessage::PARAM_REQUEST_LIST(pr) => {
            if pr.target_system != 0 && pr.target_system != app.mavlink_sys_id as u8 {
                return None;
            }
            let count = crate::parameters::param_count() as u16;
            send_all_parameters(app, udp, count);
        }
        MavMessage::PARAM_REQUEST_READ(pr) => {
            if pr.target_system != 0 && pr.target_system != app.mavlink_sys_id as u8 {
                return None;
            }
            let name = pr.param_id.to_str().unwrap_or("").trim_end_matches('\0').to_string();
            if pr.param_index >= 0 {
                let idx = pr.param_index as usize;
                let pname = crate::parameters::param_name(idx);
                let value = crate::parameters::get_parameter(app, pname).unwrap_or(f32::NAN);
                let count = crate::parameters::param_count() as u16;
                send_parameter(app, udp, pname, value, count, pr.param_index as u16);
            } else if let Some(v) = crate::parameters::get_parameter(app, &name) {
                let count = crate::parameters::param_count() as u16;
                send_parameter(app, udp, &name, v, count, 0);
            }
        }
        MavMessage::PARAM_SET(ps) => {
            if ps.target_system != 0 && ps.target_system != app.mavlink_sys_id as u8 {
                return None;
            }
            let name = ps.param_id.to_str().unwrap_or("").trim_end_matches('\0').to_string();
            if crate::parameters::set_parameter(app, &name, ps.param_value) {
                // 发送 ack（PARAM_VALUE）
                let value = crate::parameters::get_parameter(app, &name).unwrap_or(f32::NAN);
                send_parameter(app, udp, &name, value, crate::parameters::param_count() as u16, 0);
            }
        }
        MavMessage::COMMAND_LONG(cl) => {
            if cl.target_system != 0 && cl.target_system != app.mavlink_sys_id as u8 {
                return None;
            }
            handle_command_long(app, udp, cl.command, cl.param1, cl.param2);
        }
        MavMessage::SERIAL_CONTROL(sc) => {
            if sc.target_system != 0 && sc.target_system != app.mavlink_sys_id as u8 {
                return None;
            }
            let data = &sc.data[..(sc.count as usize).min(sc.data.len())];
            let cmd = String::from_utf8_lossy(data).trim().to_string();
            if !cmd.is_empty() {
                return Some(cmd);
            }
        }
        _ => {}
    }
    None
}

fn send_all_parameters(app: &App, udp: &UdpSocket, count: u16) {
    let mut index = 0u16;
    crate::parameters::for_each_parameter(app, &mut |name, value| {
        send_parameter(app, udp, name, value, count, index);
        index += 1;
    });
}

fn handle_command_long(app: &mut App, udp: &UdpSocket, command: MavCmd, param1: f32, param2: f32) {
    match command {
        MavCmd::MAV_CMD_COMPONENT_ARM_DISARM => {
            if param1 > 0.5 && app.control_throttle > 0.05 {
                return; // 油门未归零，禁止解锁
            }
            app.armed = param1 == 1.0;
            send_command_ack(app, udp, command, MavResult::MAV_RESULT_ACCEPTED);
        }
        MavCmd::MAV_CMD_DO_SET_MODE => {
            let m = param2 as i32;
            if (0..=4).contains(&m) {
                app.mode = m;
                send_command_ack(app, udp, command, MavResult::MAV_RESULT_ACCEPTED);
            } else {
                send_command_ack(app, udp, command, MavResult::MAV_RESULT_UNSUPPORTED);
            }
        }
        _ => {
            send_command_ack(app, udp, command, MavResult::MAV_RESULT_UNSUPPORTED);
        }
    }
}
