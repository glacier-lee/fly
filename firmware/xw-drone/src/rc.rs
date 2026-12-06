//! SBUS 遥控接收（Serial2），对应 rc.ino 使用的 SBUS 库。

use esp_idf_hal::uart::UartDriver;

use crate::math::mapf;
use crate::App;

pub struct Sbus<'d> {
    uart: UartDriver<'d>,
    rx: Vec<u8>,
}

impl<'d> Sbus<'d> {
    /// 创建 SBUS 接收器。SBUS 协议：100000 波特，8E2，反相信号。
    pub fn new(uart: UartDriver<'d>) -> Self {
        // 清空接收缓冲
        let mut tmp = [0u8; 256];
        while uart.read(&mut tmp, 0).unwrap_or(0) > 0 {}
        Sbus { uart, rx: Vec::with_capacity(64) }
    }

    /// 读取当前可用字节并尝试解析一帧 SBUS，返回 16 通道原始值（11bit）。
    pub fn read_channels(&mut self) -> Option<[u16; 16]> {
        let mut buf = [0u8; 256];
        loop {
            match self.uart.read(&mut buf, 0) {
                Ok(0) | Err(_) => break,
                Ok(n) => {
                    for b in &buf[..n] {
                        self.rx.push(*b);
                    }
                }
            }
        }
        self.try_parse()
    }

    fn try_parse(&mut self) -> Option<[u16; 16]> {
        while let Some(pos) = self.rx.iter().position(|&b| b == 0x0F) {
            if pos > 0 {
                self.rx.drain(..pos);
            }
            if self.rx.len() < 25 {
                return None; // 帧不完整，等待更多字节
            }
            if self.rx[24] == 0x00 {
                let frame = self.rx[..25].to_vec();
                self.rx.drain(..25);
                return Some(parse_channels(&frame));
            }
            // 无效帧（结束字节错误），丢弃起始字节后重试
            self.rx.remove(0);
        }
        None
    }
}

/// 从 25 字节 SBUS 帧解析 16 通道（11bit）。
fn parse_channels(f: &[u8]) -> [u16; 16] {
    let mut ch = [0u16; 16];
    ch[0] = ((f[1] as u16) | (f[2] as u16) << 8) & 0x07FF;
    ch[1] = ((f[2] as u16) >> 3 | (f[3] as u16) << 5) & 0x07FF;
    ch[2] = ((f[3] as u16) >> 6 | (f[4] as u16) << 2 | (f[5] as u16) << 10) & 0x07FF;
    ch[3] = ((f[5] as u16) >> 1 | (f[6] as u16) << 7) & 0x07FF;
    ch[4] = ((f[6] as u16) >> 4 | (f[7] as u16) << 4) & 0x07FF;
    ch[5] = ((f[7] as u16) >> 7 | (f[8] as u16) << 1 | (f[9] as u16) << 9) & 0x07FF;
    ch[6] = ((f[9] as u16) >> 2 | (f[10] as u16) << 6) & 0x07FF;
    ch[7] = ((f[10] as u16) >> 5 | (f[11] as u16) << 3) & 0x07FF;
    ch[8] = ((f[12] as u16) | (f[13] as u16) << 8) & 0x07FF;
    ch[9] = ((f[13] as u16) >> 3 | (f[14] as u16) << 5) & 0x07FF;
    ch[10] = ((f[14] as u16) >> 6 | (f[15] as u16) << 2 | (f[16] as u16) << 10) & 0x07FF;
    ch[11] = ((f[16] as u16) >> 1 | (f[17] as u16) << 7) & 0x07FF;
    ch[12] = ((f[17] as u16) >> 4 | (f[18] as u16) << 4) & 0x07FF;
    ch[13] = ((f[18] as u16) >> 7 | (f[19] as u16) << 1 | (f[20] as u16) << 9) & 0x07FF;
    ch[14] = ((f[20] as u16) >> 2 | (f[21] as u16) << 6) & 0x07FF;
    ch[15] = ((f[21] as u16) >> 5 | (f[22] as u16) << 3) & 0x07FF;
    ch
}

/// 对应 readRC()：读取并归一化遥控输入，成功返回 true。
pub fn read_rc(sbus: &mut Sbus, app: &mut App) -> bool {
    if app.rc_rx_pin < 0 {
        return false;
    }
    if let Some(channels) = sbus.read_channels() {
        app.channels = channels;
        normalize_rc(app);
        app.control_time = app.t;
        return true;
    }
    false
}

/// 对应 normalizeRC()：把 11bit 通道值映射到 [0,1] 并赋值给控制变量。
pub fn normalize_rc(app: &mut App) {
    let mut controls = [0.0f32; 16];
    for i in 0..16 {
        controls[i] = mapf(
            app.channels[i] as f32,
            app.channel_zero[i],
            app.channel_max[i],
            0.0,
            1.0,
        );
    }
    // 注意：偏航（yaw）不反转，与出厂固件一致。
    app.control_roll = if app.roll_channel >= 0.0 {
        controls[app.roll_channel as usize]
    } else {
        f32::NAN
    };
    app.control_pitch = if app.pitch_channel >= 0.0 {
        controls[app.pitch_channel as usize]
    } else {
        f32::NAN
    };
    app.control_throttle = if app.throttle_channel >= 0.0 {
        controls[app.throttle_channel as usize]
    } else {
        f32::NAN
    };
    app.control_yaw = if app.yaw_channel >= 0.0 {
        controls[app.yaw_channel as usize]
    } else {
        f32::NAN
    };
    app.control_mode = if app.mode_channel >= 0.0 {
        controls[app.mode_channel as usize]
    } else {
        f32::NAN
    };
}

/// 对应 printRCCalibration()。
pub fn print_rc_calibration(app: &App) {
    for i in 0..16 {
        crate::print!(
            "Channel {:2}: {}\t- {}\n",
            i,
            app.channel_zero[i],
            app.channel_max[i]
        );
    }
    crate::print!("roll: {}, pitch: {}, throttle: {}, yaw: {}, mode: {}\n",
        app.roll_channel, app.pitch_channel, app.throttle_channel, app.yaw_channel, app.mode_channel);
}
