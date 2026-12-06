//! 跨线程共享状态：主循环（飞控）与 HTTP 服务线程（Web RC / 网页控制台）之间交换的数据。

use std::sync::Mutex;

/// 网页控制台缓冲最大行数。
const CONSOLE_BUFFER_MAX: usize = 200;
/// MAVLink 打印缓冲最大字节数。
const MAVLINK_PRINT_MAX: usize = 8192;

pub struct Shared {
    // ---- Web RC 输入（HTTP 线程写入，主循环读取）----
    pub web_rc_enabled: bool,
    pub use_web_rc: bool,
    pub web_rc_updated: bool,
    pub web_rc_last_update_ms: u64,
    pub web_rc_buttons: u16,
    pub web_rc_roll: f32,
    pub web_rc_pitch: f32,
    pub web_rc_yaw: f32,
    pub web_rc_throttle: f32,
    pub web_rc_warn: String,

    // ---- 网页控制台 ----
    pub web_console_enabled: bool,
    pub console_cmd_queue: Vec<String>,
    pub console_buffer: Vec<String>,

    // ---- MAVLink 打印缓冲（log_data 用）----
    pub mavlink_print: String,

    // ---- 遥测镜像（主循环写入，HTTP 线程读取）----
    pub battery_voltage: f32,
    pub mode: i32,
    pub armed: bool,
    pub loop_rate: f32,
    pub is_inverted: bool,
}

impl Shared {
    pub const fn new() -> Self {
        Shared {
            web_rc_enabled: false,
            use_web_rc: false,
            web_rc_updated: false,
            web_rc_last_update_ms: 0,
            web_rc_buttons: 0,
            web_rc_roll: 0.0,
            web_rc_pitch: 0.0,
            web_rc_yaw: 0.0,
            web_rc_throttle: 0.0,
            web_rc_warn: String::new(),
            web_console_enabled: false,
            console_cmd_queue: Vec::new(),
            console_buffer: Vec::new(),
            mavlink_print: String::new(),
            battery_voltage: 0.0,
            mode: crate::board::STAB,
            armed: false,
            loop_rate: 0.0,
            is_inverted: false,
        }
    }
}

pub static SHARED: Mutex<Shared> = Mutex::new(Shared::new());

/// 追加一行到网页控制台缓冲（仅在启用时）。
pub fn push_console(s: &str) {
    if let Ok(mut g) = SHARED.lock() {
        if !g.web_console_enabled {
            return;
        }
        // 按行拆分追加
        for line in s.split('\n') {
            let line = line.trim_end_matches('\r');
            if line.is_empty() {
                continue;
            }
            g.console_buffer.push(line.to_string());
        }
        while g.console_buffer.len() > CONSOLE_BUFFER_MAX {
            g.console_buffer.remove(0);
        }
    }
}

/// 追加到 MAVLink 打印缓冲。
pub fn push_mavlink_print(s: &str) {
    if let Ok(mut g) = SHARED.lock() {
        g.mavlink_print.push_str(s);
        if g.mavlink_print.len() > MAVLINK_PRINT_MAX {
            g.mavlink_print = g.mavlink_print[g.mavlink_print.len() - MAVLINK_PRINT_MAX..].to_string();
        }
    }
}

/// 设置 Web RC 告警信息。
pub fn set_web_rc_warn(msg: &str) {
    if let Ok(mut g) = SHARED.lock() {
        g.web_rc_warn = msg.to_string();
    }
}
