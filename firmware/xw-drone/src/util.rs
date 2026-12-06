//! 工具函数：角度换算、字符串分割、控制台输出（标准输出 + 网页控制台 + MAVLink 打印缓冲）。

use crate::math::PI;

/// 角度制转弧度制。
pub fn radians(deg: f32) -> f32 {
    deg * PI / 180.0
}

/// 弧度制转角度制。
pub fn degrees(rad: f32) -> f32 {
    rad * 180.0 / PI
}

/// 按分隔符切分字符串（对应 util.h 的 splitString 的简易替代）。
pub fn split_str(s: &str, sep: char) -> Vec<String> {
    s.split(sep).map(|x| x.trim().to_string()).filter(|x| !x.is_empty()).collect()
}

/// 核心输出函数：写标准输出（UART0 控制台）+ 网页控制台缓冲 + MAVLink 打印缓冲。
/// 由 `print!` 宏调用。
///
/// 说明：ESP-IDF 的标准 `stdout` 通过 VFS 映射到 UART0（对应出厂固件的 Serial），
/// 因此直接用标准输出即可，无需再持有 `UartDriver`。
pub fn print_to(s: &str) {
    use std::io::Write;
    let mut out = std::io::stdout();
    let _ = out.write_all(s.as_bytes());
    let _ = out.flush();

    // 网页控制台缓冲
    crate::state::push_console(s);
    // MAVLink 打印缓冲
    crate::state::push_mavlink_print(s);
}
