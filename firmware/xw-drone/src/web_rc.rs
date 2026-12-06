//! 网页遥控器（HTTP 服务 + 摇杆协议），对应 web_rc.ino。
//!
//! HTTP 服务运行在独立线程，通过 `SHARED` 与主循环交换数据：
//! - HTTP 线程写入：web_rc_roll/pitch/yaw/throttle/buttons/last_update_ms/updated、console 命令队列
//! - 主循环读取并转换为 control*（read_web_rc）

use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::Mutex;
use std::thread;

use crate::math::constrain;
use crate::state::SHARED;
use crate::App;

/// 连接超时（ms）：最后一次收包超过此时间视为断连。
pub const WEB_RC_TIMEOUT_MS: u64 = 10_000;
/// 姿态轴最大角度（°），与前端满偏一致。
const STICK_MAX: f32 = 30.0;
/// 前端摇杆归一化满偏值。
const RAW_MAX: f32 = 100.0;
/// 油门输出上限（%）。
const THROTTLE_MAX: f32 = 100.0;

/// 灵敏度缩放（与 web_rc.ino 一致）。
const THROTTLE_SCALE: f32 = 1.0;
const STICK_SCALE: f32 = 0.85;
const YAW_SCALE: f32 = 0.68;
/// 死区（归一化比例）。
const STICK_DEADZONE: f32 = 0.06;
const THROTTLE_DEADZONE: f32 = 0.06;

/// 网页控制台缓冲行数上限。
const CONSOLE_LINES: usize = 200;

/// HTTP 线程内部状态（对应 web_rc.ino 的 static 变量）。
struct WebRcState {
    last_valid_throttle: f32,
    last_valid_roll: f32,
    last_valid_pitch: f32,
    last_valid_yaw: f32,
    last_data_error_time: u64,
}

static WEBRC: Mutex<WebRcState> = Mutex::new(WebRcState {
    last_valid_throttle: 0.0,
    last_valid_roll: 0.0,
    last_valid_pitch: 0.0,
    last_valid_yaw: 0.0,
    last_data_error_time: 0,
});

/// 当前毫秒时间戳。
fn now_ms() -> u64 {
    (unsafe { esp_idf_svc::sys::esp_timer_get_time() } / 1000) as u64
}

/// 归一化空间死区，对应 applyDeadzone()。
fn apply_deadzone(norm: f32, deadzone: f32) -> f32 {
    if norm.abs() < deadzone {
        return 0.0;
    }
    let sign = if norm > 0.0 { 1.0 } else { -1.0 };
    sign * (norm.abs() - deadzone) / (1.0 - deadzone)
}

/// 处理姿态轴，对应 processAxis()。返回角度（°）。
fn process_axis(raw: f32, last_valid: &mut f32, now: u64) -> f32 {
    if raw.is_nan() || raw.is_infinite() || raw.abs() > 1000.0 {
        if let Ok(mut st) = WEBRC.lock() {
            if now - st.last_data_error_time > 2000 {
                st.last_data_error_time = now;
            }
        }
        return *last_valid;
    }
    let norm = constrain(raw, -RAW_MAX, RAW_MAX) / RAW_MAX;
    let norm = apply_deadzone(norm, STICK_DEADZONE);
    *last_valid = norm * STICK_MAX;
    *last_valid
}

/// 处理油门轴，对应 processThrottle()。返回百分比（0~100）。
fn process_throttle(raw: f32, now: u64) -> f32 {
    let mut st = WEBRC.lock().unwrap();
    if raw.is_nan() || raw.is_infinite() || raw.abs() > 1000.0 {
        let _ = now;
        return st.last_valid_throttle;
    }
    let raw = constrain(raw, -RAW_MAX, RAW_MAX);
    let pct = (raw + RAW_MAX) / (2.0 * RAW_MAX) * THROTTLE_MAX;
    let pct = if pct < THROTTLE_DEADZONE * THROTTLE_MAX {
        0.0
    } else {
        pct
    };
    let pct = constrain(pct * THROTTLE_SCALE, 0.0, THROTTLE_MAX);
    st.last_valid_throttle = pct;
    pct
}

/// 写入摇杆/按钮数据到 Shared（HTTP 线程调用），对应 setWebRCInput() 的暂存部分。
/// 此处只存"显示值"（角度°/油门%），缩放到 control* 由主循环 read_web_rc() 完成。
fn set_web_rc_input(roll: f32, pitch: f32, yaw: f32, throttle: f32, buttons: u16) {
    let now = now_ms();
    let (p_throttle, p_yaw, p_pitch, p_roll) = {
        let mut st = WEBRC.lock().unwrap();
        let t = process_throttle(throttle, now);
        let y = process_axis(yaw, &mut st.last_valid_yaw, now);
        let p = process_axis(pitch, &mut st.last_valid_pitch, now);
        let r = process_axis(roll, &mut st.last_valid_roll, now);
        (t, y, p, r)
    };

    let mut g = SHARED.lock().unwrap();
    g.web_rc_throttle = p_throttle;
    g.web_rc_yaw = p_yaw;
    g.web_rc_pitch = p_pitch;
    g.web_rc_roll = p_roll;
    g.web_rc_buttons = buttons;
    g.web_rc_last_update_ms = now;
    g.web_rc_updated = true;
}

/// 更新按钮位（HTTP 线程调用），对应 handleJSONProtocol 的 case 2。
fn set_web_rc_button(idx: i32, state: i32) {
    if !(0..16).contains(&idx) {
        return;
    }
    let now = now_ms();
    let mut g = SHARED.lock().unwrap();
    if state != 0 {
        g.web_rc_buttons |= 1 << idx;
    } else {
        g.web_rc_buttons &= !(1 << idx);
    }
    g.web_rc_last_update_ms = now;
    g.web_rc_updated = true;
}

/// 心跳（HTTP 线程调用），对应 case 4。
fn web_rc_heartbeat() {
    let mut g = SHARED.lock().unwrap();
    g.web_rc_last_update_ms = now_ms();
    g.web_rc_updated = true;
}

/// 极简 JSON 值查找：返回 key 之后冒号后的起始位置（跳过空格与引号）。
fn find_json_value<'a>(json: &'a str, key: &str) -> Option<&'a str> {
    let p = json.find(key)?;
    let rest = &json[p + key.len()..];
    let colon = rest.find(':')?;
    let mut v = &rest[colon + 1..];
    v = v.trim_start_matches(|c| c == ' ' || c == '"');
    Some(v)
}

/// 解析前导整数。
fn parse_leading_i64(s: &str) -> Option<i64> {
    let s = s.trim_start();
    let end = s
        .char_indices()
        .find(|(_, c)| !(*c == '-' || *c == '+' || c.is_ascii_digit()))
        .map(|(i, _)| i)
        .unwrap_or(s.len());
    s[..end].parse().ok()
}

/// 解析前导浮点。
fn parse_leading_f32(s: &str) -> Option<f32> {
    let s = s.trim_start();
    let end = s
        .char_indices()
        .find(|(_, c)| !(*c == '-' || *c == '+' || *c == '.' || *c == 'e' || *c == 'E' || c.is_ascii_digit()))
        .map(|(i, _)| i)
        .unwrap_or(s.len());
    s[..end].parse().ok()
}

/// 处理 JSON 协议体，对应 handleJSONProtocol()。
fn handle_json_protocol(body: &str) -> bool {
    if body.is_empty() || !body.contains('{') {
        return false;
    }
    let type_pos = match body.find("\"t\":") {
        Some(p) => p,
        None => return false,
    };
    let type_str = &body[type_pos + 4..];
    let ttype = parse_leading_i64(type_str).unwrap_or(0);

    match ttype {
        1 => {
            // 摇杆数据
            let th = find_json_value(body, "\"th\"").and_then(parse_leading_f32).unwrap_or(0.0);
            let r = find_json_value(body, "\"r\"").and_then(parse_leading_f32).unwrap_or(0.0);
            let p = find_json_value(body, "\"p\"").and_then(parse_leading_f32).unwrap_or(0.0);
            let y = find_json_value(body, "\"y\"").and_then(parse_leading_f32).unwrap_or(0.0);
            let buttons = SHARED.lock().unwrap().web_rc_buttons;
            set_web_rc_input(r, p, y, th, buttons);
        }
        2 => {
            // 按钮事件
            let idx = find_json_value(body, "\"b\"").and_then(parse_leading_i64).unwrap_or(-1) as i32;
            let state = find_json_value(body, "\"s\"").and_then(parse_leading_i64).unwrap_or(0) as i32;
            set_web_rc_button(idx, state);
        }
        4 => {
            web_rc_heartbeat();
        }
        _ => {}
    }
    true
}

/// 发送 HTTP 响应。
fn send_response(stream: &mut TcpStream, code: u16, content_type: &str, body: &str) {
    let reason = match code {
        200 => "OK",
        400 => "Bad Request",
        404 => "Not Found",
        503 => "Service Unavailable",
        _ => "OK",
    };
    let resp = format!(
        "HTTP/1.1 {} {}\r\nContent-Type: {}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
        code,
        reason,
        content_type,
        body.len(),
        body
    );
    let _ = stream.write_all(resp.as_bytes());
}

/// 读取一个 HTTP 请求（请求行 + 头部 + body）。
/// 返回 (method, path, query, body)。解析失败返回 None。
fn read_request(stream: &mut TcpStream) -> Option<(String, String, String, String)> {
    let _ = stream.set_read_timeout(Some(std::time::Duration::from_secs(2)));
    let mut buf = Vec::new();
    let mut tmp = [0u8; 1024];
    // 读到头部结束
    loop {
        let n = stream.read(&mut tmp).ok()?;
        if n == 0 {
            return None;
        }
        buf.extend_from_slice(&tmp[..n]);
        if buf.windows(4).any(|w| w == b"\r\n\r\n") {
            break;
        }
        if buf.len() > 8192 {
            return None;
        }
    }
    let header_end = buf
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .map(|p| p + 4)
        .unwrap_or(buf.len());
    let header = String::from_utf8_lossy(&buf[..header_end]).into_owned();

    // 解析请求行
    let mut lines = header.split("\r\n");
    let request_line = lines.next()?;
    let mut parts = request_line.split_whitespace();
    let method = parts.next()?.to_string();
    let full_path = parts.next()?.to_string();

    // 分离 path 与 query
    let (path, query) = match full_path.find('?') {
        Some(i) => (&full_path[..i], &full_path[i + 1..]),
        None => (full_path.as_str(), ""),
    };

    // 解析 Content-Length
    let mut content_length = 0usize;
    for line in lines {
        if let Some(v) = line.strip_prefix("Content-Length:") {
            content_length = v.trim().parse().unwrap_or(0);
        }
    }

    // 读取 body
    let mut body = String::new();
    let mut remaining = content_length;
    while remaining > 0 {
        let n = stream.read(&mut tmp).ok()?;
        if n == 0 {
            break;
        }
        let take = n.min(remaining);
        body.push_str(&String::from_utf8_lossy(&tmp[..take]));
        remaining -= take;
    }

    Some((method, path.to_string(), query.to_string(), body))
}

/// 解析 query 字符串中的单个整型参数。
fn query_i64(query: &str, key: &str) -> Option<i64> {
    for pair in query.split('&') {
        if let Some((k, v)) = pair.split_once('=') {
            if k == key {
                return v.parse().ok();
            }
        }
    }
    None
}

/// 转义 JSON 字符串（控制台行）。
fn json_escape(s: &str) -> String {
    s.replace('\\', "\\\\").replace('"', "\\\"").replace('\n', "\\n").replace('\r', "\\r")
}

/// 处理单个连接。
fn handle_connection(mut stream: TcpStream) {
    let (method, path, query, body) = match read_request(&mut stream) {
        Some(x) => x,
        None => return,
    };

    if path == "/" && method == "GET" {
        let html = include_str!("web_rc_html.html");
        send_response(&mut stream, 200, "text/html; charset=utf-8", html);
        return;
    }

    if (path == "/web_rc" || path == "/web_rc/heartbeat") && method == "POST" {
        if handle_json_protocol(&body) {
            let (mode, armed, warn) = {
                let mut g = SHARED.lock().unwrap();
                let w = g.web_rc_warn.clone();
                if !g.web_rc_warn.is_empty() {
                    g.web_rc_warn.clear();
                }
                (g.mode, g.armed, w)
            };
            let resp = if warn.is_empty() {
                format!("{{\"s\":\"ok\",\"m\":{},\"arm\":{}}}", mode, armed as i32)
            } else {
                format!(
                    "{{\"s\":\"ok\",\"m\":{},\"arm\":{},\"warn\":\"{}\"}}",
                    mode,
                    armed as i32,
                    json_escape(&warn)
                )
            };
            send_response(&mut stream, 200, "application/json", &resp);
        } else {
            send_response(&mut stream, 400, "application/json", "{\"e\":\"parse failed\"}");
        }
        return;
    }

    if path == "/console" && method == "GET" {
        let since = query_i64(&query, "since").unwrap_or(-1);
        let mut limit = query_i64(&query, "limit").unwrap_or(20);
        if limit <= 0 {
            limit = 20;
        }
        if limit > CONSOLE_LINES as i64 {
            limit = CONSOLE_LINES as i64;
        }

        let g = SHARED.lock().unwrap();
        let total = g.console_buffer.len() as u64; // 简化：以当前保留行数作为 total
        let available_from = 0u64;
        let send_from = if since >= 0 { since as u64 } else { available_from };
        let send_from = send_from.min(total);
        let send_to = (send_from + limit as u64).min(total);

        let has_more = if send_to < total { "true" } else { "false" };
        let mut json = format!(
            "{{\"total\":{},\"next\":{},\"has_more\":{},\"lines\":[",
            total,
            send_to,
            has_more
        );
        for (i, line) in g.console_buffer.iter().enumerate().skip(send_from as usize).take((send_to - send_from) as usize) {
            if i != send_from as usize {
                json.push(',');
            }
            json.push('"');
            json.push_str(&json_escape(line));
            json.push('"');
        }
        json.push_str("]}");
        drop(g);
        send_response(&mut stream, 200, "application/json", &json);
        return;
    }

    if path == "/console/cmd" && method == "POST" {
        let cmd = body.trim().to_string();
        if cmd.is_empty() {
            send_response(&mut stream, 400, "application/json", "{\"ok\":0,\"e\":\"empty command\"}");
            return;
        }
        crate::state::push_console(&format!("> {}", cmd));
        let mut g = SHARED.lock().unwrap();
        if g.console_cmd_queue.len() >= 4 {
            crate::state::push_console("! command queue is full");
            drop(g);
            send_response(&mut stream, 503, "application/json", "{\"ok\":0,\"e\":\"queue full\"}");
            return;
        }
        g.console_cmd_queue.push(cmd);
        drop(g);
        send_response(&mut stream, 200, "application/json", "{\"ok\":1,\"queued\":1}");
        return;
    }

    if path == "/console/enable" && method == "POST" {
        SHARED.lock().unwrap().web_console_enabled = true;
        send_response(&mut stream, 200, "application/json", "{\"ok\":1}");
        return;
    }

    if path == "/console/disable" && method == "POST" {
        SHARED.lock().unwrap().web_console_enabled = false;
        send_response(&mut stream, 200, "application/json", "{\"ok\":1}");
        return;
    }

    if path == "/web_rc/status" && method == "GET" {
        let g = SHARED.lock().unwrap();
        let enabled = g.web_rc_updated && now_ms() - g.web_rc_last_update_ms < WEB_RC_TIMEOUT_MS;
        let active = enabled;
        let resp = format!(
            "{{\"enabled\":{},\"active\":{},\"voltage\":{:.2},\"throttle\":{:.1},\"roll\":{:.1},\"pitch\":{:.1},\"yaw\":{:.1}}}",
            enabled,
            active,
            g.battery_voltage,
            g.web_rc_throttle,
            g.web_rc_roll,
            g.web_rc_pitch,
            g.web_rc_yaw
        );
        drop(g);
        send_response(&mut stream, 200, "application/json", &resp);
        return;
    }

    send_response(&mut stream, 404, "application/json", "{\"e\":\"not found\"}");
}

/// HTTP 服务线程。
fn http_server_main() {
    let listener = match TcpListener::bind("0.0.0.0:8080") {
        Ok(l) => l,
        Err(_) => return,
    };
    for stream in listener.incoming() {
        if let Ok(s) = stream {
            let _ = s.set_nodelay(true);
            handle_connection(s);
        }
    }
}

/// 对应 setupWebRC()：启动 HTTP 服务线程。
pub fn setup_web_rc() {
    thread::Builder::new()
        .name("web_rc_http".into())
        .stack_size(16 * 1024)
        .spawn(http_server_main)
        .expect("spawn web_rc http thread");
    crate::print!("✓ Web RC 已启动: http://192.168.4.1:8080\n");
}

/// 对应 readWebRC()：把 Shared 中的 Web RC 输入转换为 control*，并刷新连接状态。
pub fn read_web_rc(app: &mut App) {
    let g = SHARED.lock().unwrap();
    let enabled = g.web_rc_updated && app.now_ms.saturating_sub(g.web_rc_last_update_ms) < WEB_RC_TIMEOUT_MS;
    app.web_rc_last_update_ms = g.web_rc_last_update_ms;

    if enabled {
        app.control_roll = constrain(g.web_rc_roll * STICK_SCALE / STICK_MAX, -1.0, 1.0);
        app.control_pitch = constrain(g.web_rc_pitch * STICK_SCALE / STICK_MAX, -1.0, 1.0);
        app.control_yaw = constrain(g.web_rc_yaw * YAW_SCALE / STICK_MAX, -1.0, 1.0);
        app.control_throttle = g.web_rc_throttle / THROTTLE_MAX;
        app.control_mode = f32::NAN;
        app.control_time = app.t;
        app.web_rc_buttons = g.web_rc_buttons;
    }

    app.web_rc_enabled = enabled;
    app.use_web_rc = enabled;
}

/// 对应 processConsoleCommandQueue()：把网页命令交给主循环执行。
/// 返回并逐条执行（每次最多一条，避免阻塞主循环过久）。
pub fn process_console_command_queue() -> Option<String> {
    let mut g = SHARED.lock().unwrap();
    if g.console_cmd_queue.is_empty() {
        return None;
    }
    Some(g.console_cmd_queue.remove(0))
}
