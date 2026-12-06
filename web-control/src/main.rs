//! 无人机网页控制服务（适配出厂 WiFi Web RC 协议）。
//!
//! 架构：
//!
//! ```text
//! 浏览器网页 UI  <--WebSocket-->  本服务  <--HTTP(192.168.4.1:8080)-->  无人机(出厂固件)
//! ```
//!
//! 出厂固件通过 WiFi AP（`XW_Drone_WiFi`，密码 `12345678`）提供 Web RC：
//!
//! - 控制：`POST /web_rc`（摇杆 `{t:1,th,r,p,y}`、按钮 `{t:2,b,s}`）
//! - 心跳：`POST /web_rc/heartbeat`（返回解锁状态 / 飞行模式）
//! - 状态：`GET /web_rc/status`（电池电压等）
//! - 遥测：调试控制台命令 `ps`（姿态，度）、`imu`（IMU 原始数据）
//!
//! 按钮编号（`b`）：`0` 解锁、`1` 上锁、`2` 急停、`6/7/8` 切换飞行模式。
//!
//! 运行：
//!
//! ```text
//! cargo run -- [无人机地址]
//! cargo run -- http://192.168.4.1:8080
//! ```
//!
//! 启动后浏览器访问 <http://127.0.0.1:12354>。
//!
//! > 前置条件：电脑需先连上无人机 WiFi（`XW_Drone_WiFi`）。

use axum::{
    extract::{
        ws::{Message, WebSocket, WebSocketUpgrade},
        State,
    },
    response::Response,
    routing::get,
    Router,
};
use drone_driver::{EulerAngles, Telemetry, Vec3};
use serde::Deserialize;
use std::sync::atomic::{AtomicI32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::sync::broadcast;
use tower_http::services::ServeDir;

/// 出厂固件 Web RC 地址（默认值）。
const DEFAULT_DRONE: &str = "http://192.168.4.1:8080";
/// 角度换算：度 → 弧度。
const DEG2RAD: f32 = std::f32::consts::PI / 180.0;

/// 网页下发的控制指令（JSON，`tag` 为 `type`）。
#[derive(Debug, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
enum ControlCommand {
    /// 解锁。
    Arm,
    /// 上锁。
    Disarm,
    /// 急停。
    Estop,
    /// 原始摇杆值（与出厂协议对齐，`th/r/p/y ∈ [-100, 100]`）。
    SetRc {
        th: i32,
        r: i32,
        p: i32,
        y: i32,
    },
}

/// 与无人机出厂固件通信的 HTTP 客户端（`Clone` 轻量、可多任务共享）。
#[derive(Clone)]
struct DroneClient {
    http: reqwest::Client,
    base: String,
}

/// `GET /web_rc/status` 返回的状态（仅电压为实时值）。
struct DroneStatus {
    /// 电池电压（伏）。
    voltage: f32,
}

impl DroneClient {
    fn new(base: &str) -> Self {
        Self {
            http: reqwest::Client::builder()
                .timeout(Duration::from_secs(2))
                .build()
                .expect("构建 HTTP 客户端失败"),
            base: base.to_string(),
        }
    }

    /// 发送摇杆数据（`t:1`）。
    async fn send_rc(&self, th: i32, r: i32, p: i32, y: i32) -> Result<(), String> {
        let body = serde_json::json!({ "t": 1, "th": th, "r": r, "p": p, "y": y, "ts": 1.0 });
        self.post_json("/web_rc", &body).await
    }

    /// 发送按钮：先按下、100ms 后松开。
    async fn send_button(&self, b: i32) -> Result<(), String> {
        self.send_button_state(b, 1).await?;
        tokio::time::sleep(Duration::from_millis(100)).await;
        self.send_button_state(b, 0).await
    }

    async fn send_button_state(&self, b: i32, s: i32) -> Result<(), String> {
        let body = serde_json::json!({ "t": 2, "b": b, "s": s, "ts": 1.0 });
        self.post_json("/web_rc", &body).await
    }

    /// 心跳，返回 `(armed, mode)`。
    async fn heartbeat(&self) -> Result<(bool, i32), String> {
        let body = serde_json::json!({ "t": 4, "ts": 1.0 });
        let v: serde_json::Value = self
            .http
            .post(format!("{}/web_rc/heartbeat", self.base))
            .json(&body)
            .send()
            .await
            .map_err(|e| e.to_string())?
            .json()
            .await
            .map_err(|e| e.to_string())?;
        let arm = v["arm"].as_i64().unwrap_or(0) != 0;
        let mode = v["m"].as_i64().unwrap_or(2) as i32;
        Ok((arm, mode))
    }

    /// 状态（电池电压）。姿态/IMU 走控制台 `ps`/`imu`，`status` 的姿态字段恒为 0 死值。
    async fn status(&self) -> Result<DroneStatus, String> {
        let v: serde_json::Value = self
            .http
            .get(format!("{}/web_rc/status", self.base))
            .send()
            .await
            .map_err(|e| e.to_string())?
            .json()
            .await
            .map_err(|e| e.to_string())?;
        Ok(DroneStatus {
            voltage: v["voltage"].as_f64().unwrap_or(0.0) as f32,
        })
    }

    async fn post_json(&self, path: &str, body: &serde_json::Value) -> Result<(), String> {
        let _: serde_json::Value = self
            .http
            .post(format!("{}{}", self.base, path))
            .json(body)
            .send()
            .await
            .map_err(|e| e.to_string())?
            .json()
            .await
            .map_err(|e| e.to_string())?;
        Ok(())
    }

    /// 开启调试控制台（遥测走控制台输出）。
    async fn console_enable(&self) -> Result<(), String> {
        let _: serde_json::Value = self
            .http
            .post(format!("{}/console/enable", self.base))
            .send()
            .await
            .map_err(|e| e.to_string())?
            .json()
            .await
            .map_err(|e| e.to_string())?;
        Ok(())
    }

    /// 发送控制台命令（如 `ps`、`imu`）。
    async fn console_cmd(&self, cmd: &str) -> Result<(), String> {
        let _: serde_json::Value = self
            .http
            .post(format!("{}/console/cmd", self.base))
            .header("Content-Type", "text/plain")
            .body(cmd.to_string())
            .send()
            .await
            .map_err(|e| e.to_string())?
            .json()
            .await
            .map_err(|e| e.to_string())?;
        Ok(())
    }

    /// 拉取控制台新增日志，返回新行并推进游标 `since`。
    async fn console_logs(&self, since: &mut usize) -> Result<Vec<String>, String> {
        let url = format!("{}/console?since={}&limit=100", self.base, since);
        let v: serde_json::Value = self
            .http
            .get(&url)
            .send()
            .await
            .map_err(|e| e.to_string())?
            .json()
            .await
            .map_err(|e| e.to_string())?;
        if let Some(next) = v["next"].as_u64() {
            *since = next as usize;
        }
        let mut lines = Vec::new();
        if let Some(arr) = v["lines"].as_array() {
            for l in arr {
                if let Some(s) = l.as_str() {
                    lines.push(s.to_string());
                }
            }
        }
        Ok(lines)
    }
}

/// 各 WebSocket 连接与遥测轮询共享的状态。
struct AppState {
    drone: DroneClient,
    telemetry_tx: broadcast::Sender<Telemetry>,
    /// 最近一次下发的油门摇杆值（`th ∈ [-100, 100]`）。
    last_th: Arc<AtomicI32>,
}

#[tokio::main]
async fn main() {
    let drone_addr = std::env::args()
        .nth(1)
        .unwrap_or_else(|| DEFAULT_DRONE.to_string());

    let drone = DroneClient::new(&drone_addr);

    // 启动前自检：能否连上无人机。
    match drone.status().await {
        Ok(s) => println!("已连接无人机：{drone_addr}（电池 {:.2}V）", s.voltage),
        Err(e) => {
            eprintln!("无法连接无人机 {drone_addr}: {e}");
            eprintln!("请确认电脑已连接无人机 WiFi（XW_Drone_WiFi）。");
            std::process::exit(1);
        }
    }

    // 启动后安全初始化：上锁 + 低油门（10%），避免飞控上电后默认高油门。
    let _ = drone.send_button(1).await;         // disarm 上锁
    let _ = drone.send_rc(-80, 0, 0, 0).await;  // 10% 油门

    let (telemetry_tx, _) = broadcast::channel::<Telemetry>(64);
    let last_th = Arc::new(AtomicI32::new(-80)); // 初始 10% 油门

    // 遥测轮询任务。
    {
        let d = drone.clone();
        let tx = telemetry_tx.clone();
        let th = last_th.clone();
        tokio::spawn(async move { telemetry_loop(d, tx, th).await });
    }

    let state = Arc::new(AppState {
        drone,
        telemetry_tx,
        last_th,
    });

    let app = Router::new()
        .route("/ws", get(ws_handler))
        .fallback_service(ServeDir::new("static"))
        .with_state(state);

    let addr = "127.0.0.1:12354";
    let listener = tokio::net::TcpListener::bind(addr)
        .await
        .expect("绑定端口失败");
    println!("网页控制服务已启动：http://{addr}  （无人机 {drone_addr}）");
    axum::serve(listener, app).await.expect("服务启动失败");
}

/// 遥测轮询：周期读取状态（电池 / 油门 / 姿态）与心跳（解锁），广播给所有网页客户端。
///
/// 说明：姿态与电池直接取自 `GET /web_rc/status`，不再使用调试控制台（console）遥测。
/// 早期方案通过 `console_cmd("ps"/"imu")` + `console_logs` 轮询遥测，会在飞控控制台
/// 缓冲区无限追加命令回显，导致 JSON 序列化越来越慢、最终压垮 ESP32 事件循环。
async fn telemetry_loop(
    drone: DroneClient,
    tx: broadcast::Sender<Telemetry>,
    last_th: Arc<AtomicI32>,
) {
    let mut att = EulerAngles::default();
    let mut gyro = Vec3::default();
    let mut acc = Vec3::default();
    let mut voltage = 0.0f32;
    let mut armed = false;
    let mut mode = 2u8; // 默认 STAB 自稳

    let mut console_since = 0usize;
    let mut next_status = Instant::now();
    let mut next_ps = Instant::now();
    let mut next_imu = Instant::now();
    let mut next_console = Instant::now();

    // 开启控制台并同步日志游标（丢弃历史）。
    let _ = drone.console_enable().await;
    let _ = drone.console_logs(&mut console_since).await;

    loop {
        // 心跳（解锁 / 模式）+ 电池电压（1s）。
        if next_status.elapsed() >= Duration::from_millis(1000) {
            if let Ok((a, m)) = drone.heartbeat().await {
                armed = a;
                mode = m as u8;
            }
            if let Ok(s) = drone.status().await {
                voltage = s.voltage;
            }
            next_status = Instant::now();
        }

        // 姿态（ps，度，实时）。
        if next_ps.elapsed() >= Duration::from_millis(200) {
            let _ = drone.console_cmd("ps").await;
            next_ps = Instant::now();
        }
        // IMU（imu，陀螺 / 加速度）。
        if next_imu.elapsed() >= Duration::from_millis(200) {
            let _ = drone.console_cmd("imu").await;
            next_imu = Instant::now();
        }

        // 拉取并解析新增日志（200ms）。
        if next_console.elapsed() >= Duration::from_millis(200) {
            if let Ok(lines) = drone.console_logs(&mut console_since).await {
                for line in lines {
                    if let Some(v) = parse_ps(&line) {
                        att = v;
                    } else if let Some(v) = parse_imu_gyro(&line) {
                        gyro = v;
                    } else if let Some(v) = parse_imu_acc(&line) {
                        acc = v;
                    }
                }
            }
            next_console = Instant::now();
        }

        let throttle = (last_th.load(Ordering::Relaxed) as f32 + 100.0) / 200.0;
        let t = Telemetry {
            attitude: att,
            angular_rate: gyro,
            acceleration: acc,
            battery_voltage: voltage,
            battery_percent: battery_percent(voltage),
            armed,
            throttle,
            mode,
        };
        let _ = tx.send(t);

        tokio::time::sleep(Duration::from_millis(200)).await;
    }
}

/// 解析一行中的前三个浮点数（`roll:`/`gyro:`/`acc:` 行均为「标签 + 3 个数字」）。
fn parse_triplet(line: &str) -> Option<(f32, f32, f32)> {
    let mut nums = line.split_whitespace().filter_map(|t| t.parse::<f32>().ok());
    let x = nums.next()?;
    let y = nums.next()?;
    let z = nums.next()?;
    Some((x, y, z))
}

/// 解析 `ps` 输出：`roll: X pitch: Y yaw: Z`（单位：度 → 弧度）。
fn parse_ps(line: &str) -> Option<EulerAngles> {
    if !line.trim_start().starts_with("roll:") {
        return None;
    }
    let (roll, pitch, yaw) = parse_triplet(line)?;
    Some(EulerAngles::new(roll * DEG2RAD, pitch * DEG2RAD, yaw * DEG2RAD))
}

/// 解析 `imu` 输出的陀螺行：`gyro: gx gy gz`（rad/s）。
fn parse_imu_gyro(line: &str) -> Option<Vec3> {
    if !line.trim_start().starts_with("gyro:") {
        return None;
    }
    let (x, y, z) = parse_triplet(line)?;
    Some(Vec3::new(x, y, z))
}

/// 解析 `imu` 输出的加速度行：`acc: ax ay az`（m/s²）。
fn parse_imu_acc(line: &str) -> Option<Vec3> {
    if !line.trim_start().starts_with("acc:") {
        return None;
    }
    let (x, y, z) = parse_triplet(line)?;
    Some(Vec3::new(x, y, z))
}

/// 1S 锂电电压 → 电量百分比（3.0V ~ 4.2V 粗略映射）。
fn battery_percent(v: f32) -> f32 {
    ((v - 3.0) / (4.2 - 3.0)).clamp(0.0, 1.0)
}

async fn ws_handler(ws: WebSocketUpgrade, State(state): State<Arc<AppState>>) -> Response {
    ws.on_upgrade(move |socket| handle_socket(socket, state))
}

/// 单个 WebSocket 连接：上行转发指令到无人机，下行推送遥测。
async fn handle_socket(mut socket: WebSocket, state: Arc<AppState>) {
    let mut telemetry_rx = state.telemetry_tx.subscribe();

    loop {
        tokio::select! {
            // 浏览器 -> 服务：控制指令。
            msg = socket.recv() => {
                match msg {
                    Some(Ok(Message::Text(text))) => {
                        if let Ok(cmd) = serde_json::from_str::<ControlCommand>(text.as_str()) {
                            if let Err(e) = apply_command(&state, cmd).await {
                                eprintln!("指令下发失败: {e}");
                            }
                        }
                    }
                    Some(Ok(Message::Close(_))) | None => break,
                    _ => {}
                }
            }
            // 服务 -> 浏览器：遥测广播。
            res = telemetry_rx.recv() => {
                match res {
                    Ok(t) => {
                        if let Ok(json) = serde_json::to_string(&t) {
                            if socket.send(Message::Text(json.into())).await.is_err() {
                                break;
                            }
                        }
                    }
                    Err(broadcast::error::RecvError::Lagged(_)) => continue,
                    Err(broadcast::error::RecvError::Closed) => break,
                }
            }
        }
    }
}

async fn apply_command(state: &AppState, cmd: ControlCommand) -> Result<(), String> {
    match cmd {
        ControlCommand::Arm => state.drone.send_button(0).await,
        ControlCommand::Disarm => state.drone.send_button(1).await,
        ControlCommand::Estop => state.drone.send_button(2).await,
        ControlCommand::SetRc { th, r, p, y } => {
            state.last_th.store(th, Ordering::Relaxed);
            state.drone.send_rc(th, r, p, y).await
        }
    }
}
