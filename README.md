# fly — 欣薇 Z1 V2.0 四轴无人机打通记录

对欣薇 `XW_Z1_V2.0` 空心杯四轴（ESP32）做二次开发的过程备份：包含 **Windows 网页控制服务**、**自定义串口协议 SDK** 与 **ESP-IDF Rust 自研固件**。

## 系统架构

```text
┌──────────────┐   WebSocket    ┌───────────────┐   HTTP    ┌────────────────────┐
│ 浏览器控制台  │ ◄────────────► │  web-control  │ ◄───────► │ 无人机 ESP32 固件   │
│ 摇杆 / 键盘   │ 127.0.0.1:12354│  Rust + axum  │  :8080    │ Web RC / 调试控制台 │
└──────────────┘                └───────────────┘           └────────────────────┘
```

- 浏览器与 `web-control` 之间通过 WebSocket 传输控制指令与遥测。
- `web-control` 与无人机之间走无人机 WiFi 热点内的 HTTP（出厂固件 Web RC 协议）。
- 遥测（姿态 / IMU / 电压）由服务端轮询后广播给所有网页客户端。

## 仓库结构

```text
fly/
├─ web-control/          # 上位机服务：axum + WebSocket + 静态网页
│  ├─ src/main.rs        # 启动自检、遥测轮询、控制转发
│  └─ static/index.html  # 控制台 UI：双虚拟摇杆 + 键盘 + 姿态仪
├─ drone-driver/         # 自定义串口二进制帧协议 Rust SDK
└─ firmware/
   └─ xw-drone/          # ESP-IDF Rust 固件：WiFi AP + Web RC + 姿态控制
```

## 硬件与环境

- 机型：欣薇 `XW_Z1_V2.0` 空心杯四轴
  - 主控 ESP32，姿态传感器 MPU6500（SPI）
  - 动力：4 × 8520 空心杯电机，AO3416 MOSFET 直接 PWM 调速（无外置 ESC 电调）
  - 供电：1S 锂电池
  - 无气压计 / GPS / 光流，仅支持姿态自稳与手动飞行
- 上位机：Windows 10/11，Rust 1.87（`x86_64-pc-windows-gnu`，WinLibs MinGW）
- 固件工具链：`espup` 安装的 `esp` 工具链（`xtensa-esp32-espidf`），`espflash` 烧录

## 快速开始（出厂固件 + 网页控制）

1. 无人机上电，电脑连接无人机热点 `XW_Drone_WiFi`（默认密码 `12345678`），本机获得 `192.168.4.x` 地址。
2. 构建并启动服务：

   ```powershell
   cd web-control
   cargo run                      # 默认连接 http://192.168.4.1:8080
   cargo run -- http://192.168.4.1:8080
   ```

3. 浏览器打开 <http://127.0.0.1:12354>。

服务启动时会先请求无人机 `/web_rc/status` 自检，连不上则直接退出；自检通过后自动上锁并把油门置于 10% 怠速。

## 操作说明

键盘（机头跟随视角）：

| 按键 | 功能 |
| --- | --- |
| ↑ / ↓ | 前进 / 后退（俯仰） |
| ← / → | 左移 / 右移（横滚） |
| 1 / 3 | 左偏航 / 右偏航 |
| 空格 | 未解锁时：油门归零 → 解锁 → 抬到 10% 怠速；解锁后每按一次目标油门 +5%，按住上升、松开缓降 |

页面同时提供双虚拟摇杆：左摇杆控制油门 / 偏航，右摇杆控制俯仰 / 横滚。

## 通信接口（出厂固件 Web RC）

| 接口 | 说明 |
| --- | --- |
| `POST /web_rc` | 摇杆 `{t:1,th,r,p,y}` 或按钮 `{t:2,b,s}`，数值范围 ±100 |
| `POST /web_rc/heartbeat` | 心跳，返回解锁状态 / 飞行模式 |
| `GET /web_rc/status` | 电池电压等状态 |
| 调试控制台 `ps` / `imu` | 姿态角 / IMU 原始数据，用于遥测 |

按钮编号：`0` 解锁、`1` 上锁、`2` 急停、`6/7/8` 切换飞行模式。

## 自研固件（firmware/xw-drone）

ESP-IDF Rust 实现，包含 WiFi AP/STA、Web RC、姿态串级控制、MAVLink、NVS 参数、串口 CLI、电池采样与 LED。

```powershell
cd firmware/xw-drone
cargo build --release
espflash flash --monitor
```

关键配置：

- `.cargo/config.toml` 将 `target-dir` 固定为 `C:/fw/t`，规避 `esp-idf-sys` 的路径长度检查。
- `sdkconfig.defaults`：4MB Flash、单应用大分区、主任务栈 64KB、1000Hz tick，并关闭 brownout 以适配电机大电流。

## 踩坑记录

1. **出厂固件不支持自定义串口协议**：最初按 `drone-driver` 的串口帧协议通过 CH340 直连，飞控不响应；最终改用出厂 WiFi Web RC（HTTP）完成控制与遥测。
2. **解锁条件**：飞控要求油门处于最低位 `th=-100` 才允许解锁，必须先归零油门再发解锁，确认成功后才能抬到 10% 怠速。
3. **遥测轮询频率**：50ms 轮询会让 ESP32 控制台命令队列堆积、响应延迟剧烈波动；调整为 200ms（约 3Hz）后稳定。
4. **供电**：Type-C 数据线供电电流不足会导致飞控卡死，改用 1S 锂电池供电。
5. **Brownout**：电机启动大电流会触发欠压复位，固件关闭 brownout 检测。
6. **Rust 工具链**：`ignore 0.4.30` 使用了 Rust 1.88 才稳定的 let-chains，在 Rust 1.87 下编译失败，固定为 `0.4.29`。
7. **MAVLink 依赖**：`mavlink` crate 默认开启 `transport-direct-serial`，会引入无法在 ESP-IDF 目标编译的 `serialport` / `nix` 依赖；改为 `default-features = false`，仅启用 `std`、`dialect-common`、`mav2-message-extensions`。
8. **构建路径**：`esp-idf-sys` 对工程路径长度敏感，构建产物需输出到短路径。

## 已知限制

- 无气压计，无法定高；空格控制为固定油门，不是闭环定高。
- 无 GPS / 光流，无法定点悬停或自主导航。
- 遥测约 3Hz，适合监视姿态与电压，不适合高频波形分析。
- 仅在无人机热点局域网内可用。

## 安全提示

- 首次通电或修改固件后，请拆桨测试电机转向与解锁逻辑。
- 关注 1S 电池电压，避免过放；飞行前确认场地安全。
