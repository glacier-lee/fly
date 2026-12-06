//! 示例：读取并打印实时遥测（姿态、电池等）。
//!
//! 运行前请确认：
//! 1. 已通过 CH340 串口连接飞控并安装串口驱动；
//! 2. 将下方 `PORT` 改为实际的串口号（设备管理器中查看）。
//!
//! ```text
//! cargo run --example telemetry
//! ```

use drone_driver::Drone;

const PORT: &str = "COM3";
const BAUD: u32 = 115200;

fn main() -> drone_driver::Result<()> {
    println!("正在打开串口 {PORT} @ {BAUD} ...");
    let mut drone = Drone::connect(PORT, BAUD)?;
    println!("连接成功，等待遥测数据...\n");

    loop {
        if let Some(t) = drone.poll()? {
            println!(
                "姿态 roll={:+7.2}° pitch={:+7.2}° yaw={:+7.2}° | \
                 角速度 ({:+.2},{:+.2},{:+.2}) | \
                 电池 {:.2}V ({:.0}%) | {}",
                t.attitude.roll.to_degrees(),
                t.attitude.pitch.to_degrees(),
                t.attitude.yaw.to_degrees(),
                t.angular_rate.x,
                t.angular_rate.y,
                t.angular_rate.z,
                t.battery_voltage,
                t.battery_percent * 100.0,
                if t.armed { "已解锁" } else { "已上锁" }
            );
        }
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
}
