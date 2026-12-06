//! 示例：控制无人机解锁、油门、姿态与上锁。
//!
//! **安全提示**：请务必先拆桨或在空旷安全环境运行本示例，
//! 并随时准备点击 `Ctrl+C` 或执行 `disarm` 上锁。
//!
//! 运行前将 `PORT` 改为实际串口号。
//!
//! ```text
//! cargo run --example control
//! ```

use drone_driver::Drone;
use std::thread::sleep;
use std::time::Duration;

const PORT: &str = "COM3";
const BAUD: u32 = 115200;

fn main() -> drone_driver::Result<()> {
    let mut drone = Drone::connect(PORT, BAUD)?;
    println!("连接成功，开始控制演示...\n");

    // 1. 解锁
    println!("[1] 解锁");
    drone.arm()?;
    sleep(Duration::from_millis(500));

    // 2. 缓加油门到 30%
    println!("[2] 缓加油门");
    for step in 1..=10 {
        let throttle = step as f32 / 10.0 * 0.3;
        drone.set_throttle(throttle)?;
        // 同时打印遥测反馈。
        if let Some(t) = drone.poll()? {
            println!("    油门 {:.0}% | 实际 {:.0}%", throttle * 100.0, t.throttle * 100.0);
        }
        sleep(Duration::from_millis(100));
    }

    // 3. 保持水平 + 维持油门
    println!("[3] 保持水平悬停");
    drone.set_attitude(0.0, 0.0, 0.0, 0.3)?;
    sleep(Duration::from_secs(2));

    // 4. 缓降油门并上锁
    println!("[4] 缓降油门");
    for step in (1..=10).rev() {
        let throttle = step as f32 / 10.0 * 0.3;
        drone.set_throttle(throttle)?;
        sleep(Duration::from_millis(100));
    }

    println!("[5] 上锁");
    drone.disarm()?;

    println!("控制演示完成。");
    Ok(())
}
