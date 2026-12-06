//! 命令行接口，对应 cli.ino（doCommand / handleInput / pause / motd）。

use crate::board::{AUTO, MOTOR_FRONT_LEFT, MOTOR_FRONT_RIGHT, MOTOR_REAR_LEFT, MOTOR_REAR_RIGHT, RAW, STAB, ACRO};
use crate::math::Quaternion;
use crate::App;
use crate::Drone;

/// 命令帮助信息（对应 cli.ino 的 motd）。
const MOTD: &str =
"输入命令，然后回车:\n\
help - 帮助\n\
p - 显示所有参数\n\
p <name> - 显示指定参数\n\
p <name> <value> - 设置参数\n\
p MOT_PIN_FL 14 - 参数设置示例，前左电机引脚为14\n\
preset - 重置参数存储，设置参数后运行此命令\n\
mfr, mfl, mrr, mrl - 测试马达 (马达会全速运转，为了安全不要装桨叶！！！)\n\
ca - 校准陀螺仪加速度计\n\
ps - 显示pitch/roll/yaw姿态\n\
cr - 校准RC遥控器\n\
rc - 显示RC遥控数据\n\
wifi - 显示WiFi信息\n\
ap <ssid> <password> - 配置AP模式SSID和密码\n\
sta <ssid> <password> - 配置STA客户端模式\n\
raw/stab/acro/auto - 飞行模式设定\n\
arm - 解锁无人机\n\
disarm - 锁定无人机\n\
psq - 显示姿态四元数\n\
imu - 显示IMU数据\n\
time - 显示时间信息\n\
mot - 显示motor输出\n\
sys - 显示系统info信息\n\
log [dump] - 打印日志\n\
reboot - 重启无人机\n\
reset - 重置无人机\n";

/// 打印系统信息（对应 `sys` 命令；任务表/温度省略）。
fn print_system_info() {
    // esp_idf_sys 未导出 esp_chip_info()，直接输出目标芯片型号信息。
    crate::print!("Chip: ESP32 (双核, revision 0)\n");
    crate::print!("Free heap: {}\n", unsafe { esp_idf_sys::esp_get_free_heap_size() });
}

/// 执行单条命令，对应 doCommand()。
pub fn do_command(app: &mut App, drone: &mut Drone, str: &str, echo: bool) {
    // 拆分为 command / arg0 / arg1
    let mut tokens = str.trim().split_whitespace();
    let command = tokens.next().unwrap_or("").to_lowercase();
    let arg0 = tokens.next().unwrap_or("").to_string();
    let arg1 = tokens.next().unwrap_or("").to_string();

    if command.is_empty() {
        return;
    }

    if echo {
        crate::print!("> {}\n", str);
    }

    if command == "help" || command == "motd" {
        crate::print!("{}\n", MOTD);
    } else if command == "p" && arg0.is_empty() {
        crate::parameters::print_parameters(app);
    } else if command == "p" && !arg0.is_empty() && arg1.is_empty() {
        crate::print!("{} = {}\n", arg0, crate::parameters::get_parameter(app, &arg0).unwrap_or(f32::NAN));
    } else if command == "p" {
        let ok = crate::parameters::set_parameter(app, &arg0, arg1.parse::<f32>().unwrap_or(f32::NAN));
        if ok {
            crate::print!("{} = {}\n", arg0, crate::parameters::get_parameter(app, &arg0).unwrap_or(f32::NAN));
        } else {
            crate::print!("Parameter not found: {}\n", arg0);
        }
    } else if command == "preset" {
        crate::parameters::reset_parameters(&mut drone.nvs);
    } else if command == "time" {
        crate::print!("Time: {}\n", app.t);
        crate::print!("Loop rate: {:.0}\n", app.loop_rate);
        crate::print!("dt: {}\n", app.dt);
    } else if command == "ps" {
        let a = app.attitude.to_euler();
        crate::print!(
            "roll: {} pitch: {} yaw: {}\n",
            crate::util::degrees(a.x),
            crate::util::degrees(a.y),
            crate::util::degrees(a.z)
        );
    } else if command == "psq" {
        crate::print!(
            "qw: {} qx: {} qy: {} qz: {}\n",
            app.attitude.w, app.attitude.x, app.attitude.y, app.attitude.z
        );
    } else if command == "imu" {
        let _ = crate::imu::print_imu_info(&mut drone.imu, app);
        crate::imu::print_imu_calibration(app);
        crate::print!("landed: {}\n", app.landed as i32);
    } else if command == "arm" {
        app.armed = true;
    } else if command == "disarm" {
        app.armed = false;
    } else if command == "raw" {
        app.mode = RAW;
    } else if command == "stab" {
        app.mode = STAB;
    } else if command == "acro" {
        app.mode = ACRO;
    } else if command == "auto" {
        app.mode = AUTO;
    } else if command == "rc" {
        crate::print!("channels: ");
        for c in app.channels.iter() {
            crate::print!("{} ", c);
        }
        crate::print!(
            "\nroll: {} pitch: {} yaw: {} throttle: {} mode: {}\n",
            app.control_roll, app.control_pitch, app.control_yaw, app.control_throttle, app.control_mode
        );
        crate::print!("time: {:.1}\n", app.control_time);
        crate::print!("mode: {}\n", crate::control::get_mode_name(app.mode));
        crate::print!("armed: {}\n", app.armed as i32);
    } else if command == "wifi" {
        crate::wifi::print_wifi_info(app, &drone.wifi);
    } else if command == "ap" {
        crate::wifi::config_wifi(app, true, &arg0, &arg1, &mut drone.nvs);
    } else if command == "sta" {
        crate::wifi::config_wifi(app, false, &arg0, &arg1, &mut drone.nvs);
    } else if command == "mot" {
        crate::print!(
            "front-right {} front-left {} rear-right {} rear-left {}\n",
            app.motors[MOTOR_FRONT_RIGHT], app.motors[MOTOR_FRONT_LEFT],
            app.motors[MOTOR_REAR_RIGHT], app.motors[MOTOR_REAR_LEFT]
        );
    } else if command == "log" {
        crate::log::print_log_header();
        if arg0 == "dump" {
            crate::log::print_log_data(app);
        }
    } else if command == "cr" {
        drone.calibrate_rc(app);
    } else if command == "ca" {
        drone.calibrate_accel(app);
    } else if command == "mfr" {
        drone.test_motor(app, MOTOR_FRONT_RIGHT);
    } else if command == "mfl" {
        drone.test_motor(app, MOTOR_FRONT_LEFT);
    } else if command == "mrr" {
        drone.test_motor(app, MOTOR_REAR_RIGHT);
    } else if command == "mrl" {
        drone.test_motor(app, MOTOR_REAR_LEFT);
    } else if command == "sys" {
        print_system_info();
    } else if command == "reset" {
        app.attitude = Quaternion::identity();
        app.gyro_bias_filter.reset();
    } else if command == "reboot" {
        unsafe { esp_idf_sys::esp_restart() };
    } else {
        crate::print!("Invalid command: {}\n", command);
    }
}

/// 对应 handleInput()：每循环从统一命令队列（串口 + 网页控制台）取一条并执行。
pub fn handle_input(app: &mut App, drone: &mut Drone) {
    use std::sync::atomic::{AtomicBool, Ordering};
    static SHOW_MOTD: AtomicBool = AtomicBool::new(true);
    if SHOW_MOTD.swap(false, Ordering::Relaxed) {
        crate::print!("{}\n", MOTD);
    }

    let cmd = {
        let mut g = crate::state::SHARED.lock().unwrap();
        if g.console_cmd_queue.is_empty() {
            return;
        }
        g.console_cmd_queue.remove(0)
    };
    do_command(app, drone, &cmd, false);
}
