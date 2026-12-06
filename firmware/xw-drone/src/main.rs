//! XW-Drone 飞控固件（Rust 重写）——主入口。
//! 对应出厂固件 XW-Drone.ino 的全局变量、setup()、loop()。

#![allow(dead_code)]

pub mod battery;
pub mod board;
pub mod cli;
pub mod control;
pub mod estimate;
pub mod imu;
pub mod led;
pub mod log;
pub mod math;
pub mod mavlink;
pub mod motors;
pub mod parameters;
pub mod rc;
pub mod safety;
pub mod state;
pub mod time;
pub mod util;
pub mod web_rc;
pub mod wifi;

use std::io::BufRead;
use std::net::UdpSocket;
use std::thread;

use esp_idf_hal::gpio::{AnyInputPin, AnyOutputPin};
use esp_idf_hal::peripherals::Peripherals;
use esp_idf_hal::spi::{SpiConfig, SpiDeviceDriver, SpiDriver, SpiDriverConfig};
use esp_idf_hal::uart::config::{Config as UartConfig, DataBits, StopBits};
use esp_idf_hal::uart::UartDriver;
use esp_idf_hal::units::Hertz;
use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::nvs::{EspDefaultNvsPartition, EspNvs};

use board::*;
use math::*;

// ---------------------------------------------------------------------------
// print!/println! 宏：重定向到 util::print_to，同时转发到网页控制台 / MAVLink。
// ---------------------------------------------------------------------------

#[macro_export]
macro_rules! print {
    ($($arg:tt)*) => {
        $crate::util::print_to(&::std::format!($($arg)*))
    };
}

#[macro_export]
macro_rules! println {
    () => { $crate::print!("\n") };
    ($($arg:tt)*) => { $crate::print!("{}\n", ::std::format!($($arg)*)) };
}

// ---------------------------------------------------------------------------
// 全局飞行状态与参数（对应 XW-Drone.ino 的全局变量）。
// 体积较大（含 56KB 日志缓冲），必须在堆上分配（见 main() 的 Box::leak）。
// ---------------------------------------------------------------------------

pub struct App {
    // 时间
    pub t: f32,
    pub dt: f32,
    pub loop_rate: f32,
    pub loop_rate_count: u32,
    pub loop_window_start: f32,
    pub now_ms: u64,
    // 控制输入（归一化）
    pub control_roll: f32,
    pub control_pitch: f32,
    pub control_yaw: f32,
    pub control_throttle: f32,
    pub control_mode: f32,
    pub control_time: f32,
    // 传感器 / 姿态
    pub gyro: Vector,
    pub acc: Vector,
    pub rates: Vector,
    pub attitude: Quaternion,
    pub attitude_target: Quaternion,
    pub rates_target: Vector,
    pub rates_extra: Vector,
    pub torque_target: Vector,
    pub landed: bool,
    // 飞行模式
    pub mode: i32,
    pub armed: bool,
    pub flight_modes: [i32; 3],
    // 级联 PID
    pub roll_rate_pid: Pid,
    pub pitch_rate_pid: Pid,
    pub yaw_rate_pid: Pid,
    pub roll_pid: Pid,
    pub pitch_pid: Pid,
    pub yaw_pid: Pid,
    pub max_rate: Vector,
    pub tilt_max: f32,
    // 电机
    pub motors: [f32; 4],
    pub motor_pins: [i32; 4],
    pub pwm_frequency: i32,
    pub pwm_resolution: i32,
    pub pwm_stop: i32,
    pub pwm_min: i32,
    pub pwm_max: i32,
    pub mot_thr_min: f32,
    pub mot_thr_max: f32,
    // RC
    pub rc_rx_pin: i32,
    pub channels: [u16; 16],
    pub channel_zero: [f32; 16],
    pub channel_max: [f32; 16],
    pub roll_channel: f32,
    pub pitch_channel: f32,
    pub throttle_channel: f32,
    pub yaw_channel: f32,
    pub mode_channel: f32,
    // IMU
    pub imu_rotation: Vector,
    pub acc_bias: Vector,
    pub acc_scale: Vector,
    pub gyro_bias: Vector,
    pub gyro_bias_filter: LowPassFilter<Vector>,
    pub rates_filter: LowPassFilter<Vector>,
    pub acc_weight: f32,
    pub landed_delay: Delay,
    // 电池
    pub battery_voltage: f32,
    // 安全
    pub rc_loss_timeout: f32,
    pub descend_time: f32,
    pub failsafe_roll: f32,
    pub failsafe_pitch: f32,
    pub failsafe_yaw: f32,
    pub failsafe_throttle: f32,
    pub is_inverted: bool,
    pub inverted_start_time: f32,
    pub l3_latched: bool,
    pub low_since: f32,
    pub l3_last_notify: f32,
    pub arm_warn_notified: bool,
    // Web RC
    pub use_web_rc: bool,
    pub web_rc_enabled: bool,
    pub web_rc_buttons: u16,
    pub last_web_rc_buttons: u16,
    pub last_armed_state: bool,
    pub last_mode: i32,
    pub web_rc_last_update_ms: u64,
    // WiFi / UDP
    pub wifi_mode: i32,
    pub udp_local_port: i32,
    pub udp_remote_port: i32,
    pub udp_remote_ip: [u8; 4],
    pub mavlink_connected: bool,
    // MAVLink
    pub mavlink_sys_id: i32,
    pub telemetry_slow: Rate,
    pub telemetry_fast: Rate,
    // 日志
    pub log_period: Rate,
    pub log_buffer: [[f32; log::LOG_COLUMNS]; log::LOG_SIZE],
    pub log_pointer: usize,
    // 推力目标（用于电池分级与飞行判定）
    pub thrust_target: f32,
}

impl App {
    pub fn new() -> Self {
        let (roll_rate_pid, pitch_rate_pid, yaw_rate_pid, roll_pid, pitch_pid, yaw_pid) =
            control::default_pids();
        App {
            t: f32::NAN,
            dt: 0.0,
            loop_rate: 0.0,
            loop_rate_count: 0,
            loop_window_start: 0.0,
            now_ms: 0,
            control_roll: f32::NAN,
            control_pitch: f32::NAN,
            control_yaw: f32::NAN,
            control_throttle: f32::NAN,
            control_mode: f32::NAN,
            control_time: 0.0,
            gyro: Vector::zero(),
            acc: Vector::zero(),
            rates: Vector::zero(),
            attitude: Quaternion::identity(),
            attitude_target: Quaternion::identity(),
            rates_target: Vector::zero(),
            rates_extra: Vector::zero(),
            torque_target: Vector::zero(),
            landed: false,
            mode: STAB,
            armed: false,
            flight_modes: [STAB; 3],
            roll_rate_pid,
            pitch_rate_pid,
            yaw_rate_pid,
            roll_pid,
            pitch_pid,
            yaw_pid,
            max_rate: Vector::new(util::radians(360.0), util::radians(360.0), util::radians(300.0)),
            tilt_max: util::radians(30.0),
            motors: [0.0; 4],
            motor_pins: MOTOR_PINS,
            pwm_frequency: PWM_FREQUENCY as i32,
            pwm_resolution: PWM_RESOLUTION as i32,
            pwm_stop: 0,
            pwm_min: 0,
            pwm_max: -1,
            mot_thr_min: 0.10,
            mot_thr_max: 1.0,
            rc_rx_pin: RC_RX_PIN,
            channels: [0; 16],
            channel_zero: [0.0; 16],
            channel_max: [0.0; 16],
            roll_channel: f32::NAN,
            pitch_channel: f32::NAN,
            throttle_channel: f32::NAN,
            yaw_channel: f32::NAN,
            mode_channel: f32::NAN,
            imu_rotation: Vector::new(0.0, 0.0, -PI / 2.0),
            acc_bias: Vector::zero(),
            acc_scale: Vector::new(1.0, 1.0, 1.0),
            gyro_bias: Vector::zero(),
            gyro_bias_filter: LowPassFilter::new(0.001),
            rates_filter: LowPassFilter::new(0.2),
            acc_weight: 0.003,
            landed_delay: Delay::new(2.0),
            battery_voltage: 0.0,
            rc_loss_timeout: 1.0,
            descend_time: 10.0,
            failsafe_roll: 0.0,
            failsafe_pitch: 0.0,
            failsafe_yaw: 0.0,
            failsafe_throttle: 0.0,
            is_inverted: false,
            inverted_start_time: 0.0,
            l3_latched: false,
            low_since: 0.0,
            l3_last_notify: 0.0,
            arm_warn_notified: false,
            use_web_rc: false,
            web_rc_enabled: false,
            web_rc_buttons: 0,
            last_web_rc_buttons: 0,
            last_armed_state: false,
            last_mode: STAB,
            web_rc_last_update_ms: 0,
            wifi_mode: wifi::W_AP,
            udp_local_port: 14550,
            udp_remote_port: 14550,
            udp_remote_ip: [255, 255, 255, 255],
            mavlink_connected: false,
            mavlink_sys_id: 1,
            telemetry_slow: Rate::new(2.0),
            telemetry_fast: Rate::new(10.0),
            log_period: Rate::new(log::LOG_RATE),
            log_buffer: [[0.0; log::LOG_COLUMNS]; log::LOG_SIZE],
            log_pointer: 0,
            thrust_target: 0.0,
        }
    }
}

// ---------------------------------------------------------------------------
// 硬件句柄集合（对应 XW-Drone.ino 中的硬件对象）。
// ---------------------------------------------------------------------------

pub struct Drone<'d> {
    pub motors: motors::Motors<'d>,
    pub imu: imu::Mpu9250<SpiDeviceDriver<'d, SpiDriver<'d>>>,
    pub battery: battery::Battery<'d>,
    pub led: led::Led<'d>,
    pub sbus: Option<rc::Sbus<'d>>,
    pub udp: UdpSocket,
    pub nvs: parameters::Nvs,
    pub wifi: wifi::WifiHandle,
    pub last_battery_check: f32,
}

/// RC 校准过程中待识别的通道（用枚举避免同时可变借用 App 多个字段）。
enum RcChannel {
    None,
    Throttle,
    Yaw,
    Pitch,
    Roll,
    Mode,
}

impl<'d> Drone<'d> {
    /// 对应 pause()：保持主循环（处理 CLI / MAVLink / Web RC）等待一段时间。
    pub fn pause(&mut self, app: &mut App, duration: f32) {
        let start = app.t;
        while app.t - start < duration {
            time::step(app, unsafe { esp_idf_sys::esp_timer_get_time() });
            cli::handle_input(app, self);
            self.process_mavlink(app);
            web_rc::read_web_rc(app);
            thread::sleep(std::time::Duration::from_millis(50));
        }
    }

    /// 对应 processMavlink()。
    pub fn process_mavlink(&mut self, app: &mut App) {
        mavlink::send_mavlink(app, &self.udp);
        let cmds = mavlink::receive_mavlink(app, &self.udp);
        for cmd in cmds {
            cli::do_command(app, self, &cmd, true);
        }
    }

    /// 对应 updateBatteryVoltage()：每 0.5 秒采样一次电池电压。
    pub fn update_battery_voltage(&mut self, app: &mut App) {
        if app.t - self.last_battery_check >= 0.5 {
            self.last_battery_check = app.t;
            if let Ok(v) = self.battery.read_voltage() {
                app.battery_voltage = v;
            }
        }
    }

    /// 对应 updateLED()。
    pub fn update_led(&mut self, app: &App) {
        let now = unsafe { esp_idf_sys::esp_timer_get_time() } as u64;
        if !app.armed {
            if battery_alert_active(app) {
                let _ = self.led.set(now / BLINK_FAST_PERIOD_US % 2 == 0);
            } else {
                let _ = self.led.set(false);
            }
            return;
        }
        if led_alert_active(app) {
            let _ = self.led.set(now / BLINK_FAST_PERIOD_US % 2 == 0);
        } else {
            let _ = self.led.set(now / BLINK_PERIOD_US % 2 == 0);
        }
    }

    /// 对应 syncParameters()。
    pub fn sync_parameters(&mut self, app: &App) {
        parameters::sync_parameters(app, &mut self.nvs);
    }

    /// 对应 testMotor()：让某个电机全速运转 3 秒（危险，勿装桨）。
    pub fn test_motor(&mut self, app: &mut App, n: usize) {
        app.motors[n] = 1.0;
        thread::sleep(std::time::Duration::from_millis(50));
        let _ = self.motors.send(app);
        self.pause(app, 3.0);
        app.motors[n] = 0.0;
        let _ = self.motors.send(app);
    }

    /// 对应 calibrateAccel()：6 姿态加速度计校准。
    pub fn calibrate_accel(&mut self, app: &mut App) {
        crate::print!("校准陀螺仪加速计 Calibrating accelerometer\n");
        let _ = self.imu.set_accel_range_2g();

        crate::print!("1/6 水平放置：机头朝前（正常飞行方向），底部朝下水平放置在平坦表面，确保完全水平无倾斜。保持不动，8秒后开始校准；\n");
        self.pause(app, 8.0);
        let _ = imu::calibrate_accel_once(&mut self.imu, app);
        crate::print!("水平校准完成。请继续。\n");
        self.pause(app, 1.0);

        crate::print!("2/6 机头朝上：保持机头朝前,将机头指向天空，尾部朝下并接触支撑面，与地面垂直。保持不动，8秒后开始校准；\n");
        self.pause(app, 8.0);
        let _ = imu::calibrate_accel_once(&mut self.imu, app);
        crate::print!("机头向上校准完成。请继续。\n");
        self.pause(app, 1.0);

        crate::print!("3/6 机头朝下：保持机头朝前,将机头指向地面并接触支撑面，尾部朝上，与地面垂直。保持不动，8秒后开始校准；\n");
        self.pause(app, 8.0);
        let _ = imu::calibrate_accel_once(&mut self.imu, app);
        crate::print!("机头向下校准完成。请继续。\n");
        self.pause(app, 1.0);

        crate::print!("4/6 右侧朝下：保持机头朝前,将飞行器右侧朝下并接触支撑面，左侧机臂朝上，与地面垂直。保持不动，8秒后开始校准；\n");
        self.pause(app, 8.0);
        let _ = imu::calibrate_accel_once(&mut self.imu, app);
        crate::print!("右侧向下校准完成。请继续。\n");
        self.pause(app, 1.0);

        crate::print!("5/6 左侧朝下：保持机头朝前,将飞行器左侧朝下并接触支撑面，右侧机臂朝上，与地面垂直。保持不动，8秒后开始校准；\n");
        self.pause(app, 8.0);
        let _ = imu::calibrate_accel_once(&mut self.imu, app);
        crate::print!("左侧向下校准完成。请继续。\n");
        self.pause(app, 1.0);

        crate::print!("6/6 倒置放置：保持机头朝前,将飞行器完全翻转，顶部朝下、底部朝上，整体呈水平倒置状态。保持不动，8秒后开始校准；\n");
        self.pause(app, 8.0);
        let _ = imu::calibrate_accel_once(&mut self.imu, app);

        imu::print_imu_calibration(app);
        crate::print!("✓全部校准完成！将机身放正，执行ps命令查看校准结果。\n");
        let _ = self.imu.configure();
    }

    /// 对应 calibrateRC()：8 步 RC 通道识别与量程校准。
    pub fn calibrate_rc(&mut self, app: &mut App) {
        let mut zero = [0u16; 16];
        let mut center = [0u16; 16];
        let mut max = [0u16; 16];

        crate::print!("1/8 校准遥控,所有摇杆归中位置[3秒]\n");
        self.pause(app, 8.0);

        let zero_in = zero;
        self.calibrate_rc_channel(app, RcChannel::None, &zero_in, &mut zero, "2/8 左摇杆:向下,右摇杆:居中[3秒]\n");
        let center_in = center;
        self.calibrate_rc_channel(app, RcChannel::None, &center_in, &mut center, "3/8 左摇杆:居中,右摇杆:居中[3秒]\n");
        self.calibrate_rc_channel(app, RcChannel::Throttle, &zero, &mut max, "4/8 左摇杆:向上推到底,右摇杆:居中[3秒]\n");
        self.calibrate_rc_channel(app, RcChannel::Yaw, &center, &mut max, "5/8 左摇杆:向右推到底,右摇杆:居中[3秒]\n");
        self.calibrate_rc_channel(app, RcChannel::Pitch, &zero, &mut max, "6/8 左摇杆:向下,右摇杆:向上推到底[3秒]\n");
        self.calibrate_rc_channel(app, RcChannel::Roll, &zero, &mut max, "7/8 左摇杆:向下,右摇杆:向右推到底[3秒]\n");
        self.calibrate_rc_channel(app, RcChannel::Mode, &zero, &mut max, "8/8 左摇杆:向下,模式开关:拨到最高档[3秒]\n");

        rc::print_rc_calibration(app);
    }

    /// 对应 calibrateRCChannel()：读 30 次 RC，识别变化最大的通道并记录量程。
    fn calibrate_rc_channel(
        &mut self,
        app: &mut App,
        channel: RcChannel,
        input: &[u16; 16],
        output: &mut [u16; 16],
        msg: &str,
    ) {
        crate::print!("{}", msg);
        self.pause(app, 8.0);
        for _ in 0..30 {
            if let Some(sbus) = self.sbus.as_mut() {
                rc::read_rc(sbus, app);
            }
        }
        *output = app.channels;

        if let RcChannel::None = channel {
            return;
        }

        let mut ch = -1i32;
        let mut diff = 0i32;
        for i in 0..16 {
            let d = (output[i] as i32 - input[i] as i32).abs();
            if d > diff {
                ch = i as i32;
                diff = d;
            }
        }

        if ch >= 0 && diff > 10 {
            let ci = ch as usize;
            match channel {
                RcChannel::Throttle => app.throttle_channel = ch as f32,
                RcChannel::Yaw => app.yaw_channel = ch as f32,
                RcChannel::Pitch => app.pitch_channel = ch as f32,
                RcChannel::Roll => app.roll_channel = ch as f32,
                RcChannel::Mode => app.mode_channel = ch as f32,
                RcChannel::None => {}
            }
            app.channel_zero[ci] = input[ci] as f32;
            app.channel_max[ci] = output[ci] as f32;
        } else {
            match channel {
                RcChannel::Throttle => app.throttle_channel = f32::NAN,
                RcChannel::Yaw => app.yaw_channel = f32::NAN,
                RcChannel::Pitch => app.pitch_channel = f32::NAN,
                RcChannel::Roll => app.roll_channel = f32::NAN,
                RcChannel::Mode => app.mode_channel = f32::NAN,
                RcChannel::None => {}
            }
        }
    }
}

// ---------------------------------------------------------------------------
// LED 告警判定（对应 led.ino 的 batteryAlertActive / ledAlertActive）。
// ---------------------------------------------------------------------------

fn battery_alert_active(app: &App) -> bool {
    if app.battery_voltage <= VBAT_ABSENT_THRESHOLD {
        return false;
    }
    let flying = app.armed && app.thrust_target >= BATTERY_FLYING_THRUST_MIN;
    if flying {
        app.battery_voltage < VBAT_LOW_THRESHOLD
    } else {
        app.battery_voltage < VBAT_WARN_THRESHOLD
    }
}

fn led_alert_active(app: &App) -> bool {
    if app.is_inverted {
        return true;
    }
    if app.control_time != 0.0 && app.armed && (app.t - app.control_time > app.rc_loss_timeout) {
        return true;
    }
    battery_alert_active(app)
}

// ---------------------------------------------------------------------------
// 工具函数
// ---------------------------------------------------------------------------

/// 启动独立线程读取串口（stdin）命令，推入统一命令队列。
fn spawn_console_stdin() {
    let _ = thread::Builder::new()
        .name("console_stdin".into())
        .stack_size(8 * 1024)
        .spawn(|| {
            let stdin = std::io::stdin();
            for line in stdin.lock().lines() {
                if let Ok(line) = line {
                    let line = line.trim().to_string();
                    if line.is_empty() {
                        continue;
                    }
                    let mut g = state::SHARED.lock().unwrap();
                    if g.console_cmd_queue.len() < 4 {
                        g.console_cmd_queue.push(line);
                    }
                }
            }
        });
}

// ---------------------------------------------------------------------------
// 主入口：setup + loop
// ---------------------------------------------------------------------------

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();

    // App 较大（含 56KB 日志缓冲），分配到堆上避免主任务栈溢出。
    let app: &'static mut App = Box::leak(Box::new(App::new()));

    crate::print!("程序初始化！\n");

    let peripherals = Peripherals::take()?;

    // setupParameters()：从 NVS 载入参数
    let nvs_partition = EspDefaultNvsPartition::take()?;
    let nvs: parameters::Nvs = EspNvs::new(nvs_partition.clone(), "storage", true)?;
    parameters::load_parameters(app, &nvs);

    // setupLED()
    let led = led::Led::new(peripherals.pins.gpio2.degrade_output())?;

    // setupMotors()
    let motors = motors::Motors::new(peripherals.ledc, [
        peripherals.pins.gpio12.degrade_output(),
        peripherals.pins.gpio13.degrade_output(),
        peripherals.pins.gpio15.degrade_output(),
        peripherals.pins.gpio14.degrade_output(),
    ])?;

    // setLED(true)
    let mut led = led;
    let _ = led.set(true);

    // setupWiFi()
    let sys_loop = EspSystemEventLoop::take()?;
    let wifi = wifi::setup_wifi(app, &nvs, nvs_partition, peripherals.modem, sys_loop)?;
    let udp = wifi::setup_udp(app.udp_local_port as u16)?;

    // setupWebRC()
    web_rc::setup_web_rc();

    // setupIMU()
    let spi = SpiDriver::new(
        peripherals.spi2,
        peripherals.pins.gpio18, // sck
        peripherals.pins.gpio23, // sdo (mosi)
        Some(peripherals.pins.gpio19), // sdi (miso)
        &SpiDriverConfig::new(),
    )?;
    let spi_dev = SpiDeviceDriver::new(spi, Some(peripherals.pins.gpio5), &SpiConfig::new())?;
    let imu = imu::Mpu9250::new(spi_dev)?;

    // setupRC()
    let sbus = if app.rc_rx_pin >= 0 {
        let uart = UartDriver::new(
            peripherals.uart2,
            peripherals.pins.gpio17, // tx
            peripherals.pins.gpio16, // rx
            None::<AnyInputPin<'static>>,
            None::<AnyOutputPin<'static>>,
            &UartConfig::new()
                .baudrate(Hertz(100_000))
                .data_bits(DataBits::DataBits8)
                .parity_even()
                .stop_bits(StopBits::STOP2),
        )?;
        // SBUS 信号为反相电平，需要使能 RX 反相
        unsafe {
            esp_idf_sys::uart_set_line_inverse(esp_idf_sys::uart_port_t_UART_NUM_2, 0x4);
        }
        Some(rc::Sbus::new(uart))
    } else {
        None
    };

    // setupBattery()
    let battery = battery::Battery::new(peripherals.adc1, peripherals.pins.gpio36)?;

    // setLED(false)
    let _ = led.set(false);

    let mut drone = Drone {
        motors,
        imu,
        battery,
        led,
        sbus,
        udp,
        nvs,
        wifi,
        last_battery_check: 0.0,
    };

    crate::print!("初始化完成！\n");
    crate::print!("Web RC地址: http://192.168.4.1:8080\n");

    // 串口命令输入线程
    spawn_console_stdin();

    // 主循环（对应 loop() 顺序）
    loop {
        let now_us = unsafe { esp_idf_sys::esp_timer_get_time() };
        app.now_ms = (now_us / 1000) as u64;

        let _ = imu::read_imu(&mut drone.imu, app);
        time::step(app, now_us);
        if let Some(sbus) = drone.sbus.as_mut() {
            rc::read_rc(sbus, app);
        }
        web_rc::read_web_rc(app);
        estimate::estimate(app);
        drone.update_battery_voltage(app);
        control::control(app);
        let _ = drone.motors.send(app);
        cli::handle_input(app, &mut drone);
        drone.process_mavlink(app);
        log::log_data(app);
        drone.sync_parameters(app);
        drone.update_led(app);
    }
}
