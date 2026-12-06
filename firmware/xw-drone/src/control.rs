//! 飞行控制：输入解释、级联 PID、X 型混控，对应 control.ino。

use crate::board::{ARM_THROTTLE_LIMIT, RAW, STAB, ACRO, AUTO};
use crate::math::{constrain, mapf, wrap_angle, Pid, Quaternion, Vector};
use crate::App;

/// 角速率环（内环）PID 参数（control.ino 精确值）。
const ROLLRATE_P: f32 = 0.06;
const ROLLRATE_I: f32 = 0.2;
const ROLLRATE_D: f32 = 0.002;
const ROLLRATE_I_LIM: f32 = 0.35;
const PITCHRATE_P: f32 = 0.05;
const PITCHRATE_I: f32 = 0.2;
const PITCHRATE_D: f32 = 0.001;
const PITCHRATE_I_LIM: f32 = 0.35;
const YAWRATE_P: f32 = 0.3;
const YAWRATE_I: f32 = 0.01;
const YAWRATE_D: f32 = 0.01;
const YAWRATE_I_LIM: f32 = 0.3;
/// 角度环（外环）PID 参数。
const ROLL_P: f32 = 7.0;
const ROLL_I: f32 = 0.0;
const ROLL_D: f32 = 0.0;
const PITCH_P: f32 = 7.0;
const PITCH_I: f32 = 0.0;
const PITCH_D: f32 = 0.0;
const YAW_P: f32 = 3.0;
/// 限值。
const PITCHRATE_MAX: f32 = 360.0; // 度，调用处转弧度
const ROLLRATE_MAX: f32 = 360.0;
const YAWRATE_MAX: f32 = 300.0;
const TILT_MAX: f32 = 30.0; // 度

/// 构造一个 PID（角度/角速率环共用），对应 C++ 的 PID 构造函数。
pub fn new_rate_pid(p: f32, i: f32, d: f32, windup: f32) -> Pid {
    Pid::new(p, i, d, windup, crate::board::RATES_D_LPF_ALPHA, 0.1)
}

/// 角度环 PID（无积分/微分，dAlpha 默认 1，dtMax 默认 0.1）。
pub fn new_angle_pid(p: f32, i: f32, d: f32) -> Pid {
    Pid::new(p, i, d, 0.0, 1.0, 0.1)
}

/// 构造与出厂固件完全一致的 6 个 PID，返回顺序：
/// (roll_rate, pitch_rate, yaw_rate, roll, pitch, yaw)。
///
/// 注意：`yawRatePID` 在出厂固件中用 3 参数构造（`PID(p,i,d)`），
/// 其 windup 取 pid.h 默认值 0（`YAWRATE_I_LIM` 虽被定义但从未使用）。
pub fn default_pids() -> (Pid, Pid, Pid, Pid, Pid, Pid) {
    (
        new_rate_pid(ROLLRATE_P, ROLLRATE_I, ROLLRATE_D, ROLLRATE_I_LIM),
        new_rate_pid(PITCHRATE_P, PITCHRATE_I, PITCHRATE_D, PITCHRATE_I_LIM),
        new_rate_pid(YAWRATE_P, YAWRATE_I, YAWRATE_D, 0.0),
        new_angle_pid(ROLL_P, ROLL_I, ROLL_D),
        new_angle_pid(PITCH_P, PITCH_I, PITCH_D),
        new_angle_pid(YAW_P, 0.0, 0.0),
    )
}

/// 对应 control()：完整的每周期控制流程。
pub fn control(app: &mut App) {
    interpret_controls(app);
    interpret_web_rc(app);
    crate::safety::failsafe(app);
    control_attitude(app);
    control_rates(app);
    control_torque(app);
}

/// 对应 interpretControls()：解析摇杆/模式开关输入。
pub fn interpret_controls(app: &mut App) {
    if app.control_mode < 0.25 {
        app.mode = app.flight_modes[0];
    } else if app.control_mode <= 0.75 {
        app.mode = app.flight_modes[1];
    } else {
        app.mode = app.flight_modes[2];
    }

    if app.mode == AUTO {
        return; // AUTO 模式下飞行员输入无效
    }

    // SBUS 手势解锁仅在 Web RC 未活跃时生效
    if !app.use_web_rc {
        if app.control_throttle < 0.05 && app.control_yaw > 0.95 {
            // arm gesture
            if app.battery_voltage > crate::board::VBAT_ABSENT_THRESHOLD
                && app.battery_voltage < crate::board::VBAT_WARN_THRESHOLD
            {
                // L1 及以下：禁止解锁，状态变化时提示一次
                if !app.arm_warn_notified {
                    crate::print!("电量低({:.2}V)，禁止解锁\n", app.battery_voltage);
                    crate::state::set_web_rc_warn(&format!(
                        "电量低({:.2}V) 禁止解锁",
                        app.battery_voltage
                    ));
                    app.arm_warn_notified = true;
                }
            } else {
                app.armed = true;
                app.arm_warn_notified = false; // 换新电池后重置
            }
        }
        if app.control_throttle < 0.05 && app.control_yaw < -0.95 {
            app.armed = false; // disarm gesture
        }
    }

    if app.control_yaw.abs() < 0.1 {
        app.control_yaw = 0.0; // yaw 死区
    }

    if app.control_throttle < 0.05 {
        app.thrust_target = 0.0; // 底部死区 → 怠速，PID 不运行
    } else {
        app.thrust_target = mapf(app.control_throttle, 0.05, 1.0, app.mot_thr_min, app.mot_thr_max);
    }

    if app.mode == STAB {
        let mut yaw_target = app.attitude_target.get_yaw();
        if !app.armed || !yaw_target.is_finite() || app.control_yaw != 0.0 {
            yaw_target = app.attitude.get_yaw(); // 复位偏航目标
        }
        app.attitude_target = Quaternion::from_euler(&Vector::new(
            app.control_roll * app.tilt_max,
            app.control_pitch * app.tilt_max,
            yaw_target,
        ));
        app.rates_extra = Vector::new(0.0, 0.0, -app.control_yaw * app.max_rate.z);
    }

    if app.mode == ACRO {
        app.attitude_target.invalidate(); // 跳过姿态环
        app.rates_target.x = app.control_roll * app.max_rate.x;
        app.rates_target.y = app.control_pitch * app.max_rate.y;
        app.rates_target.z = -app.control_yaw * app.max_rate.z;
    }

    if app.mode == RAW {
        // 直接力矩控制
        app.attitude_target.invalidate();
        app.rates_target.invalidate();
        app.torque_target = Vector::new(app.control_roll, app.control_pitch, -app.control_yaw) * 0.1;
    }
}

/// 对应 interpretWebRC()：处理 Web RC 的按钮（ARM/DISARM/模式切换，上升沿）。
pub fn interpret_web_rc(app: &mut App) {
    if !app.use_web_rc {
        return;
    }

    let rising_edge = app.web_rc_buttons & !app.last_web_rc_buttons;
    app.last_web_rc_buttons = app.web_rc_buttons;

    // 解锁/上锁状态变化日志
    if app.armed != app.last_armed_state {
        crate::print!("{}\n", if app.armed { "Web RC: 已解锁" } else { "Web RC: 已上锁" });
        app.last_armed_state = app.armed;
    }

    // 按钮 0：解锁（上升沿）
    if rising_edge & 0x0001 != 0 {
        if app.control_throttle < ARM_THROTTLE_LIMIT {
            app.armed = true;
        } else {
            crate::state::set_web_rc_warn("油门过高，无法解锁");
        }
    }

    // 按钮 1：上锁（上升沿）
    if rising_edge & 0x0002 != 0 {
        app.armed = false;
    }

    // 按钮 2：急停（上升沿）
    if rising_edge & 0x0004 != 0 {
        app.armed = false;
        app.thrust_target = 0.0;
    }

    // 按钮 6：STAB 模式（上升沿）
    if rising_edge & 0x0040 != 0 {
        app.mode = STAB;
    }

    // 按钮 7：ACRO 模式（上升沿）
    if rising_edge & 0x0080 != 0 {
        app.mode = ACRO;
    }

    // 按钮 8：ALTHOLD 定高（暂未实现，切到 STAB）
    if rising_edge & 0x0100 != 0 {
        app.mode = STAB;
        crate::state::set_web_rc_warn("定高模式暂不支持，已切换为自稳");
    }

    // 模式切换日志
    if app.mode != app.last_mode {
        crate::print!("Web RC: 模式切换到 {}\n", get_mode_name(app.mode));
        app.last_mode = app.mode;
    }
}

/// 对应 controlAttitude()：角度环。
pub fn control_attitude(app: &mut App) {
    if !app.armed || app.attitude_target.invalid() || app.thrust_target < app.mot_thr_min {
        return; // 跳过姿态环
    }

    let up = Vector::new(0.0, 0.0, 1.0);
    let up_actual = Quaternion::rotate_vector(&up, &app.attitude);
    let up_target = Quaternion::rotate_vector(&up, &app.attitude_target);

    let error = Vector::rotation_vector_between(&up_target, &up_actual);

    app.rates_target.x = app.roll_pid.update(error.x, app.t) + app.rates_extra.x;
    app.rates_target.y = app.pitch_pid.update(error.y, app.t) + app.rates_extra.y;

    let yaw_error = wrap_angle(app.attitude_target.get_yaw() - app.attitude.get_yaw());
    app.rates_target.z = app.yaw_pid.update(yaw_error, app.t) + app.rates_extra.z;
}

/// 对应 controlRates()：角速率环。
pub fn control_rates(app: &mut App) {
    if !app.armed || app.rates_target.invalid() || app.thrust_target < app.mot_thr_min {
        return; // 跳过角速率环
    }

    let error = app.rates_target - app.rates;

    app.torque_target.x = app.roll_rate_pid.update(error.x, app.t);
    app.torque_target.y = app.pitch_rate_pid.update(error.y, app.t);
    app.torque_target.z = app.yaw_rate_pid.update(error.z, app.t);
}

/// 对应 controlTorque()：X 型混控，把推力与力矩分配到 4 个电机。
pub fn control_torque(app: &mut App) {
    if !app.torque_target.valid() {
        return; // 跳过力矩控制
    }

    if !app.armed {
        app.motors = [0.0; 4]; // 未解锁停机
        return;
    }

    if app.thrust_target < app.mot_thr_min {
        app.motors = [app.mot_thr_min; 4]; // 怠速推力
        return;
    }

    let t = app.thrust_target;
    let tx = app.torque_target.x;
    let ty = app.torque_target.y;
    let tz = app.torque_target.z;

    use crate::board::{MOTOR_FRONT_LEFT, MOTOR_FRONT_RIGHT, MOTOR_REAR_LEFT, MOTOR_REAR_RIGHT};
    app.motors[MOTOR_FRONT_LEFT] = t + tx - ty + tz;
    app.motors[MOTOR_FRONT_RIGHT] = t - tx - ty - tz;
    app.motors[MOTOR_REAR_LEFT] = t + tx + ty - tz;
    app.motors[MOTOR_REAR_RIGHT] = t - tx + ty + tz;

    for m in app.motors.iter_mut() {
        *m = constrain(*m, 0.0, 1.0);
    }
}

/// 对应 getModeName()。
pub fn get_mode_name(mode: i32) -> &'static str {
    match mode {
        RAW => "RAW",
        ACRO => "ACRO",
        STAB => "STAB",
        crate::board::ALTHOLD => "ALTHOLD",
        AUTO => "AUTO",
        _ => "UNKNOWN",
    }
}

