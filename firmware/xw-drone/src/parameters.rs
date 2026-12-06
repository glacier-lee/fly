//! 参数系统（NVS 持久化），对应 parameters.ino。
//!
//! 出厂固件用 Preferences（命名空间 "flix"）以字符串键 + float 值存储参数。
//! 这里用 esp-idf-svc 的 NVS 以 raw 字节保存 f32，语义一致。

use std::sync::Mutex;

use esp_idf_svc::nvs::{EspNvs, NvsDefault};
use esp_idf_sys::EspError;

use crate::board::{MOTOR_FRONT_LEFT, MOTOR_FRONT_RIGHT, MOTOR_REAR_LEFT, MOTOR_REAR_RIGHT};
use crate::App;

/// 简化 NVS 句柄类型别名。
pub type Nvs = EspNvs<NvsDefault>;

/// 参数同步缓存：记录上次写入 NVS 的值，避免重复写闪存（对应 C++ 的 parameter.cache）。
static PARAM_CACHE: Mutex<Vec<f32>> = Mutex::new(Vec::new());

/// 读一个 f32 参数（缺省返回 None）。
pub fn nvs_get_float(nvs: &Nvs, key: &str) -> Option<f32> {
    let mut buf = [0u8; 4];
    let bytes = nvs.get_blob(key, &mut buf).ok().flatten()?;
    if bytes.len() < 4 {
        return None;
    }
    Some(f32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
}

/// 写一个 f32 参数。
pub fn nvs_set_float(nvs: &mut Nvs, key: &str, v: f32) -> Result<(), EspError> {
    nvs.set_blob(key, &v.to_le_bytes())?;
    Ok(())
}

/// 写一个字符串参数（WiFi SSID/密码）。
pub fn nvs_set_str(nvs: &mut Nvs, key: &str, v: &str) -> Result<(), EspError> {
    nvs.set_blob(key, v.as_bytes())?;
    Ok(())
}

/// 读一个字符串参数。
pub fn nvs_get_str(nvs: &Nvs, key: &str) -> Option<String> {
    let mut buf = [0u8; 128];
    let bytes = nvs.get_blob(key, &mut buf).ok().flatten()?;
    Some(String::from_utf8_lossy(bytes).into_owned())
}

/// 参数表生成宏：每个参数声明为 (名称, 是否整数, get 表达式, set 表达式)。
/// get/set 表达式统一引用 `$app`，set 表达式引用 `$val`（新值）。
/// 说明：`app`/`v` 必须由调用处作为标识符传入，否则宏内局部变量与调用处
/// 表达式中的同名标识符因卫生性（hygiene）无法绑定。
macro_rules! define_params {
    (
        $app:ident, $val:ident;
        $(
            ($name:literal, $int:expr, $get:expr, $set:expr)
        ),* $(,)?
    ) => {
        pub const PARAM_NAMES: &[&str] = &[ $( $name ),* ];
        pub const PARAM_IS_INT: &[bool] = &[ $( $int ),* ];

        pub fn param_count() -> usize {
            PARAM_NAMES.len()
        }

        pub fn param_name(i: usize) -> &'static str {
            PARAM_NAMES.get(i).copied().unwrap_or("")
        }

        pub fn get_parameter($app: &App, name: &str) -> Option<f32> {
            $(
                if name.eq_ignore_ascii_case($name) {
                    return Some($get);
                }
            )*
            None
        }

        pub fn set_parameter($app: &mut App, name: &str, $val: f32) -> bool {
            $(
                if name.eq_ignore_ascii_case($name) {
                    if $int && !$val.is_finite() {
                        return false;
                    }
                    $set;
                    return true;
                }
            )*
            false
        }

        /// 从 NVS 载入所有参数（缺省保留 App 默认值）。
        pub fn load_parameters($app: &mut App, nvs: &Nvs) {
            $(
                if let Some($val) = crate::parameters::nvs_get_float(nvs, $name) {
                    $set;
                }
            )*
            // 初始化同步缓存
            let mut cache = PARAM_CACHE.lock().unwrap();
            cache.clear();
            $(
                cache.push($get);
            )*
        }

        /// 把所有参数写回 NVS（仅写入与缓存不同的参数）。
        /// 对应 syncParameters()：每秒最多同步一次，且电机运转时跳过（避免写闪存抖动）。
        pub fn sync_parameters($app: &App, nvs: &mut Nvs) {
            {
                static SYNC_RATE: std::sync::OnceLock<Mutex<crate::math::Rate>> = std::sync::OnceLock::new();
                let mut rate = SYNC_RATE.get_or_init(|| Mutex::new(crate::math::Rate::new(1.0))).lock().unwrap();
                if !rate.ready($app.t) {
                    return;
                }
            }
            if crate::motors::motors_active($app) {
                return;
            }
            let mut cache = PARAM_CACHE.lock().unwrap();
            if cache.is_empty() {
                $(
                    cache.push($get);
                )*
                return; // 本轮只建立缓存，不写闪存
            }
            $(
                {
                    let idx = PARAM_NAMES.iter().position(|n| *n == $name).unwrap_or(usize::MAX);
                    let $val = $get;
                    if idx < cache.len() && cache[idx].to_bits() != $val.to_bits() {
                        let _ = crate::parameters::nvs_set_float(nvs, $name, $val);
                        cache[idx] = $val;
                    }
                }
            )*
        }

        pub fn print_parameters($app: &App) {
            $(
                crate::print!("{} = {}\n", $name, $get);
            )*
        }

        /// 遍历所有参数 (名称, 值)，供 MAVLink PARAM_VALUE 上报使用。
        pub fn for_each_parameter($app: &App, f: &mut dyn FnMut(&str, f32)) {
            $(
                f($name, $get);
            )*
        }
    };
}

define_params! {
    app, v;
    // ---- 控制（角速率环）----
    ("CTL_R_RATE_P", false, app.roll_rate_pid.p, app.roll_rate_pid.p = v),
    ("CTL_R_RATE_I", false, app.roll_rate_pid.i, app.roll_rate_pid.i = v),
    ("CTL_R_RATE_D", false, app.roll_rate_pid.d, app.roll_rate_pid.d = v),
    ("CTL_R_RATE_WU", false, app.roll_rate_pid.windup, app.roll_rate_pid.windup = v),
    ("CTL_P_RATE_P", false, app.pitch_rate_pid.p, app.pitch_rate_pid.p = v),
    ("CTL_P_RATE_I", false, app.pitch_rate_pid.i, app.pitch_rate_pid.i = v),
    ("CTL_P_RATE_D", false, app.pitch_rate_pid.d, app.pitch_rate_pid.d = v),
    ("CTL_P_RATE_WU", false, app.pitch_rate_pid.windup, app.pitch_rate_pid.windup = v),
    ("CTL_Y_RATE_P", false, app.yaw_rate_pid.p, app.yaw_rate_pid.p = v),
    ("CTL_Y_RATE_I", false, app.yaw_rate_pid.i, app.yaw_rate_pid.i = v),
    ("CTL_Y_RATE_D", false, app.yaw_rate_pid.d, app.yaw_rate_pid.d = v),
    // ---- 控制（角度环）----
    ("CTL_R_P", false, app.roll_pid.p, app.roll_pid.p = v),
    ("CTL_R_I", false, app.roll_pid.i, app.roll_pid.i = v),
    ("CTL_R_D", false, app.roll_pid.d, app.roll_pid.d = v),
    ("CTL_P_P", false, app.pitch_pid.p, app.pitch_pid.p = v),
    ("CTL_P_I", false, app.pitch_pid.i, app.pitch_pid.i = v),
    ("CTL_P_D", false, app.pitch_pid.d, app.pitch_pid.d = v),
    ("CTL_Y_P", false, app.yaw_pid.p, app.yaw_pid.p = v),
    // ---- 控制（限值）----
    ("CTL_P_RATE_MAX", false, app.max_rate.y, app.max_rate.y = v),
    ("CTL_R_RATE_MAX", false, app.max_rate.x, app.max_rate.x = v),
    ("CTL_Y_RATE_MAX", false, app.max_rate.z, app.max_rate.z = v),
    ("CTL_TILT_MAX", false, app.tilt_max, app.tilt_max = v),
    // ---- 飞行模式拨杆映射 ----
    ("CTL_FLT_MODE_0", true, app.flight_modes[0] as f32, app.flight_modes[0] = v as i32),
    ("CTL_FLT_MODE_1", true, app.flight_modes[1] as f32, app.flight_modes[1] = v as i32),
    ("CTL_FLT_MODE_2", true, app.flight_modes[2] as f32, app.flight_modes[2] = v as i32),
    // ---- IMU ----
    ("IMU_ROT_ROLL", false, app.imu_rotation.x, app.imu_rotation.x = v),
    ("IMU_ROT_PITCH", false, app.imu_rotation.y, app.imu_rotation.y = v),
    ("IMU_ROT_YAW", false, app.imu_rotation.z, app.imu_rotation.z = v),
    ("IMU_GYRO_BIAS_A", false, app.gyro_bias_filter.alpha, app.gyro_bias_filter.alpha = v),
    ("IMU_ACC_BIAS_X", false, app.acc_bias.x, app.acc_bias.x = v),
    ("IMU_ACC_BIAS_Y", false, app.acc_bias.y, app.acc_bias.y = v),
    ("IMU_ACC_BIAS_Z", false, app.acc_bias.z, app.acc_bias.z = v),
    ("IMU_ACC_SCALE_X", false, app.acc_scale.x, app.acc_scale.x = v),
    ("IMU_ACC_SCALE_Y", false, app.acc_scale.y, app.acc_scale.y = v),
    ("IMU_ACC_SCALE_Z", false, app.acc_scale.z, app.acc_scale.z = v),
    // ---- 姿态估计 ----
    ("EST_ACC_WEIGHT", false, app.acc_weight, app.acc_weight = v),
    ("EST_RATES_LPF_A", false, app.rates_filter.alpha, app.rates_filter.alpha = v),
    // ---- 电机 ----
    ("MOT_PIN_FL", true, app.motor_pins[MOTOR_FRONT_LEFT] as f32, app.motor_pins[MOTOR_FRONT_LEFT] = v as i32),
    ("MOT_PIN_FR", true, app.motor_pins[MOTOR_FRONT_RIGHT] as f32, app.motor_pins[MOTOR_FRONT_RIGHT] = v as i32),
    ("MOT_PIN_RL", true, app.motor_pins[MOTOR_REAR_LEFT] as f32, app.motor_pins[MOTOR_REAR_LEFT] = v as i32),
    ("MOT_PIN_RR", true, app.motor_pins[MOTOR_REAR_RIGHT] as f32, app.motor_pins[MOTOR_REAR_RIGHT] = v as i32),
    ("MOT_PWM_FREQ", true, app.pwm_frequency as f32, app.pwm_frequency = v as i32),
    ("MOT_PWM_RES", true, app.pwm_resolution as f32, app.pwm_resolution = v as i32),
    ("MOT_PWM_STOP", true, app.pwm_stop as f32, app.pwm_stop = v as i32),
    ("MOT_PWM_MIN", true, app.pwm_min as f32, app.pwm_min = v as i32),
    ("MOT_PWM_MAX", true, app.pwm_max as f32, app.pwm_max = v as i32),
    ("MOT_THR_MIN", false, app.mot_thr_min, app.mot_thr_min = v),
    ("MOT_THR_MAX", false, app.mot_thr_max, app.mot_thr_max = v),
    // ---- RC 校准（前 8 通道）----
    ("RC_ZERO_0", false, app.channel_zero[0], app.channel_zero[0] = v),
    ("RC_ZERO_1", false, app.channel_zero[1], app.channel_zero[1] = v),
    ("RC_ZERO_2", false, app.channel_zero[2], app.channel_zero[2] = v),
    ("RC_ZERO_3", false, app.channel_zero[3], app.channel_zero[3] = v),
    ("RC_ZERO_4", false, app.channel_zero[4], app.channel_zero[4] = v),
    ("RC_ZERO_5", false, app.channel_zero[5], app.channel_zero[5] = v),
    ("RC_ZERO_6", false, app.channel_zero[6], app.channel_zero[6] = v),
    ("RC_ZERO_7", false, app.channel_zero[7], app.channel_zero[7] = v),
    ("RC_MAX_0", false, app.channel_max[0], app.channel_max[0] = v),
    ("RC_MAX_1", false, app.channel_max[1], app.channel_max[1] = v),
    ("RC_MAX_2", false, app.channel_max[2], app.channel_max[2] = v),
    ("RC_MAX_3", false, app.channel_max[3], app.channel_max[3] = v),
    ("RC_MAX_4", false, app.channel_max[4], app.channel_max[4] = v),
    ("RC_MAX_5", false, app.channel_max[5], app.channel_max[5] = v),
    ("RC_MAX_6", false, app.channel_max[6], app.channel_max[6] = v),
    ("RC_MAX_7", false, app.channel_max[7], app.channel_max[7] = v),
    // ---- RC 通道映射 ----
    ("RC_ROLL", false, app.roll_channel, app.roll_channel = v),
    ("RC_PITCH", false, app.pitch_channel, app.pitch_channel = v),
    ("RC_THROTTLE", false, app.throttle_channel, app.throttle_channel = v),
    ("RC_YAW", false, app.yaw_channel, app.yaw_channel = v),
    ("RC_MODE", false, app.mode_channel, app.mode_channel = v),
    ("RC_RX_PIN", true, app.rc_rx_pin as f32, app.rc_rx_pin = v as i32),
    // ---- WiFi ----
    ("WIFI_MODE", true, app.wifi_mode as f32, app.wifi_mode = v as i32),
    ("WIFI_LOC_PORT", true, app.udp_local_port as f32, app.udp_local_port = v as i32),
    ("WIFI_REM_PORT", true, app.udp_remote_port as f32, app.udp_remote_port = v as i32),
    // ---- MAVLink ----
    ("MAV_SYS_ID", true, app.mavlink_sys_id as f32, app.mavlink_sys_id = v as i32),
    ("MAV_RATE_SLOW", false, app.telemetry_slow.rate, app.telemetry_slow.rate = v),
    ("MAV_RATE_FAST", false, app.telemetry_fast.rate, app.telemetry_fast.rate = v),
    // ---- 安全 ----
    ("SF_RC_LOSS_TIME", false, app.rc_loss_timeout, app.rc_loss_timeout = v),
    ("SF_DESCEND_TIME", false, app.descend_time, app.descend_time = v),
}

/// 对应 resetParameters()：清空参数存储并重启（预设值需重启后由默认值重新生成）。
pub fn reset_parameters(nvs: &mut Nvs) {
    for name in PARAM_NAMES {
        let _ = nvs.remove(name);
    }
    let _ = nvs.remove("WIFI_AP_SSID");
    let _ = nvs.remove("WIFI_AP_PASS");
    let _ = nvs.remove("WIFI_STA_SSID");
    let _ = nvs.remove("WIFI_STA_PASS");
    crate::print!("参数已重置，重启中...\n");
    unsafe { esp_idf_sys::esp_restart() };
}
