//! 故障安全保护，对应 safety.ino：RC 丢失、Web RC 丢失、自动模式干预、倒置保护、电池低压保护。

use crate::board::{
    AUTO, BATTERY_ACTION_DEBOUNCE_TIME, BATTERY_FLYING_THRUST_MIN, INVERTED_COS_THRESHOLD,
    INVERTED_TIMEOUT, STAB, VBAT_ABSENT_THRESHOLD, VBAT_CRITICAL_THRESHOLD, VBAT_WARN_THRESHOLD,
    WEB_RC_LOSS_TIMEOUT_MS,
};
use crate::math::Quaternion;
use crate::App;

/// 对应 failsafe()。
pub fn failsafe(app: &mut App) {
    rc_loss_failsafe(app);
    web_rc_loss_failsafe(app);
    auto_failsafe(app);
    inverted_failsafe(app);
    battery_failsafe(app);
}

/// 对应 rcLossFailsafe()：RC 丢失超时后平滑下降。
fn rc_loss_failsafe(app: &mut App) {
    if app.control_time == 0.0 {
        return; // 从未收到 RC
    }
    if !app.armed {
        return;
    }
    if app.use_web_rc {
        return; // Web RC 独立负责其超时
    }
    if app.t - app.control_time > app.rc_loss_timeout {
        descend(app);
    }
}

/// 对应 descend()：进入 AUTO 并逐步减小推力直至停机。
pub fn descend(app: &mut App) {
    app.mode = AUTO;
    app.attitude_target = Quaternion::identity();
    app.thrust_target -= app.dt / app.descend_time;
    if app.thrust_target < 0.0 {
        app.thrust_target = 0.0;
        app.armed = false;
    }
}

/// 对应 autoFailsafe()：飞行员输入变化时退出自动模式。
fn auto_failsafe(app: &mut App) {
    if app.failsafe_roll != app.control_roll
        || app.failsafe_pitch != app.control_pitch
        || app.failsafe_yaw != app.control_yaw
        || (app.failsafe_throttle - app.control_throttle).abs() > 0.05
    {
        if app.mode == AUTO {
            app.mode = STAB;
        }
    }

    app.failsafe_roll = app.control_roll;
    app.failsafe_pitch = app.control_pitch;
    app.failsafe_yaw = app.control_yaw;
    app.failsafe_throttle = app.control_throttle;
}

/// 对应 webRCLossFailsafe()：Web 遥控失联超时后下降。
fn web_rc_loss_failsafe(app: &mut App) {
    if !app.web_rc_enabled || !app.use_web_rc {
        return;
    }
    if !app.armed {
        return;
    }

    if app.now_ms.saturating_sub(app.web_rc_last_update_ms) > WEB_RC_LOSS_TIMEOUT_MS {
        crate::print!("Web RC连接丢失，启动下降\n");
        descend(app);
        app.web_rc_enabled = false;
        app.use_web_rc = false;
    }
}

/// 对应 invertedFailsafe()：倒置持续超时后停机。
fn inverted_failsafe(app: &mut App) {
    if !app.armed {
        app.is_inverted = false;
        app.inverted_start_time = 0.0;
        return;
    }

    let world_up = Quaternion::rotate_vector(&crate::math::Vector::new(0.0, 0.0, 1.0), &app.attitude);

    if world_up.z < INVERTED_COS_THRESHOLD {
        app.is_inverted = true;
        if app.inverted_start_time == 0.0 {
            app.inverted_start_time = app.t;
        }
        if app.t - app.inverted_start_time > INVERTED_TIMEOUT {
            app.armed = false;
            app.thrust_target = 0.0;
            app.inverted_start_time = 0.0;
            crate::print!("倒置保护：停机\n");
        }
    } else {
        app.is_inverted = false;
        app.inverted_start_time = 0.0;
    }
}

/// 对应 batteryFailsafe()：低压分级保护（L1 禁解锁/怠速上锁，L2 LED 告警，L3 自动降落）。
fn battery_failsafe(app: &mut App) {
    if app.battery_voltage < VBAT_ABSENT_THRESHOLD {
        return; // 未接电池，忽略
    }
    if !app.armed {
        app.l3_latched = false;
        app.low_since = 0.0;
        app.l3_last_notify = 0.0;
        return;
    }

    // L3 已触发后保持降落，直到上锁
    if app.l3_latched {
        if app.t - app.l3_last_notify >= 2.0 {
            crate::print!(
                "电池电量告急({:.2}V)，持续降落，推力{:.0}%\n",
                app.battery_voltage,
                app.thrust_target * 100.0
            );
            crate::state::set_web_rc_warn(&format!(
                "电池电量告急({:.2}V) 持续降落 推力{:.0}%",
                app.battery_voltage,
                app.thrust_target * 100.0
            ));
            app.l3_last_notify = app.t;
        }
        descend(app);
        return;
    }

    let flying = app.thrust_target >= BATTERY_FLYING_THRUST_MIN;

    let mut action_condition = false;
    let mut critical_action = false;

    if flying {
        // 飞行中：仅 L3 触发强动作
        if app.battery_voltage < VBAT_CRITICAL_THRESHOLD {
            action_condition = true;
            critical_action = true;
        }
    } else {
        // 解锁怠速：L1 触发自动上锁
        if app.battery_voltage < VBAT_WARN_THRESHOLD {
            action_condition = true;
        }
    }

    if !action_condition {
        app.low_since = 0.0;
        return;
    }

    if app.low_since == 0.0 {
        app.low_since = app.t;
    }
    if app.t - app.low_since < BATTERY_ACTION_DEBOUNCE_TIME {
        return;
    }

    app.low_since = 0.0;
    if critical_action {
        app.l3_latched = true;
        app.l3_last_notify = 0.0;
        crate::print!(
            "电池电量告急({:.2}V)，进入自动降落\n",
            app.battery_voltage
        );
        crate::state::set_web_rc_warn(&format!(
            "电池电量告急({:.2}V) 进入自动降落",
            app.battery_voltage
        ));
        descend(app);
        return;
    }

    app.armed = false;
    app.thrust_target = 0.0;
    crate::print!("电量低({:.2}V)，自动上锁\n", app.battery_voltage);
    crate::state::set_web_rc_warn(&format!("电量低({:.2}V) 已自动上锁", app.battery_voltage));
}
