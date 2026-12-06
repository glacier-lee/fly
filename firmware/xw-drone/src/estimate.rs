//! 姿态解算：陀螺仪积分 + 加速度计重力校正（互补滤波），对应 estimate.ino。

use crate::math::{Quaternion, Vector, ONE_G};
use crate::App;

/// 姿态估计主入口，对应 estimate()。
pub fn estimate(app: &mut App) {
    apply_gyro(app);
    apply_acc(app);
}

/// 对应 applyGyro()：对陀螺仪低通滤波后，用四元数积分更新姿态。
fn apply_gyro(app: &mut App) {
    app.rates = app.rates_filter.update(app.gyro);
    let rotation = Quaternion::from_rotation_vector(&(app.rates * app.dt));
    app.attitude = Quaternion::rotate(&app.attitude, &rotation);
}

/// 对应 applyAcc()：仅在静止且加速度模长接近 1g 时，用重力方向修正漂移。
fn apply_acc(app: &mut App) {
    let acc_norm = app.acc.norm();
    app.landed = !crate::motors::motors_active(app) && (acc_norm - ONE_G).abs() < ONE_G * 0.1;

    if !app.landed {
        return;
    }

    let up = Quaternion::rotate_vector(&Vector::new(0.0, 0.0, 1.0), &app.attitude);
    let correction = Vector::rotation_vector_between(&app.acc, &up) * app.acc_weight;
    let rotation = Quaternion::from_rotation_vector(&correction);
    app.attitude = Quaternion::rotate(&app.attitude, &rotation);
}
