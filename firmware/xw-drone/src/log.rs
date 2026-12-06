//! RAM 日志记录，对应 log.ino。解锁后以 100Hz 记录关键量到环形缓冲。

use crate::App;

/// 采样率（Hz）。
pub const LOG_RATE: f32 = 100.0;
/// 记录时长（秒）。
pub const LOG_DURATION: usize = 10;
/// 缓冲行数。
pub const LOG_SIZE: usize = LOG_DURATION * (LOG_RATE as usize);
/// 每行列数：t, rates(3), ratesTarget(3), attitude(3), attitudeTarget(3), thrustTarget(1)。
pub const LOG_COLUMNS: usize = 14;

/// 列名表，对应 log.ino 的 logEntries。
pub const LOG_NAMES: [&str; LOG_COLUMNS] = [
    "t",
    "rates.x",
    "rates.y",
    "rates.z",
    "ratesTarget.x",
    "ratesTarget.y",
    "ratesTarget.z",
    "attitude.x",
    "attitude.y",
    "attitude.z",
    "attitudeTarget.x",
    "attitudeTarget.y",
    "attitudeTarget.z",
    "thrustTarget",
];

/// 对应 logData()：解锁后按 LOG_RATE 采样写入。
pub fn log_data(app: &mut App) {
    if !app.armed {
        return;
    }
    if !app.log_period.ready(app.t) {
        return;
    }

    let euler = app.attitude.to_euler();
    let target_euler = app.attitude_target.to_euler();

    let row = &mut app.log_buffer[app.log_pointer];
    row[0] = app.t;
    row[1] = app.rates.x;
    row[2] = app.rates.y;
    row[3] = app.rates.z;
    row[4] = app.rates_target.x;
    row[5] = app.rates_target.y;
    row[6] = app.rates_target.z;
    row[7] = euler.x;
    row[8] = euler.y;
    row[9] = euler.z;
    row[10] = target_euler.x;
    row[11] = target_euler.y;
    row[12] = target_euler.z;
    row[13] = app.thrust_target;

    app.log_pointer = (app.log_pointer + 1) % LOG_SIZE;
}

/// 打印日志表头（CSV），对应 printLogHeader()。
pub fn print_log_header() {
    for (i, name) in LOG_NAMES.iter().enumerate() {
        if i < LOG_COLUMNS - 1 {
            crate::print!("{},", name);
        } else {
            crate::print!("{}\n", name);
        }
    }
}

/// 打印全部日志数据，对应 printLogData()。
pub fn print_log_data(app: &App) {
    for row in app.log_buffer.iter() {
        if row[0] == 0.0 {
            continue; // 跳过空记录
        }
        for (j, &v) in row.iter().enumerate() {
            if j < LOG_COLUMNS - 1 {
                crate::print!("{},", v);
            } else {
                crate::print!("{}\n", v);
            }
        }
    }
}
