//! 时间步进与主循环频率统计，对应 time.ino。

use crate::App;

/// 对应 step()：计算 dt 与 t，并刷新 loopRate。
pub fn step(app: &mut App, now_us: i64) {
    let now = now_us as f32 / 1_000_000.0;
    app.dt = now - app.t;
    app.t = now;

    if !(app.dt > 0.0) {
        app.dt = 0.0; // 首步或复位时 dt 记为 0
    }

    compute_loop_rate(app);
}

/// 对应 computeLoopRate()：1 秒窗口统计循环频率。
fn compute_loop_rate(app: &mut App) {
    app.loop_rate_count += 1;
    if app.t - app.loop_window_start >= 1.0 {
        app.loop_rate = app.loop_rate_count as f32;
        app.loop_window_start = app.t;
        app.loop_rate_count = 0;
    }
}
