//! 数学与滤波库：矢量、四元数、低通滤波、PID、限速器/延时器。
//! 与出厂固件 vector.h / quaternion.h / lpf.h / pid.h / util.h 一一对应。

use core::ops::{Add, Div, Mul, Sub};

/// 重力加速度常量 (m/s^2)，对应 util.h 中的 ONE_G。
pub const ONE_G: f32 = 9.80665;
pub const PI: f32 = core::f32::consts::PI;

/// 数值钳位，对应 Arduino 的 constrain。
pub fn constrain(x: f32, min: f32, max: f32) -> f32 {
    x.max(min).min(max)
}

/// 线性映射，对应 util.h 的 mapf。
pub fn mapf(x: f32, in_min: f32, in_max: f32, out_min: f32, out_max: f32) -> f32 {
    (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min
}

/// 把角度折算到 [-PI, PI)，对应 util.h 的 wrapAngle。
pub fn wrap_angle(angle: f32) -> f32 {
    let mut a = angle % (2.0 * PI);
    if a > PI {
        a -= 2.0 * PI;
    } else if a < -PI {
        a += 2.0 * PI;
    }
    a
}

/// 三维矢量，对应 vector.h。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vector {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vector {
    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Vector { x, y, z }
    }

    pub fn zero() -> Self {
        Vector::new(0.0, 0.0, 0.0)
    }

    pub fn is_zero(&self) -> bool {
        self.x == 0.0 && self.y == 0.0 && self.z == 0.0
    }

    pub fn finite(&self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }

    pub fn valid(&self) -> bool {
        self.finite()
    }

    pub fn invalid(&self) -> bool {
        !self.valid()
    }

    pub fn invalidate(&mut self) {
        self.x = f32::NAN;
        self.y = f32::NAN;
        self.z = f32::NAN;
    }

    pub fn norm(&self) -> f32 {
        (self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
    }

    pub fn normalize(&mut self) {
        let n = self.norm();
        self.x /= n;
        self.y /= n;
        self.z /= n;
    }

    pub fn normalized(&self) -> Vector {
        let mut v = *self;
        v.normalize();
        v
    }

    pub fn dot(a: &Vector, b: &Vector) -> f32 {
        a.x * b.x + a.y * b.y + a.z * b.z
    }

    pub fn cross(a: &Vector, b: &Vector) -> Vector {
        Vector::new(
            a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x,
        )
    }

    pub fn angle_between(a: &Vector, b: &Vector) -> f32 {
        let d = Vector::dot(a, b) / (a.norm() * b.norm());
        constrain(d, -1.0, 1.0).acos()
    }

    pub fn rotation_vector_between(a: &Vector, b: &Vector) -> Vector {
        let mut direction = Vector::cross(a, b);
        if direction.is_zero() {
            return Vector::cross(a, &Vector::new(1.0, 0.0, 0.0));
        }
        direction.normalize();
        let angle = Vector::angle_between(a, b);
        direction * angle
    }
}

impl Add for Vector {
    type Output = Vector;
    fn add(self, o: Vector) -> Vector {
        Vector::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}

impl Sub for Vector {
    type Output = Vector;
    fn sub(self, o: Vector) -> Vector {
        Vector::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}

impl Mul<f32> for Vector {
    type Output = Vector;
    fn mul(self, b: f32) -> Vector {
        Vector::new(self.x * b, self.y * b, self.z * b)
    }
}

impl Mul<Vector> for f32 {
    type Output = Vector;
    fn mul(self, b: Vector) -> Vector {
        b * self
    }
}

impl Div<f32> for Vector {
    type Output = Vector;
    fn div(self, b: f32) -> Vector {
        Vector::new(self.x / b, self.y / b, self.z / b)
    }
}

/// 逐元素相乘（对应 C++ `Vector * Vector`）。
impl Mul<Vector> for Vector {
    type Output = Vector;
    fn mul(self, b: Vector) -> Vector {
        Vector::new(self.x * b.x, self.y * b.y, self.z * b.z)
    }
}

/// 逐元素相除（对应 C++ `Vector / Vector`，用于 (acc - accBias) / accScale）。
impl Div<Vector> for Vector {
    type Output = Vector;
    fn div(self, b: Vector) -> Vector {
        Vector::new(self.x / b.x, self.y / b.y, self.z / b.z)
    }
}

/// 旋转四元数，对应 quaternion.h。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quaternion {
    pub w: f32,
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Quaternion {
    pub const fn new(w: f32, x: f32, y: f32, z: f32) -> Self {
        Quaternion { w, x, y, z }
    }

    pub fn identity() -> Self {
        Quaternion::new(1.0, 0.0, 0.0, 0.0)
    }

    pub fn from_axis_angle(axis: &Vector, angle: f32) -> Self {
        let half = angle * 0.5;
        let sin2 = half.sin();
        let cos2 = half.cos();
        let sin_norm = sin2 / axis.norm();
        Quaternion::new(
            cos2,
            axis.x * sin_norm,
            axis.y * sin_norm,
            axis.z * sin_norm,
        )
    }

    pub fn from_rotation_vector(rotation: &Vector) -> Self {
        if rotation.is_zero() {
            return Quaternion::identity();
        }
        Quaternion::from_axis_angle(rotation, rotation.norm())
    }

    pub fn from_euler(euler: &Vector) -> Self {
        let cx = (euler.x / 2.0).cos();
        let cy = (euler.y / 2.0).cos();
        let cz = (euler.z / 2.0).cos();
        let sx = (euler.x / 2.0).sin();
        let sy = (euler.y / 2.0).sin();
        let sz = (euler.z / 2.0).sin();
        Quaternion::new(
            cx * cy * cz + sx * sy * sz,
            sx * cy * cz - cx * sy * sz,
            cx * sy * cz + sx * cy * sz,
            cx * cy * sz - sx * sy * cz,
        )
    }

    pub fn from_between_vectors(u: &Vector, v: &Vector) -> Self {
        let dot = Vector::dot(u, v);
        let w1 = u.y * v.z - u.z * v.y;
        let w2 = u.z * v.x - u.x * v.z;
        let w3 = u.x * v.y - u.y * v.x;
        let mut ret = Quaternion::new(
            dot + (dot * dot + w1 * w1 + w2 * w2 + w3 * w3).sqrt(),
            w1,
            w2,
            w3,
        );
        ret.normalize();
        ret
    }

    pub fn finite(&self) -> bool {
        self.w.is_finite() && self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }

    pub fn valid(&self) -> bool {
        self.finite()
    }

    pub fn invalidate(&mut self) {
        self.w = f32::NAN;
        self.x = f32::NAN;
        self.y = f32::NAN;
        self.z = f32::NAN;
    }

    pub fn norm(&self) -> f32 {
        (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
    }

    pub fn normalize(&mut self) {
        let n = self.norm();
        self.w /= n;
        self.x /= n;
        self.y /= n;
        self.z /= n;
    }

    pub fn inversed(&self) -> Quaternion {
        let norm_sq_inv = 1.0 / (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z);
        Quaternion::new(
            self.w * norm_sq_inv,
            -self.x * norm_sq_inv,
            -self.y * norm_sq_inv,
            -self.z * norm_sq_inv,
        )
    }

    /// q * v * q^-1，把矢量 v 按本四元数旋转，对应 conjugate()。
    pub fn conjugate(&self, v: &Vector) -> Vector {
        let qv = Quaternion::new(0.0, v.x, v.y, v.z);
        let res = (*self) * qv * self.inversed();
        Vector::new(res.x, res.y, res.z)
    }

    /// q^-1 * v * q，对应 conjugateInversed()。
    pub fn conjugate_inversed(&self, v: &Vector) -> Vector {
        let qv = Quaternion::new(0.0, v.x, v.y, v.z);
        let res = self.inversed() * qv * (*self);
        Vector::new(res.x, res.y, res.z)
    }

    /// 用四元数 q 旋转矢量 v，对应 rotateVector()。
    pub fn rotate_vector(v: &Vector, q: &Quaternion) -> Vector {
        q.conjugate_inversed(v)
    }

    /// 对应 C++ 的 `Quaternion::rotate(a, b)`：先相乘再归一化。
    pub fn rotate(a: &Quaternion, b: &Quaternion) -> Quaternion {
        let mut q = (*a) * (*b);
        q.normalize();
        q
    }

    pub fn get_roll(&self) -> f32 {
        self.to_euler().x
    }

    pub fn get_pitch(&self) -> f32 {
        self.to_euler().y
    }

    pub fn get_yaw(&self) -> f32 {
        self.to_euler().z
    }

    /// 对应 C++ 的 `invalid()`：四元数无效（分量非有限）时为 true。
    pub fn invalid(&self) -> bool {
        !self.valid()
    }

    pub fn to_rotation_vector(&self) -> Vector {
        if !self.valid() {
            return Vector::zero();
        }
        if self.w > 1.0 || self.w < -1.0 {
            return Vector::zero();
        }
        let angle = 2.0 * self.w.acos();
        let norm = self.x * self.x + self.y * self.y + self.z * self.z;
        if norm < 0.000001 {
            return Vector::zero();
        }
        Vector::new(self.x, self.y, self.z) * (angle / norm.sqrt())
    }

    pub fn to_euler(&self) -> Vector {
        let sqx = self.x * self.x;
        let sqy = self.y * self.y;
        let sqz = self.z * self.z;
        let sqw = self.w * self.w;
        let sarg = -2.0 * (self.x * self.z - self.w * self.y) / (sqx + sqy + sqz + sqw);
        if sarg <= -0.99999 {
            return Vector::new(0.0, -0.5 * PI, -2.0 * self.y.atan2(self.x));
        }
        if sarg >= 0.99999 {
            return Vector::new(0.0, 0.5 * PI, 2.0 * self.y.atan2(self.x));
        }
        Vector::new(
            (2.0 * (self.y * self.z + self.w * self.x)).atan2(sqw - sqx - sqy + sqz),
            sarg.asin(),
            (2.0 * (self.x * self.y + self.w * self.z)).atan2(sqw + sqx - sqy - sqz),
        )
    }
}

impl Mul for Quaternion {
    type Output = Quaternion;
    fn mul(self, q: Quaternion) -> Quaternion {
        Quaternion::new(
            self.w * q.w - self.x * q.x - self.y * q.y - self.z * q.z,
            self.w * q.x + self.x * q.w + self.y * q.z - self.z * q.y,
            self.w * q.y + self.y * q.w + self.z * q.x - self.x * q.z,
            self.w * q.z + self.z * q.w + self.x * q.y - self.y * q.x,
        )
    }
}

/// 低通滤波，对应 lpf.h（用于标量与矢量）。
pub struct LowPassFilter<T> {
    pub alpha: f32,
    pub output: T,
    initialized: bool,
}

impl<T> LowPassFilter<T>
where
    T: Copy + Add<Output = T> + Sub<Output = T> + Mul<f32, Output = T>,
{
    pub fn new(alpha: f32) -> Self {
        LowPassFilter {
            alpha,
            output: unsafe { core::mem::zeroed() },
            initialized: false,
        }
    }

    pub fn update(&mut self, input: T) -> T {
        if self.alpha == 1.0 {
            return input;
        }
        if !self.initialized {
            self.output = input;
            self.initialized = true;
        }
        self.output = self.output + (input - self.output) * self.alpha;
        self.output
    }

    pub fn reset(&mut self) {
        self.initialized = false;
    }
}

/// PID 控制器，对应 pid.h。dt 由调用方传入（对应全局 t）。
pub struct Pid {
    pub p: f32,
    pub i: f32,
    pub d: f32,
    pub windup: f32,
    pub dt_max: f32,

    pub derivative: f32,
    pub integral: f32,
    pub lpf: LowPassFilter<f32>,

    prev_error: f32,
    prev_time: f32,
}

impl Pid {
    pub fn new(p: f32, i: f32, d: f32, windup: f32, d_alpha: f32, dt_max: f32) -> Self {
        Pid {
            p,
            i,
            d,
            windup,
            dt_max,
            derivative: 0.0,
            integral: 0.0,
            lpf: LowPassFilter::new(d_alpha),
            prev_error: f32::NAN,
            prev_time: f32::NAN,
        }
    }

    pub fn update(&mut self, error: f32, t: f32) -> f32 {
        let dt = t - self.prev_time;

        if dt > 0.0 && dt < self.dt_max {
            self.integral += error * dt;
            self.derivative = self.lpf.update((error - self.prev_error) / dt);
        } else {
            self.integral = 0.0;
            self.derivative = 0.0;
        }

        self.prev_error = error;
        self.prev_time = t;

        self.p * error + constrain(self.i * self.integral, -self.windup, self.windup)
            + self.d * self.derivative
    }

    pub fn reset(&mut self) {
        self.prev_error = f32::NAN;
        self.prev_time = f32::NAN;
        self.integral = 0.0;
        self.derivative = 0.0;
        self.lpf.reset();
    }
}

/// 限速器，对应 util.h 的 Rate。t 由调用方传入。
pub struct Rate {
    pub rate: f32,
    last: f32,
}

impl Rate {
    pub fn new(rate: f32) -> Self {
        Rate { rate, last: 0.0 }
    }

    pub fn ready(&mut self, t: f32) -> bool {
        if t - self.last >= 1.0 / self.rate {
            self.last = t;
            true
        } else {
            false
        }
    }
}

/// 布尔信号延时器，对应 util.h 的 Delay。
pub struct Delay {
    pub delay: f32,
    start: f32,
}

impl Delay {
    pub fn new(delay: f32) -> Self {
        Delay {
            delay,
            start: f32::NAN,
        }
    }

    pub fn update(&mut self, on: bool, t: f32) -> bool {
        if !on {
            self.start = f32::NAN;
            return false;
        }
        if self.start.is_nan() {
            self.start = t;
        }
        t - self.start >= self.delay
    }
}
