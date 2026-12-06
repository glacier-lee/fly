//! MPU9250（含 6050/6500）SPI 驱动，对应 imu.ino 使用的 FlixPeriph MPU9250 库。

use std::sync::Mutex;

use embedded_hal::spi::{Operation, SpiDevice};

use crate::math::{Delay, LowPassFilter, Quaternion, Vector, ONE_G, PI};
use crate::App;

const REG_PWR_MGMT_1: u8 = 0x6B;
const REG_SMPLRT_DIV: u8 = 0x19;
const REG_CONFIG: u8 = 0x1A;
const REG_GYRO_CONFIG: u8 = 0x1B;
const REG_ACCEL_CONFIG: u8 = 0x1C;
const REG_ACCEL_CONFIG2: u8 = 0x1D;
const REG_INT_ENABLE: u8 = 0x38;
const REG_INT_STATUS: u8 = 0x3A;
const REG_ACCEL_XOUT_H: u8 = 0x3B;
const REG_GYRO_XOUT_H: u8 = 0x43;
const REG_WHO_AM_I: u8 = 0x75;

/// 陀螺仪灵敏度：±2000dps → 16.4 LSB/(deg/s)。
const GYRO_SENS: f32 = 16.4;
/// 加速度计灵敏度（±4g）。
const ACCEL_SENS_4G: f32 = 8192.0;
/// 加速度计灵敏度（±2g，最灵敏，校准用）。
const ACCEL_SENS_2G: f32 = 16384.0;

/// 校准累计的最大/最小加速度（对应 C++ calibrateAccelOnce 中的函数级 static）。
static ACC_MAX: Mutex<Vector> = Mutex::new(Vector::new(f32::NEG_INFINITY, f32::NEG_INFINITY, f32::NEG_INFINITY));
static ACC_MIN: Mutex<Vector> = Mutex::new(Vector::new(f32::INFINITY, f32::INFINITY, f32::INFINITY));

pub struct Mpu9250<D> {
    dev: D,
    accel_sens: f32,
}

impl<D: SpiDevice<u8>> Mpu9250<D> {
    pub fn new(mut dev: D) -> Result<Self, D::Error> {
        // 复位设备
        Self::write_reg(&mut dev, REG_PWR_MGMT_1, 0x80)?;
        std::thread::sleep(std::time::Duration::from_millis(100));
        // 唤醒：PLL with X 轴陀螺作为时钟源
        Self::write_reg(&mut dev, REG_PWR_MGMT_1, 0x01)?;
        std::thread::sleep(std::time::Duration::from_millis(10));
        let mut imu = Mpu9250 {
            dev,
            accel_sens: ACCEL_SENS_4G,
        };
        imu.configure()?;
        Ok(imu)
    }

    /// 对应 configureIMU()：量程 + DLPF + 采样率 + 数据就绪中断。
    pub fn configure(&mut self) -> Result<(), D::Error> {
        Self::write_reg(&mut self.dev, REG_ACCEL_CONFIG, 0x08)?; // ±4g
        self.accel_sens = ACCEL_SENS_4G;
        Self::write_reg(&mut self.dev, REG_GYRO_CONFIG, 0x18)?; // ±2000dps
        Self::write_reg(&mut self.dev, REG_CONFIG, 0x00)?; // 陀螺 DLPF 关闭（最高带宽）
        Self::write_reg(&mut self.dev, REG_ACCEL_CONFIG2, 0x00)?; // 加速度计 DLPF
        Self::write_reg(&mut self.dev, REG_SMPLRT_DIV, 0x00)?; // 1kHz
        Self::write_reg(&mut self.dev, REG_INT_ENABLE, 0x01)?; // RAW_DATA_RDY 中断
        Ok(())
    }

    /// 切换到 ±2g（最灵敏），校准用。
    pub fn set_accel_range_2g(&mut self) -> Result<(), D::Error> {
        Self::write_reg(&mut self.dev, REG_ACCEL_CONFIG, 0x00)?; // ±2g
        self.accel_sens = ACCEL_SENS_2G;
        Ok(())
    }

    pub fn who_am_i(&mut self) -> Result<u8, D::Error> {
        let mut b = [0u8; 1];
        Self::read_reg(&mut self.dev, REG_WHO_AM_I, &mut b)?;
        Ok(b[0])
    }

    /// 等待数据就绪（轮询 INT_STATUS bit0）。
    pub fn wait_for_data(&mut self) -> Result<(), D::Error> {
        loop {
            let mut b = [0u8; 1];
            Self::read_reg(&mut self.dev, REG_INT_STATUS, &mut b)?;
            if b[0] & 0x01 != 0 {
                return Ok(());
            }
        }
    }

    /// 读取角速度（rad/s），对应 getGyro()。
    pub fn read_gyro(&mut self) -> Result<Vector, D::Error> {
        let raw = self.read_xyz(REG_GYRO_XOUT_H)?;
        Ok(Vector::new(
            raw.x * PI / 180.0 / GYRO_SENS,
            raw.y * PI / 180.0 / GYRO_SENS,
            raw.z * PI / 180.0 / GYRO_SENS,
        ))
    }

    /// 读取加速度（m/s²），对应 getAccel()。
    pub fn read_accel(&mut self) -> Result<Vector, D::Error> {
        let raw = self.read_xyz(REG_ACCEL_XOUT_H)?;
        let sens = self.accel_sens;
        Ok(Vector::new(
            raw.x * ONE_G / sens,
            raw.y * ONE_G / sens,
            raw.z * ONE_G / sens,
        ))
    }

    fn read_xyz(&mut self, reg: u8) -> Result<Vector, D::Error> {
        let mut buf = [0u8; 6];
        Self::read_reg(&mut self.dev, reg, &mut buf)?;
        Ok(Vector::new(
            to_i16(buf[0], buf[1]) as f32,
            to_i16(buf[2], buf[3]) as f32,
            to_i16(buf[4], buf[5]) as f32,
        ))
    }

    fn write_reg(dev: &mut D, reg: u8, value: u8) -> Result<(), D::Error> {
        let buf = [reg, value];
        let mut ops = [Operation::Write(&buf)];
        dev.transaction(&mut ops)
    }

    fn read_reg(dev: &mut D, reg: u8, buf: &mut [u8]) -> Result<(), D::Error> {
        let addr = [reg | 0x80];
        let mut ops = [Operation::Write(&addr), Operation::Read(buf)];
        dev.transaction(&mut ops)
    }
}

fn to_i16(hi: u8, lo: u8) -> i16 {
    ((hi as i16) << 8) | (lo as i16)
}

/// 对应 readIMU()：读取原始数据、去偏置/缩放、旋转到机体坐标系。
pub fn read_imu<D: SpiDevice<u8>>(imu: &mut Mpu9250<D>, app: &mut App) -> Result<(), D::Error> {
    imu.wait_for_data()?;
    let raw_gyro = imu.read_gyro()?;
    let raw_acc = imu.read_accel()?;

    calibrate_gyro_once(app, raw_gyro);

    // apply scale and bias
    let mut acc = (raw_acc - app.acc_bias) / app.acc_scale;
    let mut gyro = raw_gyro - app.gyro_bias;

    // rotate to body frame using imuRotation Euler angles
    let rotation = Quaternion::from_euler(&app.imu_rotation).inversed();
    acc = Quaternion::rotate_vector(&acc, &rotation);
    gyro = Quaternion::rotate_vector(&gyro, &rotation);

    app.acc = acc;
    app.gyro = gyro;
    Ok(())
}

/// 对应 calibrateGyroOnce()：仅在静止（landed）时更新陀螺偏置。
fn calibrate_gyro_once(app: &mut App, raw_gyro: Vector) {
    if !app.landed_delay.update(app.landed, app.t) {
        return;
    }
    app.gyro_bias = app.gyro_bias_filter.update(raw_gyro);
}

/// 对应 calibrateAccelOnce()：采样 1000 次求均值，累计 accMax/accMin，更新缩放与偏置。
pub fn calibrate_accel_once<D: SpiDevice<u8>>(imu: &mut Mpu9250<D>, app: &mut App) -> Result<(), D::Error> {
    const SAMPLES: usize = 1000;
    let mut acc = Vector::zero();
    for _ in 0..SAMPLES {
        imu.wait_for_data()?;
        let sample = imu.read_accel()?;
        acc = acc + sample;
    }
    acc = acc / SAMPLES as f32;

    let mut acc_max = ACC_MAX.lock().unwrap();
    let mut acc_min = ACC_MIN.lock().unwrap();

    if acc.x > acc_max.x {
        acc_max.x = acc.x;
    }
    if acc.y > acc_max.y {
        acc_max.y = acc.y;
    }
    if acc.z > acc_max.z {
        acc_max.z = acc.z;
    }
    if acc.x < acc_min.x {
        acc_min.x = acc.x;
    }
    if acc.y < acc_min.y {
        acc_min.y = acc.y;
    }
    if acc.z < acc_min.z {
        acc_min.z = acc.z;
    }

    app.acc_scale = (*acc_max - *acc_min) / 2.0 / ONE_G;
    app.acc_bias = (*acc_max + *acc_min) / 2.0;
    Ok(())
}

/// 对应 printIMUCalibration()。
pub fn print_imu_calibration(app: &App) {
    crate::print!(
        "gyro bias: {} {} {}\n",
        app.gyro_bias.x, app.gyro_bias.y, app.gyro_bias.z
    );
    crate::print!(
        "accel bias: {} {} {}\n",
        app.acc_bias.x, app.acc_bias.y, app.acc_bias.z
    );
    crate::print!(
        "accel scale: {} {} {}\n",
        app.acc_scale.x, app.acc_scale.y, app.acc_scale.z
    );
}

/// 对应 printIMUInfo()。
pub fn print_imu_info<D: SpiDevice<u8>>(imu: &mut Mpu9250<D>, app: &App) -> Result<(), D::Error> {
    crate::print!("who am I: 0x{:02X}\n", imu.who_am_i()?);
    crate::print!("rate: {:.0}\n", app.loop_rate);
    crate::print!("gyro: {} {} {}\n", app.gyro.x, app.gyro.y, app.gyro.z);
    crate::print!("acc: {} {} {}\n", app.acc.x, app.acc.y, app.acc.z);
    imu.wait_for_data()?;
    let raw_gyro = imu.read_gyro()?;
    let raw_acc = imu.read_accel()?;
    crate::print!("raw gyro: {} {} {}\n", raw_gyro.x, raw_gyro.y, raw_gyro.z);
    crate::print!("raw acc: {} {} {}\n", raw_acc.x, raw_acc.y, raw_acc.z);
    Ok(())
}

// 使 LowPassFilter / Delay 的类型被使用（App 中引用），避免未使用告警。
#[allow(dead_code)]
fn _type_anchor() {
    let _ = LowPassFilter::<Vector>::new(0.0);
    let _ = Delay::new(0.0);
}
