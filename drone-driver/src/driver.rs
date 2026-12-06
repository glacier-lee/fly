//! 高层驱动封装：面向用户的 `Drone` 类型。

use crate::error::Result;
use crate::link::serial::SerialLink;
use crate::link::Link;
use crate::message::command::Command;
use crate::message::telemetry;
use crate::protocol::frame::{Frame, FrameDecoder};
use crate::types::Telemetry;

/// 单次读取缓冲区大小。
const READ_BUF_SIZE: usize = 512;

/// 无人机驱动入口。
///
/// 泛型参数 `L` 为传输层实现，默认场景使用 [`SerialLink`]（串口）。
/// 通过 [`Drone::connect`] 可直接按串口路径打开连接。
///
/// 典型用法：
///
/// ```no_run
/// use drone_driver::Drone;
///
/// # fn main() -> drone_driver::Result<()> {
/// let mut drone = Drone::connect("COM3", 115200)?;
/// drone.arm()?;
/// loop {
///     if let Some(telemetry) = drone.poll()? {
///         println!("roll={:.2} pitch={:.2} yaw={:.2}",
///             telemetry.attitude.roll, telemetry.attitude.pitch, telemetry.attitude.yaw);
///     }
/// }
/// # }
/// ```
pub struct Drone<L: Link> {
    link: L,
    decoder: FrameDecoder,
    seq: u8,
    telemetry: Telemetry,
    read_buf: [u8; READ_BUF_SIZE],
}

impl Drone<SerialLink> {
    /// 便捷构造：打开串口并创建驱动。
    ///
    /// - `path`：串口路径，Windows 下形如 `COM3`。
    /// - `baud_rate`：波特率，需与飞控固件一致（常见 115200）。
    pub fn connect(path: &str, baud_rate: u32) -> Result<Self> {
        let link = SerialLink::open(path, baud_rate)?;
        Ok(Self::new(link))
    }
}

impl<L: Link> Drone<L> {
    /// 使用自定义传输层创建驱动。
    pub fn new(link: L) -> Self {
        Self {
            link,
            decoder: FrameDecoder::new(),
            seq: 0,
            telemetry: Telemetry::default(),
            read_buf: [0u8; READ_BUF_SIZE],
        }
    }

    /// 编码并发送一帧数据。
    pub fn send_frame(&mut self, frame: &Frame) -> Result<()> {
        self.link.write(&frame.encode())?;
        self.link.flush()?;
        Ok(())
    }

    /// 解锁：允许电机转动。
    pub fn arm(&mut self) -> Result<()> {
        let frame = Command::arm(self.next_seq())?;
        self.send_frame(&frame)
    }

    /// 上锁：立即停止电机。
    pub fn disarm(&mut self) -> Result<()> {
        let frame = Command::disarm(self.next_seq())?;
        self.send_frame(&frame)
    }

    /// 设置油门（0.0 ~ 1.0），不带姿态控制。
    pub fn set_throttle(&mut self, throttle: f32) -> Result<()> {
        let frame = Command::set_throttle(self.next_seq(), throttle)?;
        self.send_frame(&frame)
    }

    /// 设置目标姿态角（弧度）与油门（0.0 ~ 1.0）。
    pub fn set_attitude(&mut self, roll: f32, pitch: f32, yaw: f32, throttle: f32) -> Result<()> {
        let frame = Command::set_attitude(self.next_seq(), roll, pitch, yaw, throttle)?;
        self.send_frame(&frame)
    }

    /// 设置目标角速度（弧度/秒）与油门（0.0 ~ 1.0）。
    pub fn set_rate(
        &mut self,
        roll_rate: f32,
        pitch_rate: f32,
        yaw_rate: f32,
        throttle: f32,
    ) -> Result<()> {
        let frame = Command::set_rate(self.next_seq(), roll_rate, pitch_rate, yaw_rate, throttle)?;
        self.send_frame(&frame)
    }

    /// 轮询并处理飞控上报的数据。
    ///
    /// 有新的遥测帧被解析时返回 `Some`（含当前累计状态），
    /// 无数据时立即返回 `None`，不阻塞。
    pub fn poll(&mut self) -> Result<Option<Telemetry>> {
        let avail = self.link.bytes_available()?;
        if avail == 0 {
            return Ok(None);
        }

        let to_read = (avail as usize).min(READ_BUF_SIZE);
        let n = self.link.read(&mut self.read_buf[..to_read])?;
        if n == 0 {
            return Ok(None);
        }

        let frames = self.decoder.push(&self.read_buf[..n])?;
        for frame in &frames {
            self.handle_frame(frame)?;
        }

        if frames.is_empty() {
            Ok(None)
        } else {
            Ok(Some(self.telemetry.clone()))
        }
    }

    /// 获取最近一次解析出的遥测状态。
    pub fn telemetry(&self) -> &Telemetry {
        &self.telemetry
    }

    /// 生成并递增发送序号。
    fn next_seq(&mut self) -> u8 {
        let seq = self.seq;
        self.seq = self.seq.wrapping_add(1);
        seq
    }

    /// 处理单帧，将遥测数据合并进内部状态。
    fn handle_frame(&mut self, frame: &Frame) -> Result<()> {
        telemetry::parse(frame, &mut self.telemetry)
    }
}
