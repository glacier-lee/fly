//! 传输层抽象与串口实现。

pub mod serial;

use crate::error::Result;

/// 可插拔的传输层抽象。
///
/// 上层驱动仅依赖此 trait，因此可以轻松替换为串口、TCP、WiFi 等
/// 不同的物理/逻辑链路。
pub trait Link {
    /// 向链路写入字节。
    fn write(&mut self, data: &[u8]) -> Result<()>;

    /// 从链路读取字节，返回实际读到的字节数（可能小于 `buf` 长度）。
    fn read(&mut self, buf: &mut [u8]) -> Result<usize>;

    /// 冲刷输出缓冲区，确保数据已发出。
    fn flush(&mut self) -> Result<()>;

    /// 当前可读取的字节数（无数据时返回 0）。
    fn bytes_available(&self) -> Result<u32>;
}
