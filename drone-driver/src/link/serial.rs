//! 串口传输实现，基于 [`serialport`] crate。

use crate::error::{DriverError, Result};
use crate::link::Link;
use serialport::SerialPort;
use std::io::{Read, Write};
use std::time::Duration;

/// 串口链路。
pub struct SerialLink {
    port: Box<dyn SerialPort>,
}

impl SerialLink {
    /// 打开指定串口。
    ///
    /// - `path`：串口路径，Windows 下形如 `COM3`。
    /// - `baud_rate`：波特率，与飞控固件配置保持一致。
    pub fn open(path: &str, baud_rate: u32) -> Result<Self> {
        let port = serialport::new(path, baud_rate)
            .timeout(Duration::from_millis(100))
            .open()
            .map_err(DriverError::Serial)?;
        Ok(Self { port })
    }

    /// 枚举系统当前可用的串口。
    pub fn available_ports() -> Result<Vec<serialport::SerialPortInfo>> {
        serialport::available_ports().map_err(DriverError::Serial)
    }
}

impl Link for SerialLink {
    fn write(&mut self, data: &[u8]) -> Result<()> {
        self.port.write_all(data)?;
        Ok(())
    }

    fn read(&mut self, buf: &mut [u8]) -> Result<usize> {
        Ok(self.port.read(buf)?)
    }

    fn flush(&mut self) -> Result<()> {
        self.port.flush()?;
        Ok(())
    }

    fn bytes_available(&self) -> Result<u32> {
        self.port.bytes_to_read().map_err(DriverError::Serial)
    }
}
