//! 驱动统一错误类型。

use thiserror::Error;

/// 驱动运行过程中可能出现的错误。
#[derive(Debug, Error)]
pub enum DriverError {
    /// 串口打开、配置或读写错误。
    #[error("串口错误: {0}")]
    Serial(#[from] serialport::Error),

    /// 底层 IO 错误。
    #[error("IO 错误: {0}")]
    Io(#[from] std::io::Error),

    /// 协议层错误（帧结构非法、长度非法等）。
    #[error("协议错误: {0}")]
    Protocol(String),

    /// 帧 CRC 校验失败，说明传输中数据损坏。
    #[error("CRC 校验失败")]
    CrcMismatch,

    /// 帧不完整。
    #[error("帧不完整: 期望 {expected} 字节, 实际 {actual} 字节")]
    FrameIncomplete { expected: usize, actual: usize },

    /// 收到未知的消息类型。
    #[error("未知的消息类型: 0x{0:02X}")]
    InvalidMessageType(u8),

    /// 设备尚未连接。
    #[error("设备未连接")]
    NotConnected,
}

/// 驱动通用的 `Result` 别名。
pub type Result<T> = std::result::Result<T, DriverError>;
