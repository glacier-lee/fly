//! 二进制帧协议定义与编解码。
//!
//! 帧格式（小端字节序）：
//!
//! ```text
//! ┌────────┬────────┬────────┬────────┬────────┬─────────────┬──────────────┐
//! │ SOF1   │ SOF2   │ TYPE   │ LEN    │ SEQ    │ PAYLOAD     │ CRC16        │
//! │ 0xA5   │ 0x5A   │ u8     │ u8     │ u8     │ LEN bytes   │ u16 (LE)     │
//! └────────┴────────┴────────┴────────┴────────┴─────────────┴──────────────┘
//! ```
//!
//! - `SOF1/SOF2`：帧起始标志，用于在流中定位帧边界。
//! - `TYPE`：消息类型，见 [`crate::message::msg_id`]。
//! - `LEN`：`PAYLOAD` 长度（0 ~ 255）。
//! - `SEQ`：发送序号，用于丢包/重传检测。
//! - `CRC16`：对 `TYPE..=PAYLOAD` 计算 CRC16-CCITT-FALSE。

use crate::error::{DriverError, Result};
use crate::protocol::crc::crc16;

/// 帧起始标志字节。
pub const SOF1: u8 = 0xA5;
pub const SOF2: u8 = 0x5A;
/// 帧头长度：SOF1 + SOF2 + TYPE + LEN + SEQ。
pub const HEADER_LEN: usize = 5;
/// CRC 字段长度。
pub const CRC_LEN: usize = 2;
/// 单个帧 PAYLOAD 最大长度。
pub const MAX_PAYLOAD: usize = 255;

/// 一帧完整消息。
#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    /// 消息类型。
    pub msg_type: u8,
    /// 发送序号。
    pub seq: u8,
    /// 载荷数据。
    pub payload: Vec<u8>,
}

impl Frame {
    /// 构造一帧，校验 payload 长度是否合法。
    pub fn new(msg_type: u8, seq: u8, payload: Vec<u8>) -> Result<Self> {
        if payload.len() > MAX_PAYLOAD {
            return Err(DriverError::Protocol(format!(
                "payload 长度 {} 超过上限 {}",
                payload.len(),
                MAX_PAYLOAD
            )));
        }
        Ok(Self {
            msg_type,
            seq,
            payload,
        })
    }

    /// 将帧编码为可写入串口的字节序列。
    pub fn encode(&self) -> Vec<u8> {
        let len = self.payload.len() as u8;
        let mut buf = Vec::with_capacity(HEADER_LEN + self.payload.len() + CRC_LEN);
        buf.push(SOF1);
        buf.push(SOF2);
        buf.push(self.msg_type);
        buf.push(len);
        buf.push(self.seq);
        buf.extend_from_slice(&self.payload);
        let crc = crc16(&buf[2..]); // 覆盖 TYPE..=PAYLOAD
        buf.push((crc & 0xFF) as u8);
        buf.push((crc >> 8) as u8);
        buf
    }
}

/// 流式帧解码器：维护接收缓冲区，从串口读取的字节流中切分出完整帧。
///
/// 用法：每次从串口读到字节后调用 [`FrameDecoder::push`]，
/// 返回本次新解析出的所有帧（可能为空）。
#[derive(Debug, Default)]
pub struct FrameDecoder {
    buf: Vec<u8>,
}

impl FrameDecoder {
    pub fn new() -> Self {
        Self { buf: Vec::new() }
    }

    /// 已缓冲但尚未构成完整帧的字节数。
    pub fn buffered_len(&self) -> usize {
        self.buf.len()
    }

    /// 喂入新读取的字节，返回解析出的完整帧列表。
    ///
    /// 遇到 CRC 校验失败的帧会直接丢弃并继续解析后续帧。
    pub fn push(&mut self, data: &[u8]) -> Result<Vec<Frame>> {
        self.buf.extend_from_slice(data);
        let mut frames = Vec::new();

        loop {
            // 定位帧头 SOF1 SOF2。
            let start = match self.locate_sof() {
                Some(s) => s,
                None => {
                    // 只保留可能构成帧头的最后 1 个字节。
                    if self.buf.len() > 1 {
                        let keep = self.buf[self.buf.len() - 1];
                        self.buf.clear();
                        self.buf.push(keep);
                    }
                    break;
                }
            };

            if start > 0 {
                self.buf.drain(..start);
            }

            // 帧头尚不完整，等待更多数据。
            if self.buf.len() < HEADER_LEN {
                break;
            }

            let payload_len = self.buf[3] as usize;
            let total = HEADER_LEN + payload_len + CRC_LEN;
            if self.buf.len() < total {
                break;
            }

            // 计算并比对 CRC。
            let crc_calc = crc16(&self.buf[2..HEADER_LEN + payload_len]);
            let crc_recv = u16::from_le_bytes([
                self.buf[HEADER_LEN + payload_len],
                self.buf[HEADER_LEN + payload_len + 1],
            ]);

            let frame_bytes: Vec<u8> = self.buf[..total].to_vec();
            self.buf.drain(..total);

            if crc_calc != crc_recv {
                // 丢弃损坏帧，继续解析后续数据。
                continue;
            }

            frames.push(Frame {
                msg_type: frame_bytes[2],
                seq: frame_bytes[4],
                payload: frame_bytes[HEADER_LEN..HEADER_LEN + payload_len].to_vec(),
            });
        }

        Ok(frames)
    }

    /// 在缓冲区中查找帧头位置。
    fn locate_sof(&self) -> Option<usize> {
        for i in 0..self.buf.len().saturating_sub(1) {
            if self.buf[i] == SOF1 && self.buf[i + 1] == SOF2 {
                return Some(i);
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encode_decode_roundtrip() {
        let frame = Frame::new(0x01, 7, vec![1, 2, 3, 4]).unwrap();
        let encoded = frame.encode();

        let mut decoder = FrameDecoder::new();
        let decoded = decoder.push(&encoded).unwrap();
        assert_eq!(decoded.len(), 1);
        assert_eq!(decoded[0], frame);
    }

    #[test]
    fn decode_with_leading_noise() {
        let frame = Frame::new(0x02, 0, vec![9, 9]).unwrap();
        let encoded = frame.encode();

        let mut noisy = vec![0x00, 0xFF, 0x00];
        noisy.extend_from_slice(&encoded);

        let mut decoder = FrameDecoder::new();
        let decoded = decoder.push(&noisy).unwrap();
        assert_eq!(decoded.len(), 1);
        assert_eq!(decoded[0], frame);
    }

    #[test]
    fn decode_streamed_in_chunks() {
        let frame = Frame::new(0x03, 1, vec![1, 2, 3, 4, 5]).unwrap();
        let encoded = frame.encode();

        let mut decoder = FrameDecoder::new();
        let mut all = Vec::new();
        // 每次仅喂 1 字节，模拟串口流式读取。
        for byte in encoded {
            all.extend(decoder.push(&[byte]).unwrap());
        }
        assert_eq!(all.len(), 1);
        assert_eq!(all[0], frame);
    }

    #[test]
    fn rejects_bad_crc() {
        let frame = Frame::new(0x01, 0, vec![1, 2, 3]).unwrap();
        let mut encoded = frame.encode();
        let last = encoded.len() - 1;
        encoded[last] ^= 0xFF; // 破坏 CRC

        let mut decoder = FrameDecoder::new();
        assert!(decoder.push(&encoded).unwrap().is_empty());
    }
}
