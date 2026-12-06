//! 帧校验：CRC16-CCITT-FALSE（多项式 0x1021，初始值 0xFFFF）。

const POLY: u16 = 0x1021;
const INIT: u16 = 0xFFFF;

/// 计算 CRC16-CCITT-FALSE 校验值。
///
/// 对帧中从 `TYPE` 到 `PAYLOAD` 末尾的字节计算校验，
/// 覆盖范围不包含帧头（SOF）与 CRC 自身。
pub fn crc16(data: &[u8]) -> u16 {
    let mut crc = INIT;
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ POLY
            } else {
                crc << 1
            };
        }
    }
    crc
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_vector() {
        // CRC16-CCITT-FALSE("123456789") == 0x29B1
        assert_eq!(crc16(b"123456789"), 0x29B1);
    }
}
