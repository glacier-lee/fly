/*
 * ============================================================================
 *  欣薇_Z1_V2.0 无人机飞控端串口协议参考实现（ESP32 / Arduino）
 * ============================================================================
 *
 *  本文件是配合上位机 Rust 驱动（drone-driver）的飞控端参考实现，
 *  实现与上位机之间的二进制帧协议收发：
 *
 *    SOF1(0xA5) SOF2(0x5A) TYPE(u8) LEN(u8) SEQ(u8) PAYLOAD(LEN) CRC16(u16 LE)
 *
 *  - CRC16-CCITT-FALSE，多项式 0x1021，初始值 0xFFFF，覆盖 TYPE..=PAYLOAD。
 *  - 所有 f32 字段均为小端字节序（ESP32 本身即小端，memcpy 直接一致）。
 *  - CRC 字段为小端 u16，低字节在前。
 *
 *  消息类型（与 Rust 端 message::msg_id 保持一致）：
 *    飞控 -> 上位机（遥测）：
 *      0x01 HEARTBEAT   [armed:u8][throttle:f32][battery_v:f32][battery_pct:f32]
 *      0x02 ATTITUDE    [roll:f32][pitch:f32][yaw:f32]            （单位：弧度）
 *      0x03 IMU         [gx:fy][gy][gz][ax][ay][az]               （rad/s, m/s^2）
 *    上位机 -> 飞控（指令）：
 *      0x10 ARM         无 payload
 *      0x11 DISARM      无 payload
 *      0x12 SET_THROTTLE   [throttle:f32]
 *      0x13 SET_ATTITUDE   [roll:pitch:yaw:throttle]
 *      0x14 SET_RATE       [roll_rate:pitch_rate:yaw_rate:throttle]
 *
 *  ⚠ 注意：
 *  1. 引脚定义（PIN_MOTOR_* / PIN_BAT_ADC / IMU_SPI_*）仅为示例默认值，
 *     务必根据 SCH_XW_Z1_V2.0.pdf 原理图或实物接线核对后修改。
 *  2. 传感器读取（readIMU）与电机控制律（updateMotors）为接入骨架，
 *     请替换为你自己的 MPU6500 读取、姿态解算与 PID 控制。
 * ============================================================================
 */

#include <Arduino.h>
#include <string.h>

/* ============================ 引脚配置（请核对） ============================ */

// 电机 PWM 引脚（AO3416 MOSFET 栅极，经 PWM1~PWM4 驱动 8520 空心杯电机）
#define PIN_MOTOR_LF  16   // 左前
#define PIN_MOTOR_RF  17   // 右前
#define PIN_MOTOR_LR  18   // 左后
#define PIN_MOTOR_RR  19   // 右后

// 电池电压 ADC 引脚（VBAT 经分压电阻接入 ADC_1）
#define PIN_BAT_ADC   25
// 电池分压比：VBAT / ADC 电压。例如 10k/10k 分压则为 2.0。
#define VOLTAGE_DIVIDER 2.0f

// MPU6500 SPI 引脚（若使用 SPI 直接读取；若用现成库可忽略）
#define IMU_SCK   18
#define IMU_MISO  19
#define IMU_MOSI  23
#define IMU_CS    5

/* ============================ 协议常量 ============================ */

#define SOF1  0xA5
#define SOF2  0x5A
#define MAX_PAYLOAD 255

// 消息类型（与 Rust 端一致）
enum MsgId : uint8_t {
  MSG_HEARTBEAT    = 0x01,
  MSG_ATTITUDE     = 0x02,
  MSG_IMU          = 0x03,
  MSG_ARM          = 0x10,
  MSG_DISARM       = 0x11,
  MSG_SET_THROTTLE = 0x12,
  MSG_SET_ATTITUDE = 0x13,
  MSG_SET_RATE     = 0x14,
};

/* ============================ CRC16-CCITT-FALSE ============================ */

uint16_t crc16_update(uint16_t crc, uint8_t b) {
  crc ^= (uint16_t)b << 8;
  for (int j = 0; j < 8; j++) {
    crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
  }
  return crc;
}

uint16_t crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc = crc16_update(crc, data[i]);
  }
  return crc;
}

/* ============================ 小端 f32 编解码 ============================ */

static inline void putF32(uint8_t* dst, float v) {
  memcpy(dst, &v, 4);
}

static inline float getF32(const uint8_t* src) {
  float v;
  memcpy(&v, src, 4);
  return v;
}

/* ============================ 帧发送 ============================ */

// 发送序号（每帧递增，供上位机做丢包检测）。
static uint8_t txSeq = 0;

void sendFrame(uint8_t type, uint8_t seq, const uint8_t* payload, uint8_t len) {
  uint8_t buf[5 + MAX_PAYLOAD + 2];
  buf[0] = SOF1;
  buf[1] = SOF2;
  buf[2] = type;
  buf[3] = len;
  buf[4] = seq;
  if (len > 0) {
    memcpy(buf + 5, payload, len);
  }
  // CRC 覆盖 TYPE..=PAYLOAD，共 3 + len 字节。
  uint16_t crc = crc16(buf + 2, 3 + len);
  buf[5 + len]     = (uint8_t)(crc & 0xFF);   // 低字节在前
  buf[6 + len]     = (uint8_t)(crc >> 8);     // 高字节在后
  Serial.write(buf, 7 + len);
}

/* ============================ 帧接收状态机 ============================ */

enum RxState : uint8_t {
  RX_WAIT_SOF1 = 0,
  RX_WAIT_SOF2,
  RX_TYPE,
  RX_LEN,
  RX_SEQ,
  RX_PAYLOAD,
  RX_CRC_LO,
  RX_CRC_HI,
};

static RxState rxState = RX_WAIT_SOF1;
static uint8_t  rxType, rxLen, rxSeq, rxIdx;
static uint8_t  rxBuf[MAX_PAYLOAD];
static uint16_t rxCrc;
static uint16_t rxCrcRecv;

// 收到完整且 CRC 校验通过的一帧后，调用指令处理（在 parseFrame 末尾调用）。
void handleCommand(uint8_t type, uint8_t seq, const uint8_t* payload, uint8_t len);

void processIncoming() {
  while (Serial.available()) {
    uint8_t b = (uint8_t)Serial.read();
    switch (rxState) {
      case RX_WAIT_SOF1:
        if (b == SOF1) rxState = RX_WAIT_SOF2;
        break;

      case RX_WAIT_SOF2:
        if (b == SOF2) {
          rxState = RX_TYPE;
          rxCrc = 0xFFFF;
        } else if (b == SOF1) {
          // 保持在本状态，等待 SOF2。
        } else {
          rxState = RX_WAIT_SOF1;
        }
        break;

      case RX_TYPE:
        rxType = b;
        rxCrc = crc16_update(rxCrc, b);
        rxState = RX_LEN;
        break;

      case RX_LEN:
        rxLen = b;
        rxCrc = crc16_update(rxCrc, b);
        rxState = RX_SEQ;
        break;

      case RX_SEQ:
        rxSeq = b;
        rxCrc = crc16_update(rxCrc, b);
        rxIdx = 0;
        rxState = (rxLen == 0) ? RX_CRC_LO : RX_PAYLOAD;
        break;

      case RX_PAYLOAD:
        rxBuf[rxIdx++] = b;
        rxCrc = crc16_update(rxCrc, b);
        if (rxIdx >= rxLen) rxState = RX_CRC_LO;
        break;

      case RX_CRC_LO:
        rxCrcRecv = b;
        rxState = RX_CRC_HI;
        break;

      case RX_CRC_HI:
        rxCrcRecv |= ((uint16_t)b << 8);
        if (rxCrcRecv == rxCrc) {
          handleCommand(rxType, rxSeq, rxBuf, rxLen);
        }
        rxState = RX_WAIT_SOF1;
        break;
    }
  }
}

/* ============================ 飞行状态 ============================ */

static bool    armed        = false;
static float   throttle     = 0.0f;   // 0.0 ~ 1.0

// 目标姿态（弧度）——由 SET_ATTITUDE 设置。
static float   targetRoll   = 0.0f;
static float   targetPitch  = 0.0f;
static float   targetYaw    = 0.0f;

// 目标角速度（弧度/秒）——由 SET_RATE 设置。
static float   targetRollRate  = 0.0f;
static float   targetPitchRate = 0.0f;
static float   targetYawRate   = 0.0f;

// 当前姿态与 IMU 数据（由 readIMU 填充）。
static float   roll  = 0.0f, pitch = 0.0f, yaw = 0.0f;
static float   gx = 0.0f, gy = 0.0f, gz = 0.0f;   // 角速度 rad/s
static float   ax = 0.0f, ay = 0.0f, az = 0.0f;   // 加速度 m/s^2

/* ============================ 指令处理 ============================ */

void handleCommand(uint8_t type, uint8_t /*seq*/, const uint8_t* payload, uint8_t len) {
  switch (type) {
    case MSG_ARM:
      armed = true;
      break;

    case MSG_DISARM:
      armed = false;
      throttle = 0.0f;
      targetRoll = targetPitch = targetYaw = 0.0f;
      targetRollRate = targetPitchRate = targetYawRate = 0.0f;
      break;

    case MSG_SET_THROTTLE:
      if (len >= 4) {
        throttle = constrain(getF32(payload), 0.0f, 1.0f);
      }
      break;

    case MSG_SET_ATTITUDE:
      if (len >= 16) {
        targetRoll  = getF32(payload);
        targetPitch = getF32(payload + 4);
        targetYaw   = getF32(payload + 8);
        throttle    = constrain(getF32(payload + 12), 0.0f, 1.0f);
      }
      break;

    case MSG_SET_RATE:
      if (len >= 16) {
        targetRollRate  = getF32(payload);
        targetPitchRate = getF32(payload + 4);
        targetYawRate   = getF32(payload + 8);
        throttle        = constrain(getF32(payload + 12), 0.0f, 1.0f);
      }
      break;

    default:
      break;
  }
}

/* ============================ 传感器读取（接入骨架） ============================ */

/*
 * 在此接入 MPU6500 的读取与姿态解算。
 *
 * 建议流程：
 *   1. 用你的 MPU6500 库（或 SPI 直接读取）拿到原始角速度 gx/gy/gz 与
 *      加速度 ax/ay/az。
 *   2. 用互补滤波 / 卡尔曼滤波融合出姿态角 roll/pitch/yaw（单位：弧度）。
 *
 * 示例（互补滤波，仅供参考，需按你的采样周期 dt 调整）：
 *
 *   const float dt = 0.01f;             // 采样周期（秒）
 *   const float alpha = 0.98f;          // 陀螺仪权重
 *   float accRoll  = atan2f(ay, az);
 *   float accPitch = atan2f(-ax, sqrtf(ay*ay + az*az));
 *   roll  = alpha * (roll  + gx * dt) + (1.0f - alpha) * accRoll;
 *   pitch = alpha * (pitch + gy * dt) + (1.0f - alpha) * accPitch;
 *   yaw  += gz * dt;                    // 无磁力计时会漂移
 */
void readIMU() {
  // TODO: 读取 MPU6500，填充 gx/gy/gz、ax/ay/az，并更新 roll/pitch/yaw。
  // 当前为占位：保持上次值。
}

/* ============================ 电池电压 ============================ */

float readBatteryVoltage() {
  // ADC_1 通过分压电阻接 VBAT，读到的电压需乘 VOLTAGE_DIVIDER 还原。
  int raw = analogRead(PIN_BAT_ADC);
  float v = (float)raw / 4095.0f * 3.3f;   // 12 位 ADC，基准约 3.3V
  return v * VOLTAGE_DIVIDER;
}

/* ============================ 电机控制 ============================ */

// LEDC 通道：4 个电机各占一个通道。
static const int CH_LF = 0, CH_RF = 1, CH_LR = 2, CH_RR = 3;

void setupMotors() {
  const int freq = 20000;   // 空心杯电机常用 20kHz PWM
  const int res  = 8;       // 8 位分辨率（0~255）
  ledcSetup(CH_LF, freq, res);
  ledcSetup(CH_RF, freq, res);
  ledcSetup(CH_LR, freq, res);
  ledcSetup(CH_RR, freq, res);
  ledcAttachPin(PIN_MOTOR_LF, CH_LF);
  ledcAttachPin(PIN_MOTOR_RF, CH_RF);
  ledcAttachPin(PIN_MOTOR_LR, CH_LR);
  ledcAttachPin(PIN_MOTOR_RR, CH_RR);
}

void setMotor(int ch, float duty) {
  duty = constrain(duty, 0.0f, 1.0f);
  ledcWrite(ch, (uint32_t)(duty * 255.0f));
}

void stopMotors() {
  setMotor(CH_LF, 0);
  setMotor(CH_RF, 0);
  setMotor(CH_LR, 0);
  setMotor(CH_RR, 0);
}

/*
 * 电机混控（示意）。此处用姿态误差的简单 P 控制演示数据通路，
 * 请替换为你的真实控制律（姿态/角速率 PID + 电机分配矩阵）。
 *
 * 电机顺序与旋转方向需按实物布局调整，增益需现场整定。
 */
void updateMotors() {
  if (!armed) {
    stopMotors();
    return;
  }

  const float KP = 2.0f;   // 示意增益，需整定
  float rollErr  = targetRoll  - roll;
  float pitchErr = targetPitch - pitch;
  float yawErr   = targetYaw   - yaw;

  float rollP  = rollErr  * KP;
  float pitchP = pitchErr * KP;
  float yawP   = yawErr   * KP;

  // X 型四轴混控（符号与电机映射按实物调整）。
  float m1 = throttle - rollP + pitchP + yawP;
  float m2 = throttle + rollP + pitchP - yawP;
  float m3 = throttle + rollP - pitchP + yawP;
  float m4 = throttle - rollP - pitchP - yawP;

  setMotor(CH_LF, m1);
  setMotor(CH_RF, m2);
  setMotor(CH_LR, m3);
  setMotor(CH_RR, m4);
}

/* ============================ 遥测发送 ============================ */

void sendHeartbeat() {
  uint8_t p[13];
  p[0] = armed ? 1 : 0;
  putF32(p + 1, throttle);
  float v = readBatteryVoltage();
  putF32(p + 5, v);
  // 1S 锂电线性映射：3.3V=0%，4.2V=100%（示意，可按实际电池曲线调整）。
  float pct = constrain((v - 3.3f) / (4.2f - 3.3f), 0.0f, 1.0f);
  putF32(p + 9, pct);
  sendFrame(MSG_HEARTBEAT, txSeq++, p, sizeof(p));
}

void sendAttitude() {
  uint8_t p[12];
  putF32(p,      roll);
  putF32(p + 4,  pitch);
  putF32(p + 8,  yaw);
  sendFrame(MSG_ATTITUDE, txSeq++, p, sizeof(p));
}

void sendImu() {
  uint8_t p[24];
  putF32(p,      gx);
  putF32(p + 4,  gy);
  putF32(p + 8,  gz);
  putF32(p + 12, ax);
  putF32(p + 16, ay);
  putF32(p + 20, az);
  sendFrame(MSG_IMU, txSeq++, p, sizeof(p));
}

/* ============================ setup / loop ============================ */

void setup() {
  Serial.begin(115200);   // 与上位机 Drone::connect 的波特率一致
  analogReadResolution(12);
  setupMotors();
  stopMotors();
}

// 遥测发送节流周期（毫秒）。
static unsigned long lastHeartbeat = 0;
static unsigned long lastTelemetry = 0;

void loop() {
  // 1. 处理上位机下发的指令。
  processIncoming();

  // 2. 定时读取传感器并回传遥测。
  unsigned long now = millis();
  if (now - lastTelemetry >= 20) {     // 50Hz
    lastTelemetry = now;
    readIMU();
    sendAttitude();
    sendImu();
  }
  if (now - lastHeartbeat >= 500) {    // 2Hz
    lastHeartbeat = now;
    sendHeartbeat();
  }

  // 3. 更新电机输出。
  updateMotors();
}
