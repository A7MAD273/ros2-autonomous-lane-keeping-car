// =====================================================================================
//  ESP32 <-> Raspberry Pi serial protocol (USB cable, 460800 baud, 8N1)
//
//  Every message is one frame:   COBS( type | payload | crc16 ) 0x00
//    * COBS (Consistent Overhead Byte Stuffing) removes every 0x00 from the data, so a
//      0x00 byte always means "end of frame". After a lost or broken byte the receiver
//      re-synchronises at the next 0x00.
//    * crc16 = CRC-16/CCITT-FALSE over type + payload, little-endian. A frame with a wrong
//      CRC is thrown away, never half-used.
//    * All numbers are little-endian (ESP32 and Raspberry Pi are both little-endian).
//
//  The same layout is implemented in Python in amr_ackermann_hw/protocol.py.
//  If you change a struct here, change it there too.
// =====================================================================================
#pragma once
#include <stdint.h>
#include <stddef.h>

#define PROTO_MAX_FRAME 96

// ---- ESP32 -> Pi -------------------------------------------------------------------
#define MSG_TELEMETRY 0x01   // 100 Hz, one per IMU sample
#define MSG_TEXT      0x02   // log line (boot, errors)

// ---- Pi -> ESP32 -------------------------------------------------------------------
#define MSG_COMMAND   0x10   // >= 20 Hz; if none for cmd_timeout_ms the car brakes
#define MSG_CONFIG    0x11   // sent by the Pi at connect and after every calibration change

// telemetry flags
#define FLAG_IMU_OK        0x01
#define FLAG_CMD_TIMEOUT   0x02   // no command from the Pi: braking, steering centred
#define FLAG_MOTORS_ON     0x04   // BTS7960 enable pins high
#define FLAG_CONFIGURED    0x08   // a MSG_CONFIG has been received since boot

// command modes
#define MODE_BRAKE     0   // both motors braked, steering as commanded
#define MODE_SPEED     1   // closed-loop wheel speed (m/s) on both rear wheels
#define MODE_PWM_TEST  2   // open loop: left/right are PWM fractions -1..1 (calibration only)

#pragma pack(push, 1)
struct Telemetry {            // MSG_TELEMETRY payload (36 bytes)
  uint32_t t_us;              // ESP32 micros() when the IMU sample was read
  int32_t  enc_left;          // accumulated encoder counts (sign already applied)
  int32_t  enc_right;
  int16_t  ax, ay, az;        // MPU6050 raw, +-4 g   -> 8192 LSB/g
  int16_t  gx, gy, gz;        // MPU6050 raw, +-500 deg/s -> 65.5 LSB/(deg/s)
  uint16_t us_mm;             // last ultrasonic distance [mm], 0xFFFF = no echo
  uint8_t  us_seq;            // +1 at every new ultrasonic measurement
  int16_t  pwm_left;          // applied duty, -1000..1000
  int16_t  pwm_right;
  uint16_t servo_us;          // applied servo pulse [us]
  uint8_t  flags;             // FLAG_*
  uint8_t  seq;               // +1 per telemetry frame (lost-frame counter on the Pi)
  uint8_t  cpu_load;          // control loop load, percent of its period
};

struct Command {              // MSG_COMMAND payload (13 bytes)
  float   left;               // MODE_SPEED: wheel ground speed [m/s];  MODE_PWM_TEST: -1..1
  float   right;
  float   steer;              // bicycle (centre) steering angle [rad], + = left
  uint8_t mode;               // MODE_*
};

struct Config {               // MSG_CONFIG payload (52 bytes)
  float    m_per_count;       // wheel travel per encoder count [m]
  int8_t   enc_sign_left;     // +1 / -1 so that forward = counts up
  int8_t   enc_sign_right;
  int8_t   motor_sign_left;   // +1 / -1 so that + PWM = forward
  int8_t   motor_sign_right;
  float    kp;                // wheel speed PI: duty per (m/s) error
  float    ki;                // duty per (m/s * s)
  float    kff;               // feed-forward: duty per (m/s) of target
  float    max_duty;          // 0..1
  float    servo_center_us;   // pulse for straight wheels
  float    servo_us_per_rad;  // pulse change per rad of centre steering (sign = direction)
  float    servo_min_us;      // mechanical limits of the linkage
  float    servo_max_us;
  float    max_steer_rad;     // centre steering limit
  float    speed_window_s;    // wheel speed is measured over this window
  uint16_t cmd_timeout_ms;    // brake if no MSG_COMMAND for this long
  uint16_t reserved;
};
#pragma pack(pop)

// ---- CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) --------------------------------
static inline uint16_t proto_crc16(const uint8_t *d, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; i++) {
    crc ^= (uint16_t)d[i] << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
  }
  return crc;
}

// ---- COBS ----------------------------------------------------------------------------
// encode n bytes of `in` into `out` (needs n + n/254 + 1 bytes); returns encoded length
static inline size_t proto_cobs_encode(const uint8_t *in, size_t n, uint8_t *out) {
  size_t code_i = 0, o = 1;
  uint8_t code = 1;
  for (size_t i = 0; i < n; i++) {
    if (in[i] == 0) {
      out[code_i] = code; code = 1; code_i = o++;
    } else {
      out[o++] = in[i];
      if (++code == 0xFF) { out[code_i] = code; code = 1; code_i = o++; }
    }
  }
  out[code_i] = code;
  return o;
}

// decode n bytes (no trailing 0x00); returns decoded length or 0 on a malformed frame
static inline size_t proto_cobs_decode(const uint8_t *in, size_t n, uint8_t *out) {
  size_t i = 0, o = 0;
  while (i < n) {
    uint8_t code = in[i++];
    if (code == 0 || i + code - 1 > n) return 0;
    for (uint8_t k = 1; k < code; k++) out[o++] = in[i++];
    if (code != 0xFF && i < n) out[o++] = 0;
  }
  return o;
}

// build a complete frame (COBS + 0x00) from type + payload; returns its length
static inline size_t proto_build_frame(uint8_t type, const void *payload, size_t n,
                                       uint8_t *frame) {
  uint8_t raw[PROTO_MAX_FRAME];
  raw[0] = type;
  for (size_t i = 0; i < n; i++) raw[1 + i] = ((const uint8_t *)payload)[i];
  uint16_t crc = proto_crc16(raw, n + 1);
  raw[n + 1] = crc & 0xFF;
  raw[n + 2] = crc >> 8;
  size_t len = proto_cobs_encode(raw, n + 3, frame);
  frame[len++] = 0x00;
  return len;
}

// check a decoded frame: returns payload length (type in *type) or -1 if the CRC is wrong
static inline int proto_check(const uint8_t *raw, size_t n, uint8_t *type) {
  if (n < 3) return -1;
  uint16_t crc = raw[n - 2] | (raw[n - 1] << 8);
  if (crc != proto_crc16(raw, n - 2)) return -1;
  *type = raw[0];
  return (int)n - 3;
}
