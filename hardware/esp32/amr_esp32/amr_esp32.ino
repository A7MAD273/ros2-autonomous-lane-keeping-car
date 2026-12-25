// =====================================================================================
//  AMR Ackermann car - ESP32 low-level controller (MCT443s, section 6 "motor drivers")
//
//  Board:  ESP32 38-pin DevKit (ESP32-WROOM-32), Arduino IDE, "esp32 by Espressif" 3.3.x
//          Tools > Board > ESP32 Arduino > "ESP32 Dev Module"
//
//  What runs here (everything that needs exact timing):
//    * two rear motors (BTS7960) with a closed-loop wheel speed PI each
//    * two quadrature encoders, counted by the ESP32 hardware pulse counter (PCNT):
//      the CPU never sees the ~7600 encoder edges per second
//    * the MG996R steering servo (LEDC 50 Hz)
//    * MPU6050 IMU at 100 Hz (I2C, with a timeout so a loose wire can never hang the code)
//    * HC-SR04 ultrasonic at ~16 Hz (echo timed by an interrupt, no pulseIn())
//    * the serial link to the Raspberry Pi (protocol.h), with a command watchdog:
//      no command for cmd_timeout_ms -> brake and centre the steering
//
//  Tasks:
//    core 1  control_task  200 Hz, highest priority: encoders -> speed PI -> PWM, servo
//    core 0  sensor_task   100 Hz: IMU, ultrasonic, telemetry to the Pi
//    core 0  comms_task    reads commands / configuration from the Pi
//  A hardware task watchdog restarts the board if a task ever stops running.
//
//  The numbers (encoder scale, PI gains, servo calibration) are NOT in this file: the Pi
//  sends them at connect (MSG_CONFIG) from amr_ackermann_hw/config/hardware.yaml and the GUI
//  calibration. Until then the motors stay disabled.
// =====================================================================================
#include <driver/mcpwm_prelude.h>
#include <Arduino.h>
#include <Wire.h>
#include "driver/pulse_cnt.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"

#include "pins.h"
#include "protocol.h"

// ---- fixed settings ----------------------------------------------------------------
static const uint32_t SERIAL_BAUD      = 460800;
static const uint32_t CONTROL_HZ       = 200;
static const uint32_t SENSOR_HZ        = 100;     // IMU and telemetry rate
static const uint32_t US_PERIOD_TICKS  = 6;       // ultrasonic every 6 sensor ticks = 60 ms
static const uint32_t US_MAX_ECHO_US   = 25000;   // > 4.3 m: treated as "no echo"
static const uint32_t MOTOR_PWM_HZ     = 20000;   // above hearing
static const uint8_t  MOTOR_PWM_BITS   = 10;      // 0..1023
static const uint8_t  SERVO_PWM_BITS   = 16;
static const uint8_t  MPU_ADDR         = 0x68;
static const int      PCNT_LIMIT       = 30000;   // hardware counter wraps here; accumulated

// LEDC channels chosen by hand: two channels share one timer, so the 20 kHz motor
// channels (0-3) and the 50 Hz servo channel (4) never share a timer.
static const uint8_t CH_L_RPWM = 0, CH_L_LPWM = 1, CH_R_RPWM = 2, CH_R_LPWM = 3, CH_SERVO = 4;

// ---- shared state (protected by `lock`) ----------------------------------------------
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static Command  g_cmd = {0.0f, 0.0f, 0.0f, MODE_BRAKE};
static Config   g_cfg;
static bool     g_configured = false;
static int64_t  g_last_cmd_us = 0;

// written by control_task, read by sensor_task (telemetry)
static volatile int32_t  g_enc_left = 0, g_enc_right = 0;
static volatile int16_t  g_pwm_left = 0, g_pwm_right = 0;
static volatile uint16_t g_servo_us = 1475;
static volatile uint32_t g_step_max_us = 0;   // longest time between two control steps
static volatile bool     g_timeout = true;
static volatile bool     g_motors_on = false;
static volatile uint8_t  g_cpu_load = 0;

// ---- encoders (PCNT) ---------------------------------------------------------------
static pcnt_unit_handle_t pcnt_left = nullptr, pcnt_right = nullptr;

static pcnt_unit_handle_t make_encoder(int pin_a, int pin_b) {
  pcnt_unit_config_t ucfg = {};
  ucfg.low_limit = -PCNT_LIMIT;
  ucfg.high_limit = PCNT_LIMIT;
  ucfg.flags.accum_count = 1;                 // keep counting past the limits
  pcnt_unit_handle_t unit = nullptr;
  ESP_ERROR_CHECK(pcnt_new_unit(&ucfg, &unit));

  pcnt_glitch_filter_config_t filter = {};
  filter.max_glitch_ns = 2000;                // ignore spikes shorter than 2 us
  ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(unit, &filter));

  // Full quadrature (x4): every edge of A and of B counts, the other channel's level
  // gives the direction.
  pcnt_chan_config_t ca = {};
  ca.edge_gpio_num = pin_a;
  ca.level_gpio_num = pin_b;
  pcnt_channel_handle_t chan_a = nullptr;
  ESP_ERROR_CHECK(pcnt_new_channel(unit, &ca, &chan_a));
  pcnt_chan_config_t cb = {};
  cb.edge_gpio_num = pin_b;
  cb.level_gpio_num = pin_a;
  pcnt_channel_handle_t chan_b = nullptr;
  ESP_ERROR_CHECK(pcnt_new_channel(unit, &cb, &chan_b));

  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                               PCNT_CHANNEL_EDGE_ACTION_INCREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                               PCNT_CHANNEL_EDGE_ACTION_DECREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
  // accum_count needs watch points at the limits
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit, PCNT_LIMIT));
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit, -PCNT_LIMIT));
  ESP_ERROR_CHECK(pcnt_unit_enable(unit));
  ESP_ERROR_CHECK(pcnt_unit_clear_count(unit));
  ESP_ERROR_CHECK(pcnt_unit_start(unit));
  return unit;
}

static int32_t read_count(pcnt_unit_handle_t unit) {
  int c = 0;
  pcnt_unit_get_count(unit, &c);
  return (int32_t)c;
}

// ---- serial output (one writer at a time) -------------------------------------------
static SemaphoreHandle_t tx_mutex;

static void send_frame(uint8_t type, const void *payload, size_t n) {
  uint8_t frame[PROTO_MAX_FRAME + 8];
  size_t len = proto_build_frame(type, payload, n, frame);
  if (xSemaphoreTake(tx_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    // never block the sensor task on a full buffer: drop the frame instead
    if ((size_t)Serial.availableForWrite() >= len) Serial.write(frame, len);
    xSemaphoreGive(tx_mutex);
  }
}

static void send_text(const char *s) {
  size_t n = strnlen(s, PROTO_MAX_FRAME - 4);
  send_frame(MSG_TEXT, s, n);
}

// ---- motors and servo ----------------------------------------------------------------
static void set_motor(int pin_fwd, int pin_rev, float duty) {
  const uint32_t full = (1u << MOTOR_PWM_BITS) - 1;
  uint32_t d = (uint32_t)(fminf(fabsf(duty), 1.0f) * full);
  // duty 0 -> both low sides on -> the motor is braked (BTS7960 with EN high)
  ledcWrite(pin_fwd, duty > 0 ? d : 0);
  ledcWrite(pin_rev, duty < 0 ? d : 0);
}

static void set_enable(bool on) {
  digitalWrite(PIN_L_EN, on ? HIGH : LOW);
  digitalWrite(PIN_R_EN, on ? HIGH : LOW);
  g_motors_on = on;
}

// The servo has its own MCPWM timer (1 us steps, 50 Hz). The LEDC driver blocked the caller for
// up to two servo periods (40 ms) on every changed pulse: the wheel PI and the encoder counts
// stood still whenever the steering moved. A compare value only waits in a register and is
// taken over at the start of the next period, so this returns at once.
static mcpwm_cmpr_handle_t servo_cmp = nullptr;

static void servo_begin(float us) {
  mcpwm_timer_handle_t timer = nullptr;
  mcpwm_oper_handle_t oper = nullptr;
  mcpwm_gen_handle_t gen = nullptr;
  mcpwm_timer_config_t tcfg = {};
  tcfg.group_id = 0;
  tcfg.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
  tcfg.resolution_hz = 1000000;
  tcfg.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
  tcfg.period_ticks = 20000;
  ESP_ERROR_CHECK(mcpwm_new_timer(&tcfg, &timer));
  mcpwm_operator_config_t ocfg = {};
  ocfg.group_id = 0;
  ESP_ERROR_CHECK(mcpwm_new_operator(&ocfg, &oper));
  ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper, timer));
  mcpwm_comparator_config_t ccfg = {};
  ccfg.flags.update_cmp_on_tez = true;
  ESP_ERROR_CHECK(mcpwm_new_comparator(oper, &ccfg, &servo_cmp));
  mcpwm_generator_config_t gcfg = {};
  gcfg.gen_gpio_num = PIN_SERVO;
  ESP_ERROR_CHECK(mcpwm_new_generator(oper, &gcfg, &gen));
  ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(servo_cmp, (uint32_t)us));
  ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(gen,
      MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY,
                                   MCPWM_GEN_ACTION_HIGH)));
  ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(gen,
      MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, servo_cmp,
                                     MCPWM_GEN_ACTION_LOW)));
  ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
  ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP));
  g_servo_us = (uint16_t)us;
}

static void set_servo_us(float us) {
  uint32_t ticks = (uint32_t)lroundf(us);
  if (ticks == g_servo_us) return;
  if (mcpwm_comparator_set_compare_value(servo_cmp, ticks) == ESP_OK) g_servo_us = ticks;
}

// ---- wheel speed PI ------------------------------------------------------------------
struct WheelPI {
  float integ = 0.0f;
  float step(float ref, float meas, float dt, const Config &c) {
    if (fabsf(ref) < 0.005f) {          // stop: brake, forget the integral
      integ = 0.0f;
      return 0.0f;
    }
    float e = ref - meas;
    float out_wo_i = c.kff * ref + c.kp * e;
    float new_integ = integ + e * dt;
    float out = out_wo_i + c.ki * new_integ;
    // anti-windup: only integrate while the output is not saturated
    if (fabsf(out) < c.max_duty || (out > 0) != (e > 0)) integ = new_integ;
    out = out_wo_i + c.ki * integ;
    return fmaxf(-c.max_duty, fminf(c.max_duty, out));
  }
};

// ---- control task: core 1, 200 Hz ----------------------------------------------------
static void control_task(void *) {
  esp_task_wdt_add(nullptr);
  const TickType_t period = pdMS_TO_TICKS(1000 / CONTROL_HZ);
  const float dt_nominal = 1.0f / CONTROL_HZ;
  const int HIST = 41;                         // up to 200 ms speed window
  int32_t hist_l[HIST] = {0}, hist_r[HIST] = {0};
  int64_t hist_t[HIST] = {0};
  int head = 0, filled = 0;
  WheelPI pi_l, pi_r;
  TickType_t wake = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&wake, period);
    esp_task_wdt_reset();
    int64_t t0 = esp_timer_get_time();
    static int64_t t_prev = 0;
    if (t_prev && t0 - t_prev > g_step_max_us) g_step_max_us = (uint32_t)(t0 - t_prev);
    t_prev = t0;

    Command cmd; Config cfg; bool configured; int64_t last_cmd;
    portENTER_CRITICAL(&lock);
    cmd = g_cmd; cfg = g_cfg; configured = g_configured; last_cmd = g_last_cmd_us;
    portEXIT_CRITICAL(&lock);

    // encoders -> counts with the configured sign
    int32_t cl = read_count(pcnt_left), cr = read_count(pcnt_right);
    if (configured) { cl *= cfg.enc_sign_left; cr *= cfg.enc_sign_right; }
    g_enc_left = cl; g_enc_right = cr;

    hist_l[head] = cl; hist_r[head] = cr; hist_t[head] = t0;
    if (filled < HIST) filled++;
    int window = configured ? (int)lroundf(cfg.speed_window_s * CONTROL_HZ) : 4;
    window = window < 1 ? 1 : (window > HIST - 1 ? HIST - 1 : window);
    if (window > filled - 1) window = filled - 1;
    float v_l = 0.0f, v_r = 0.0f;
    if (window >= 1 && configured) {
      int old = (head - window + HIST) % HIST;
      float span = (t0 - hist_t[old]) * 1e-6f;
      if (span > 0) {
        v_l = (cl - hist_l[old]) * cfg.m_per_count / span;
        v_r = (cr - hist_r[old]) * cfg.m_per_count / span;
      }
    }
    head = (head + 1) % HIST;

    bool timeout = !configured || (t0 - last_cmd) > (int64_t)cfg.cmd_timeout_ms * 1000;
    g_timeout = timeout;

    float duty_l = 0.0f, duty_r = 0.0f, steer = 0.0f;
    if (!timeout) {
      steer = fmaxf(-cfg.max_steer_rad, fminf(cfg.max_steer_rad, cmd.steer));
      if (cmd.mode == MODE_SPEED) {
        duty_l = pi_l.step(cmd.left, v_l, dt_nominal, cfg);
        duty_r = pi_r.step(cmd.right, v_r, dt_nominal, cfg);
      } else if (cmd.mode == MODE_PWM_TEST) {
        duty_l = fmaxf(-cfg.max_duty, fminf(cfg.max_duty, cmd.left));
        duty_r = fmaxf(-cfg.max_duty, fminf(cfg.max_duty, cmd.right));
        pi_l.integ = pi_r.integ = 0.0f;
      } else {
        pi_l.integ = pi_r.integ = 0.0f;
      }
    } else {
      pi_l.integ = pi_r.integ = 0.0f;
    }

    if (configured) {
      set_enable(true);                        // enabled + duty 0 = braked
      set_motor(PIN_L_RPWM, PIN_L_LPWM, duty_l * cfg.motor_sign_left);
      set_motor(PIN_R_RPWM, PIN_R_LPWM, duty_r * cfg.motor_sign_right);
      float us = cfg.servo_center_us + steer * cfg.servo_us_per_rad;
      us = fmaxf(cfg.servo_min_us, fminf(cfg.servo_max_us, us));
      set_servo_us(us);
    } else {
      set_motor(PIN_L_RPWM, PIN_L_LPWM, 0);
      set_motor(PIN_R_RPWM, PIN_R_LPWM, 0);
      set_enable(false);
    }
    g_pwm_left = (int16_t)(duty_l * 1000);
    g_pwm_right = (int16_t)(duty_r * 1000);

    int64_t used = esp_timer_get_time() - t0;
    g_cpu_load = (uint8_t)min<int64_t>(100, used * CONTROL_HZ / 10000);
  }
}

// ---- ultrasonic echo interrupt -------------------------------------------------------
static volatile int64_t us_rise = 0;
static volatile uint32_t us_width = 0;
static volatile bool us_done = false;

static void IRAM_ATTR echo_isr() {
  int64_t now = esp_timer_get_time();
  if (digitalRead(PIN_US_ECHO)) {
    us_rise = now;
  } else if (us_rise != 0) {
    us_width = (uint32_t)(now - us_rise);
    us_rise = 0;
    us_done = true;
  }
}

// ---- MPU6050 -------------------------------------------------------------------------
static bool mpu_write(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool mpu_init() {
  bool ok = mpu_write(0x6B, 0x80);           // reset
  delay(100);
  ok = mpu_write(0x6B, 0x01);                // wake up, clock = gyro X PLL
  ok = ok && mpu_write(0x19, 9);             // sample rate 1 kHz / (1 + 9) = 100 Hz
  ok = ok && mpu_write(0x1A, 0x03);          // digital low-pass 44 Hz
  ok = ok && mpu_write(0x1B, 0x08);          // gyro +-500 deg/s
  ok = ok && mpu_write(0x1C, 0x08);          // accel +-4 g
  if (!ok) return false;
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);                          // WHO_AM_I
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU_ADDR, (uint8_t)1) != 1)
    return false;
  uint8_t who = Wire.read();
  char msg[48];
  snprintf(msg, sizeof msg, "MPU6050 ready, WHO_AM_I=0x%02X", who);
  send_text(msg);
  return who != 0x00 && who != 0xFF;
}

static bool mpu_read(int16_t v[7]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);                          // ACCEL_XOUT_H .. GYRO_ZOUT_L (14 bytes)
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read(), lo = Wire.read();
    v[i] = (int16_t)((hi << 8) | lo);        // ax ay az temp gx gy gz
  }
  return true;
}

// ---- sensor task: core 0, 100 Hz -----------------------------------------------------
static void sensor_task(void *) {
  esp_task_wdt_add(nullptr);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  Wire.setTimeOut(3);                        // ms: a loose wire cannot hang the task
  bool imu_ok = mpu_init();
  int imu_fail = 0;
  int64_t last_imu_retry = 0;

  pinMode(PIN_US_TRIG, OUTPUT);
  digitalWrite(PIN_US_TRIG, LOW);
  pinMode(PIN_US_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_US_ECHO), echo_isr, CHANGE);
  uint16_t us_mm = 0xFFFF;
  uint8_t us_seq = 0;
  bool us_waiting = false;

  Telemetry tm = {};
  int16_t raw[7] = {0};
  uint32_t tick = 0;
  TickType_t wake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / SENSOR_HZ);

  for (;;) {
    vTaskDelayUntil(&wake, period);
    esp_task_wdt_reset();
    tick++;

    // -- IMU --
    int64_t t_sample = esp_timer_get_time();
    if (imu_ok) {
      if (mpu_read(raw)) {
        imu_fail = 0;
      } else if (++imu_fail >= 5) {
        imu_ok = false;
        send_text("MPU6050 lost: check SDA 13 / SCL 14 / power");
      }
    } else if (t_sample - last_imu_retry > 1000000) {      // retry once a second
      last_imu_retry = t_sample;
      imu_ok = mpu_init();
    }

    // -- ultrasonic: finished measurement? --
    if (us_done) {
      uint32_t w = us_width;
      us_done = false;
      us_waiting = false;
      us_mm = (w > US_MAX_ECHO_US) ? 0xFFFF : (uint16_t)(w * 0.1715f);  // 343 m/s, there and back
      us_seq++;
    }
    // -- ultrasonic: next trigger every 60 ms --
    if (tick % US_PERIOD_TICKS == 0) {
      if (us_waiting) {                       // previous ping never came back
        us_mm = 0xFFFF;
        us_seq++;
        us_waiting = false;
      }
      if (!digitalRead(PIN_US_ECHO)) {        // sensor ready (echo line low)
        us_rise = 0;
        digitalWrite(PIN_US_TRIG, HIGH);
        delayMicroseconds(10);
        digitalWrite(PIN_US_TRIG, LOW);
        us_waiting = true;
      }
    }

    // -- control loop health: every stall over 8 ms (at most once a second), else once a minute --
    static int64_t t_health = 0;
    int64_t since = t_sample - t_health;
    if (since > 60000000 || (since > 1000000 && g_step_max_us > 8000)) {
      char msg[56];
      snprintf(msg, sizeof msg, "longest control step %.1f ms (normal 5.0)", g_step_max_us / 1000.0f);
      send_text(msg);
      g_step_max_us = 0;
      t_health = t_sample;
    }

    // -- telemetry --
    tm.t_us = (uint32_t)t_sample;
    tm.enc_left = g_enc_left;
    tm.enc_right = g_enc_right;
    tm.ax = raw[0]; tm.ay = raw[1]; tm.az = raw[2];
    tm.gx = raw[4]; tm.gy = raw[5]; tm.gz = raw[6];
    tm.us_mm = us_mm;
    tm.us_seq = us_seq;
    tm.pwm_left = g_pwm_left;
    tm.pwm_right = g_pwm_right;
    tm.servo_us = g_servo_us;
    bool configured;
    portENTER_CRITICAL(&lock);
    configured = g_configured;
    portEXIT_CRITICAL(&lock);
    tm.flags = (imu_ok ? FLAG_IMU_OK : 0) | (g_timeout ? FLAG_CMD_TIMEOUT : 0) |
               (g_motors_on ? FLAG_MOTORS_ON : 0) | (configured ? FLAG_CONFIGURED : 0);
    tm.seq++;
    tm.cpu_load = g_cpu_load;
    send_frame(MSG_TELEMETRY, &tm, sizeof tm);
  }
}

// ---- comms task: core 0, reads frames from the Pi -------------------------------------
static void comms_task(void *) {
  uint8_t buf[PROTO_MAX_FRAME + 8];
  uint8_t raw[PROTO_MAX_FRAME + 8];
  size_t n = 0;
  bool overflow = false;
  for (;;) {
    int avail = Serial.available();
    if (avail <= 0) { vTaskDelay(1); continue; }
    while (avail-- > 0) {
      int b = Serial.read();
      if (b < 0) break;
      if (b != 0) {
        if (n < sizeof buf) buf[n++] = (uint8_t)b; else overflow = true;
        continue;
      }
      // end of frame
      if (!overflow && n > 0) {
        size_t len = proto_cobs_decode(buf, n, raw);
        uint8_t type = 0;
        int plen = proto_check(raw, len, &type);
        if (type == MSG_COMMAND && plen == (int)sizeof(Command)) {
          Command c;
          memcpy(&c, raw + 1, sizeof c);
          portENTER_CRITICAL(&lock);
          g_cmd = c;
          g_last_cmd_us = esp_timer_get_time();
          portEXIT_CRITICAL(&lock);
        } else if (type == MSG_CONFIG && plen == (int)sizeof(Config)) {
          Config c;
          memcpy(&c, raw + 1, sizeof c);
          portENTER_CRITICAL(&lock);
          g_cfg = c;
          g_configured = true;
          portEXIT_CRITICAL(&lock);
        }
      }
      n = 0;
      overflow = false;
    }
  }
}

// ---- setup -----------------------------------------------------------------------------
void setup() {
  // motors off before anything else
  pinMode(PIN_L_EN, OUTPUT);
  pinMode(PIN_R_EN, OUTPUT);
  set_enable(false);

  Serial.setRxBufferSize(1024);
  Serial.setTxBufferSize(2048);
  Serial.begin(SERIAL_BAUD);
  tx_mutex = xSemaphoreCreateMutex();

  ledcAttachChannel(PIN_L_RPWM, MOTOR_PWM_HZ, MOTOR_PWM_BITS, CH_L_RPWM);
  ledcAttachChannel(PIN_L_LPWM, MOTOR_PWM_HZ, MOTOR_PWM_BITS, CH_L_LPWM);
  ledcAttachChannel(PIN_R_RPWM, MOTOR_PWM_HZ, MOTOR_PWM_BITS, CH_R_RPWM);
  ledcAttachChannel(PIN_R_LPWM, MOTOR_PWM_HZ, MOTOR_PWM_BITS, CH_R_LPWM);
  set_motor(PIN_L_RPWM, PIN_L_LPWM, 0);
  set_motor(PIN_R_RPWM, PIN_R_LPWM, 0);
  servo_begin(1475);                         // the car's centre; the Pi's config follows

  pcnt_left = make_encoder(PIN_ENC_L_A, PIN_ENC_L_B);
  pcnt_right = make_encoder(PIN_ENC_R_A, PIN_ENC_R_B);

  // task watchdog: 1 s, restart the board if a task hangs
  esp_task_wdt_config_t wdt = {};
  wdt.timeout_ms = 1000;
  wdt.idle_core_mask = 0;
  wdt.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);

  xTaskCreatePinnedToCore(control_task, "control", 6144, nullptr, configMAX_PRIORITIES - 2,
                          nullptr, 1);
  xTaskCreatePinnedToCore(sensor_task, "sensor", 6144, nullptr, 5, nullptr, 0);
  xTaskCreatePinnedToCore(comms_task, "comms", 4096, nullptr, 4, nullptr, 0);
  send_text("AMR ESP32 controller started, waiting for configuration from the Pi");
}

void loop() {
  vTaskDelete(nullptr);   // all work is in the tasks above
}
