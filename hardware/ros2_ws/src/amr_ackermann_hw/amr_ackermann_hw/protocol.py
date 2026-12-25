"""ESP32 <-> Raspberry Pi serial protocol (Python side).

The same layout as esp32/amr_esp32/protocol.h (read that file for the details):
    frame = COBS(type | payload | crc16-ccitt-false little-endian) + b'\\x00'
If a struct changes there, change it here too.
"""
import struct

MSG_TELEMETRY = 0x01
MSG_TEXT = 0x02
MSG_COMMAND = 0x10
MSG_CONFIG = 0x11

FLAG_IMU_OK = 0x01
FLAG_CMD_TIMEOUT = 0x02
FLAG_MOTORS_ON = 0x04
FLAG_CONFIGURED = 0x08

MODE_BRAKE = 0
MODE_SPEED = 1
MODE_PWM_TEST = 2

# little-endian, packed (same order as the C structs)
TELEMETRY = struct.Struct('<Iii6hHBhhHBBB')
COMMAND = struct.Struct('<fffB')
CONFIG = struct.Struct('<f4b10fHH')

TELEMETRY_FIELDS = ('t_us', 'enc_left', 'enc_right', 'ax', 'ay', 'az', 'gx', 'gy', 'gz',
                    'us_mm', 'us_seq', 'pwm_left', 'pwm_right', 'servo_us', 'flags', 'seq',
                    'cpu_load')

CONFIG_FIELDS = ('m_per_count', 'enc_sign_left', 'enc_sign_right', 'motor_sign_left',
                 'motor_sign_right', 'kp', 'ki', 'kff', 'max_duty', 'servo_center_us',
                 'servo_us_per_rad', 'servo_min_us', 'servo_max_us', 'max_steer_rad',
                 'speed_window_s', 'cmd_timeout_ms')

assert TELEMETRY.size == 36 and COMMAND.size == 13 and CONFIG.size == 52


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    out = bytearray(b'\x00')
    code_i, code = 0, 1
    for b in data:
        if b == 0:
            out[code_i] = code
            code, code_i = 1, len(out)
            out.append(0)
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_i] = code
                code, code_i = 1, len(out)
                out.append(0)
    out[code_i] = code
    return bytes(out)


def cobs_decode(data: bytes):
    """Returns the decoded bytes, or None for a malformed frame."""
    out = bytearray()
    i, n = 0, len(data)
    while i < n:
        code = data[i]
        i += 1
        if code == 0 or i + code - 1 > n:
            return None
        out += data[i:i + code - 1]
        i += code - 1
        if code != 0xFF and i < n:
            out.append(0)
    return bytes(out)


def build_frame(msg_type: int, payload: bytes) -> bytes:
    raw = bytes([msg_type]) + payload
    crc = crc16(raw)
    return cobs_encode(raw + bytes([crc & 0xFF, crc >> 8])) + b'\x00'


def parse_frame(encoded: bytes):
    """One frame without its 0x00. Returns (type, payload) or None (bad COBS or CRC)."""
    raw = cobs_decode(encoded)
    if raw is None or len(raw) < 3:
        return None
    if crc16(raw[:-2]) != (raw[-2] | (raw[-1] << 8)):
        return None
    return raw[0], raw[1:-2]


class FrameReader:
    """Collects bytes from the serial port and yields complete, checked frames."""

    def __init__(self, max_len=128):
        self.buf = bytearray()
        self.max_len = max_len
        self.bad_frames = 0

    def feed(self, data: bytes):
        frames = []
        for b in data:
            if b != 0:
                if len(self.buf) <= self.max_len:
                    self.buf.append(b)
                continue
            if self.buf:
                if len(self.buf) > self.max_len:
                    self.bad_frames += 1
                else:
                    f = parse_frame(bytes(self.buf))
                    if f is None:
                        self.bad_frames += 1
                    else:
                        frames.append(f)
            self.buf.clear()
        return frames


def decode_telemetry(payload: bytes):
    if len(payload) != TELEMETRY.size:
        return None
    return dict(zip(TELEMETRY_FIELDS, TELEMETRY.unpack(payload)))


def encode_command(left: float, right: float, steer: float, mode: int) -> bytes:
    return build_frame(MSG_COMMAND, COMMAND.pack(left, right, steer, mode))


def encode_config(cfg: dict) -> bytes:
    values = [cfg[k] for k in CONFIG_FIELDS] + [0]
    values[1:5] = [int(v) for v in values[1:5]]
    values[15] = int(values[15])
    return build_frame(MSG_CONFIG, CONFIG.pack(*values))
