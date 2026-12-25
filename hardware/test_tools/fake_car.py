"""Test harness: a fake ESP32 on a pty (speaks protocol.h) + simple car physics on the
Task 2 track + fake /lane/measurement (instead of the camera). Not shipped."""
import math, os, sys, threading, time, struct, random
sys.path.insert(0, '/tmp/ws/install/amr_ackermann_hw/lib/python3.12/site-packages')
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3Stamped
from amr_ackermann_hw import protocol as P

L, T, LOOK = 0.26, 0.21, 0.6
SENSOR = 0.31
START_LINE = 0.34
OBST = [(START_LINE + 4.0, 0.0), (START_LINE + 8.0, 0.42)]

master, slave = os.openpty()
os.set_blocking(master, False)
open('/tmp/t/pty', 'w').write(os.ttyname(slave))
import tty; tty.setraw(slave)

st = dict(X=0.0, Y=0.0, th=0.0, vl=0.0, vr=0.0, dl=0.0, dr=0.0, cfg=None, cmd=(0, 0, 0, 0),
          cmd_t=0.0, us=0xFFFF, us_seq=0, collisions=0, maxy=0.0, cmds=0, configs=0)
lock = threading.Lock()
reader = P.FrameReader()


def ultrasonic():
    X, Y, th = st['X'], st['Y'], st['th']
    sx, sy = X + SENSOR * math.cos(th), Y + SENSOR * math.sin(th)
    best = None
    for ox, oy in OBST:
        dx, dy = ox - sx, oy - sy
        d = dx * math.cos(th) + dy * math.sin(th) - 0.15
        lat = abs(-dx * math.sin(th) + dy * math.cos(th))
        if 0 < d < 4.0 and lat < 0.15 + d * math.tan(math.radians(7.5)):
            if random.random() < 0.85:
                best = d if best is None else min(best, d)
    return 0xFFFF if best is None else int(best * 1000)


def esp_loop():
    seq = 0; t0 = time.time(); tick = 0
    while True:
        time.sleep(0.01); tick += 1
        try:
            data = os.read(master, 4096)
        except BlockingIOError:
            data = b''
        for typ, pl in reader.feed(data):
            if typ == P.MSG_CONFIG:
                st['cfg'] = dict(zip(P.CONFIG_FIELDS, P.CONFIG.unpack(pl)[:16])); st['configs'] += 1
            elif typ == P.MSG_COMMAND:
                st['cmd'] = P.COMMAND.unpack(pl); st['cmd_t'] = time.time(); st['cmds'] += 1
        dt = 0.01
        cfg = st['cfg']
        left, right, steer, mode = st['cmd']
        if cfg is None or time.time() - st['cmd_t'] > 0.3 or mode != P.MODE_SPEED:
            left = right = 0.0
        a = dt / 0.08
        st['vl'] += a * (left - st['vl']); st['vr'] += a * (right - st['vr'])
        v = (st['vl'] + st['vr']) / 2; w = (st['vr'] - st['vl']) / T
        st['th'] += w * dt
        st['X'] += v * math.cos(st['th']) * dt; st['Y'] += v * math.sin(st['th']) * dt
        st['dl'] += st['vl'] * dt; st['dr'] += st['vr'] * dt
        for ox, oy in OBST:   # car body near a box?
            if abs(st['X'] + 0.15 - ox) < 0.3 and abs(st['Y'] - oy) < 0.27:
                st['collisions'] += 1
        if tick % 6 == 0:
            st['us'] = ultrasonic(); st['us_seq'] = (st['us_seq'] + 1) % 256
        res = cfg['m_per_count'] if cfg else 0.000712
        gz = int(math.degrees(w) * 65.5 + random.gauss(0, 3)) + 4
        seq = (seq + 1) % 256
        pl = P.TELEMETRY.pack(int((time.time() - t0) * 1e6) & 0xFFFFFFFF, int(st['dl'] / res), int(st['dr'] / res),
                              0, 0, 8192, 0, 0, max(-32768, min(32767, gz)), st['us'], st['us_seq'],
                              int(left * 300), int(right * 300), int(1500 + steer * 636), 0x0D if cfg else 0x02, seq, 2)
        os.write(master, P.build_frame(P.MSG_TELEMETRY, pl))


class FakeLane(Node):
    def __init__(self):
        super().__init__('fake_lane')
        self.pub = self.create_publisher(Vector3Stamped, '/lane/measurement', 10)
        self.create_timer(1 / 30, self.tick)

    def tick(self):
        X, Y, th = st['X'], st['Y'], st['th']
        py = Y + LOOK * math.sin(th)
        c = min(0.42, max(0.0, round(py / 0.42) * 0.42))
        if abs(py - 0.21) < 0.06:      # halfway: detector would not see a clean lane
            return
        if X + 0.31 > START_LINE + 10.0:   # past the finish: tape ends
            return
        m = Vector3Stamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.vector.x = (c - Y - LOOK * math.sin(th)) / math.cos(th) + random.gauss(0, 0.005)
        m.vector.y = -th + random.gauss(0, 0.005)
        m.vector.z = 0.42
        self.pub.publish(m)


threading.Thread(target=esp_loop, daemon=True).start()
rclpy.init()
n = FakeLane()
last = 0
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.time() - last > 1.0:
        last = time.time()
        print(f"X={st['X']:.2f} Y={st['Y']:.3f} th={math.degrees(st['th']):.1f} v={(st['vl']+st['vr'])/2:.2f} "
              f"us={st['us']} cmds={st['cmds']} cfgs={st['configs']} coll={st['collisions']}", flush=True)
