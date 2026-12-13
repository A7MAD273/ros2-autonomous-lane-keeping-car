"""Drive straight at 0.4 m/s towards obstacle 1 and record raw ultrasonic scans + true distance."""
import math, time, json, rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
rclpy.init(); n = Node('rec_us')
v = n.create_publisher(Float64, '/velocity', 10); s = n.create_publisher(Float64, '/steering_angle', 10)
pose = [None]; rec = []
n.create_subscription(Odometry, '/ground_truth/odom', lambda m: pose.__setitem__(0, (m.pose.pose.position.x, m.pose.pose.position.y)), 10)
def on_scan(m):
    if pose[0] is None: return
    rec.append({'x': pose[0][0], 'y': pose[0][1], 'amin': m.angle_min, 'ainc': m.angle_increment,
                'r': [r if math.isfinite(r) else None for r in m.ranges]})
n.create_subscription(LaserScan, '/ultrasonic/scan', on_scan, 10)
t0 = time.time()
while pose[0] is None and time.time() - t0 < 60: rclpy.spin_once(n, timeout_sec=0.1)
while pose[0][0] < 3.3 and time.time() - t0 < 60:
    v.publish(Float64(data=0.4)); s.publish(Float64(data=0.0)); rclpy.spin_once(n, timeout_sec=0.02)
for _ in range(20): v.publish(Float64(data=0.0)); rclpy.spin_once(n, timeout_sec=0.05)
json.dump(rec, open('us_scans.json', 'w'))
print('scans', len(rec), 'last x', pose[0])
