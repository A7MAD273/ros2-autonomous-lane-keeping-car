#!/usr/bin/env python3
"""Environment representation (section 5.3): what the car has perceived, in the odom frame,
for RViz (launch with rviz:=true).

  * the car's path         (EKF pose)                                -> /env/path
  * the lane lines it saw  (camera: each result's left and right tape at `lane_lookahead`
                            ahead, placed with the EKF pose at the image time) -> /env/markers
  * the lane centre        (same, the middle)                        -> /env/markers
  * the obstacles it saw   (ultrasonic distances put in front of the sensor; readings
                            within `env_obstacle_merge` of a known one refine it; shown
                            once `obstacle_confirm_count` readings agree, or once the
                            driver changes lane for it; kept for the whole run)
Like the driver, results are used only while it drives in a lane (state FOLLOW).
                                                                     -> /env/markers
The map starts again at every /task/start. Only perception results are used, never the
Gazebo positions, so it shows what the car knows, not where things really are.

The car itself is drawn from /robot_description with the same colours as in Gazebo
(-> /env/car, one marker per URDF box / cylinder / sphere, fixed to its link's TF frame).

For comparison only (simulation, the robot never knows it): the real tapes of the task, from
the track layout in config/parameters.yaml, drawn faint grey ("ground truth (sim only)").
They are put in odom with the EKF pose while the car stands on its start pose (state WAIT),
so they also show how far the EKF has drifted by the end of the run.
"""
import math
import xml.etree.ElementTree as ET
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rcl_interfaces.msg import ParameterDescriptor
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import ColorRGBA, Float64, Int32, String
from visualization_msgs.msg import Marker, MarkerArray


def param(node, name):
    node.declare_parameter(name, descriptor=ParameterDescriptor(dynamic_typing=True))
    v = node.get_parameter(name).value
    if v is None:
        raise RuntimeError(f'parameter {name} missing in config/parameters.yaml')
    return v


class EnvironmentMap(Node):
    def __init__(self):
        super().__init__('environment_map')
        p = lambda name: float(param(self, name))                 # noqa: E731
        self.lookahead = p('lane_lookahead')
        front = p('wheelbase') + p('front_overhang')             # rear axle to front bumper
        self.sensor_x = front                                    # ultrasonic at the bumper
        self.spacing = p('env_point_spacing')
        self.merge = p('env_obstacle_merge')
        self.confirm = int(p('obstacle_confirm_count'))
        # track layout (ground truth, sim only) and the car's start pose, as in the task panel
        self.lane_w, self.tape_w, self.tape_l = p('lane_width'), p('tape_width'), p('tape_length')
        self.start_x = -(front + p('start_line_gap'))
        self.task1_y = p('task1_lane_centre_y')
        self.task = 0
        self.history = deque(maxlen=200)          # (time, x, y, yaw) to place camera results
        self.reset()
        self.path_pub = self.create_publisher(Path, '/env/path', 1)
        self.marker_pub = self.create_publisher(MarkerArray, '/env/markers', 1)
        self.create_subscription(Odometry, '/odom/filtered', self.on_pose, 20)
        self.create_subscription(Vector3Stamped, '/lane/measurement', self.on_lane, 10)
        self.create_subscription(Float64, '/obstacle/distance', self.on_obstacle, 10)
        self.create_subscription(Int32, '/task/start', self.on_start, 10)
        self.create_subscription(String, '/driver/state', self.on_state, 10)
        self.state = 'IDLE'
        self.create_timer(0.2, self.publish)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.car_pub = self.create_publisher(MarkerArray, '/env/car', latched)
        self.create_subscription(String, '/robot_description', self.on_robot, latched)

    def on_robot(self, m):
        """The car as markers, with the URDF colours (RViz's RobotModel draws it very dark)."""
        robot = ET.fromstring(m.data)
        colours = {mat.get('name'): mat.find('color').get('rgba')
                   for mat in robot.findall('material') if mat.find('color') is not None}
        arr = MarkerArray()
        for link in robot.findall('link'):
            for visual in link.findall('visual'):
                geometry = visual.find('geometry')[0]
                mk = Marker(id=len(arr.markers), action=Marker.ADD, ns='car', frame_locked=True)
                mk.header.frame_id = link.get('name')
                if geometry.tag == 'box':
                    mk.type = Marker.CUBE
                    mk.scale.x, mk.scale.y, mk.scale.z = map(float, geometry.get('size').split())
                elif geometry.tag in ('cylinder', 'sphere'):
                    r = float(geometry.get('radius'))
                    mk.type = Marker.CYLINDER if geometry.tag == 'cylinder' else Marker.SPHERE
                    mk.scale.x = mk.scale.y = 2 * r
                    mk.scale.z = float(geometry.get('length', 2 * r))
                else:
                    continue                      # (no meshes in this model)
                origin = visual.find('origin')
                xyz = origin.get('xyz', '0 0 0') if origin is not None else '0 0 0'
                rpy = origin.get('rpy', '0 0 0') if origin is not None else '0 0 0'
                pos = mk.pose.position
                pos.x, pos.y, pos.z = map(float, xyz.split())
                r, p, y = map(float, rpy.split())
                o = mk.pose.orientation              # roll-pitch-yaw -> quaternion
                cr, sr, cp, sp = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2)
                cy, sy = math.cos(y / 2), math.sin(y / 2)
                o.w = cr * cp * cy + sr * sp * sy
                o.x = sr * cp * cy - cr * sp * sy
                o.y = cr * sp * cy + sr * cp * sy
                o.z = cr * cp * sy - sr * sp * cy
                material = visual.find('material')
                rgba = '0.5 0.5 0.5 1'
                if material is not None:
                    inline = material.find('color')
                    rgba = inline.get('rgba') if inline is not None else colours.get(
                        material.get('name'), rgba)
                c = [float(v) for v in rgba.split()]
                mk.color = ColorRGBA(r=c[0], g=c[1], b=c[2], a=c[3])
                arr.markers.append(mk)
        self.car_pub.publish(arr)

    def reset(self):
        self.path = []
        self.left, self.right, self.centre = [], [], []
        self.obstacles = []                       # [x, y, readings, driver went round it]
        self.latest = None                        # the obstacle of the last reading
        self.anchor = None                        # EKF pose at the start pose (ground truth)

    def on_start(self, m):
        self.reset()
        self.task = m.data

    def on_state(self, m):
        if m.data == 'WAIT' and self.history:   # standing on the start pose: tie the
            self.anchor = self.history[-1][1:]   # track layout to odom here
        if m.data == 'CHANGE' and self.state != 'CHANGE' and self.latest:
            self.latest[3] = True     # the car is going round it: the driver confirmed it
        self.state = m.data

    def on_pose(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        self.history.append((t, x, y, yaw))
        if not self.path or math.dist(self.path[-1], (x, y)) >= self.spacing:
            self.path.append((x, y))

    def pose_at(self, t):
        if not self.history:
            return None
        return min(self.history, key=lambda h: abs(h[0] - t))[1:]

    def on_lane(self, m):
        # same rule as the driver: lane results only while driving in a lane
        pose = self.pose_at(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec)
        if pose is None or self.state != 'FOLLOW':
            return
        x, y, yaw = pose
        offset, heading, width = m.vector.x, m.vector.y, m.vector.z
        cx = x + self.lookahead * math.cos(yaw) - offset * math.sin(yaw)   # lane centre
        cy = y + self.lookahead * math.sin(yaw) + offset * math.cos(yaw)
        nx, ny = -math.sin(yaw + heading), math.cos(yaw + heading)          # lane's left
        for line, side in ((self.centre, 0.0), (self.left, 0.5), (self.right, -0.5)):
            px, py = cx + side * width * nx, cy + side * width * ny
            if not line or math.dist(line[-1], (px, py)) >= self.spacing:
                line.append((px, py))

    def on_obstacle(self, m):
        if not math.isfinite(m.data) or not self.history or self.state != 'FOLLOW':
            return
        _, x, y, yaw = self.history[-1]
        r = self.sensor_x + m.data
        ox, oy = x + r * math.cos(yaw), y + r * math.sin(yaw)
        for o in self.obstacles:
            if math.dist(o[:2], (ox, oy)) < self.merge:
                o[2] += 1
                o[0] += (ox - o[0]) / o[2]
                o[1] += (oy - o[1]) / o[2]
                self.latest = o
                return
        self.latest = [ox, oy, 1, False]
        self.obstacles.append(self.latest)

    def publish(self):
        now = self.get_clock().now().to_msg()
        path = Path()
        path.header.frame_id = 'odom'
        path.header.stamp = now
        for x, y in self.path:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)

        arr = MarkerArray()
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = 'odom'
        arr.markers.append(clear)

        def marker(i, kind, ns, rgba, scale):
            mk = Marker(id=i, type=kind, action=Marker.ADD, ns=ns)
            mk.header.frame_id = 'odom'
            mk.header.stamp = now
            mk.pose.orientation.w = 1.0
            mk.scale.x = mk.scale.y = mk.scale.z = scale
            mk.color = ColorRGBA(r=float(rgba[0]), g=float(rgba[1]), b=float(rgba[2]), a=float(rgba[3]))
            mk.lifetime = Duration(sec=1)
            return mk

        for i, (line, ns, rgba) in enumerate((
                (self.left, 'lane lines (camera)', (0.1, 0.1, 0.1, 1.0)),
                (self.right, 'lane lines (camera)', (0.1, 0.1, 0.1, 1.0)),
                (self.centre, 'lane centre (camera)', (1.0, 0.85, 0.1, 1.0)))):
            mk = marker(i, Marker.POINTS, ns, rgba, 0.02)
            mk.points = [Point(x=px, y=py, z=0.005) for px, py in line]
            arr.markers.append(mk)
        # confirmed only: enough readings, or the driver changed lane for it (at high speed
        # the driver may confirm it from fewer readings than this node received)
        truth = self.true_tapes()
        if truth:
            mk = marker(200, Marker.LINE_LIST, 'ground truth (sim only)', (0.5, 0.5, 0.5, 0.35),
                        self.tape_w)
            mk.points = [Point(x=px, y=py, z=0.002) for px, py in truth]
            arr.markers.append(mk)
        seen = [o for o in self.obstacles if o[2] >= self.confirm or o[3]]
        for i, (ox, oy, n, _) in enumerate(seen):
            mk = marker(10 + i, Marker.CYLINDER, 'obstacles (ultrasonic)', (0.9, 0.2, 0.2, 0.7),
                        0.25)
            mk.scale.z = 0.3
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = ox, oy, 0.15
            arr.markers.append(mk)
            label = marker(100 + i, Marker.TEXT_VIEW_FACING, 'obstacles (ultrasonic)',
                           (1, 1, 1, 1), 0.1)
            label.text = f'obstacle {i + 1} ({n} readings)'
            label.pose.position.x, label.pose.position.y, label.pose.position.z = ox, oy, 0.45
            arr.markers.append(label)
        self.marker_pub.publish(arr)

    def true_tapes(self):
        """End points of the task's real tapes (and the finish line), in odom."""
        if self.anchor is None or self.task not in (1, 2):
            return []
        w = self.lane_w
        start_y = self.task1_y if self.task == 1 else -w / 2
        ys = [self.task1_y - w / 2, self.task1_y + w / 2] if self.task == 1 else [-w, 0.0, w]
        lines = [((0.0, y), (self.tape_l, y)) for y in ys]
        lines.append(((self.tape_l, min(ys)), (self.tape_l, max(ys))))       # finish line
        ax, ay, ayaw = self.anchor
        c, s = math.cos(ayaw), math.sin(ayaw)
        out = []
        for line in lines:
            for wx, wy in line:                   # world -> odom: relative to the start pose
                dx, dy = wx - self.start_x, wy - start_y
                out.append((ax + c * dx - s * dy, ay + s * dx + c * dy))
        return out


def main():
    rclpy.init()
    node = EnvironmentMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
