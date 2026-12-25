#!/usr/bin/env python3
"""Draw the live ROS 2 graph (nodes and topics), like rqt_graph's "Nodes/Topics (all)" view,
to an image for the report (section 5.6).

Run it while the simulation is running:
    python3 tools/ros_graph.py media/rqt_graph.png

Ellipses are nodes, boxes are topics, an arrow is a publisher -> topic or topic -> subscriber
link, read from the running system (rclpy graph API), so it shows what really communicates.
Hidden like rqt_graph's "Hide debug" / "Hide dead sinks": /rosout, /parameter_events, /clock,
the ROS CLI daemon and this script, topics without a subscriber. Also hidden, or the picture
is not readable: the switches of the task window (/disturbance/...) and what it shows of the
corrections (/compensation/...).
"""
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node

HIDE_TOPICS = {'/rosout', '/parameter_events', '/clock'}
HIDE_PREFIXES = '/disturbance/', '/compensation/'
HIDE_NODES = {'ros_graph', 'scenario_test', 'launch_ros', 'transform_listener_impl'}
ROBOT = {'lane_detector', 'obstacle_detector', 'ekf_localization', 'autonomous_driver',
         'vehicle_controller', 'wheel_encoders'}


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'rqt_graph.png'
    rclpy.init()
    node = Node('ros_graph')
    end = time.time() + 6.0                   # let discovery see everyone
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)

    edges, topics, nodes = set(), set(), set()
    subscribed = set()
    for name, ns in node.get_node_names_and_namespaces():
        if name in HIDE_NODES or name.startswith('_ros2cli') or name.startswith('transform_listener'):
            continue
        full = (ns.rstrip('/') + '/' + name)
        for topic, _ in node.get_publisher_names_and_types_by_node(name, ns):
            if topic not in HIDE_TOPICS and not topic.startswith(HIDE_PREFIXES):
                edges.add((full, topic))
                topics.add(topic)
                nodes.add(full)
        for topic, _ in node.get_subscriber_names_and_types_by_node(name, ns):
            if topic not in HIDE_TOPICS and not topic.startswith(HIDE_PREFIXES):
                edges.add((topic, full))
                topics.add(topic)
                nodes.add(full)
                subscribed.add(topic)
    topics = {t for t in topics if t in subscribed}            # hide dead sinks
    edges = {(a, b) for a, b in edges if (a in topics or b in topics)}
    nodes = {n for n in nodes if any(n in e for e in edges)}

    q = lambda s: '"' + s + '"'                                 # noqa: E731
    lines = ['digraph rqt_graph {', '  rankdir=TB; nodesep=0.25; ranksep=0.45; newrank=true;',
             '  node [fontname="Helvetica", fontsize=11];',
             '  edge [color="#5a5a5a", arrowsize=0.6];']
    for n in sorted(nodes):
        robot = n.split('/')[-1] in ROBOT
        lines.append(f'  {q(n)} [shape=ellipse, style=filled, '
                     f'fillcolor="{"#fbe3cc" if robot else "#dbe9f6"}"];')
    for t in sorted(topics):
        lines.append(f'  {q(t)} [shape=box, style="rounded,filled", fillcolor="#f2f2f2", '
                     f'fontsize=10];')
    for a, b in sorted(edges):
        lines.append(f'  {q(a)} -> {q(b)};')
    lines.append('  legend [shape=plaintext, fontsize=10, label="orange: runs on the robot   '
                 'blue: simulation only   box: topic   (/disturbance, /compensation hidden)"];')
    lines.append('}')
    dot = '\n'.join(lines)
    subprocess.run(['dot', '-Tpng', '-Gdpi=130', '-o', out], input=dot.encode(), check=True)
    print(f'{len(nodes)} nodes, {len(topics)} topics -> {out}')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
