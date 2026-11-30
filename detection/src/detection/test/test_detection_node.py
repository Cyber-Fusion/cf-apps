"""The node's process on a ROS domain of its own, away from the robot's graph (a test, so Python).

No engine is given, so the node runs the tracker and reports NO_ENGINE: idle without a reader, People v2
on /detection/people with a reader (the frame, the pose, the health), a 2 Hz heartbeat once clouds stop.
"""

import math
import os
import struct
import subprocess
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix
from ayg_msgs.msg import People
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from tf2_msgs.msg import TFMessage


def cloud(stamp):
    """A floor 0.47 m below Base and a person 3 m ahead, in lidar_link (= Base here)."""
    points = []
    for a in range(0, 360, 2):
        th = math.radians(a)
        r = 0.8
        while r < 8.0:
            points.append((r * math.cos(th), r * math.sin(th), -0.47))
            r += 0.1
    h = 0.05
    while h <= 1.7:
        for k in range(12):
            th = k * math.pi / 6
            points.append((3.0 + 0.2 * math.cos(th), 0.2 * math.sin(th), -0.47 + h))
        h += 0.05
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = 'lidar_link'
    msg.height, msg.width = 1, len(points)
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='timestamp', offset=12, datatype=PointField.FLOAT64, count=1),
    ]
    msg.point_step, msg.row_step = 20, 20 * len(points)
    t = stamp.sec + stamp.nanosec * 1e-9
    msg.data = b''.join(struct.pack('<fffd', x, y, z, t) for x, y, z in points)
    return msg


def test_idle_without_a_reader_then_people_v2_and_a_heartbeat(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(200 + os.getpid() % 20))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    # On a user board the shell's DDS profile binds a node to the robot's network: the test
    # stays on this machine alone.
    monkeypatch.delenv('FASTDDS_DEFAULT_PROFILES_FILE', raising=False)
    monkeypatch.delenv('FASTRTPS_DEFAULT_PROFILES_FILE', raising=False)
    binary = Path(get_package_prefix('detection')) / 'lib/detection/detection_node'
    process = subprocess.Popen(
        [str(binary), '--ros-args', '-p', 'cameras:=[1]', '-p', 'camera1.f:=670.0']
    )
    rclpy.init()
    node = rclpy.create_node('detection_test')
    try:
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        tf = node.create_publisher(TFMessage, '/tf_static', latched)
        mount = TransformStamped()
        mount.header.frame_id, mount.child_frame_id = 'Base', 'lidar_link'
        mount.transform.rotation.w = 1.0
        tf.publish(TFMessage(transforms=[mount]))
        clouds = node.create_publisher(PointCloud2, '/lidar/points_raw_half', 10)
        odom = node.create_publisher(Odometry, '/state_estimator/odom', 50)

        def spin_until(predicate, timeout=15.0):
            end = time.monotonic() + timeout
            while time.monotonic() < end and not predicate():
                rclpy.spin_once(node, timeout_sec=0.05)
            return predicate()

        # Idle: nobody reads /detection/people, so nothing of the cloud is read either.
        assert spin_until(lambda: node.count_publishers('/detection/people') == 1)
        time.sleep(1.0)
        assert node.count_subscribers('/lidar/points_raw_half') == 0

        received = []
        reader = node.create_subscription(People, '/detection/people', received.append, 10)
        assert spin_until(lambda: node.count_subscribers('/lidar/points_raw_half') == 1)
        for _ in range(20):
            now = node.get_clock().now().to_msg()
            o = Odometry()
            o.header.stamp = now
            o.pose.pose.position.z = 0.47
            o.pose.pose.orientation.w = 1.0
            odom.publish(o)
            clouds.publish(cloud(now))
            spin_until(lambda: False, timeout=0.1)
        # A cloud too small to step publishes nothing: never a READY message without a pose.
        empty = cloud(node.get_clock().now().to_msg())
        empty.width, empty.row_step, empty.data = 0, 0, b''
        clouds.publish(empty)
        spin_until(lambda: False, timeout=0.2)

        def placed(m):
            return not m.faults & People.FAULT_NO_POSE

        assert spin_until(lambda: any(placed(m) for m in received))
        stepped = [m for m in received if placed(m)]
        assert all(placed(m) or m.health == People.HEALTH_SUSPENDED for m in received)
        last = stepped[-1]
        assert last.schema_version == 2
        assert (last.header.frame_id, last.pose_session) == ('odom', 0)
        assert last.faults & People.FAULT_NO_ENGINE
        assert last.health == People.HEALTH_DEGRADED
        assert abs(last.base.position.z - 0.47) < 1e-6
        assert len(last.people) == 0  # nobody is named without the network

        # The clouds stop: a SUSPENDED heartbeat at 2 Hz, NO_CLOUD, no people, no pose (NO_POSE,
        # the identity), the last step's session kept.
        received.clear()
        assert spin_until(lambda: len(received) >= 2, timeout=5.0)
        assert all(m.health == People.HEALTH_SUSPENDED and not m.people for m in received)
        beat = received[-1]
        assert beat.faults & People.FAULT_NO_CLOUD and beat.faults & People.FAULT_NO_POSE
        assert beat.base.position.z == 0.0 and beat.base.orientation.w == 1.0
        assert beat.session == last.session

        # The reader leaves: the inputs are released after the idle time, and taken again on return.
        node.destroy_subscription(reader)
        assert spin_until(
            lambda: node.count_subscribers('/lidar/points_raw_half') == 0, timeout=8.0
        )
        reader = node.create_subscription(People, '/detection/people', received.append, 10)
        assert spin_until(lambda: node.count_subscribers('/lidar/points_raw_half') == 1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        process.wait(timeout=10)
