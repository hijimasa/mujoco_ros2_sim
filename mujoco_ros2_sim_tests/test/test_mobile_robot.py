"""A mobile robot through the node: two driven wheels, a LiDAR and an IMU (urdf/rover.urdf),
with its joint states, its sensors' topics and its ground truth."""
import math
import time

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu, LaserScan

from conftest import urdf_path

WHEEL_RADIUS = 0.1         # [m]
HALF_TRACK = 0.2           # [m]

WALL = """<?xml version="1.0"?>
<robot name="wall">
  <link name="world"/>
  <link name="base_link">
    <inertial><mass value="10.0"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>
    <collision><geometry><box size="0.2 4.0 1.0"/></geometry></collision>
  </link>
  <joint name="fix" type="fixed"><parent link="world"/><child link="base_link"/><origin xyz="0 0 0.5"/></joint>
</robot>"""


class Heard:
    """The last message on a topic."""

    def __init__(self, sim, kind, topic):
        self.sim, self.last, self.count = sim, None, 0
        self._sub = sim.node.create_subscription(kind, topic, self._on, 10)

    def _on(self, msg):
        self.last, self.count = msg, self.count + 1

    def settled(self):
        seen, quiet_since, deadline = self.count, time.monotonic(), time.monotonic() + 5.0
        while time.monotonic() < deadline and (self.last is None or time.monotonic() - quiet_since < 0.2):
            rclpy.spin_once(self.sim.node, timeout_sec=0.01)
            if self.count != seen:
                seen, quiet_since = self.count, time.monotonic()
        return self.last


@pytest.fixture
def rover(sim, joints):
    sim.spawn('rover', urdf_path=urdf_path('rover.urdf'))
    sim.spawn('wall', urdf=WALL, pose=(3.0, 0.0, 0.0))
    sim.pause()
    heard = {
        'truth': Heard(sim, PoseStamped, '/rover/ground_truth'),
        'scan': Heard(sim, LaserScan, '/rover/lidar_link/scan'),
        'imu': Heard(sim, Imu, '/rover/base_link/imu'),
    }
    io = joints('/rover/joint_states', '/rover/joint_command')
    io.step(50)          # a second to settle on its wheels
    yield sim, io, heard
    for h in heard.values():
        sim.node.destroy_subscription(h._sub)


def test_joints_sensors_and_ground_truth_at_rest(rover):
    sim, io, heard = rover
    assert set(io.state()[1]) == {'left_wheel_joint', 'right_wheel_joint'}
    truth = heard['truth'].settled()
    assert truth is not None, 'no ground truth'
    assert math.hypot(truth.pose.position.x, truth.pose.position.y) < 0.02
    # The IMU feels gravity and nothing else.
    imu = heard['imu'].settled()
    assert imu is not None, 'no IMU'
    assert imu.linear_acceleration.z == pytest.approx(9.81, abs=0.3)
    assert math.hypot(imu.linear_acceleration.x, imu.linear_acceleration.y) < 0.5
    # The LiDAR sees the wall 3 m ahead (its near face at 2.9 m) and nothing behind.
    scan = heard['scan'].settled()
    assert scan is not None, 'no scan'
    assert len(scan.ranges) == 360 and scan.angle_min == pytest.approx(-math.pi, abs=1e-3)
    assert scan.ranges[len(scan.ranges) // 2] == pytest.approx(2.9, abs=0.05)
    assert not math.isfinite(scan.ranges[0]) or scan.ranges[0] > 19.0


def test_wheels_drive_it_forward_as_far_as_they_turn(rover):
    sim, io, heard = rover
    command = {'left_wheel_joint': 2.0, 'right_wheel_joint': 2.0}
    start = io.command_until(lambda s: all(s[j][1] > 1.9 for j in command), velocity=command)
    x0 = heard['truth'].settled().pose.position.x
    end = io.step(100)                    # two seconds at 2 rad/s
    truth = heard['truth'].settled()
    turned = [end[1][j][0] - start[1][j][0] for j in command]
    assert turned == pytest.approx([4.0, 4.0], abs=0.02)
    # Forward, straight, and by what the wheels rolled.
    # (to 15 mm: the body rocks between its two balls, and the truth is a publish behind).
    assert truth.pose.position.x - x0 == pytest.approx(WHEEL_RADIUS * 4.0, abs=0.015)
    assert abs(truth.pose.position.y) < 0.01
    assert abs(truth.pose.orientation.z) < 0.01


def test_wheels_turn_it_on_the_spot(rover):
    sim, io, heard = rover
    command = {'left_wheel_joint': -1.0, 'right_wheel_joint': 1.0}
    io.command_until(lambda s: s['left_wheel_joint'][1] < -0.95 and s['right_wheel_joint'][1] > 0.95, velocity=command)
    q0 = heard['truth'].settled().pose.orientation
    io.step(100)
    q1 = heard['truth'].settled().pose
    turned = 2.0 * (math.atan2(q1.orientation.z, q1.orientation.w) - math.atan2(q0.z, q0.w))
    # Two seconds at 1 rad/s on wheels 0.4 m apart: 2 * 0.1 / 0.2 = 1.0 rad, to the left.
    assert turned == pytest.approx(2.0 * WHEEL_RADIUS / HALF_TRACK, rel=0.05)
    assert math.hypot(q1.position.x, q1.position.y) < 0.03
