"""Velocity drives on joints that are light against the drive's gain (urdf/small_rover.urdf:
wheels of 1e-4 kg m^2 under kv = 100 at 1 ms steps). The drive is a constraint solved with
the contacts (mujoco_sim_node.cpp, VelocityDrive); as an actuator it threw such wheels to and
fro around their command, and the robot turned by anything between a quarter and the whole of
what it was told."""
import math

import pytest
from geometry_msgs.msg import PoseStamped

from conftest import urdf_path
from test_mobile_robot import Heard

WHEEL_RADIUS = 0.05        # [m]
HALF_TRACK = 0.1           # [m]
FORCE_LIMIT = 100.0 * math.pi / 180.0   # [N m], of <limit effort="100">
WHEELS = ('left_wheel_joint', 'right_wheel_joint')


def spawn(sim, joints, urdf=None):
    if urdf is None:
        sim.spawn('small_rover', urdf_path=urdf_path('small_rover.urdf'))
    else:
        sim.spawn('small_rover', urdf=urdf)
    sim.pause()
    truth = Heard(sim, PoseStamped, '/small_rover/ground_truth')
    io = joints('/small_rover/joint_states', '/small_rover/joint_command')
    io.step(50)          # a second to settle on its wheels
    return io, truth


def test_light_wheels_keep_the_commanded_speed(sim, joints):
    io, truth = spawn(sim, joints)
    command = {'left_wheel_joint': 11.6, 'right_wheel_joint': 12.4}
    io.command_until(lambda s: s['left_wheel_joint'][1] > 11.5 and s['right_wheel_joint'][1] > 12.3, velocity=command)
    io.step(25)
    for _ in range(40):                   # at 40 moments, 20 ms apart
        state = io.step(1)[1]
        for joint, wanted in command.items():
            assert state[joint][1] == pytest.approx(wanted, abs=0.01)
            # Rolling on at a steady speed takes next to nothing.
            assert abs(state[joint][2]) < 0.1 * FORCE_LIMIT
    sim.node.destroy_subscription(truth._sub)


def test_it_turns_as_its_wheels_roll(sim, joints):
    io, truth = spawn(sim, joints)
    command = {'left_wheel_joint': -2.0, 'right_wheel_joint': 2.0}
    io.command_until(lambda s: s['left_wheel_joint'][1] < -1.95 and s['right_wheel_joint'][1] > 1.95, velocity=command)
    q0 = truth.settled().pose.orientation
    io.step(100)
    q1 = truth.settled().pose
    turned = 2.0 * (math.atan2(q1.orientation.z, q1.orientation.w) - math.atan2(q0.z, q0.w))
    # Two seconds at 2 rad/s on wheels 0.2 m apart: 2 * 2 * 0.05 / 0.1 = 2.0 rad, to the left.
    assert turned == pytest.approx(2.0 * 2.0 * WHEEL_RADIUS / HALF_TRACK, rel=0.03)
    assert math.hypot(q1.position.x, q1.position.y) < 0.03
    sim.node.destroy_subscription(truth._sub)


def test_the_force_limit_holds_the_drive_back(sim, joints):
    # The same robot with a hundredth of the force: 0.01745 N m on each wheel pushes its
    # 1.1 kg with 0.7 N, so the wheels gain about 12 rad/s in a second, not at once.
    with open(urdf_path('small_rover.urdf')) as f:
        weak = f.read().replace('effort="100"', 'effort="1"')
    io, truth = spawn(sim, joints, urdf=weak)
    limit = FORCE_LIMIT / 100.0
    command = {j: 12.0 for j in WHEELS}
    io.command_until(lambda s: all(s[j][1] > 0.1 for j in WHEELS), velocity=command)
    state = io.step(10)[1]                # about 0.2 s after the command
    for joint in WHEELS:
        assert 1.0 < state[joint][1] < 6.0
        assert state[joint][2] == pytest.approx(limit, rel=0.01)
    state = io.step(100)[1]               # and it does arrive
    for joint in WHEELS:
        assert state[joint][1] == pytest.approx(12.0, abs=0.01)
        assert abs(state[joint][2]) < limit
    sim.node.destroy_subscription(truth._sub)
