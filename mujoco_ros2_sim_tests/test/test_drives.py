"""What drives a robot besides its joints, through the node: the thruster and the drive by a
body velocity (mujoco_ros2_sim_core's drives). A 2 kg box in the air: the drive moves it level
while it falls (on the floor the friction would take a part of the speed)."""
import math
import time

import pytest
from geometry_msgs.msg import Twist

from conftest import STEP

BOX = '''<robot name="Box">
  <link name="base_link">
    <inertial><mass value="2.0"/><inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/></inertial>
    <collision><geometry><box size="0.4 0.4 0.2"/></geometry></collision>
  </link>
  <simulation>%s</simulation>
</robot>'''

THRUSTER = '''<sensor name="base_link" type="thruster" id="up">
  <axis xyz="0 0 1"/><max_force>40</max_force><initial_throttle>%s</initial_throttle>
</sensor>'''

TWIST_DRIVE = '<sensor name="base_link" type="body_twist_drive"><command_timeout>0.5</command_timeout></sensor>'

GRAVITY = 9.81


def rise(sim, throttle, seconds):
    """How far the box in the air moves up with its thruster at that throttle [m]."""
    sim.pause()
    sim.spawn('box', urdf=BOX % (THRUSTER % throttle), pose=(0.0, 0.0, 20.0))
    start = sim.position('box')[2]
    sim.step(round(seconds / STEP))
    return sim.position('box')[2] - start


def test_a_thruster_is_its_throttle_times_its_force(sim):
    # 0.75 of 40 N on 2 kg against gravity; the steps of 1 ms make it 1/2 a T (T - 0.001).
    acceleration = 0.75 * 40.0 / 2.0 - GRAVITY
    assert rise(sim, 0.75, 1.0) == pytest.approx(0.5 * acceleration * 1.0 * 0.999, abs=2e-3)


def test_a_thruster_that_carries_the_weight_holds_the_box(sim):
    assert rise(sim, 2.0 * GRAVITY / 40.0, 1.0) == pytest.approx(0.0, abs=1e-3)


def test_the_throttle_is_kept_within_one(sim):
    acceleration = 40.0 / 2.0 - GRAVITY
    assert rise(sim, 2.0, 1.0) == pytest.approx(0.5 * acceleration * 1.0 * 0.999, abs=2e-3)


def test_a_body_velocity_drives_the_box_and_silence_stops_it(sim):
    sim.pause()
    sim.spawn('box', urdf=BOX % TWIST_DRIVE, pose=(0.0, 0.0, 1000.0))
    publisher = sim.node.create_publisher(Twist, '/box/cmd_vel', 10)
    try:
        sim.step(25)                      # falling, held level without a command
        rest = sim.position('box')
        command = Twist()
        command.linear.x = 0.5
        # Until it is heard (the first messages on a new topic are lost), then two seconds of it.
        for _ in range(200):
            publisher.publish(command)
            time.sleep(0.02)
            sim.step(1)
            if sim.position('box')[0] - rest[0] > 0.02:
                break
        else:
            raise AssertionError('the box did not move on /box/cmd_vel')
        before = sim.position('box')
        for _ in range(100):
            publisher.publish(command)
            time.sleep(0.01)
            sim.step(1)
        after = sim.position('box')
        assert (after[0] - before[0]) / (100 * STEP) == pytest.approx(0.5, abs=0.005)
        assert abs(after[1] - before[1]) < 0.005
        # No command for longer than command_timeout: held at rest.
        sim.step(round(1.5 / STEP))
        stopped = sim.position('box')
        sim.step(round(0.5 / STEP))
        assert math.dist(sim.position('box')[:2], stopped[:2]) < 1e-3
    finally:
        sim.node.destroy_publisher(publisher)
