"""Two robots in one world: they collide with each other, and neither with itself
(mujoco_sim_node.cpp, collideWithOtherRobots)."""
import math

import pytest
from geometry_msgs.msg import PoseStamped

from conftest import urdf_path
from test_mobile_robot import Heard

WHEELS = ('left_wheel_joint', 'right_wheel_joint')


def rover(name):
    with open(urdf_path('rover.urdf')) as f:
        return f.read().replace('<robot name="rover">', '<robot name="%s">' % name).replace('/rover/', '/%s/' % name)


def test_a_robot_is_stopped_by_another(sim, joints):
    # Two rovers 0.5 m long, the second one metre ahead of the first and across its way.
    sim.spawn('first', urdf=rover('first'))
    sim.spawn('second', urdf=rover('second'), pose=(1.0, 0.0, 0.0), yaw=math.pi / 2)
    sim.pause()
    truths = {n: Heard(sim, PoseStamped, '/%s/ground_truth' % n) for n in ('first', 'second')}
    io = joints('/first/joint_states', '/first/joint_command')
    io.step(50)
    start = {n: truths[n].settled().pose for n in truths}
    # Each stands on its own wheels: neither is thrown about by its own overlapping shapes.
    for pose in start.values():
        assert abs(pose.position.z) < 0.02
    command = {j: 3.0 for j in WHEELS}       # 0.3 m/s
    io.command_until(lambda s: all(s[j][1] > 0.5 for j in WHEELS), velocity=command)
    for _ in range(20):                      # eight seconds: 2.4 m if nothing were in the way
        io.send(velocity=command)
        io.step(20)
    end = {n: truths[n].settled().pose for n in truths}
    # The first has met the second, 0.6 m ahead (0.25 m of itself, 0.15 m of the other), and
    # pushes it along or is held: it has not passed through, and the second has been moved.
    assert end['first'].position.x < end['second'].position.x - 0.3
    assert end['second'].position.x > start['second'].position.x + 0.05
    for t in truths.values():
        sim.node.destroy_subscription(t._sub)
