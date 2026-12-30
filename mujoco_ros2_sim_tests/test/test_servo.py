"""Position commands through the node: a plain position servo of its <drive>, and a joint
with a <servo_model> (friction and backlash). urdf/servo_demo.urdf."""
import pytest

from conftest import urdf_path

TOPICS = ('/ServoPair/joint_states', '/ServoPair/joint_command')


def test_position_servo_and_servo_model_reach_their_goal(sim, joints):
    sim.spawn('servos', urdf_path=urdf_path('servo_demo.urdf'))
    sim.pause()
    io = joints(*TOPICS)
    goal = {'plain_joint': 0.6, 'model_joint': 0.6}
    io.command_until(lambda s: s['plain_joint'][0] > 0.01, position=goal)
    for _ in range(250):                 # five seconds, commanded at every step as a controller does
        io.send(position=goal)
        io.spin(0.005)
        io.sim.step(1)
    state = io.state()[1]
    # The plain servo: on the goal, at rest.
    assert state['plain_joint'][0] == pytest.approx(0.6, abs=1e-3)
    assert state['plain_joint'][1] == pytest.approx(0.0, abs=1e-3)
    # The servo model: at rest within what its friction and its play leave open
    # (static friction / Kp = 0.0075 rad of the rotor, half the play 0.0087 rad of the joint).
    assert state['model_joint'][1] == pytest.approx(0.0, abs=1e-3)
    assert abs(state['model_joint'][0] - 0.6) < 0.0075 + 0.0087 + 0.002
    assert state['model_joint'][0] != pytest.approx(0.6, abs=1e-6)      # and not ideal


def test_range_of_a_revolute_joint_is_in_radians(sim, joints):
    """A joint with limits of +-1.7 rad goes to 1.5 rad (the range was once handed to MuJoCo
    as degrees: the joint stopped at 0.03 rad)."""
    sim.spawn('servos', urdf_path=urdf_path('servo_demo.urdf'))
    sim.pause()
    io = joints(*TOPICS)
    goal = {'plain_joint': 1.5, 'model_joint': 0.0}
    io.command_until(lambda s: s['plain_joint'][0] > 0.01, position=goal)
    assert io.step(100)[1]['plain_joint'][0] == pytest.approx(1.5, abs=1e-3)
    # And not beyond the limit.
    goal['plain_joint'] = 3.0
    io.command_until(lambda s: s['plain_joint'][0] > 1.6, position=goal)
    assert io.step(100)[1]['plain_joint'][0] == pytest.approx(1.7, abs=0.01)


def test_position_goal_is_led_at_the_joints_velocity_limit(sim, joints):
    """<limit velocity="8.0">: a goal 1.5 rad away is reached at 8 rad/s, not at a blow (the
    Unity simulator makes the limit the joint's top speed). A steering joint sent 90 degrees
    at once threw its robot half a metre about before this."""
    sim.spawn('servos', urdf_path=urdf_path('servo_demo.urdf'))
    sim.pause()
    io = joints(*TOPICS)
    goal = {'plain_joint': 1.5, 'model_joint': 0.0}
    io.command_until(lambda s: s['plain_joint'][0] > 0.01, position=goal)
    start = io.step(2)                                   # the soft servo has caught up with the moving goal
    after = io.step(3)                                   # 0.06 s on the way
    assert after[1]['plain_joint'][0] < 1.4
    assert (after[1]['plain_joint'][0] - start[1]['plain_joint'][0]) / (after[0] - start[0]) == pytest.approx(8.0, rel=0.05)
    assert io.step(25)[1]['plain_joint'][0] == pytest.approx(1.5, abs=1e-3)
