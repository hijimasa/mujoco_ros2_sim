"""Commands through the node: torque (effort), the limit on it, and the watchdog on the
commands (command_timeout). urdf/command_demo.urdf: two joints of 0.02 kg m2 commanded by
effort, one of them limited to 0.02 N m on its interface, and a wheel commanded by velocity;
command_timeout 0.5 s."""
import pytest

from conftest import STEP, urdf_path

TOPICS = ('/CommandDemo/joint_states', '/CommandDemo/joint_command')


def demo(with_timeout=True):
    with open(urdf_path('command_demo.urdf')) as f:
        lines = f.readlines()
    return ''.join(line for line in lines if with_timeout or 'command_timeout">' not in line)


def rate(before, after, joint):
    """How fast the joint's speed changed between two states [rad/s2]."""
    return (after[1][joint][1] - before[1][joint][1]) / (after[0] - before[0])


def test_effort_is_the_joints_torque_and_is_held(sim, joints):
    sim.spawn('demo', urdf=demo(with_timeout=False))
    sim.pause()
    io = joints(*TOPICS)
    start = io.command_until(lambda s: s['arm_joint'][2] > 0.019,
                             effort={'arm_joint': 0.02, 'capped_joint': 1.0}, velocity={'wheel_joint': 2.0})
    # No command for two seconds: the torque stays (an effort interface holds its command).
    end = io.step(100)
    assert end[0] - start[0] == pytest.approx(100 * STEP, abs=1e-6)
    assert rate(start, end, 'arm_joint') == pytest.approx(0.02 / 0.02, rel=1e-3)
    assert end[1]['arm_joint'][2] == pytest.approx(0.02, abs=1e-6)
    # Asked for 1 N m, limited to 0.02 on its interface.
    assert rate(start, end, 'capped_joint') == pytest.approx(1.0, rel=1e-3)
    assert end[1]['capped_joint'][2] == pytest.approx(0.02, abs=1e-6)
    assert end[1]['wheel_joint'][1] == pytest.approx(2.0, abs=1e-3)


def test_reset_drops_the_held_torque(sim, joints):
    sim.spawn('demo', urdf=demo(with_timeout=False))
    sim.pause()
    io = joints(*TOPICS)
    io.command_until(lambda s: s['arm_joint'][2] > 0.019, effort={'arm_joint': 0.02, 'capped_joint': 0.02},
                     velocity={'wheel_joint': 2.0})
    io.step(25)
    sim.reset()
    state = io.step(50)
    for joint in ('arm_joint', 'capped_joint', 'wheel_joint'):
        assert state[1][joint][1] == pytest.approx(0.0, abs=1e-9), joint
        assert state[1][joint][0] == pytest.approx(0.0, abs=1e-9), joint


def test_watchdog_stops_the_drives_and_lets_them_start_again(sim, joints, simulator):
    sim.spawn('demo', urdf=demo(with_timeout=True))
    sim.pause()
    io = joints(*TOPICS)
    command = dict(effort={'arm_joint': 0.02, 'capped_joint': 0.02}, velocity={'wheel_joint': 2.0})
    io.command_until(lambda s: s['arm_joint'][2] > 0.019 and s['wheel_joint'][1] > 1.9, **command)
    # 0.4 s of silence: still driven.
    before = io.step(20)
    assert before[1]['arm_joint'][2] == pytest.approx(0.02, abs=1e-6)
    assert before[1]['wheel_joint'][1] == pytest.approx(2.0, abs=1e-3)
    # 0.6 s: the torque is gone. The wheel is being braked (its drive has a torque limit).
    after = io.step(10)
    assert after[1]['arm_joint'][2] == pytest.approx(0.0, abs=1e-9)
    assert after[1]['capped_joint'][2] == pytest.approx(0.0, abs=1e-9)
    assert after[1]['wheel_joint'][1] < 1.9
    # Later: the arms coast at the speed they had, the wheel stands.
    coasting = io.step(10)
    stopped = io.step(100)
    assert rate(coasting, stopped, 'arm_joint') == pytest.approx(0.0, abs=1e-6)
    assert stopped[1]['arm_joint'][1] > 0.4
    assert stopped[1]['wheel_joint'][1] == pytest.approx(0.0, abs=1e-3)
    # The next command puts them back to work.
    back = io.command_until(lambda s: s['arm_joint'][2] > 0.019, **command)
    later = io.step(20)                  # 0.4 s: within the time the watchdog allows
    assert rate(back, later, 'arm_joint') == pytest.approx(1.0, rel=1e-3)
    assert later[1]['wheel_joint'][1] > 1.0
    with open(simulator.log_path) as f:
        assert 'drives stopped (command_timeout)' in f.read()
