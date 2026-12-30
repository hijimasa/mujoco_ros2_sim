"""The simulation services as scripts use them: entities, the state, stepping, reset."""
import pytest
from simulation_interfaces.msg import SimulationState
from simulation_interfaces.srv import DeleteEntity, GetEntities, ResetSimulation, SpawnEntity, StepSimulation

from conftest import STEP, urdf_path

BOX = """<?xml version="1.0"?>
<robot name="box">
  <link name="base_link">
    <inertial><mass value="1.0"/><inertia ixx="0.015" ixy="0" ixz="0" iyy="0.015" iyz="0" izz="0.015"/></inertial>
    <collision><geometry><box size="0.3 0.3 0.3"/></geometry></collision>
  </link>
</robot>"""


def test_spawn_list_delete(sim):
    assert sim.entities() == []
    sim.spawn('a', urdf=BOX, pose=(1.0, 2.0, 0.15))
    sim.spawn('b', urdf_path=urdf_path('command_demo.urdf'), pose=(-1.0, 0.0, 0.0))
    assert sorted(sim.entities()) == ['a', 'b']
    x, y, z = sim.position('a')
    assert (x, y) == pytest.approx((1.0, 2.0), abs=1e-6) and z == pytest.approx(0.15, abs=1e-3)
    sim.delete('a')
    assert sim.entities() == ['b']


def test_spawn_refusals(sim):
    """What a script that spawns relies on: a spawn that failed says so, and leaves nothing behind."""
    sim.spawn('a', urdf=BOX)
    again = SpawnEntity.Request()
    again.name = 'a'
    again.entity_resource.resource_string = BOX
    result = sim.call(SpawnEntity, '/spawn_entity', again).result
    assert result.result == SpawnEntity.Response.NAME_NOT_UNIQUE, result.error_message
    broken = SpawnEntity.Request()
    broken.name = 'broken'
    broken.entity_resource.resource_string = '<robot name="x"><link'
    result = sim.call(SpawnEntity, '/spawn_entity', broken).result
    assert result.result == SpawnEntity.Response.RESOURCE_PARSE_ERROR, result.error_message
    assert sim.entities() == ['a']
    gone = DeleteEntity.Request()
    gone.entity = 'nobody'
    assert sim.call(DeleteEntity, '/delete_entity', gone).result.result != 1


def test_states_and_stepping(sim, clock):
    """Stopped at first (as the Unity simulator starts); steps are taken only when not playing,
    and each is 0.02 s."""
    assert sim.sim_state() == SimulationState.STATE_STOPPED
    sim.pause()
    assert sim.sim_state() == SimulationState.STATE_PAUSED
    sim.step(1)
    t0 = clock.read()
    sim.step(25)
    assert clock.read() - t0 == pytest.approx(25 * STEP, abs=1e-6)
    assert clock.read() == pytest.approx(clock.read())      # and it stands
    sim.play()
    assert sim.sim_state() == SimulationState.STATE_PLAYING
    request = StepSimulation.Request()
    request.steps = 1
    assert sim.call(StepSimulation, '/step_simulation', request).result.result != 1
    sim.wait(lambda: clock.read() > t0 + 25 * STEP + 0.2, timeout=10.0, message='the time goes while playing')
    sim.pause()


def test_reset_scopes(sim, clock):
    sim.spawn('a', urdf=BOX, pose=(0.0, 0.0, 2.0))
    sim.pause()
    sim.step(25)                                   # half a second of falling: 1.2 m
    assert sim.position('a')[2] == pytest.approx(2.0 - 0.5 * 9.81 * 0.5 ** 2, abs=0.02)
    assert clock.read() > 0.4
    # The state alone: the box is back up, the time goes on from where it was.
    t = clock.read()
    sim.reset(scope=ResetSimulation.Request.SCOPE_STATE)
    assert sim.position('a')[2] == pytest.approx(2.0, abs=1e-6)
    sim.step(1)
    assert clock.read() == pytest.approx(t + STEP, abs=1e-6)
    # The time alone.
    z = sim.position('a')[2]
    sim.reset(scope=ResetSimulation.Request.SCOPE_TIME)
    sim.step(1)
    assert clock.read() == pytest.approx(STEP, abs=1e-6)
    assert sim.position('a')[2] < z
    # What was spawned.
    sim.reset(scope=ResetSimulation.Request.SCOPE_SPAWNED)
    assert sim.entities() == []


def test_entity_namespace_keeps_two_robots_apart(sim, joints):
    """Two of the same URDF: the namespace goes before the topics the URDF names."""
    for name in ('one', 'two'):
        request = SpawnEntity.Request()
        request.name = name
        request.entity_namespace = name
        request.entity_resource.uri = 'file://' + urdf_path('command_demo.urdf')
        request.initial_pose.pose.position.y = 2.0 if name == 'two' else 0.0
        assert sim.call(SpawnEntity, '/spawn_entity', request).result.result == 1
        sim.spawned.append(name)
    sim.pause()
    one = joints('/one/CommandDemo/joint_states', '/one/CommandDemo/joint_command')
    two = joints('/two/CommandDemo/joint_states', '/two/CommandDemo/joint_command')
    one.command_until(lambda s: s['arm_joint'][2] > 0.019, effort={'arm_joint': 0.02, 'capped_joint': 0.0})
    one.step(10)
    assert one.state()[1]['arm_joint'][1] > 0.1
    assert two.state()[1]['arm_joint'][1] == pytest.approx(0.0, abs=1e-9)
