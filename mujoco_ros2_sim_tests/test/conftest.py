"""The tests of mujoco_sim through the running node.

One mujoco_sim_node is started for the session, on a ROS domain of its own
(MUJOCO_SIM_TEST_DOMAIN, default 96): a simulator that is running elsewhere on this
computer is neither seen nor disturbed. The fixture `sim` is sim_test_utils' client of the
simulation services; after every test what the test spawned is removed, the simulation is
stopped and its time put back.

What depends on time is written paused, with /step_simulation: the results then do not
depend on how fast the computer is.
"""
import os
import signal
import subprocess
import time

# Before rclpy is imported by anything: the domain of this session.
DOMAIN = os.environ.get('MUJOCO_SIM_TEST_DOMAIN', '96')
os.environ['ROS_DOMAIN_ID'] = DOMAIN



def _one_interface():
    """Fast DDS told to use one network interface, by a profile written for this session.

    Where a computer has several interfaces of which some do not carry multicast (WSL with
    mirrored networking), two participants alone on a ROS domain do not find
    each other - a plain talker and listener do not either. A simulator in daily use is not
    troubled, for there the ros2 daemon is a third. On the interface of the default route
    alone they do find each other. Not done when a profile is already given, when another
    RMW is asked for, or when there is no route (then the loopback is all there is)."""
    import atexit
    import socket
    import tempfile
    if os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE') or \
            os.environ.get('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp') != 'rmw_fastrtps_cpp':
        return
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(('192.0.2.1', 9))          # nothing is sent: the address a packet would leave from
            address = s.getsockname()[0]
    except OSError:
        return
    if address.startswith('127.'):
        return
    handle, path = tempfile.mkstemp(prefix='mujoco_ros2_sim_tests_', suffix='.xml')
    with os.fdopen(handle, 'w') as f:
        f.write(f"""<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>one_interface</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList><address>{address}</address></interfaceWhiteList>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="mujoco_ros2_sim_tests" is_default_profile="true">
    <rtps>
      <userTransports><transport_id>one_interface</transport_id></userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
""")
    atexit.register(lambda: os.path.exists(path) and os.remove(path))
    os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = path


_one_interface()

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from simulation_interfaces.srv import GetSimulationState, ResetSimulation

from sim_test_utils.client import SimClient

STEP = 0.02     # simulated seconds of one step of /step_simulation


def _nodes_on_domain(domain):
    """PIDs of the mujoco_sim_node processes on a ROS domain."""
    found = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            with open(f'/proc/{pid}/comm') as f:
                if f.read().strip() != 'mujoco_sim_node':
                    continue
            with open(f'/proc/{pid}/environ', 'rb') as f:
                env = dict(e.split(b'=', 1) for e in f.read().split(b'\0') if b'=' in e)
            if env.get(b'ROS_DOMAIN_ID', b'0').decode() == domain:
                found.append(int(pid))
        except OSError:
            pass
    return found


@pytest.fixture(scope='session')
def simulator(tmp_path_factory):
    """mujoco_sim_node with every extension that is installed, without a window."""
    stale = _nodes_on_domain(DOMAIN)
    if stale:
        pytest.exit(f'a mujoco_sim_node is already running on ROS domain {DOMAIN} (PID {stale}): '
                    'stop it, or give another domain in MUJOCO_SIM_TEST_DOMAIN', returncode=3)
    prefix = get_package_prefix('mujoco_ros2_sim_core')
    log_path = tmp_path_factory.mktemp('node') / 'mujoco_sim_node.log'
    log = open(log_path, 'w')
    env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN)
    env.pop('DISPLAY', None)          # no window, whatever the parameters say
    env.pop('WAYLAND_DISPLAY', None)
    node = subprocess.Popen(
        [os.path.join(prefix, 'lib', 'mujoco_ros2_sim_core', 'mujoco_sim_node'), '--ros-args',
         '-p', 'world:=' + os.path.join(prefix, 'share', 'mujoco_ros2_sim_core', 'worlds', 'flat.xml'),
         '-p', 'start_paused:=true'],
        stdout=log, stderr=subprocess.STDOUT, env=env)
    node.log_path = str(log_path)
    yield node
    if node.poll() is None:
        node.send_signal(signal.SIGINT)
        try:
            node.wait(timeout=10)
        except subprocess.TimeoutExpired:
            node.kill()
            node.wait()
    log.close()


def node_log(simulator):
    with open(simulator.log_path) as f:
        return f.read()


@pytest.fixture(scope='session')
def sim_session(simulator):
    rclpy.init()
    client = SimClient()
    # Until the node answers; a node that died says why in its log.
    deadline = time.monotonic() + 30.0
    answered = False
    while time.monotonic() < deadline and simulator.poll() is None and not answered:
        try:
            client.call(GetSimulationState, '/get_simulation_state', GetSimulationState.Request(), timeout=3.0)
            answered = True
        except Exception:
            pass
    if not answered:
        pytest.exit('mujoco_sim_node does not answer:\n' + node_log(simulator)[-3000:], returncode=3)
    yield client
    client.close()
    rclpy.shutdown()


@pytest.fixture
def sim(sim_session, simulator):
    assert simulator.poll() is None, 'mujoco_sim_node has died:\n' + node_log(simulator)[-3000:]
    yield sim_session
    sim_session.cleanup_spawned()
    for put_back in (sim_session.stop, lambda: sim_session.reset(scope=ResetSimulation.Request.SCOPE_TIME)):
        try:
            put_back()
        except Exception:
            pass
    assert simulator.poll() is None, 'mujoco_sim_node died in this test:\n' + node_log(simulator)[-3000:]


class Joints:
    """A robot's joints by its topics: the last state heard, and commands sent."""

    def __init__(self, sim, states_topic, commands_topic):
        self.sim = sim
        self.last = None       # (time, {joint: (position, velocity, effort)})
        self.count = 0
        self._sub = sim.node.create_subscription(JointState, states_topic, self._on_state, 100)
        self._pub = sim.node.create_publisher(JointState, commands_topic, 10)

    def _on_state(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        effort = list(msg.effort) + [float('nan')] * len(msg.name)
        self.last = (t, {j: (msg.position[i], msg.velocity[i], effort[i]) for i, j in enumerate(msg.name)})
        self.count += 1

    def close(self):
        self.sim.node.destroy_subscription(self._sub)
        self.sim.node.destroy_publisher(self._pub)

    def send(self, position=None, velocity=None, effort=None):
        """Each a dict {joint: value}; one message with the joints named in any of them."""
        names = sorted(set(position or {}) | set(velocity or {}) | set(effort or {}))
        msg = JointState()
        msg.name = names
        for field, given in (('position', position), ('velocity', velocity), ('effort', effort)):
            if given is not None:
                setattr(msg, field, [float(given.get(j, 0.0)) for j in names])
        self._pub.publish(msg)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.sim.node, timeout_sec=0.01)

    def state(self):
        """The state once no newer one comes (the simulation is paused): (time, {joint: (q, w, effort)})."""
        seen, quiet_since = self.count, time.monotonic()
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and (self.last is None or time.monotonic() - quiet_since < 0.15):
            rclpy.spin_once(self.sim.node, timeout_sec=0.01)
            if self.count != seen:
                seen, quiet_since = self.count, time.monotonic()
        assert self.last is not None, 'no joint state heard'
        return self.last

    def step(self, steps):
        """So many steps of /step_simulation, and the state after them."""
        self.sim.step(steps)
        return self.state()

    def command_until(self, heard, steps=100, **command):
        """The command sent and one step taken, again and again, until heard(state) - the
        first messages on a new topic are lost while the two ends find each other. Then
        what is still on its way is let arrive. Returns the state."""
        for _ in range(steps):
            self.send(**command)
            self.spin(0.02)
            state = self.step(1)
            if heard(state[1]):
                self.spin(0.3)
                return self.state()
        raise AssertionError('the command had no effect within %d steps' % steps)


@pytest.fixture
def joints(sim):
    made = []

    def make(states_topic, commands_topic):
        made.append(Joints(sim, states_topic, commands_topic))
        return made[-1]
    yield make
    for j in made:
        j.close()


class SimClock:
    def __init__(self, sim):
        self.sim = sim
        self.now = None
        self._sub = sim.node.create_subscription(Clock, '/clock', self._on, 100)

    def _on(self, msg):
        self.now = msg.clock.sec + msg.clock.nanosec * 1e-9

    def read(self):
        """The time once no newer one comes."""
        last, quiet_since, deadline = self.now, time.monotonic(), time.monotonic() + 5.0
        while time.monotonic() < deadline and (self.now is None or time.monotonic() - quiet_since < 0.15):
            rclpy.spin_once(self.sim.node, timeout_sec=0.01)
            if self.now != last:
                last, quiet_since = self.now, time.monotonic()
        assert self.now is not None, 'no /clock heard'
        return self.now


@pytest.fixture
def clock(sim):
    c = SimClock(sim)
    yield c
    sim.node.destroy_subscription(c._sub)


def urdf_path(name):
    return os.path.join(os.path.dirname(__file__), 'urdf', name)
