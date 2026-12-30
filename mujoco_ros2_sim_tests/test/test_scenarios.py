"""The scenarios written for the Unity simulator with sim_test_utils (its examples: wrenches,
contacts and obstacles, the magnetic guide, resets, sensor-only shapes), run as they are
against mujoco_sim_node. They are taken from the sources of sim_test_utils in the workspace
of this package, or from where it is installed (which has fewer of them)."""
import glob
import importlib.util
import os

import pytest


def _examples():
    # The sources, wherever simulation_ros2_utils is in the workspace above this file.
    above = os.path.dirname(os.path.abspath(__file__))
    while True:
        beside = os.path.join(above, 'simulation_ros2_utils', 'sim_test_utils', 'examples')
        if os.path.isdir(beside):
            return beside
        parent = os.path.dirname(above)
        if parent == above:
            break
        above = parent
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('sim_test_utils'), 'examples')
    except Exception:
        return None


_directory = _examples()
_loaded = 0
for _path in sorted(glob.glob(os.path.join(_directory, 'test_*.py'))) if _directory else []:
    _name = os.path.splitext(os.path.basename(_path))[0]
    _spec = importlib.util.spec_from_file_location('sim_test_utils_examples_' + _name, _path)
    _module = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(_module)
    for _attribute in dir(_module):
        if _attribute.startswith('test_') and callable(getattr(_module, _attribute)):
            # test_<file>__<scenario>
            globals()[_name + '__' + _attribute[len('test_'):]] = getattr(_module, _attribute)
            _loaded += 1


def test_the_scenarios_were_found():
    if _directory is None:
        pytest.skip('sim_test_utils has no examples here')
    assert _loaded >= 4, f'only {_loaded} scenarios in {_directory}'
