"""Robot snapshot on real hardware (use_unity false): read-only, no Unity calls."""

from types import SimpleNamespace

import yaml

from pm_robot_sim_state.sim_state_node import SimStateNode, StateServiceError
from pm_robot_sim_state.snapshot_message import to_snapshot_message

CONFIGURATION = {'pm_robot_tools': {'pm_robot_vacuum_tools': {'use_vacuum_tool': True}},
                 'pm_smparpod_station': {'with_smarpod_station': True}}
JOINTS = {'X_Axis_Joint': 0.01, 'T_Axis_Joint': -1.5, 'SP_X_Joint': 0.002}


def node():
    """SimStateNode without ROS; every Unity or controller call would fail."""
    real = object.__new__(SimStateNode)
    real.use_unity = False
    real._wait_for_configuration = lambda: SimpleNamespace(
        config_yaml=yaml.safe_dump(CONFIGURATION))
    real._fresh_joint_states = lambda: dict(JOINTS)

    def forbidden(*args, **kwargs):
        raise AssertionError('Unity must not be used without use_unity')
    real._ensure_simulation = forbidden
    real._call = forbidden

    def unavailable():
        raise StateServiceError('controller not available')
    real._read_pneumatics = real._read_nozzles = real._read_lights = real._read_uv = unavailable
    return real


def test_snapshot_reads_joint_states_and_configuration_only():
    configuration, robot_state, missing = node()._collect()
    assert configuration == CONFIGURATION
    assert robot_state['joint_states'] == JOINTS  # SmarPod joints included
    assert robot_state['unity_joints'] == {} and 'smarpod' not in robot_state
    assert 'unity_joints' in missing and set(missing) >= {'pneumatics', 'nozzles'}
    message = to_snapshot_message(configuration, robot_state)
    assert dict(zip(message.joint_names, message.joint_positions)) == JOINTS
    assert not message.unity_joint_names and not message.has_smarpod


def test_device_sections_are_kept_when_readable():
    real = node()
    real._read_nozzles = lambda: {'nozzle_a': 1}
    _, robot_state, missing = real._collect()
    assert robot_state['nozzles'] == {'nozzle_a': 1} and 'nozzles' not in missing
    assert 'joints' in SimStateNode._summary('Read', robot_state, missing)


def test_ros_only_snapshot_with_unity_never_calls_unity():
    simulated = node()
    simulated.use_unity = True
    simulated._ensure_simulation = lambda: None  # only checks the setup, no Unity call
    configuration, robot_state, missing = simulated._collect(ros_only=True)
    assert configuration == CONFIGURATION and robot_state['joint_states'] == JOINTS
    assert robot_state['unity_joints'] == {} and 'smarpod' not in robot_state
    assert missing['unity_joints'] == 'restore only; Unity was not asked'
