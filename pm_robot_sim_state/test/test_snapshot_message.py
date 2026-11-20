import yaml

from pm_robot_sim_state.snapshot_message import to_snapshot_message


CONFIGURATION = {'pm_robot_tools': {'use_tool': 'SmarAct'},
                 'pm_smparpod_station': {'with_smarpod_station': True}}
STATE = {
    'unity_joints': {'RobotAxisX': 0.01, 'RobotAxisT': 1.5},
    'joint_states': {'X_Axis_Joint': 0.01, 'T_Axis_Joint': -1.5},
    'smarpod': {'pose': [0.0, 0.001, 0.0, 0.0, 0.0, 0.1], 'speed': 0.001,
                'virtual_pivot_active': True},
    'pneumatics': {'cylinder_a': 1, 'cylinder_b': -1},
    'nozzles': {'nozzle_a': -1},
    'lights': {'coax_light': True, 'ring_light': [True, False, True, False],
               'ring_light_rgb': [10, 20, 30], 'camera2_light': 128},
    'uv': {'on_off': [False, True, False, False], 'power': [1, 2, 3, 4],
           'time': [0.5, 1.0, 1.5, 2.0]},
}


def test_full_state_is_converted():
    message = to_snapshot_message(CONFIGURATION, STATE)
    assert yaml.safe_load(message.configuration_yaml) == CONFIGURATION
    assert dict(zip(message.joint_names, message.joint_positions)) == STATE['joint_states']
    assert dict(zip(message.unity_joint_names,
                    message.unity_joint_positions)) == STATE['unity_joints']
    assert message.has_smarpod and message.smarpod_virtual_pivot_active
    assert list(message.smarpod_pose) == STATE['smarpod']['pose']
    assert dict(zip(message.pneumatic_names,
                    message.pneumatic_positions)) == STATE['pneumatics']
    assert dict(zip(message.nozzle_names, message.nozzle_states)) == STATE['nozzles']
    assert message.has_lights and list(message.ring_light_rgb) == [10, 20, 30]
    assert message.camera2_light == 128
    assert message.has_uv and list(message.uv_time) == [0.5, 1.0, 1.5, 2.0]


def test_optional_sections_stay_unset():
    state = {key: STATE[key] for key in ('unity_joints', 'joint_states')}
    message = to_snapshot_message(CONFIGURATION, state)
    assert not message.has_smarpod and not message.has_lights and not message.has_uv
    assert list(message.pneumatic_names) == [] and list(message.nozzle_names) == []
