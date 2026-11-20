"""Convert a collected robot state into a pm_msgs/RobotSnapshot message."""

from typing import Any

from pm_msgs.msg import RobotSnapshot
import yaml


def to_snapshot_message(configuration: dict[str, Any],
                        robot_state: dict[str, Any]) -> RobotSnapshot:
    """Build the message from the same data a state file holds."""
    message = RobotSnapshot()
    message.configuration_yaml = yaml.safe_dump(configuration, sort_keys=True)
    message.joint_names, message.joint_positions = _pairs(
        robot_state['joint_states'], float)
    message.unity_joint_names, message.unity_joint_positions = _pairs(
        robot_state['unity_joints'], float)
    message.pneumatic_names, message.pneumatic_positions = _pairs(
        robot_state.get('pneumatics', {}), int)
    message.nozzle_names, message.nozzle_states = _pairs(
        robot_state.get('nozzles', {}), int)

    smarpod = robot_state.get('smarpod')
    if smarpod is not None:
        message.has_smarpod = True
        message.smarpod_pose = [float(value) for value in smarpod['pose']]
        message.smarpod_speed = float(smarpod['speed'])
        message.smarpod_virtual_pivot_active = bool(smarpod['virtual_pivot_active'])

    lights = robot_state.get('lights')
    if lights is not None:
        message.has_lights = True
        message.coax_light = bool(lights['coax_light'])
        message.ring_light = [bool(value) for value in lights['ring_light']]
        message.ring_light_rgb = [int(value) for value in lights['ring_light_rgb']]
        message.camera2_light = int(lights['camera2_light'])

    uv = robot_state.get('uv')
    if uv is not None:
        message.has_uv = True
        message.uv_on_off = [bool(value) for value in uv['on_off']]
        message.uv_power = [int(value) for value in uv['power']]
        message.uv_time = [float(value) for value in uv['time']]
    return message


def _pairs(values: dict[str, Any], kind) -> tuple[list[str], list]:
    return list(values), [kind(value) for value in values.values()]
