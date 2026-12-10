"""
Move the tool to a frame with the best orientation the 4-axis tool can reach.

The PM robot tool has X, Y, Z and the rotation axis T. A target frame that is tilted
relative to the tool cannot be reached exactly, so pm_moveit_server/move_tool_to_frame
fails for it. This node computes the reachable pose closest to the target (exact
position, best rotation about the T axis), reports the remaining tilt and sends the
reachable pose to the unchanged pm_moveit_server/move_tool_to_pose.

Service: /pm_tool_orientation_optimizer/move_tool_to_frame_orientation_optimized
"""

import math
from threading import Event

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Pose
from pm_moveit_interfaces.srv import MoveToFrameOrientationOptimized, MoveToPose
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from urdf_parser_py.urdf import URDF

from pm_robot_primitive_skills.py_modules.orientation_optimization import (
    best_rotation_about_axis,
    choose_joint_target,
    matrix_to_quaternion,
    quaternion_to_matrix,
    rotation_about_axis,
)

DEFAULT_FRAME = 'use_default_frame'


class ToolOrientationOptimizer(Node):

    def __init__(self):
        super().__init__('pm_tool_orientation_optimizer')
        self.declare_parameter('world_frame', 'world')
        self.declare_parameter('tool_tcp_frame', 'PM_Robot_Tool_TCP')
        self.declare_parameter('t_joint', 'T_Axis_Joint')
        self.declare_parameter('move_tool_to_pose_service', '/pm_moveit_server/move_tool_to_pose')
        self.declare_parameter('move_timeout_sec', 120.0)

        self.world_frame = self.get_parameter('world_frame').value
        self.tool_tcp_frame = self.get_parameter('tool_tcp_frame').value
        self.t_joint = self.get_parameter('t_joint').value
        self.move_timeout = float(self.get_parameter('move_timeout_sec').value)

        # From /robot_description: axis (in the child link frame), child link, limits.
        self.t_axis_local = None
        self.t_child_link = None
        self.t_limits = None
        self.t_position = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        description_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(String, '/robot_description',
                                 self._robot_description_callback, description_qos)
        self.create_subscription(JointState, '/joint_states', self._joint_state_callback, 10)

        self.client_group = ReentrantCallbackGroup()
        self.move_client = self.create_client(
            MoveToPose, self.get_parameter('move_tool_to_pose_service').value,
            callback_group=self.client_group)

        self.create_service(
            MoveToFrameOrientationOptimized,
            self.get_name() + '/move_tool_to_frame_orientation_optimized',
            self._move_callback,
            callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info('Tool orientation optimizer ready.')

    # --- Inputs ----------------------------------------------------------------------------

    def _robot_description_callback(self, msg):
        try:
            robot = URDF.from_xml_string(msg.data)
        except Exception as error:  # urdf_parser_py raises various exception types
            self.get_logger().error(f'Could not parse /robot_description: {error}')
            return
        joint = robot.joint_map.get(self.t_joint)
        if joint is None:
            self.get_logger().error(f"Joint '{self.t_joint}' not found in /robot_description")
            return
        axis = np.array(joint.axis if joint.axis is not None else [1.0, 0.0, 0.0], dtype=float)
        self.t_axis_local = axis / np.linalg.norm(axis)
        self.t_child_link = joint.child
        self.t_limits = (joint.limit.lower, joint.limit.upper)
        self.get_logger().info(
            f"T axis '{self.t_joint}': axis {self.t_axis_local.tolist()} in "
            f"'{self.t_child_link}', limits [{math.degrees(self.t_limits[0]):.1f}, "
            f'{math.degrees(self.t_limits[1]):.1f}] deg')

    def _joint_state_callback(self, msg):
        if self.t_joint in msg.name:
            self.t_position = msg.position[msg.name.index(self.t_joint)]

    def _lookup(self, frame):
        """World pose of a frame as (position, rotation matrix)."""
        transform = self.tf_buffer.lookup_transform(
            self.world_frame, frame, Time(), timeout=Duration(seconds=1.0)).transform
        position = np.array([transform.translation.x, transform.translation.y,
                             transform.translation.z])
        q = transform.rotation
        return position, quaternion_to_matrix([q.x, q.y, q.z, q.w])

    def _moves_with_t_axis(self, frame):
        """Check whether frame is the T child link or below it in the TF tree."""
        frames = yaml.safe_load(self.tf_buffer.all_frames_as_yaml()) or {}
        visited = set()
        while frame and frame not in visited:
            if frame == self.t_child_link:
                return True
            visited.add(frame)
            frame = (frames.get(frame) or {}).get('parent')
        return False

    # --- Service ---------------------------------------------------------------------------

    def _move_callback(self, request, response):
        try:
            self._optimize_and_move(request, response)
        except (RuntimeError, TransformException) as error:
            response.success = False
            response.message = str(error)
        if response.success:
            self.get_logger().info(response.message)
        else:
            self.get_logger().error(response.message)
        return response

    def _optimize_and_move(self, request, response):
        if self.t_axis_local is None:
            raise RuntimeError('No /robot_description received yet; T axis unknown')
        if self.t_position is None:
            raise RuntimeError(f"No joint state for '{self.t_joint}' received yet")
        if not request.target_frame:
            raise RuntimeError('target_frame must not be empty')

        endeffector = request.endeffector_frame_override
        if endeffector in ('', DEFAULT_FRAME):
            endeffector = self.tool_tcp_frame
        if not self._moves_with_t_axis(endeffector):
            raise RuntimeError(
                f"Frame '{endeffector}' is not attached below '{self.t_child_link}', "
                'so the T axis cannot rotate it')

        # Target pose of the endeffector frame: target frame plus the translation in that
        # frame's coordinates, same as move_tool_to_frame.
        target_position, target_rotation = self._lookup(request.target_frame)
        t = request.translation
        target_position = target_position + target_rotation @ np.array([t.x, t.y, t.z])

        _, endeffector_rotation = self._lookup(endeffector)
        _, t_link_rotation = self._lookup(self.t_child_link)
        axis_world = t_link_rotation @ self.t_axis_local

        theta, residual = best_rotation_about_axis(
            endeffector_rotation, target_rotation, axis_world)
        theta_deg, residual_deg = math.degrees(theta), math.degrees(residual)
        response.t_rotation_deg = theta_deg
        response.residual_deg = residual_deg

        if choose_joint_target(self.t_position, theta, *self.t_limits) is None:
            raise RuntimeError(
                f'Rotating T by {theta_deg:.3f} deg from {math.degrees(self.t_position):.3f} deg '
                'exceeds the T axis limits')
        if 0.0 <= request.max_residual_deg < residual_deg:
            raise RuntimeError(
                f'Remaining tilt {residual_deg:.3f} deg exceeds max_residual_deg '
                f'{request.max_residual_deg:.3f} deg; not moving')

        reachable_rotation = rotation_about_axis(axis_world, theta) @ endeffector_rotation
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = target_position.tolist()
        quaternion = matrix_to_quaternion(reachable_rotation).tolist()
        (pose.orientation.x, pose.orientation.y,
         pose.orientation.z, pose.orientation.w) = quaternion
        response.calculated_endeffector_pose = pose

        self.get_logger().info(
            f"Aligning '{endeffector}' to '{request.target_frame}': T rotation "
            f'{theta_deg:.3f} deg, remaining tilt {residual_deg:.3f} deg')

        move_request = MoveToPose.Request()
        move_request.endeffector_frame_override = (
            DEFAULT_FRAME if endeffector == self.tool_tcp_frame else endeffector)
        move_request.move_to_pose = pose
        move_request.execute_movement = request.execute_movement
        result = self._call_move(move_request)

        response.success = result.success
        response.joint_names = list(result.joint_names)
        response.joint_values = list(result.joint_values)
        summary = f'T rotation {theta_deg:.3f} deg, remaining tilt {residual_deg:.3f} deg'
        if result.success:
            response.message = summary
        else:
            response.message = f'move_tool_to_pose failed ({summary}): {result.message}'

    def _call_move(self, move_request):
        name = self.move_client.srv_name
        if not self.move_client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError(f"Service '{name}' is unavailable")
        future = self.move_client.call_async(move_request)
        done = Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(self.move_timeout):
            self.move_client.remove_pending_request(future)
            raise RuntimeError(f"Service '{name}' timed out after {self.move_timeout:.0f} s")
        result = future.result()
        if result is None:
            raise RuntimeError(f"Service '{name}' returned no response")
        return result


def main(args=None):
    rclpy.init(args=args)
    node = ToolOrientationOptimizer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
