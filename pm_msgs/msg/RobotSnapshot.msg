# State of the PM robot at one moment. Same content as the robot part of a
# pm_robot_sim_state YAML file (pm_robot_configuration and robot_state).
# Units: [m] for prismatic and [rad] for revolute joints and angles.

# Equipment selection: the with_*/use_* entries of the bringup configuration
# as a YAML mapping, keeping their nesting.
string configuration_yaml

# ROS joint positions as reported on /joint_states.
string[] joint_names
float64[] joint_positions

# Unity ArticulationBody (URDF link) names and positions. They mirror the
# joints above and are needed to restore the Unity simulation.
string[] unity_joint_names
float64[] unity_joint_positions

# SmarPod station, only valid when has_smarpod is true.
bool has_smarpod
# Platform pose X, Y, Z [m] and A, B, C [rad].
float64[6] smarpod_pose
float64 smarpod_speed
bool smarpod_virtual_pivot_active

# Pneumatic cylinders: 1 forward, -1 backward.
string[] pneumatic_names
int8[] pneumatic_positions

# Nozzles: -1 vacuum, 0 off, 1 air.
string[] nozzle_names
int8[] nozzle_states

# Lights, only valid when has_lights is true.
bool has_lights
bool coax_light
bool[4] ring_light
uint8[3] ring_light_rgb
uint8 camera2_light

# UV curing, only valid when has_uv is true. time in [s].
bool has_uv
bool[4] uv_on_off
int32[4] uv_power
float64[4] uv_time
