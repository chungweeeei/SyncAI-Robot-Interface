# A robot's status as the other robots of the fleet see it: published by
# syncai_robot_state on the relative topic `fleet/robot_state` at its
# publish_rate, carried by syncai_dds_bridge to the fleet's `/robot_state`, and
# published on every other robot as its own absolute `/robot_state`, which
# holds the other robots' only. RobotState stays this robot's own: what the
# backend needs (motors, wifi, the gait controller) is not sent.
#
# There is no type hash on Humble: a robot built on another layout of this
# message reads garbage, not an error. `version` is the first field so that a
# reader can at least refuse another one; the fleet is upgraded together.
uint8 VERSION = 1
uint8 version

string robot_id
# The localizer's loaded map, and which mapping run it is: FNV-1a 64 of its
# poses.txt as 16 hex digits ("" with none), Octo3D's mapFrameId(). Two robots
# share coordinates only on one frame; the name says nothing about that.
string map
string map_frame

# RobotMode / RobotStatus, as in RobotState.
uint8 mode
uint8 state
string state_message

# False: no map -> base_link, and `pose` is zero.
bool localization_valid
# base_link in the map frame, RobotState's localization_status.position: z is
# base_link's height (through the lidar), some tenths above the floor, which a
# receiver finds as the nearest one.
RobotPose pose
# Forward speed (odom linear.x), m/s.
float64 speed
# 0-100.
float64 battery_percentage

# The robot's footprint in base_link (z unused), so that the others keep off
# its nose and tail while it stands. Empty: not configured.
geometry_msgs/Point32[] footprint
