# Where a robot is going: published by Octo3D (syncai_global_planner) on the
# relative topic `peer/intent` once a second while it has a route, never while
# it stands (FleetRobotState says where it is then), and carried by
# syncai_dds_bridge to the other robots' `peer/heard`. The planner's
# peer_intent.hpp has what a receiver does with it.
#
# No type hash on Humble: `version` first, as in FleetRobotState.
uint8 VERSION = 1
uint8 version

string robot_id
# Grows with every message of one sender.
uint64 seq
# The sender's map (for the log, never compared) and its mapping run, as in
# FleetRobotState.
string map
string map_frame
# The sender's robot_radius, m.
float32 radius
# Higher goes first; the same, the smaller robot_id. 0..99 with a task.
int32 priority
# The next metres of its route, ground heights in the map frame; at most 64
# points, no two more than 5 m apart.
geometry_msgs/Point[] path
