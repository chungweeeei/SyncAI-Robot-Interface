# What the robot's own controller says about itself, as facts and nothing
# else. Published by syncai_driver_manager on the relative topic
# `driver_status` (<robot_id>/driver_status), RELIABLE + TRANSIENT_LOCAL depth
# 1 and on a change only -- LocalizationStatus's QoS, and the reader must
# request TRANSIENT_LOCAL too.
#
# One consumer: syncai_robot_state, which latches RobotStatus.ERROR on an
# emergency stop or a PROTECTION fault and says which in
# RobotState.state_message. driver_manager judges nothing and stops nothing.
#
# Lynx M20 only today; a G23's driver_manager does not publish it.

# driver_manager's clock when this sample was published.
builtin_interfaces/Time stamp

# The controller's reports are arriving. While false every field below is the
# last one heard, not the present.
bool link_alive

# The controller's own motion state number and its name ("stand", "soft
# emergency stop", ...). The vocabulary is the robot model's.
int32 motion_state
string motion_state_name

# A soft emergency stop is a moment, not a state that lasts: an M20 leaves it
# for idle by itself after 3 s. A reader that must not miss it latches it.
bool soft_estop
# The hard emergency stop button is pressed.
bool hard_estop

# Every fault the controller reports now; empty when it reports none.
DriverFault[] faults
