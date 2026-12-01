# One fault the robot's own controller reports, as DriverStatus.faults carries
# it. The numbers are the robot's, passed through: on a Lynx M20 `code` is the
# errorCode of its abnormal status report (0x8002 motor over-temperature
# protection, 0x8211 CPU usage overload protection, ...).

uint8 WARNING    = 1
# The controller protects itself on this one (it stops, lies down or refuses
# to move). A code the publisher has no name for is reported as PROTECTION.
uint8 PROTECTION = 2

uint32 code
# Which part, as the robot numbers it: on the M20 a bit mask of joints or
# battery packs. 0 when the report names none.
uint32 component
uint8 severity
# The code's name in English, for a log line or an operator; "unknown" for a
# code the publisher does not know.
string name
