# Operating modes: one byobu session each, built by syncai_sys_manager's
# NodeManager (switch_mode / get_mode / restart_mode, and RobotState.mode).
#
# MAINTENANCE is bringup + driver_manager (the workspace's
# config/sessions/maintenance.yaml); get_mode also reports it, with an empty
# session name, when no session is up at all. CALIBRATION is the lidar-camera
# calibration session (the workspace's config/sessions/calib_lidar_camera.yaml:
# bringup with the livox driver on PointCloud2, plus the camera feeder) -- no
# LIO, no navigation, no driver_manager.
uint8 MAINTENANCE = 0
uint8 MANUAL      = 1
uint8 AUTO        = 2
uint8 CALIBRATION = 3
