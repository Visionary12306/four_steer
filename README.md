# sevenova_swerve_controller_ws

ROS 2 Humble four-wheel independent steering and drive chassis workspace.

## Packages

- `sevenova_bringup`: combined launch files and keyboard teleoperation
- `sevenova_description`: URDF/Xacro model and ros2_control configuration
- `sevenova_ethercat_hardware`: IgH EtherCAT and ZeroErr CiA 402 hardware plugin
- `sevenova_swerve_controller`: swerve kinematics, wheel commands, odometry, and TF
- `sevenova_viz`: RViz configurations
- `swerve_controller`: SocketCAN controller for DJI C620/M3508 drive and GM6020 steering motors

Fake hardware remains the default. The real-hardware path contains an IgH
EtherCAT framework for eight ZeroErr axes, but starts disarmed and cannot run on
this host until IgH, the native I210 `ec_igb` driver, eight-axis calibration,
torque limits, brake timing, watchdog behavior, and the independent safety
circuit have been commissioned. Keep `allow_ethercat_motion=false`; all eight
per-axis `calibrated` flags are intentionally `false`.

## Build

```bash
mkdir -p ~/sevenova_swerve_controller_ws/src
cd ~/sevenova_swerve_controller_ws/src
git clone https://github.com/Visionary12306/four_steer.git
cd ..
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  sevenova_description \
  sevenova_ethercat_hardware \
  sevenova_swerve_controller \
  sevenova_viz \
  sevenova_bringup \
  swerve_controller
```

## Run

Terminal 1:

```bash
cd ~/sevenova_swerve_controller_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sevenova_bringup swerve_rviz.launch.py
```

Terminal 2:

```bash
cd ~/sevenova_swerve_controller_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run sevenova_bringup keyboard_teleop
```

See `sevenova_bringup/docs/control_chain_zh_CN.md` for the detailed Chinese
control-chain and handover guide. EtherCAT commissioning and the physical
disconnect safety boundary are documented in
`sevenova_ethercat_hardware/docs/commissioning_zh_CN.md`.
