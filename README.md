# four_steer

ROS 2 Humble four-wheel independent steering and drive chassis workspace.

## Packages

- `sevenova_bringup`: combined launch files and keyboard teleoperation
- `sevenova_description`: URDF/Xacro model and ros2_control configuration
- `sevenova_swerve_controller`: swerve kinematics, wheel commands, odometry, and TF
- `sevenova_viz`: RViz configurations

The current setup uses `mock_components/GenericSystem` fake hardware. A real
EtherCAT hardware interface is not included yet.

## Build

```bash
mkdir -p ~/zinger_ws/src
cd ~/zinger_ws/src
git clone https://github.com/Visionary12306/four_steer.git
cd ..
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  sevenova_description \
  sevenova_swerve_controller \
  sevenova_viz \
  sevenova_bringup
```

## Run

Terminal 1:

```bash
cd ~/zinger_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sevenova_bringup swerve_rviz.launch.py
```

Terminal 2:

```bash
cd ~/zinger_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run sevenova_bringup keyboard_teleop
```

See `sevenova_bringup/docs/control_chain_zh_CN.md` for the detailed Chinese
control-chain and handover guide.
