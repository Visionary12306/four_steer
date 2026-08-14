# sevenova_bringup
The starting library for Sevenova running under ROS2

## Project handover

- [四驱舵轮控制链路与交接手册（中文）](docs/control_chain_zh_CN.md)

## Keyboard teleop

Run the keyboard node in a separate interactive terminal:

```bash
cd ~/zinger_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run sevenova_bringup keyboard_teleop
```

Hold `W/S/A/D` to move forward, backward, left, or right. Hold `Q/E` to rotate. Releasing the motion key stops the robot through a terminal key-repeat timeout; space or `X` stops immediately. The terminal mode supports one motion key at a time.
