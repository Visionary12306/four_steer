# swerve_controller

ROS 2 Humble 四舵轮底盘控制器。每个模块使用一台 C620 + M3508 作为行走电机、一台
GM6020 作为转向电机；节点订阅 `cmd_vel`，发布轮式里程计 `odom` 和
`odom -> base_link` TF。

## 当前硬件映射

| 模块 | GM6020 转向 ID | C620 行走 ID |
|---|---:|---:|
| front_left | 1 | 1 |
| front_right | 2 | 2 |
| rear_left | 3 | 3 |
| rear_right | 4 | 4 |

根据随附手册，CAN 总线速率为 1 Mbps。C620 ID 1–4 由 `0x200` 控制、反馈为
`0x201`–`0x204`；GM6020 ID 1–4 由 `0x1FF` 控制、反馈为 `0x205`–`0x208`。
代码会拒绝反馈 ID 或控制帧 ID 相互覆盖的配置。所有 16 位量均按大端有符号数处理。

## 构建和仿真

```bash
cd ~/zju_swerve_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select swerve_controller
source install/setup.bash
ros2 launch swerve_controller swerve_controller.launch.py
```

默认配置为 `hardware_enabled: false`、`simulation_mode: true`，不打开 CAN 设备，也不会发送
任何电机报文。可用下列命令验证导航接口：

```bash
ros2 topic pub --rate 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.3}}"
ros2 topic echo /odom
ros2 run tf2_ros tf2_echo odom base_link
```

超过 `cmd_vel_timeout` 没有新指令时，目标速度归零。舵角选择会自动在目标角加 π 并反转轮速，
将转向动作限制在最短的 ±90° 范围内。低于 `stop_speed_threshold` 时保持上一次舵角，避免停车
时舵轮反复转向。

驱动轮采用全车统一的舵角对齐门控。控制器取四个模块中最差的舵角误差：误差达到
`alignment.stop_angle_deg`（默认 15°）时四个驱动轮均保持零速；误差降到
`alignment.full_speed_angle_deg`（默认 3°）以内时完整开放目标轮速；两者之间采用余弦缓动。
这样可以先完成主要转向动作，再平滑起步，同时保持四轮速度比例和导航运动方向不变。

## 实车上线顺序

1. 先确认四个模块悬空、急停可用、电源限流，并只在 CAN 总线两端各接一个 120 Ω 终端电阻。
2. C620 手册要求额定 24 V；它不能吸收制动产生的反向能量，应加吸收/钳位模块并将母线控制在
   35 V 以内。不要同时接 C620 的 CAN 与 PWM 口。
3. 配置 SocketCAN（系统网络配置不由本节点修改）：

   ```bash
   sudo ip link set can0 down
   sudo ip link set can0 up type can bitrate 1000000 restart-ms 100
   ip -details -statistics link show can0
   ```

4. 先进入零输出标定模式。该模式打开 CAN、读取反馈并持续发送零给定，不发送非零命令：

   ```bash
   ros2 launch swerve_controller swerve_controller.launch.py \
     hardware_enabled:=true simulation_mode:=false calibration_mode:=true
   ```

5. 将四个车轮机械对正车头，记录日志中的四个角度，分别写入 `turn_offset`。如果设置了
   `turn_inverted: true`，日志已经包含该方向变换。重新启动标定模式后，对正位置应接近 0 rad。
6. 核对每个模块的 `drive_inverted`、`turn_inverted`、轮径和 M3508 减速比，再以低电源限流和小
   PID 增益测试。最后才以
   `hardware_enabled:=true simulation_mode:=false calibration_mode:=false` 启动。

硬件模式只有同时满足以下条件才允许非零输出：8 台电机反馈均未超时、温度低于阈值、C620
错误码为 0、`cmd_vel` 未超时、标定模式关闭。任何条件失效都会发送两组全零控制帧并复位 PID。
注意：将 `hardware_enabled` 设为 `true` 就是软件解锁动作。

软件无法保证进程崩溃、主机掉电或 CAN 线断开时成功发出最后一帧零命令，因此实车必须配置能
直接切断功率级的物理急停，不能把 ROS 节点超时当作唯一安全措施。

## 必须实测的参数

- `wheel_base` 和 `track_width` 均为 **0.307 m**，表示前后、左右轮中心之间的距离；
  `wheel_radius` 为 **0.058 m**。错误尺寸会影响运动学、速度闭环和里程计。
- `drive_gear_ratio` 暂设为 `19.0`。应以实际 M3508 型号/铭牌的电机转子到轮轴总减速比为准。
- `turn_offset` 必须逐轮标定。GM6020 的 0–8191 机械角是单圈绝对角，断电后无需累计圈数。
- PID 数值只是安全起调值，不是实车整定结果。先整定转向环，再整定行走速度环。
- 轮式里程计由四轮反馈积分，没有融合 IMU，打滑时会漂移；导航工程通常应再用
  `robot_localization` 融合 IMU。

主要参数位于 `config/swerve_controller.yaml`。模块顺序固定为前左、前右、后左、后右；坐标遵循
ROS REP-103：`x` 向前、`y` 向左、`z` 向上，正角速度为逆时针。
