# Sevenova 四驱舵轮控制链路与交接手册

本文面向第一次接触本项目、ROS 2 和 ros2_control 的同事。阅读后应能回答以下问题：

- 键盘按键最终如何变成四个舵向角和四个车轮转速；
- 项目中每个节点、话题和控制器分别做什么；
- RViz 中整车为什么会移动，`odom` 从哪里来；
- 当前哪些功能只是虚拟演示，哪些部分还没有接入真实电机；
- 如何启动、检查和定位常见故障。

## 1. 当前结论

当前系统已经完成：

- 四轮独立转向、独立驱动的 URDF 模型；
- WASD/QE 键盘速度输入；
- 车体速度到四个舵轮目标状态的逆运动学；
- 两个 ros2_control 关节控制器的命令下发；
- 假硬件关节反馈；
- 基于四轮反馈的里程计、TF 和 RViz 整车运动显示。

当前系统尚未完成：

- 真实电机驱动器的 CAN、串口或 EtherCAT 通信；
- 真实转向编码器和驱动轮编码器读取；
- 舵向零点标定、减速比、方向符号和电机 ID 配置；
- 急停、通信超时停车、驱动器故障处理等实车安全功能；
- IMU 融合、定位以及 `map -> odom` 变换。

因此，当前看到的底盘运动是完整的软件控制链路在假硬件上的演示，不代表真实电机层已经完成。

## 2. 一张图看懂完整链路

```text
键盘 w/s/a/d/q/e
        |
        v
keyboard_teleop 节点                       20 Hz
        |
        | geometry_msgs/msg/Twist
        | /cmd_vel: vx, vy, wz
        v
swerve_controller 节点                     50 Hz
  - 速度过渡曲线
  - 四舵轮逆运动学
  - 舵角 180 度翻转优化
        |
        +--------------------------------------+
        |                                      |
        | Float64MultiArray                    | Float64MultiArray
        | 舵向角，单位 rad                      | 轮角速度，单位 rad/s
        v                                      v
drive_module_steering_angle_controller    drive_module_velocity_controller
JointGroupPositionController              JointGroupVelocityController
        |                                      |
        | 4 个 position command interface      | 4 个 velocity command interface
        +-------------------+------------------+
                            |
                            v
                 ros2_control controller_manager       250 Hz
                            |
                            v
                mock_components/GenericSystem
                      当前为假硬件
                            |
                            | 关节状态接口
                            v
                 joint_state_broadcaster
                            |
                            | /joint_states
              +-------------+------------------+
              |                                |
              v                                v
swerve_controller 正运动学与积分         robot_state_publisher
              |                                |
              | /odom                          | /tf
              | odom -> base_footprint TF      | 车身内部各关节 TF
              +---------------+----------------+
                              |
                              v
                         RViz2 显示整车运动
```

要特别区分三种对象：

1. `swerve_controller` 是本项目的 Python 上层运动学节点，不是 ROS 2 官方的 swerve ros2_control 插件。
2. `JointGroupPositionController`、`JointGroupVelocityController` 和 `JointStateBroadcaster` 是 ros2_control 控制器插件。
3. `GenericSystem` 是 ros2_control 的假硬件插件，不是控制器，也不会连接真实电机。

## 3. 坐标、速度和按键约定

项目遵循 ROS REP-103 的车体坐标约定：

```text
从车顶向下看：

             +x 前
              ^
              |
   +y 左 <----+----> -y 右
              |
              v
             -x 后

+z 向上；绕 +z 的正角速度为逆时针。
```

键盘节点位于 `sevenova_bringup/sevenova_bringup/keyboard_teleop.py`。当前采用“按住运动、松开停车”的单键控制方式。

| 按键 | 目标速度 | 车体效果 |
| --- | --- | --- |
| 按住 `w` | `vx = +0.35 m/s` | 前进 |
| 按住 `s` | `vx = -0.35 m/s` | 后退 |
| 按住 `a` | `vy = +0.35 m/s` | 向左横移 |
| 按住 `d` | `vy = -0.35 m/s` | 向右横移 |
| 按住 `q` | `wz = +0.80 rad/s` | 逆时针旋转 |
| 按住 `e` | `wz = -0.80 rad/s` | 顺时针旋转 |
| 松开运动键 | 三个分量自动清零 | 停车 |
| 空格或 `x` | 三个分量清零 | 停车 |
| `Ctrl-C` | 先发布一次零速度 | 退出键盘节点 |

默认参数为：

- 直线速度 `linear_speed`：`0.35 m/s`；
- 旋转速度 `angular_speed`：`0.80 rad/s`；
- 首次按键等待自动连发的超时 `initial_key_timeout`：`0.75 s`；
- 已检测到自动连发后的松键超时 `repeat_key_timeout`：`0.18 s`；
- 发布频率：20 Hz。

普通终端只提供按键字符，不提供真正的 KeyUp（松键）事件。节点利用操作系统的键盘自动连发判断按键是否仍被按住：第一次收到字符后预留 `0.75 s` 等待自动连发；检测到连发后，连续 `0.18 s` 未再收到该字符就判定已经松开。因而它是“超时停车”，不是硬件级按键释放事件。终端自动连发通常只能可靠控制一个运动键，不支持同时按住两个键合成斜向运动。

键盘节点发布的消息为：

```text
/cmd_vel (geometry_msgs/msg/Twist)
  linear.x  = vx    # 前后速度，m/s
  linear.y  = vy    # 左右速度，m/s
  angular.z = wz    # 偏航角速度，rad/s
```

其余 `Twist` 分量保持为零。`/cmd_vel` 是一个 ROS 话题名，不是函数或电机命令；它表达“希望整车怎样运动”。

## 4. 启动文件做了什么

统一入口是：

```bash
ros2 launch sevenova_bringup swerve_rviz.launch.py
```

`swerve_rviz.launch.py` 按以下方式组织系统：

1. 立即包含 `sevenova_description/launch/robot_description.launch.py`。
2. `robot_description.launch.py` 启动 `robot_state_publisher`，再进入 controllers 启动链路。
3. 非 Gazebo 模式下启动 `ros2_control_node`，即 `controller_manager`。
4. 依次加载并激活 `joint_state_broadcaster`、舵向位置控制器和车轮速度控制器。
5. 延迟 2 秒启动自定义 `swerve_controller`，让 ros2_control 先完成初始化。
6. 启动 RViz，并载入 `sevenova_viz/rviz/swerve.rviz`。
7. `teleop` 默认关闭。键盘节点应在独立的交互式终端中启动。

当前统一启动文件固定传入：

```text
use_fake_hardware = true
fake_sensor_commands = false
```

所以这条启动命令一定使用假硬件。

## 5. 每个节点和控制器的职责

### 5.1 `keyboard_teleop` 节点

来源：`sevenova_bringup/sevenova_bringup/keyboard_teleop.py`

输入是当前终端的键盘字符，输出是 `/cmd_vel`。定时器每 0.05 秒读取一次键盘、检查松键超时，并发布当前保存的 `vx`、`vy`、`wz`。

重要行为：

- 按下运动键后直接使用该方向的固定目标速度，不再逐次累加；
- 按住时，操作系统自动连发会持续刷新按键时间；
- 检测到自动连发后，松键约 `0.18 s` 自动发布零速度；
- 若只是短按、尚未产生自动连发，最多使用 `0.75 s` 首次按键超时；
- 空格或 `x` 不等待超时，立即发布零速度；
- 终端控制按单键设计，后收到的运动键会替换前一个方向；
- 节点必须拥有 TTY，放在普通 launch 子进程里通常无法接收键盘输入；
- 参数 `cmd_vel_topic` 默认写成相对名 `cmd_vel`，在根命名空间中解析为 `/cmd_vel`。

### 5.2 自定义 `swerve_controller` 节点

来源：`sevenova_swerve_controller/sevenova_swerve_controller/swerve_controller.py`

它是整条链路的核心协调节点，负责：

- 订阅 `/cmd_vel`；
- 订阅 `/joint_states`；
- 根据底盘尺寸完成逆运动学；
- 生成四个舵向角和四个轮速命令；
- 根据反馈完成正运动学；
- 积分计算底盘位姿；
- 发布 `/odom` 和 `odom -> base_footprint` TF。

它以 50 Hz 运行控制定时器。收到与上一条不同的 `/cmd_vel` 后，会创建线性速度过渡过程。非零运动命令默认使用 `motion_transition_duration = 1.0 s`；零速度命令使用更短的 `stop_transition_duration = 0.10 s`。相同的 `/cmd_vel` 会被忽略，不会反复重建轨迹。

例如从静止第一次按 `w`：

```text
目标 vx = 0.35 m/s
过渡时间 = 1.0 s
50 Hz 下逐步生成约 50 组舵角/轮速目标
```

1 秒后，自定义节点停止发送这段轨迹的新点，但 ros2_control 控制器会保持最后一个目标值。松开键盘后，键盘节点会发送零速度；控制器再用约 `0.10 s` 将驱动目标降为零。若键盘节点异常退出而未发出零速度，当前系统仍缺少独立 watchdog，底盘可能继续保持最后一个目标。

### 5.3 `controller_manager`

来源配置：`sevenova_description/config/sevenova.yaml`

进程由 `controller_manager/ros2_control_node` 提供，当前更新频率是 250 Hz。它负责：

- 加载硬件插件；
- 导出硬件 command/state interface；
- 加载、激活、停用 ros2_control 控制器；
- 在每个控制周期执行硬件 `read()`、控制器 `update()` 和硬件 `write()`。

这里的 250 Hz 是 ros2_control 执行周期，不等于键盘的 20 Hz，也不等于上层舵轮解算的 50 Hz。

### 5.4 `drive_module_steering_angle_controller`

插件类型：

```text
position_controllers/JointGroupPositionController
```

输入话题：

```text
/drive_module_steering_angle_controller/commands
类型：std_msgs/msg/Float64MultiArray
单位：rad
```

它按固定顺序控制四个舵向关节的 `position` command interface：

| 数组下标 | 模块 | 关节 |
| --- | --- | --- |
| 0 | 左前 LF | `joint_chassis_to_steering_left_front` |
| 1 | 左后 LR | `joint_chassis_to_steering_left_rear` |
| 2 | 右后 RR | `joint_chassis_to_steering_right_rear` |
| 3 | 右前 RF | `joint_chassis_to_steering_right_front` |

该插件做的是“把目标位置写入四个关节接口”。当前没有在 ROS 层实现舵向电机的 PID。假硬件会直接反映目标位置；实车时通常由驱动器内部位置环或硬件插件配合底层位置环完成跟踪。

### 5.5 `drive_module_velocity_controller`

插件类型：

```text
velocity_controllers/JointGroupVelocityController
```

输入话题：

```text
/drive_module_velocity_controller/commands
类型：std_msgs/msg/Float64MultiArray
单位：rad/s
```

它按相同模块顺序控制四个车轮关节的 `velocity` command interface：

| 数组下标 | 模块 | 关节 |
| --- | --- | --- |
| 0 | 左前 LF | `joint_steering_to_wheel_left_front` |
| 1 | 左后 LR | `joint_steering_to_wheel_left_rear` |
| 2 | 右后 RR | `joint_steering_to_wheel_right_rear` |
| 3 | 右前 RF | `joint_steering_to_wheel_right_front` |

运动学先得到轮缘线速度 `v`，然后用轮半径 `r = 0.04 m` 转换：

```text
车轮关节角速度 = v / r
```

例如轮缘速度为 `0.8 m/s` 时，发送给速度控制器的是：

```text
0.8 / 0.04 = 20 rad/s，约 191 rpm
```

实车驱动若使用 rpm，硬件插件还要结合减速比完成 `rad/s -> motor rpm` 转换。

### 5.6 `joint_state_broadcaster`

插件类型：

```text
joint_state_broadcaster/JointStateBroadcaster
```

它不接收运动命令。它读取硬件导出的关节状态接口，主要发布：

```text
/joint_states (sensor_msgs/msg/JointState)
```

消息中包含关节名、位置和速度。两个下游会使用它：

- `robot_state_publisher` 根据各关节位置发布车身内部 TF；
- `swerve_controller` 根据舵角和轮速估计整车速度与里程计。

### 5.7 `mock_components/GenericSystem` 假硬件

配置位置：`sevenova_description/urdf/base.xacro` 的 `<ros2_control>` 段。

当前非 Gazebo 启动且 `use_fake_hardware=true` 时加载：

```xml
<plugin>mock_components/GenericSystem</plugin>
```

每个舵轮模块导出：

| 关节类型 | command interface | state interface |
| --- | --- | --- |
| 舵向关节 | `position` | `position`, `velocity`, `acceleration` |
| 驱动轮关节 | `velocity` | `position`, `velocity`, `acceleration` |

假硬件的作用是让命令和状态在软件中闭环，便于验证控制器、TF 和 RViz。它没有总线通信、驱动器使能、电流控制或编码器读取。

`use_fake_hardware=false` 对应的 `<hardware>` 当前是空的，所以现在不能直接切到真实底盘。

### 5.8 `robot_state_publisher`

它不是运动控制器。它读取 `/robot_description` 和 `/joint_states`，发布从 `base_footprint` 到底盘、舵架、车轮和传感器的 TF。

整车在世界中的位置不是它算的，而是 `swerve_controller` 发布的 `odom -> base_footprint` 决定的。

### 5.9 RViz2

配置：`sevenova_viz/rviz/swerve.rviz`

关键配置：

- Fixed Frame：`odom`；
- RobotModel：显示 URDF 模型；
- TF：显示坐标树；
- Odometry：订阅 `/odom`，保留轨迹箭头。

Fixed Frame 使用 `odom` 后，网格固定在里程计坐标系中，机器人随 `odom -> base_footprint` 变换在网格上移动。如果 Fixed Frame 改为 `base_footprint`，相机会跟随车体，视觉上更像网格在移动，不利于观察整车轨迹。

## 6. 四舵轮运动学

四个模块相对 `base_footprint` 原点的位置由 `sevenova_swerve_controller/config/swerve.yaml` 给出：

| 模块 | `x_i` m | `y_i` m |
| --- | ---: | ---: |
| 左前 LF | 0.125 | 0.150 |
| 左后 LR | -0.125 | 0.150 |
| 右后 RR | -0.125 | -0.150 |
| 右前 RF | 0.125 | -0.150 |

对第 `i` 个模块，输入车体速度 `(vx, vy, wz)` 后，轮接地点目标速度为：

```text
v_i_x = vx - wz * y_i
v_i_y = vy + wz * x_i

轮缘线速度 s_i = sqrt(v_i_x^2 + v_i_y^2)
舵向角 alpha_i = atan2(v_i_y, v_i_x) 的等价计算
```

代码实际使用矩阵实现相同关系，并对超出最大轮速的四轮目标做统一比例缩放，保持运动方向不变。

一个轮子面对目标方向并正转，与转向相差 180 度再反转，产生的地面速度相同：

```text
(alpha, +speed) 等价于 (alpha + pi, -speed)
```

控制器会比较当前舵角和轮速，从这两个候选状态中选择变化较小的一个。接手同事因此可能观察到“目标是前进，但某个轮子方向看似反着、轮速为负”，这不一定是错误，而可能是减少舵向旋转的优化结果。

典型动作：

| `/cmd_vel` | 理论轮组状态 |
| --- | --- |
| `vx > 0` | 四轮朝车头方向，四轮同速前进 |
| `vx < 0` | 四轮朝车头并反转，或舵角翻转后正转 |
| `vy > 0` | 四轮约为 `+pi/2`，向左横移 |
| `vy < 0` | 四轮约为 `-pi/2`，向右横移 |
| `wz > 0` | 四轮切向排列，整车逆时针原地旋转 |
| `vx, vy, wz` 同时非零 | 平移速度与旋转速度叠加，各轮角度和速度不同 |

## 7. 反馈、里程计和 TF

反馈链路不是直接对 `/cmd_vel` 积分，而是先读取 `/joint_states`：

1. 读取每个舵向关节的位置，单位 rad。
2. 读取每个驱动轮关节的角速度，单位 rad/s。
3. 使用 `轮缘速度 = 轮角速度 * 轮半径` 转为 m/s。
4. 结合每个轮子的舵角，将标量轮速分解为车体坐标下的 x/y 速度。
5. 使用逆运动学矩阵的伪逆，最小二乘求出整车 `vx`、`vy`、`wz`。
6. 对速度做梯形积分，得到 `odom` 中的 x、y 和 yaw。
7. 发布 `/odom`，同时发布 `odom -> base_footprint` TF。

当前假硬件把命令表现为关节反馈，因此这条里程计链路看起来很理想。实车后它会变成轮编码器里程计，会受到轮胎打滑、舵角零偏、轮径误差和机械间隙影响。

当前 TF 主链为：

```text
odom
  `-- base_footprint                 swerve_controller 发布
       `-- base_link                 固定关节
            `-- chassis_link         固定关节
                 |-- 四个 steering link
                 |    `-- 四个 wheel link
                 |-- IMU link
                 `-- 可选 lidar link
```

目前没有 `map -> odom`。以后运行 SLAM 或定位时，推荐完整关系为：

```text
map -> odom -> base_footprint -> base_link -> 各车身 link
```

- `odom` 连续、短时间平滑，但轮式里程计会长期漂移；
- `map` 是全局定位坐标，可由 SLAM/定位系统修正漂移，因此可能发生小幅跳变；
- 定位系统发布 `map -> odom`，底盘里程计继续发布 `odom -> base_footprint`。

## 8. 频率和单位总表

| 数据/组件 | 当前频率 | 关键单位 |
| --- | ---: | --- |
| `keyboard_teleop` | 20 Hz | `vx`,`vy`: m/s；`wz`: rad/s |
| `swerve_controller` | 50 Hz | 舵角 rad；轮缘速度 m/s；输出轮角速度 rad/s |
| `controller_manager` | 250 Hz | 按 command/state interface 定义 |
| 舵向控制命令 | 上层轨迹期间 50 Hz | rad |
| 驱动轮控制命令 | 上层轨迹期间 50 Hz | rad/s |
| `/joint_states` | 由 broadcaster/controller manager 决定 | position rad；velocity rad/s |
| `/odom` | 50 Hz 定时器内发布 | 位置 m；线速度 m/s；角速度 rad/s |

不要混淆：

- 车体速度是 m/s；
- 轮缘线速度是 m/s；
- 车轮关节速度是 rad/s；
- 电机驱动器可能要求 rpm；
- 舵向角是 rad，不是 degree。

## 9. 配置文件对应关系

| 文件 | 主要职责 | 常改内容 |
| --- | --- | --- |
| `sevenova_bringup/launch/swerve_rviz.launch.py` | 统一启动入口 | RViz、雷达、teleop 开关 |
| `sevenova_bringup/sevenova_bringup/keyboard_teleop.py` | 键盘速度源 | 按键、固定速度、松键超时、发布频率 |
| `sevenova_swerve_controller/config/swerve.yaml` | 舵轮上层参数 | 轮半径、模块位置、关节名、控制器名 |
| `sevenova_swerve_controller/.../control_model.py` | 正/逆运动学 | 运动学公式、轮速归一化 |
| `sevenova_swerve_controller/.../steering_controller.py` | 状态规划 | 舵角翻转选择、运动状态估计 |
| `sevenova_swerve_controller/.../swerve_controller.py` | ROS 接口和控制循环 | 订阅、发布、单位转换、odom/TF |
| `sevenova_description/config/sevenova.yaml` | ros2_control 控制器配置 | 控制器类型、关节顺序、250 Hz 更新率 |
| `sevenova_description/urdf/macros.xacro` | 关节和接口定义 | 轴向、command/state interface、接口限值 |
| `sevenova_description/urdf/base.xacro` | 整车模型和硬件插件 | 尺寸、轮径、假/真硬件插件 |
| `sevenova_viz/rviz/swerve.rviz` | RViz 布局 | Fixed Frame、显示项、相机视角 |

四处关节/模块顺序必须始终一致：

```text
left_front -> left_rear -> right_rear -> right_front
```

涉及位置包括：swerve 参数、运动学模块列表、两个 ros2_control 控制器的 joints 数组以及两个命令数组。改名或重排时必须一起核对。

另一个容易遗漏的点是：

- `drive_motor_maximum_velocity` 在当前运动学中实际与轮缘线速度比较，语义接近 m/s；
- URDF 中驱动轮 `velocity` command interface 的限制是 rad/s；
- 两者不是同一个量，修改参数时必须通过轮半径换算。

## 10. 标准启动步骤

第一次运行或源码修改后，在终端 1 执行：

```bash
cd ~/zinger_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  sevenova_description \
  sevenova_swerve_controller \
  sevenova_viz \
  sevenova_bringup
source install/setup.bash
ros2 launch sevenova_bringup swerve_rviz.launch.py
```

在独立的终端 2 启动键盘：

```bash
cd ~/zinger_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run sevenova_bringup keyboard_teleop
```

先点击终端 2，使它获得键盘焦点，再使用 `w/s/a/d/q/e`，按空格停车。

## 11. 启动后的验收清单

### 11.1 控制器必须是 active

```bash
ros2 control list_controllers
```

应看到：

```text
joint_state_broadcaster                     active
drive_module_steering_angle_controller      active
drive_module_velocity_controller            active
```

### 11.2 硬件接口必须存在并被 claim

```bash
ros2 control list_hardware_interfaces
ros2 control list_controllers --verbose
```

舵向控制器应占用四个 `.../position` command interface，速度控制器应占用四个 `.../velocity` command interface。

### 11.3 `/cmd_vel` 必须一发一收

```bash
ros2 topic info /cmd_vel
```

键盘和主启动都运行时，期望至少为：

```text
Publisher count: 1
Subscription count: 1
```

发布者通常是 `/keyboard_teleop`，订阅者通常是 `/swerve_controller`。

### 11.4 检查两组关节命令

分别开终端观察：

```bash
ros2 topic echo /drive_module_steering_angle_controller/commands
ros2 topic echo /drive_module_velocity_controller/commands
```

按键后每条消息都应有四个数，顺序必须是 LF、LR、RR、RF。任何 `nan` 或 `inf` 都是不允许的。

### 11.5 检查反馈和整车位姿

```bash
ros2 topic echo /joint_states
ros2 topic echo /odom
ros2 run tf2_ros tf2_echo odom base_footprint
```

运动时应看到关节速度、odom 位姿以及 TF 持续更新。

## 12. 常见故障定位

### `/cmd_vel` 的 Subscription count 是 0

说明没有活着的节点订阅 `/cmd_vel`。优先检查：

```bash
ros2 node list
ros2 node info /swerve_controller
```

常见原因：

- `swerve_controller` 尚未启动；
- 节点因异常退出；
- 当前终端没有 source 正确的工作空间；
- 参数把 `twist_topic` 改成了其他话题；
- 同时残留了旧进程，看到的发布者不是本次启动的节点。

### RViz 出现 `TF_NAN_INPUT` 或无效四元数

说明某个关节状态或里程计计算产生了非有限值。检查：

```bash
ros2 topic echo /joint_states
ros2 topic echo /drive_module_steering_angle_controller/commands
ros2 topic echo /drive_module_velocity_controller/commands
```

源码已有有限值保护，但如果仍出现该错误，应确认运行的是最新构建版本，并检查是否有旧节点仍在发布 `/joint_states` 或 TF。

### 键盘终端能启动但按键无效

键盘节点要求交互式 TTY。不要依赖 `teleop:=true` 在统一 launch 的输出窗口里读键盘；使用独立终端执行 `ros2 run`，并确保焦点在该终端。

### `/cmd_vel` 有数据，但控制命令话题没有数据

检查 `/swerve_controller` 是否存在及是否打印异常。还要注意：连续收到完全相同的 `Twist` 时，上层会忽略重复命令；非零命令只在新的 1 秒轨迹期间发送新轨迹点，零速度命令使用约 0.10 秒的停车轨迹。

### 关节在动，但 RViz 中整车不移动

检查：

- RViz Fixed Frame 是否为 `odom`；
- `/odom` 是否在更新；
- 是否存在 `odom -> base_footprint`；
- RobotModel 是否订阅 `/robot_description`；
- TF 中是否同时存在多个节点发布同一变换。

### RViz 中车轮没有明显自转

整车位移主要由 `/odom` 和 TF 表现。假硬件是否将速度命令积分成车轮 position 取决于假硬件行为；即使车轮模型没有明显滚动，只要 velocity 反馈和 odom 正常，底盘仍会在 RViz 中移动。

## 13. 真实电驱如何接入

建议新增一个 C++ 包，例如 `sevenova_hardware`，实现：

```text
hardware_interface::SystemInterface
```

它需要保持现有 ros2_control 接口契约：

```text
四个舵向关节：
  command: position [rad]
  state:   position [rad], velocity [rad/s]

四个驱动轮关节：
  command: velocity [rad/s]
  state:   position [rad], velocity [rad/s]
```

典型硬件周期：

```text
read():
  从驱动器/MCU读取舵向编码器角度和轮电机速度
  转为 ROS 关节单位 rad、rad/s
  更新八个关节的 state interface

write():
  读取四个舵向 position command
  读取四个驱动轮 velocity command
  应用零偏、正负号、减速比和限幅
  通过 CAN/串口等发送给驱动器
```

完成插件后，把 `base.xacro` 中 `use_fake_hardware=false` 的空 `<hardware>` 改为实际 plugin，并提供总线、ID、减速比、轮径和零偏参数。只要接口名称和单位不变，上面的两个 ros2_control 控制器以及 `swerve_controller` 可以继续使用。

## 14. 实车前必须补齐的项目

以下项目不是优化项，而是实车运行前的最低要求：

- `/cmd_vel` 超时自动发送零轮速；
- 独立于 ROS 软件的物理急停；
- 驱动器使能/失能状态机；
- CAN/串口断线和电机故障码处理；
- 舵向绝对零点标定及上电对齐；
- 每个电机的方向符号检查；
- 电机减速比、轮半径和最大 rpm 校验；
- 舵向角、舵向速度、轮速、电流和加速度限制；
- 先转向到位再加大轮速，避免轮胎横向冲击；
- 编码器值非有限、跳变或超范围时立即停车；
- IMU/轮速融合与 odom 协方差设置；
- 架空轮组进行单轮测试，再逐步进行低速落地测试。

当前键盘节点退出时会尝试发布一次零速度，但这不能替代硬件 watchdog。若进程崩溃、DDS 断开或计算机掉电，最后一条速度目标可能仍被控制器或驱动器保持。

## 15. 当前已知技术边界

- 自定义 `swerve_controller` 不是 ros2_control controller plugin，而是普通 ROS 2 Python 节点。
- 非零命令的过渡时间默认固定为 1 秒，停车过渡默认 0.10 秒，尚未根据真实电机加速度能力动态计算。
- 配置中的 steering/drive acceleration 参数目前没有完整约束实际轨迹。
- `/cmd_vel` 没有时间戳，`swerve_controller` 本身也没有独立的命令超时停车 watchdog。
- 里程计只使用舵角和轮速，没有融合 IMU，也没有设置有效协方差。
- 假硬件没有模拟轮胎打滑、电机延迟、摩擦、负载和通信故障。
- 参数名 `cycle_fequency` 在源码和配置中存在拼写错误；两边当前一致，修改名称时要同步处理兼容性。
- 当前控制适合软件链路验证，不应直接按现有安全级别驱动有人接近的实车。

## 16. 推荐接手顺序

新同事建议按下面顺序熟悉项目，每一步都先通过验收再进入下一步：

1. 只启动 RViz 链路，确认三个 ros2_control 控制器均为 active。
2. 手动观察 `/cmd_vel`，理解 `vx`、`vy`、`wz` 的符号。
3. 观察两组 `/commands`，对应四个模块的舵角与轮速。
4. 观察 `/joint_states`，理解 command 和 feedback 的区别。
5. 观察 `/odom` 与 `odom -> base_footprint`，确认正运动学和位姿积分。
6. 阅读 `control_model.py`，用前进、横移、原地旋转三个输入手算一组结果。
7. 确认真实电机、驱动器、总线、编码器和减速比后，再设计 `sevenova_hardware`。
8. 加入 watchdog、急停和限幅后，进行单模块台架测试。
9. 四模块架空联调，最后才进行低速落地测试。
