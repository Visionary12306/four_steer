# Sevenova EtherCAT 调试与安全边界

本文档用于八轴 ZeroErr eRob 舵轮底盘的 IgH EtherCAT 主站调试。它不是功能安全认证文件。

## 1. 固定配置

| 项目 | 值 |
| --- | --- |
| 专用网卡 | Intel I210，项目逻辑名 `sevenova_ecat0` |
| IgH 设备模块 | 原生 `ec_igb`，`DEVICE_MODULES="igb"` |
| 主站周期 | 250 Hz，4,000,000 ns |
| DC | Sync0 4,000,000 ns，AssignActivate `0x0300` |
| Vendor ID | `0x5A65726F` |
| Product Code | `0x00029252` |
| Revision | `0x00000001` |
| RxPDO | 固定映射 `0x1605`，16 bytes/axis |
| TxPDO | 固定映射 `0x1A06`，16 bytes/axis |
| 负载端编码器 | 524288 counts/rev |

从站逻辑位置固定如下。网线或拓扑变化后必须重新核对，不能通过电机名称猜位置。

| Position | 逻辑轴 | CiA 402 模式 |
| ---: | --- | --- |
| 0 | `left_front_turn` | CSP 8 |
| 1 | `left_front_drive` | CSV 9 |
| 2 | `right_front_turn` | CSP 8 |
| 3 | `right_front_drive` | CSV 9 |
| 4 | `left_rear_turn` | CSP 8 |
| 5 | `left_rear_drive` | CSV 9 |
| 6 | `right_rear_turn` | CSP 8 |
| 7 | `right_rear_drive` | CSV 9 |

ROS 关节名称保持原 URDF 命名，由 `slave_position` 参数完成映射。

## 2. 软件联锁

实机插件默认使用以下不会运动的值：

```text
allow_motion=false
calibration_verified=false
maximum_torque_per_mille=0
brake_release_delay_ms=0
brake_engage_delay_ms=0
```

此外，Xacro 中八个轴各自的 `calibrated` 当前全部为 `false`，方向临时值为 `1`、零偏临时值为 `0`。这些只是禁止误使能的占位值，不是实机标定结果。

仅将 `allow_motion` 改成 `true` 不会解除联锁。只有同时满足以下条件，插件才允许进入 Operation Enabled：

- 全局 `calibration_verified=true`；
- 八个轴各自都显式设置 `calibrated=true`；
- 八个轴的 `direction` 和 `zero_offset_counts` 均由现场逐轴验证；
- `maximum_torque_per_mille` 在现场确认且位于 `1..1000`；
- 抱闸释放和闭合延时均由现场确认，非零且不超过 `10000 ms`。

舵向软件范围为 `[-pi, +pi] rad`，最大速度 `pi/6 rad/s`。驱动轮最大速度为 `25 RPM = 2.617994 rad/s`。实际命令还会在硬件插件中再次限幅。

上层和 ros2_control 还提供以下软件停车边界：

- `swerve_controller` 以 50 Hz 连续发布四轮目标；
- `/cmd_vel` 连续 `0.50 s` 未刷新时生成停车轨迹；
- `/joint_states` 缺项、非有限或超过 `0.10 s` 未刷新时，四轮速度立即置零；
- 任一舵角与目标相差超过 `5 deg` 时，四轮速度保持为零；
- 定时轮速控制器在四轮命令缺失、维数错误、含非有限值或超过 `0.20 s` 未刷新时，直接把四个 velocity interface 写零；
- 上层和硬件层都限制驱动加速度，硬件层同时限制舵向加速度并检查编码器超速、越界和跳变。

这些软件措施只覆盖主机和通信仍能执行控制循环的场景，不能替代 STO、安全继电器或独立抱闸供电回路。

## 3. 抱闸顺序

`0x4602:00` 是 32 位 UDINT、SDO-only 对象：

```text
0 = 抱闸闭合
1 = 抱闸释放
```

插件只在 Disable Voltage 状态下发起该对象的异步 SDO。启动时先显式写 `1`，等待已确认的机械释放延时，再执行 CiA 402 使能。正常停机时先将所有可达轴置为 Disable Voltage，再显式写 `0` 并等待闭合延时。

不使用尚未确认的 `0x60FE` 抱闸 bit，也不自动发送 Fault Reset。

## 4. Watchdog 与物理断线

代码在 SM2 输出 SyncManager 上设置 `EC_WD_ENABLE`，但不调用 `ecrt_slave_config_watchdog()`，因此不会擅自改写 ESC `0x0400` divider 或 `0x0420` process-data watchdog interval。

通信存在时，WC、链路、从站数量、CiA 402 状态或错误码异常会锁存全局故障。插件给仍可达的所有轴发送零目标和 Disable Voltage，不自动恢复。

物理断线后主站不能可靠发送 `0x4602=0`。因此 EtherCAT watchdog 只是待验证的驱动本地失联保护候选，不是已验证的抱闸安全功能。底盘必须由独立 STO、安全继电器或直接受控的抱闸供电回路兜底。

## 5. 断线测试记录

测试必须经现场授权，并完成机械支撑、抬轮或运动范围限制。测试前读取并归档：

```bash
sudo ethercat reg_read -p <position> 0x0400 2
sudo ethercat reg_read -p <position> 0x0420 2
sudo ethercat reg_read -p <position> 0x0440 2
```

具体 IgH CLI 参数以安装版本帮助为准，不允许执行对应的 `reg_write`。测试记录至少包括：

- 断线时间和主站最后一个有效 PDO 时间；
- WC、link、AL State、`0x6041`、`0x603F`；
- watchdog 实际触发延迟；
- 恢复通信后读取的 AL Status `0x0130`、AL Status Code `0x0134` 和 Watchdog Status `0x0440`；
- `0x4602` 或厂家诊断状态；
- 抱闸线圈电压/电流、机械闭合状态；
- 每个轴保持、受控停止或自由运动的实际结果。

断线期间无法通过已断开的 EtherCAT 链路继续读取从站对象，线圈和机械状态必须使用独立采集设备记录。

## 6. 当前主机阻塞项与现场输入

当前开发主机尚未具备实机后端条件：

```text
ecrt.h             缺失
libethercat        缺失
/dev/EtherCAT*     缺失
/etc/ethercat.conf 缺失
```

因此当前构建使用 `unavailable_master.cpp`，只能验证状态机、配置和假硬件链路，不能连接或激活 IgH 主站。安装 IgH 或编写 `/etc/ethercat.conf` 前必须先取得现场 I210 专用口的准确 MAC 地址，不能猜测网卡或复用正在承载普通网络的接口。

解除实机运动阻塞还需要现场提交并归档：

- I210 专用 EtherCAT 口的 MAC 地址和 `ec_igb` 绑定结果；
- 八个逻辑轴逐轴确认的方向符号和零位 count；
- 经机械与电气评审的最大转矩；
- 八轴抱闸释放/闭合实测延时；
- ESC watchdog、物理断线后的轴行为和抱闸状态记录；
- 独立 STO、急停、安全继电器或抱闸供电安全链的验证记录。

在这些数据缺失时，必须保持 `allow_motion=false` 和全部 `calibrated=false`。即使软件构建及假硬件测试全部通过，也不代表允许实机运动。
