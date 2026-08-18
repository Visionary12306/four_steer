# Sevenova EtherCAT 调试与安全边界

本文档用于八轴 ZeroErr eRob 舵轮底盘的 IgH EtherCAT 主站调试。它不是功能安全认证文件。

## 1. 固定配置

| 项目 | 值 |
| --- | --- |
| 专用网卡 | Intel I210，项目逻辑名 `sevenova_ecat0` |
| IgH 设备模块 | 原生 `ec_igb`，`DEVICE_MODULES="igb"` |
| 主站周期 | 50 Hz，20,000,000 ns |
| DC | Sync0 20,000,000 ns，AssignActivate `0x0300`，参考从站位置 0 |
| Vendor ID | `0x5A65726F` |
| Product Code | `0x00029252` |
| Revision | `0x00000001` |
| RxPDO | 固定映射 `0x1605`，10 bytes/axis |
| TxPDO | 固定映射 `0x1A06`，10 bytes/axis |
| 负载端编码器 | 524288 counts/rev |

ZeroErr 驱动在重新上电后会把 SM2/SM3 的当前分配恢复为
`0x1600/0x1A00`。硬件插件不能依赖断电前的 RAM 状态：每次冷启动都会先通过
只读 SDO 完整核对固定对象 `0x1605/0x1A06` 的映射内容，再显式重新设置 PDO
分配。当前分配为默认值不表示接错线或驱动型号错误。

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

当前将 `dc_reference_slave_position=0` 显式传给 IgH。位置 3 的 A/B 实验在 300 组
样本中出现 100% 全局超限，位置 0 到位置 2 的平均绝对差值约为 0.85 s，因此已经
否决并恢复位置 0。当前按调试要求将运动联锁阈值设为 `20000000 ns`，等于完整的
50 Hz 控制周期；该数值只是放宽软件门限，不代表 DC 性能改善，也不能代替最终
I210 + `ec_igb` 验收。

## 2. 软件联锁

实机插件默认使用以下不会运动的值：

```text
allow_motion=false
calibration_verified=false
maximum_torque_per_mille=0
brake_release_delay_ms=0
brake_engage_delay_ms=0
```

此外，Xacro 中八个轴各自的 `calibrated` 当前全部为 `false`。四个转向轴按已确认的单圈固定装配基准设置 `zero_offset_counts=262144`，驱动轴零偏为 0；方向当前均为 `1`。保持 `calibrated=false`，直到 RT、DC、失联行为和逐轴运动验收全部完成。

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
- 硬件激活时命令接口初始化为非有限保持值，硬件层会令转向轴保持反馈位置、驱动轴保持零速。但 2026-08-18 使用完整控制器链进行只使能测试时，四个转向反馈仍同向变化约 `0.07-0.09 rad`；在确认上层位置控制器的激活命令前，不得把硬件层初始化等同于整条控制链的位置保持保证。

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

50 Hz 配置把过程数据周期改为 20 ms。驱动器现有 watchdog 必须实测确认具有大于一个周期且足够的工程余量；在读取并验证 divider、interval 和实际断线响应前，不允许猜测或写入新的 watchdog 数值，也不允许据此解除运动联锁。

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

## 6. 当前笔记本验证结果与阻塞项

当前笔记本已安装 IgH/EtherLab 实机后端。此前通过 USB AX88179B 网卡使用 `ec_generic` 进行的 250 Hz 无运动测试得到：

- 8 个固定身份从站全部进入 OP；
- 5 秒抽样时 Domain 工作计数为 `24/24`，但硬件插件捕获过一次 `WC=0` 并正确锁存故障；
- DC 逐从站读数大量超过当时的 `10000 ns` 阈值，记录到的最大绝对值约为 `9.13 ms`；
- 8 个错误码均为 `0x0000`，状态字均为 `0x0250`；
- 8 个控制字均为 `0x0000`，`0x4602` 均为 0；
- 四个转向轴使用 `262144` 零偏后均在 `[-pi, +pi]` 范围；
- 正常关停能够再次完成闭闸请求并释放主站。

当前源码已按要求改为 50 Hz/20 ms；该配置尚未完成实机 PDO、DC、watchdog 或断线验证。上述历史结果只证明八轴无运动 PDO/SDO 基本通信可用，不构成新配置的验收。当前仍有以下硬阻塞：

- 已创建 `realtime` 组并配置 `rtprio 99`、`memlock unlimited`，FIFO priority 50 已成功启用；
- `5.15 PREEMPT_RT` 已启动，但无总线负载的 CPU15 30 分钟定核测试仍出现 `7330 us` 最大调度延迟；这不代表新的 20 ms 控制链已经通过带载验收；
- DC 曾超过原 `15000 ns` 联锁要求；当前门限虽放宽为 `20000000 ns`，配置 1
  原生驱动测试约 `13-14 ms` 的差值将落入门限，但这不构成 DC 性能验收；
- USB AX88179B + `ec_generic` 不是最终 I210 + 原生 `ec_igb` 实时链路；
- ESC watchdog 和物理断线后的轴/抱闸实际行为尚未完成独立测量。

实时权限至少应满足以下检查：

```bash
id
ulimit -r
ulimit -l
```

推荐建立专用 `realtime` 组，在 `/etc/security/limits.d/` 中只对该组设置 `rtprio 99` 和 `memlock unlimited`，将运行用户加入该组后完整注销并重新登录。重新登录后必须确认 `ulimit -r >= 50`，且启动日志不再出现 FIFO `Operation not permitted`，再进行不少于 30 分钟的 50 Hz 无运动压力测试和 DC 最大差值统计。

解除实机运动阻塞还需要提交并归档：

- 最终 I210 专用 EtherCAT 口的 MAC 地址和 `ec_igb` 绑定结果；
- 八个逻辑轴逐轴确认的方向符号和零位 count；
- 经机械与电气评审的最大转矩；
- 八轴抱闸释放/闭合实测延时；
- ESC watchdog、物理断线后的轴行为和抱闸状态记录；
- 独立 STO、急停、安全继电器或抱闸供电安全链的验证记录。

在这些数据缺失时，必须保持 `allow_motion=false` 和全部 `calibrated=false`。即使无运动实机通信测试通过，也不代表允许实机运动。
