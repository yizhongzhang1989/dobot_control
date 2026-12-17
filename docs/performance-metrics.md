# M1 Pro 单段性能报告

`dobot_control.performance_metrics` 是纯离线分析模块。它不连接网络，也不发出运动。模块依赖 Python 标准库和 NumPy；报告可离线打开，不需要额外服务。

## 从 Dashboard 和 ROS 2 查看同一动作

硬件控制器在一次性目标发出后，从 30004 接收线程统计本动作的四轴速度，直到收到应答并确认
到位。网页「诊断调试 → 上次动作」及 ROS 2 的 `last_motion.measured_speeds` 读取相同记录；
已知动作编号时，用 `RosRobotClient.motion(motion_id)` 查询对应记录，避免误用下一个动作的数据。
先核对控制器实例、动作 ID 和终态 `succeeded`。取消、失败或没有样本时不能以零代替。

- `peak_si` 是 QDActual 绝对峰值，`robust_peak_si` 是三点中值、四个设备间隔的速度差分绝对峰值。
  按 J1、J2、J3、J4 排列，单位 rad/s、rad/s、m/s、rad/s；网页换算为 °/s 和 mm/s。
- `samples` 仅计时间推进的原始帧；`repeated`、`max_gap_ms` 和 `elapsed_ms` 随段保存。
  采样跨度包含静止确认，不是实际运动时长。重复或间隔不规则时应查看独立采集记录。
- `speed_j`、`acc_j` 是指令百分比，`override_seen` 表示采样期间观察到相同的倍率组合。
  未捕获不能推断固件接受或忽略了倍率。闭环达到目标也不证明达到了额定速度。

该在线统计仅保留七帧滚动窗口，不做文件 I/O，不替代下述有静止基线、运动质量检查及独立
原始采样的性能验收。网页最近十秒的趋势为降采样数据，不能用来替代 30004 峰值。

## 输入和调用

每条记录对应 30004 的一份独立解码反馈，加一个接收完整帧时的本机 `monotonic_s`。必须包含设备 `timestamp_ms`、`robot_mode`、四个关节的 `positions`、`velocities`、`target_positions` 和原始 `native_xyzr`。关节按 J1、J2、J3、J4 排序，均用 SI（rad、rad、m、rad），原始 TCP 用 mm、mm、mm、度。工作坐标、型号、状态和反馈代次由记录中的相应字段校验。保留原始采样，不通过浏览器刷新频率、ROS 转发频率或命令时长估计峰值。

每段只分析一次单向移动。采样应包含运动前后各至少 150 ms 的使能且空闲窗口，不包含使能、失能或第二段动作。往返分别记录。给定的目标必须是该段**请求**的目标，可传目标轴 SI 位置或完整四轴 SI 位置；不能用实测终点替代。

```python
from dobot_control.performance_metrics import analyze, write_report, write_summary

# frames 和 goal_si 来自同一个已完成的采集段。axis 取 1、2、3、4。
metrics = analyze(frames, axis=3, target=goal_si, label="J3 上升")
write_report("local_run/segment_01", frames, metrics)
# 下面的元数据须使用采集端实际记录；不可省略或以产品规格冒充。
metrics.update(mode=backend, run_index=1, name="J3 上升", speed_j=speed_ratio,
               acc_j=acc_ratio, report_path="segment_01/report.html")
write_summary("local_run", [metrics])
```

`write_report` 生成 `feedback.csv`（含原始时间和所有原始采样值，包括精确重复帧）和 `report.html`。HTML 展示固件关节目标和实测反馈、关节原始速度与位置差分、TCP 平移速度。传入不一致的样本和统计值会被拒绝。两类报告都不覆盖已有文件。

`write_summary` 接收附加 `mode`（hardware/sim）、`run_index`、`name`、SpeedJ/AccJ 百分数和相对明细路径的结果列表，生成 `summary.html`、`summary.csv` 和 `summary.json`。JSON 的 `axes` 按模式和关节分组，`segments` 保留输入的全部明细。总览可以按模式、关节和采样检查结果筛选，并按行打开明细。每组仅使用通过检查的记录，独立统计观测到的最大行程、原始峰速和稳健峰速；没有可接受数据的组显示空值。速度占比按该轴相对 `model.LIMITS` 的[产品规格参考值](research.md)计算，并非下发的速度比例。不能由此推断设备控制器当前配置的绝对速度。

## 指标解释

- J1、J2、J4 的主字段用度和度/秒，J3 用毫米和毫米/秒。`si` 内保留四轴 SI 值。
- `start` 和 `end` 为首、末 100 ms 的位置中位数，`travel=end-start` 有方向，`distance` 为去除静态噪声带后累积的路程，`goal_error=end-target` 为有符号终点偏差。目标位置和实测位置分开核对。
- `duration_s` 根据实际位置离开起点、进入终点噪声带的时刻估计，两端各计入边界采样。噪声带取首末窗口峰峰噪声的两倍和该轴到位容差的 2% 中的较大值。`running_duration_s` 独立统计固件模式 7 的时间，包含轨迹准备和收尾，不代替位置测量。`capture_duration_s` 还包含前后的空闲时间。
- `peak_velocity` 是 **QDActual 原始绝对峰值**，静止时也可能有量化噪声。`qd_median_peak_velocity` 对它取三点中值后再求峰。`position_peak_velocity` 为相邻实际位置差分的绝对峰值。`robust_peak_velocity` 为位置经三点中值过滤、再跨四个设备时间间隔差分的绝对峰值；标称 8 ms 采样时约为 32 ms 窗口。所有差分都按真实设备时间戳计算。
- `tcp_peak_mm_s` 和 `tcp_robust_peak_mm_s` 依据实测位置 XYZ 的单间隔差分和四间隔稳健差分取欧氏范数，单位 mm/s。R 旋转不纳入平移；这也不是偏置工具末端的独立外测速度。
- `quality` 记录采样率、设备最大间隔、接收端最大间隔、双时钟相对波动、去重数量和异常原因。非有限值、报警、暂停、失能、型号/代次改变、同戳不同值、时间倒退或超过 120 ms 的断流等拒绝统计。持续到达的重复帧单独计时，超过 500 ms 才报冻结。短重复不增加独立样本数，测速数据质量仍标记待复核，不触发运动故障。
- 采样稀疏或明显抖动、静态窗口不足、未到目标、折返、超出指令范围、速度来源相互矛盾、TCP 与关节正解明显不一致等会让 `quality.accepted=false`。报告保留指标，不能纳入跨段排名。采样通过不代表通过物理安全、工艺、定位精度或极限性能验收。短促峰值可能落在两个采样点之间，稳健差分也会低估短峰；原始高单点同样不足以证明持续峰速。

## 独立 J3 分级试验

本次试验只在初始位置正上方做垂直往返，不改变 Dashboard 的常规调试限制。实际试验和报告生成分离。
启动前确认升降区上下方和线缆余量、负载和偏心、急停可用、警戒区无人进入，且没有其他可写实例。
固件填零的负载值只表示配置，不是独立称量。每档需在固定基座、固定腕角和相同机械安装下单独复核。
任何反馈冻结、运动结果未知、采样检查不通过或未确认停机都要中止后续档位。

| 档位 | 上升距离 mm | SpeedJ / AccJ | 返回 SpeedJ / AccJ |
|---:|---:|---:|---:|
| 1 | 4 | 1 / 1 | 1 / 1 |
| 2 | 10 | 3 / 2 | 3 / 2 |
| 3 | 25 | 5 / 3 | 5 / 3 |
| 4 | 40 | 10 / 5 | 5 / 3 |
| 5 | 60 | 15 / 6 | 5 / 3 |
| 6 | 80 | 20 / 8 | 5 / 3 |

从模块目录、已加载 ROS 和 Python 依赖的终端执行。下面第一条只读，第二条仅从目录生成汇总：

```bash
python -m dobot_control.benchmark --directory LOCAL_SERIES --stage 1
python -m dobot_control.benchmark --directory LOCAL_SERIES --summary
```

实际执行要求独立本机 DDS 域、显式 `--execute` 和通过现场核实的 `--expected-joints` 四个值
（度、度、毫米、度）。起点和上端点须在 75–210 mm 之间。每次只启动一个独立的无网页
ros2_control 实例。每档只批准两条离散指令：上升到冻结的端点，再经实际到位和采样检查后
返回起点。没有任意速度、任意目标或循环加速入口。后续档位会核对上一档 30 分钟内的停止、
失能、实测位置与数据质量记录。原则上任何错误均须现场复核，程序不自动续跑或强制回撤。

检查每帧实测和目标轨迹、其他轴、模式、固件倍率、负载、采样延迟及软件监测速度。
上升段与返回段分别记录。命令回显确认不代替实际运动；固件可能仅在 1 帧左右显示本段倍率，
随后恢复空闲显示。报告单独列出是否观察到该瞬时字段，未捕获不能推断固件未执行。
指令比例不等于额定速度百分比，速度用原始反馈求得。
软件检查不能代替独立硬件限速、停车距离测量或现场防护。
