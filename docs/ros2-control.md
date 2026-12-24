# M1 Pro 的 ros2_control 驱动

独立工作空间需先构建工具库的 `robot_python_hardware`、`robot_application_toolkit` 及其消息依赖，
并安装 Humble 的 `controller_manager`、`robot_state_publisher`、`joint_state_broadcaster`、
`joint_trajectory_controller`、`forward_command_controller` 和 `tf2_ros`。工位构建通过子模块清单选择
虚拟环境。显式指定 `python:=...` 时，解释器版本需与 ROS 内嵌 Python 的主、次版本一致。

```bash
ros2 launch dobot_control control.launch.py namespace:=/dobot backend:=sim dashboard_port:=8096
ros2 control list_controllers -c /dobot/controller_manager
ros2 topic echo /dobot/hardware/state --once
```

不指定网页端口时只启动控制服务。设备地址由 `host` 设置；硬件默认只读。
启动、导入模块、查询反馈和浏览页面都不会使能。应用在工具库 `Ros2ControlTransport` 上注册
ROS 服务、动作、参数和状态。网页和终端都是应用层的客户端，不直接访问机械臂。

只读真机实例使用工具库插件的 `passive_observer` 能力，需同时构建
`robot_python_hardware` 和本包。原控制端仍使能时，退出只读实例仅断开观察，
不会请求物理停止或失能；此时直接调用底层停止服务也不会得到虚假的停稳确认。
检查退出结果时须查看管理器日志中的硬件 `deactivate` 和 `shutdown`，仅凭
launch 退出码为零无法确认硬件组件已正常关闭。

## 同一实例的多个操作入口

可写 M1 Pro 在 `info.capabilities` 声明 `shared_commands`。网页和 ROS 2 都通过
`/<namespace>/control` 提交有回执的请求。使用 `RosRobotClient` 或 `M1RosClient`
时直接调用 `enable()`、`movej(...)`、`stop()`、`disable()`。一次显式使能对所有入口
生效。自建 ROS 请求先读取实例标识，`control_token` 留空；无需申请或保持客户端会话。
旧客户端应删除 acquire、renew、release 调用。状态不再含 `control_lease`，使用
`command_ready`、`attach_pending`、`motion`、`streaming` 和原动作编号判断状态和进度。
确认停止释放后，仍使能的空闲驱动可由新的操作请求重新接入，不必重复使能。

对于已由原厂软件或其他入口使能的真机，`external_power` 只说明驱动在 ROS 尚未接入时
已经上电。连续 120 ms 的新鲜测量确认静止、设备空闲、工作区及故障检查通过后，
应用状态可同时为 `attach_pending=true` 和 `command_ready=true`，此时各个可写入口可直接
提交目标。此阶段 `ros2_control.armed` 仍为 false；查看页面、读取状态、无效目标均不会
使能硬件。首次受理前使用只允许接入已使能设备的单次凭据，重新核对连接代次、点动代次、
实测起点、固件查询和运动边界。期间若失能，拒绝该请求，不补发 EnableRobot 或原目标。
已有工作区起点仍然有效；首次未建立起点时，预览使用实测位置，最终起点由驱动确认。
主动停止后保持 `stop_latched=true`、`command_ready=false`，ROS 接口仍未占用。
此时 `attach_pending=true` 仅表示允许新操作重新接入，与驱动由哪个入口使能无关。
新请求通过上述复核后才清除停止锁存；停止前的预览、目标和点动输入均不得续跑。
读取状态或打开页面不会接入。接入复用已取得的 120 ms 静止证明，同时保留固件查询、
来源及下发前检查；失能、故障、停止未确认、物理接管或失联时拒绝。
只读页面、专用分级测速流程不参与首次运动接入。

已使能且没有在途动作时，可以手动拖动机械臂。进入拖动模式后，原点位核对失效，
应用释放已占用的位置接口，`command_ready=false`，只显示实测位置，不向固件发送停止、
回位或使能命令。松手后，`physical_teach.pending` 表示仍在等待新起点；同一连接上
连续 120 ms 的新鲜空闲反馈确认位置稳定后，精调基准更新为当前位置，可直接下发新目标。
未完成动作中途被接管、其他外部运动、报警、断线和更换设备不走此流程。

在开启 `wide_motion` 的真机上，**已明确停止、ROS 已释放、驱动仍上电**时也可以
连续拖动。驱动仅在同一反馈连接实际看见拖动、松手后目标与实测吻合且连续停稳
120 ms、当前位姿位于指定工作区内时，用本次松手位置更新精调起点。每次拖动只更新
一次，不改累计工作区，不向固件写入，旧预览作废。主动停止的锁存仍有效，
从新起点重新预览并提交目标时才重新接入，不需要重复使能。
单纯改变反馈位置、运行中断、外部点动或报警都不能把新位置当成正常松手起点。

松手和预检本身不操作固件队列。拖动后首次明确提交定位时，驱动复核连接、指令代次及
实测起点，在空闲状态下用一次 `ResetRobot()` 清空旧队列，确认停稳后再执行 `Sync()`
和目标检查。未确认清队或起点已变时，不发送目标。此操作不调用 `Continue()`、
`ClearError()` 或重新使能，也不补发旧目标。

按动作编号可查看 `post_drag_reset`、`queue_running_at_send` 和 `start_observed`。
收到运动回执不代表已经起动。若到达动作期限仍无运行模式、原生目标或实测位置变化，
且固件持续空闲、反馈新鲜，应用请求清队并核实停稳，原动作记为失败（`no_start=true`）。
仅确认停止后才允许独立的新请求。若应用未及时处理、实际已起动或停止无法确认，则保留故障保护。

控制器拒绝并发离散目标，不排队、不覆盖在途目标。各页面按自己的动作编号核对终态，
不能把另一页的最新动作当作本页结果。页面关闭、后台标签页限频或网络断开不会撤销
已受理的离散动作。原生按住点动有独立超时；ROS 主循环停止推进时，独立的心跳线程
停止向管理器报活。物理接管、报警、失联、工作区、停止及显式恢复检查仍在后台执行。
只读部署不能通过共享指令模式写入。升级时同时更新工具库、M1 后台和网页进程；
已加载旧版控制服务的页面显示只读，刷新页面不会更新 ROS 进程。

## 原生反馈通道

硬件后端和独立测速采集器加载同一 C++17 扩展 `dobot_control._native`。Python 建立连接并
管理重连。每条连接的 C++ 线程独立读取 30004，处理 TCP 分片，收齐一帧立即用单调时钟
打点，校验 1440 字节头、机型、模式、时间、标志和有限值，解码关节、TCP、载荷和 IO。
原始时间戳不变时逐字节检查整包；内容改变、时间倒退、接收超时和积压分别处理。
线程用 8 帧有界队列向上层移交数据，积压溢出即报错，不丢弃中间帧继续控制。
动作测速由接收线程按设备时间做三点中值及四间隔差分；结束后取出整个统计窗口。
Python 负责授权、运动互锁、实测完成判定、停止与恢复，仍由原管理器调用，
并非整套硬实时控制器。缺少扩展时驱动不会静默切回 Python 收包。

状态字段 `feedback_backend=cpp` 表明实际使用原生接收器。`feedback_clock` 中
`freeze_ms` 是当前连续重复的已观测时长，`max_freeze_ms` 为该连接最大值，
`freeze_over_500ms` 标记是否有过超过 500 ms 的冻结，`freeze_faults` 按超时次数计数，
`freeze_resumes` 统计恢复推进的次数。持续收到与上一帧逐字节相同的数据，按主机单调时间
从最后一次新测量开始计时。每段独立计时，恰好 500 ms 不报错，超过才记为冻结故障。
该规则覆盖只读、已使能空闲、微调和单轴大行程。短冻结不重连、不中止动作、不重发目标。
恢复后重新累计到位所需的静止时间。长冻结即使在两次管理器读取之间结束，也能由计数变化识别。

在管理器内部，`feedback_age` 表示最新完整包的年龄，`measurement_age` 是最后一次新测量的年龄。
应用公开状态保留 `feedback_age` 的测量年龄语义，另有 `feedback_packet_age`、`feedback_frozen`。
网页对新包的时效单独检查，不把 ROS 缓存或 HTTP 重读当作新包。包中断、同戳变值、源时间倒退、
没有对应重复过程的跳时、网络积压、控制器报警、停止请求和失效的指令仍独立处理。

在模块根目录编译独立 C++ 观察程序：

```bash
g++ -std=c++17 -O2 -Wall -Wextra dobot_control/native/observe.cpp -o /tmp/m1_observe
/tmp/m1_observe ROBOT_IPV4 600 > feedback.csv
```

该程序只读 30004，要求失能，不连接命令端口。遇首组重复后记录至下一帧推进或异常，
退出码 2 表示时序故障；不超过 500 ms 的短重复仍返回 0，1 表示采集或身份检查失败。
CSV 中 `identical` 是对先前完整包的字节比较，`arrival_ms` 是接收间隔。

## 管理器负责什么

- `robot_python_hardware/System` 在 `controller_manager` 内加载本包的 Python Backend，
  按 125 Hz 请求四轴读写。该值是调度目标，不是硬实时保证，也不是固件网络指令发送频率。
  两个位置控制器只能有一个占用四个 position 接口。启动时两者均 inactive。
- `joint_state_broadcaster` 默认激活，原始主题是
  `joint_state_broadcaster/joint_states`，按消息中的名字解释顺序。Humble 的原生顺序可能变化。
  `joint_states` 是应用按 `joint1..joint4` 重排、剔除过期样本后的兼容入口。
  第三关节是米，其余是弧度。真机原生 MActual 的第三轴单位未校准，不在兼容 JointState
  中发布为牛顿。公开 `state` 的 `native_target_positions` 保留固件目标；
  底层 `hardware/state.target_positions` 是插件最近持有的位置参考。
- `robot_state_publisher` 从基座发布到法兰；活动 TCP 由应用通过
  `flange → tcp` 动态 TF 发布。每个 namespace 使用独立的 frame 前缀。
- 仿真通过 `joint_trajectory_controller/follow_joint_trajectory` 执行定时规划。
  可在静止时原子配置仿真速度
  `hardware:simulation.velocity_limits`，每轴一个 DOUBLE，按 rad/s、rad/s、m/s、rad/s 排列。
  仅仿真支持此驱动参数。

## Dashboard 和独立 ROS 客户端

网页进程只接收交互、显示状态并通过 ROS 客户端访问控制服务。后端负责预检、逆解、
控制器切换和停止。网页使用 HTTP 发送请求，WebSocket 只推送状态。

| 操作 | 网页请求（/api 下） | 后端执行 |
| --- | --- | --- |
| 关节定位、精调单步、单轴大行程 | 定位先 `point-preview`，再 `movej`；精调 `movej`；单轴 `wide-joint` | 真机 JTC 提交单个 JointMovJ 端点 |
| TCP 编辑后执行 | 真机先 `point-preview`，再 `movel` | 仿真轨迹控制器；真机位置控制器提交已核对的 MovL 端点 |
| 原生按住点动 | `jog` | 仅限显式启用的真机，按方向启动 MoveJog，松开停止 |

仿真和真机均不提供周期关节、位姿或速度命令接口。升级时去掉旧的连续输入启动参数，
改用点位提交或单轴点动。状态字段 `streaming` 仅反映原生点动是否仍在进行或确认停止。
`forward_position_controller` 用于后端向真机插件提交 TCP 直线端点和原生点动保持值，
不提供直接向硬件发送任意参考的权限。

### 真机关节单点 Action

具备 `joint_endpoint_action` 能力的独立可写实例提供 `/<namespace>/follow_joint_trajectory`
（标准 `control_msgs/action/FollowJointTrajectory`）。真机只接收四个关节各一次、单个
`time_from_start=0` 的位置目标，允许按关节名重排；不接受定时、多点、导数、力矩或自定义容差。
此入口使用 SpeedJ=10% 和按方向选取的 AccJ。需要指定倍率时用
[`preview_point` 和 `submit_point`](point-motion.md)。两种入口都经过同一目标核验、单次交接和停止处理。

应用通过内部 `joint_trajectory_controller/follow_joint_trajectory` 下发单个零时刻目标，
保留 JTC 默认插补设置，零时刻目标没有插补段。首采样的路径容差为各轴目标距离加到位容差；
最终位置、静止速度和固件时限独立核对。SpeedJ 与 AccJ 在单次签名请求中绑定，
不是轨迹点的速度和加速度导数。运动记录中的 `jtc_goal_id`、`jtc_status` 用于核对内部结果。
只有内部 Action 成功、对应固件动作收到应答并确认停稳后，对外才报告成功。
Dashboard 停止和公开 Action 取消都先执行硬件停止，再撤销控制器；不要直接取消内部 JTC 目标。

### 原生 JTC 行为对照

在 ROS 2 Humble、`joint_trajectory_controller` 2.54.1 下，用标准
`FollowJointTrajectory`、实际控制器管理器、M1 驱动和本机固件回环测试了以下行为。
这些结果描述软件接口，不代表实机时延、速度或制动性能。

| 输入 | 回环结果 |
| --- | --- |
| 只有终点，时间为 0 | `splines` 和 `none` 均可发送一次 JointMovJ；速度仍来自驱动的单次请求。 |
| 只有终点，时间大于 0 | 默认 `splines` 生成未经授权的中间目标，驱动拒绝；`none` 等到该时间才给出终点。 |
| 起点时间为 0，另有定时终点 | `none` 从该段开始就给出终点；大步长可能立即超出路径容差，Action 返回 -4。 |
| 多段，`none` | 到分段时间会给出下一个终点，不等待上一条固件动作完成。驱动拒绝额外目标。 |
| 取消正在执行的 Action | JTC 改写位置参考，触发驱动故障停止；显式硬件停止可正常撤销控制器。 |

即使只发一个零时刻终点，关节位置和速度进入容差时，JTC 也可能已报告成功，
而固件仍处于运行模式。应用仍需核对固件应答、空闲状态和停稳证据。
仅切换控制器或关闭插补无法替代这一流程。

在已加载工作空间的空闲本机 DDS 域中复现，测试只在临时配置中更改插补模式：

```bash
ROS_DOMAIN_ID=184 ROS_LOCALHOST_ONLY=1 ROBOT_TEST_ROS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  .venv/bin/python -m pytest -q -s tests/dds_jtc.py
```

## 不中断记录程序的结果查询

网页在「诊断调试 → 本页最近一次运动」显示原动作编号、结果、推送中断与反馈过期次数。「本页动作时间线」与诊断 JSON 的 `motion_traces` 仅保留
本页最近 20 次提交，每次至多 64 条事件；刷新页面前请导出。时间线不是持久化控制记录。
即使状态流仍未恢复，诊断页也会显示按原编号查到的终态。控制器诊断暂时不可用时，
「导出诊断」仍可保存本页动作时间线与事件，文件标有 `local_only: true`，不含控制器快照。
对齐时间时，`time_ms` 和 `last_renew_ms` 是浏览器时钟，`source_ms` 来自设备，不能直接相减。

如果网页已有受理编号，随后反馈中断，会在原实例上按该编号只读回查。
回查不重发、不重新使能，也不覆盖后续停止操作的提示。原动作可能已到位，
也可能被另一入口停止或因设备故障而中止；查看「原动作结果」区分两者。没有受理编号、实例变化或未能
确认终态时保留结果未知。到位不等于当前仍可继续运动，页面断流也不证明实体已停止。

批量试验时，已确认设备使能的调用方可以选择
`submit_movej(positions, ...)` 或 `submit_wide_joint(axis, position, start_state=state, speed_j=ratio)`。
它们沿用原运动接口的校验和控制事务，不会重发目标。
每次调用返回独立回执，包含服务实例、该次写请求编号、动作编号（如已知）和错误原因；
不会把预检或其他并发请求的编号当成运动编号。提交回执的状态：

| 状态 | 含义 |
|---|---|
| `not_sent` | 本地校验、服务发现或预检失败，尚未发送动作请求 |
| `rejected` | 服务明确拒绝了本次参数或目标 |
| `accepted` | 已受理，仍需查询动作终态 |
| `unknown` | 不能确定是否受理，保留原请求编号核对，不能据此补发 |

将回执直接交给 `robot.wait_result(receipt, timeout=2.0)`。当受理应答丢失时，
查询会使用该回执的请求编号找回原动作；若目标根本没有发送则直接返回 `not_sent`。
在同一实例下保留原回执，后续只查询结果，测试程序可据此记录异常，
转入停止确认或人工复核。返回结果不代表可以自动执行下一段。
兼容入口 `movej()`、`move_wide_joint()` 继续保留原来的异常行为。

`M1RosClient.wait_result()` 只查询已经提交的动作。
使用同一个已绑定服务实例的客户端，传受理结果或动作 ID。示例仅观察：

```python
from dobot_control.client import M1RosClient

with M1RosClient("/m1pro") as robot:
    state = robot.query_state()
    if state.get("last_motion"):
        record = robot.wait_result(state["last_motion"]["id"], timeout=2.0)
        print(record["status"], record["error"], record["interrupted_reads"])
```

如果动作受理应答丢失，且能确认原请求已提交，可在同一服务实例下，用
`robot.wait_result(request_id=original_request_id, timeout=2.0)` 对照原事务记录。
动作 ID 与 ROS 请求 ID 含义不同。必须保存**该次写入**的请求 ID；不要使用被其他读写
覆盖的 `last_request_id`，也不要把尚未发送时遗留的旧 ID 当成本次请求。并发任务各自使用
独立客户端作用域。查询不会覆盖提交客户端的请求编号。

返回 `succeeded`、`aborted`、`cancelled`、`not_sent`、`rejected` 或 `unknown`，同时保留
`motion_id`、`motion`、`request_id`、`error`、`interrupted_reads`。只在调用方给定时限内
重查暂时中断的只读请求（包括 ROS 服务发现暂不可用）。发现失败由工具库的
`RosControlUnavailable` 区分，不依赖报错文字。服务实例发生变化、记录不存在、结果身份不匹配或到期仍无终态，
均不能据此继续下发运动。未知结果不证明停稳。此接口不自动使能、停止、恢复或重发指令。
原 `wait()` 仍保留失败时抛出异常的行为。参数使用错误仍需调用方修正。

## 固定腕角的连续直线路径

可写的四轴控制器和硬件插件都支持时，`info.capabilities` 包含 `linear_path`。
单点接口不变。连续路径使用一次位置控制器占用，2–512 个明确关节终点，每段由
M1 正解为原生 MovL。要求激活法兰工具、保持腕部绝对朝向，各段 SpeedL 1–100%，
每段独立检查同肘位 IK、工作区、方向倍率与单步调试比例。路径不得用于速度流。

1. 明确使能并确认停稳，`preview_lines([{"positions": q, "speed": 3}, ...])`
   预检完整路径。检查返回的起点、身份与全部目标；预览仅保留最近一次，30 秒有效。
2. `submit_lines(review)` 一次性提交预检编号。只接受受理回执中的原动作 ID。
   从游标 0 起，运行期间每约 80 ms 调用 `pulse_lines(motion_id, cursor)`；
   `completed` 是自游标以后的实测关节与设备时间，按实际返回数量推进游标。
   心跳丢失 750 ms、停止、接管或反馈故障都会中断。超时或回复不明时不重发运动。
3. 前一段起动且固件已确认后，接近终点才预备下一段。控制器单独授权该端点，
   硬件重新校验直线、正逆解和目标。预备只读、无固件运动排队。管理器写周期
   确认上段实测位置与原生目标到位、低速、空闲、反馈新鲜且控制代次未变后，
   立即发送匹配的下一段。中间点不重新切换控制器、不插入拍照或定时停留、不重复 Sync。
   保留 CP=0 的精确到位和拐点减速，不能承诺非零速度通过直角或 180° 反向点。
4. 末段需要原有的持续停稳证据。核对全部拐点、动作终态和回程后显式停止释放。
   停止撤销尚未发送的预备目标；中断后不得自动从旧游标或旧预览续跑。

`info.linear_path_limits` 保留 `protocol=positions_speed_v1`，新增可选逐段
`acceleration` 整数字段。只有实际加载驱动声明 `acc_l_selectable=true` 时，才可提交
`{"positions": q, "speed": 70, "acceleration": 35}`；范围通过 `min_acc_l/max_acc_l`
查询，当前为 1–100。省略加速度继续采用方向默认值，显式 null、布尔、非整数或越界值拒绝。
预览 `planned_ratios` 原样返回逐段 SpeedL / AccL。首段、续段和末段的两项倍率都绑定
各自的签名请求；旧驱动拒绝新的独立编码，不会将其当作关节运动或默认倍率执行。
每段 `completed[].measured_speeds` 保存原生 30004 的命中反馈（含末段）；缺测保留为空，
不以设定值代替。停止、心跳、工作域和恢复语义不变。

隔离回环固件验证旧请求与显式 AccL 的完成、丢心跳及暂存段停止共 6 项；新请求
发令 SpeedL 100→1→30→100、AccL 100→35→1→100，逐段含末段核对原生格式反馈。
离线覆盖 30,000 种签名组合及篡改、越界和非法类型拒绝。这些是软件验证，不计为
真实设备加速度或物理接触验收。

## 固件队列的限制

`info.self_collision_check=false` 表示执行层不计算自碰撞。上层负责在提交目标前检查路径。

M1 Pro 的 30003 接口是队列执行，不能把轨迹插值后逐周期发送。真实硬件只接受应用明确授权的运动目标。
[快速定位和 TCP 直线](point-motion.md)分别使用单条 JointMovJ 和 MovL。上层负责指定所有中间目标，
驱动不拆分请求或自动绕行。关节时间轨迹、直接向标准位置 topic 发送目标、TCP 速度流及圆弧均
不能用来绕过该限制。工位硬件入口不提供写许可，现场额外条件见[调试流程](commissioning.md)。

1. 控制器和管理器在同一次可写 launch 中取得仅本轮有效的配对材料，不写入 URDF、参数文件或日志。
   用户仍需显式使能。对未配对的原始使能服务调用，后端拒绝写入。
2. 应用按动作选择 JTC 或 forward 控制器。经硬件层原子参数服务提交的短期授权绑定端点、倍率、一次性 ID、
   设备代次和截止时间。仅提交参数不会产生动作；未经授权、过期或被修改的目标被拒绝。
   参数服务是内部交接入口，不是长期配置或控制凭据。每次提交前重新选择控制器，先收到
   当前实测位置的保持参考，再接受单次授权。落在到位容差内的同位置请求不视为新运动。
3. 管理器写周期收到与授权完全相同的四轴参考后，异步核验固件正解、队列同步和静止证据。
   预检线程预连接 30003；随后的写周期再核对时效、起点和门控条件，仅一次非阻塞
   send。短写、超时、回显不符均中止，不补发。预检线程独立接收 ACK，写周期不等待网络应答。
   `firmware_motion` 的进度为 prepared、preflight、running、succeeded / cancelled / aborted。
   已发送、等待确认时 `acknowledged=false`，停止会撤销当前通道，迟到的应答不能恢复旧任务。
   ACK 后还需控制器空闲、实际/目标位置均在容差内、低速且至少 120 ms 持续稳定才成功。
   硬件单次凭据最长有效 1.5 秒，目标交接还受到 1.2 秒提交期限约束。可写 launch 的两个进程
   使用只含取消代次的本机临时文件，停止先使在途授权失效，不必等待预检持有的锁。
   模式变化及队列目标在 TCP 建连后、发送前再次检查截止时间和本轮代次。
4. 反馈过期、心跳超时、物理接管或模式变化会关闭门控；正常停止先关闭实际命令入口，再撤销
   controller_manager 的占用。物理拖动或点动时不夺回设备。未确认停止保留持久化标记；
   失能请求前也置标记，只有确认稳定失能后才清除。重启后须显式确认停止，不会恢复旧运动。
   识别到替换机型、重连或物理接管后，不使用旧缓存向其发送停止。单纯反馈连接中断仅在
   上一有效帧仍小于 120 ms、连接及接管代次未变时尝试停止，结果须有新反馈确认。
   若公共插件已经锁存底层故障而拒绝参数事务，
   先由现场确认安全状态并排查故障，再重新启动控制实例和执行恢复。
5. 应用与 manager 同机，短期凭据使用本机单调时钟。原生 DDS 仍需受信部署，资源互斥不是认证。
   应用停止更新心跳时，公共插件的看门狗在约 750 ms 后撤销命令门；实际制动和网络确认还需时间。
   程序被强制终止、网络断开或设备故障时不能保证已入固件队列的动作停止，现场停止装置独立保留。

## 隔离验收

```bash
ROS_DOMAIN_ID=213 ROS_LOCALHOST_ONLY=1 bash scripts/acceptance.sh
```

验收先在 `tests/test_*.py` 中执行离线检查，再由 `tests/dds_manager.py` 核对管理器与看门狗，
`tests/dds_jtc.py` 核对 JTC 与固件终态的差异、公开 Action 及取消，
`tests/dds_point.py` 核对单点、直线和点动，`tests/dds_motion.py` 核对运动和恢复，
`tests/dds_dashboard.py` 核对浏览器端到端行为。
另外覆盖安装后的仿真控制器、标定和离线页面。设置 `ROBOT_TEST_BROWSER=0` 时跳过浏览器检查。

DDS 域必须独立且空闲。该脚本启动真实管理器及标准控制器，固件链路测试使用本机
127.0.0.1 的三个测试端口；任一端口占用会失败，不访问工位机器人。验证默认未使能、
控制器互斥、动作终态、心跳过期、只读退出、签名单次下发、320 ms 延迟应答期间的连续反馈
及 350 ms 延迟应答期间的停止抢占。回环测试不能充当真机验收。

可另外运行完整单轴选速检查。与上面的检查共用本机回环端口，须分开运行。
在已加载 ROS 环境和模块虚拟环境的终端选择空闲域：

```bash
ROS_DOMAIN_ID=178 ROS_LOCALHOST_ONLY=1 ROBOT_TEST_ROS=1 ROBOT_TEST_BROWSER=1 \
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -s tests/dds_speed_matrix.py
```

ROS 2 客户端和 Chromium 网页分别通过独立的真实管理器向回环固件提交 73 个
轴、方向和 SpeedJ 组合。逐次检查四轴终点、速度与加速度、单次发送、动作编号和
控制器终态，并检查停止、失能及控制器空闲。测试端从收到的指令构造反馈，不模拟动力学，
也不测量真机可达范围、速度或停止距离。

## 时间戳与故障后恢复

显式清故障经可写真机的 `clear_fault` 能力开放。Dashboard 将本次状态中的
`fault_review` 和现场确认提交到 `POST /api/clear-fault`。ROS 客户端使用
`M1RosClient.clear_fault(review=state["fault_review"], confirmed=True)`，由同一个
`/control` 事务接口的 `firmware_mode` 操作处理。只在静止且驱动控制接口已释放时可执行。
故障快照不可跨会话或重复使用。参数回调仅登记单次请求，故障恢复由硬件停止服务执行。
详见[停止与恢复](commissioning.md#停止与恢复)。

同一时间戳重复且测量不变时，不刷新上一帧的时效；同戳内容冲突、时间倒退、设备间隔超限、
接收间隔超限和网络积压分别记录。重连或物理接管会改变授权代次。新的控制器实例也不会续跑。

可写 M1 Pro 需要工具库插件显式声明 `ros2_control.verified_stop_recovery`。故障锁存时，
通用调参、使能和运动仍被拒绝。新鲜连接、无占用、未使能命令门且无控制器切换时，
插件仅将签名恢复请求转交给后端的 `configure_stop_recovery`。参数回调本身不下发动作、
不清理故障。显式停止操作必须在同一设备代次取得新鲜、空闲、无报警的实测反馈，并消费
后端的一次性确认，才可解除该层锁存；此时命令门仍关闭。停止和失能是分开的。
