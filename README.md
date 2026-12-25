# dobot_control · 越疆 DOBOT M1 Pro

ROS 2 Humble / Ubuntu 22.04 / Python 3.10。四轴 SCARA 的控制、仿真和标定模块。
所有运动均由 **ros2_control** 的 `controller_manager` 和工具库的
`robot_python_hardware/System` 执行。独立 Dashboard 是 ROS 客户端。导入、启动、打开网页、
选择工具和记录标定点都不会自动使能、回零或运动。

真机 Dashboard 的关节定位、精调单步和单轴大行程通过原生
`joint_trajectory_controller`（JTC）提交单个终点。可逐次设置关节加速度 AccJ（1–100%）。
TCP 单目标 MovL 的 SpeedL 和 AccL 同样支持 1–100%，默认速度保持 10%，
未指定加速度时仍按方向使用 3% 或 5%。
连续 `linear_path` 的每段 SpeedL / AccL 可独立设置 1–100%，通过
`info.linear_path_limits` 查询实际加载驱动的能力；旧驱动仅声明其实际支持的范围；独立 AccL 需 `acc_l_selectable=true`。
请求仍为逐段 `positions/speed`，未增加隐式降速或全局倍率修改；加速度沿用方向默认值。
逐段完成记录（含末段）携带独立的 30004 `measured_speeds`，`override_seen` 表示
反馈是否命中过本段请求倍率，缺测时不以请求值冒充读回。停止和心跳失效不续发。
固件完成单段插补，应用核对回执与实际停稳。接口约定见[关节单点 Action](docs/ros2-control.md#真机关节单点-action)。

真机 30004 反馈接收、二进制解码、时序检测及逐帧测速使用 C++17 原生扩展。
接收线程不需要 Python GIL。控制管理器继续使用 ros2_control，控制事务与固件命令
编排仍在 Python。真机反馈持续收到完全相同的帧时，连续冻结超过 500 ms 才报错；
空闲、运动中和只读观察使用同一阈值。重复包不作为新测量或到位证据。
架构、时效及独立 C++ 检查见[原生反馈通道](docs/ros2-control.md#原生反馈通道)。

## 第一次使用

编译需要 C++17 编译器和 Python 开发头文件。隔离构建从 `pyproject.toml` 安装 pybind11，
直接使用 colcon 时需安装 `g++ python3-dev pybind11-dev`。从源码运行驱动或测试前先构建工作空间；
在独立模块根目录也可用 `python3 setup.py build_ext --inplace` 构建当前解释器的扩展。
只读 CLI 仍使用标准库独立解码，无需安装扩展。

已在工位构建的机器，从工位根目录启动仿真：

```bash
source install/setup.bash
ros2 launch mmc_coin_battery_station robot.launch.py id:=arm_dobot mode:=sim dashboard_port:=8092
```

打开 [本机控制台](http://127.0.0.1:8092/)，确认顶部显示「仿真」，点击「使能仿真」，
在 J3 选择 1 mm 后点加号，核对三维姿态、实测曲线和到位结果。停止后需要新操作才能继续。
最后点击「失能」。普通工位启动默认不选中这台机器人，工位的真机入口固定只读。

独立使用时，在已加载本包及 ROS 依赖的终端中执行：

```bash
ros2 launch dobot_control control.launch.py namespace:=/dobot backend:=sim dashboard_port:=8096
# 省略 dashboard_port 则只启动控制服务。已有服务可另开终端单独启动网页：
ros2 launch dobot_control dashboard.launch.py namespace:=/dobot dashboard_port:=8097
```

同一 namespace 只运行一个管理器。可以同时打开同一网页的多个标签页，也可在不同端口运行
多个网页服务。URL 仅监听本机。所有可写页面和 ROS 2 客户端共享同一台机器人的使能状态；
即使由 DobotStudio Pro 使能，只要设备空闲且通过反馈和工作区核对，所有可写入口均可
直接提交目标，不必先失能、重新使能或申请控制权。运动中收到第二条
离散运动请求会立即拒绝，不排队。任何可写入口均可停止；确认停止释放后，若驱动仍使能且
空闲，新目标可重新接入，不必重复使能。停止前的目标和点动输入失效，不自动续跑。
关闭网页不会中断已受理的单次运动；连续点动仍按输入超时停止。
`python3 -m dobot_control --port 8096` 也启动上述仿真 ROS 图，不再提供独立的非 ROS 控制循环。
关掉单独启动的网页不会退出机器人控制服务；结束整个 launch 将关闭该 launch 管理的进程。

## 原厂模型与快速定位

三维视图使用越疆发布的五个 SolidWorks 导出网格。[模型来源、坐标及限制](docs/model.md)。
在独立可写真机启动命令中同时指定 `wide_motion:=true point_motion:=true`，开放
「关节 → 目标定位」和「TCP 移动」。输入目标、选择速度并核对后执行。
每次执行只提交一个目标：TCP 通过与特征点验证共用的标准 MoveIt sequence 服务/action，
真机驱动将单段 LIN 适配为一条原生 MovL；关节定位使用 JointMovJ 四轴联动。
TCP 页面失联时取消原 action，并核实保持与释放。实现及仿真/真机区别见
[TCP 控制说明](docs/point-motion.md)。
不能直达时预检拒绝，不自动抬升或绕行。自碰撞检查、避障、中间目标及执行顺序由上层负责。
见[点到点操作与限制](docs/point-motion.md)。

显式可写且支持 `linear_path` 的实例还接受[固定腕角的连续直线路径](docs/ros2-control.md#固定腕角的连续直线路径)。
上层一次核对整条路径，运行中维持心跳；硬件仅预备紧邻的下一段，确认拐点到位后立即衔接。
一般单点动作仍然独立执行，不把并发请求排队。

独立调试实例还可显式开启[原生单轴按住点动](docs/commissioning.md#原生单轴按住点动)。
该功能默认关闭。启用后，长按单轴方向按钮使用原生 MoveJog，松手制动。

Dashboard 只通过 ROS 访问控制服务。浏览器与工位客户端共享后端的目标校验、运动学、
控制器切换、停止和反馈；网页进程不连接机器人 TCP/IP 端口。

关节目标用全行程滑块或数字框编辑；TCP 用 XYZ/R 滑块、数字框或三维手柄编辑。
拖动和输入只改变预览，核对目标并点击执行后才移动。滑块标尺为完整模型行程，
点位控制默认使用机器人模型限位，不预设工位高度或额外关节范围。上层负责确定现场可行路径，
可用 `workspace_file` 显式约束工作区。见[详细操作](docs/point-motion.md#拖动控制)。

## 功能和接口

| 入口 | 用途 |
| --- | --- |
| [运动控制](docs/commissioning.md) | 关节点动、单轴大行程、分区工作区和方向倍率；滑块只预览，执行按钮才提交 |
| [路径预演](docs/path-preview.md) | 按法兰位姿选取关节解，预演最多 32 个目标点，播放或拖动虚拟姿态 |
| [工具与标定](docs/calibration.md) | 命名 TCP、参考系、固定针尖对针、独立验证及显式应用；不改写固件坐标 |
| [诊断和测速](docs/performance-metrics.md) | 状态、动作记录、反馈趋势、原始帧测速及离线报告 |
| [ROS 2 服务](docs/ros2-control.md) | 标准控制器、仿真轨迹、参数、读写权限、停止恢复与[原动作回查](docs/ros2-control.md#不中断记录程序的结果查询) |

支持原生曲线路径的驱动另提供 `plan_sequence_path`（`moveit_msgs/srv/GetMotionSequence`）
和 `sequence_move_group`（`moveit_msgs/action/MoveGroupSequence`），使用 `dobot_native` pipeline。
预检不使能、不取控制权；执行要求已使能，并在原控制进程中完成原生队列、保持和释放。
大型 ROS 消息由独立接口进程处理，该进程失联不自动重启或重发运动。
客户端还需遵循工具库 `docs/moveit-sequences.md` 的 UUID 心跳和逐段观测契约；
标准 action 本身不提供这些额外保证。SpeedL/AccL 请求为整数 1–100%，全局倍率单独记录，
不以请求值补齐实测反馈；仅支持恒姿态相切连接，预检不做碰撞检测。

关节顺序为 J1/J2/J3/J4，单位 rad、rad、**m**、rad。TCP 用米和 xyzw 四元数。
仿真支持 MoveJ、MoveL、MoveC 和定时路点。仿真和真机均不接受外部伺服参考流。
[模型与协议依据](docs/research.md)列出适用范围。读取状态的示例：

```python
from dobot_control.client import M1RosClient

with M1RosClient("/dobot") as robot:
    print(robot.info()["capabilities"])
    print(robot.query_state()["positions"])
```

## 真机接入

只读通信检查只需要标准库，不打开运动端口：

```bash
python3 -m dobot_control.cli --host 192.168.1.6 --frames 125
ros2 launch dobot_control control.launch.py backend:=hardware host:=192.168.1.6 namespace:=/m1pro dashboard_port:=8096
```

默认只读，不提供运动或物理停止。若 30004 正常而 29999 返回 `-1`，检查
DobotStudio Pro → 设置 → 远程控制 → TCP/IP 二次开发 → 应用（[官方截图](https://github.com/Dobot-Arm/TCP-IP-4Axis-Python/blob/b5f95647cfc44a60f92babf5a464d38dd1e4f72c/picture/checkTcpMode.png)）。
`-1` 为通用失败，不能唯一确定原因。只读检查退出码 2 时按 `blockers` 处理。
本包仅接收 M1 Pro 类型 2/4，使用无偏置的 User 0 和 Tool 0。J3 指令范围 5–245 mm，
真实读数在范围外也不裁剪，须在厂商软件中核实设备、起点和零位。

确实需要真机动作时，请按[调试流程](docs/commissioning.md)独立启动显式可写实例。
可写控制器与网页分别需要 `allow_motion:=true`，组合 launch 会将此参数传给两者。
运动前核对工作区，未使能时须显式使能。精调和单轴大行程仍按各自的单次步长执行。
不能把 125 Hz 调度周期解释为 TCP/IP 固件可接收 125 条运动指令每秒。

独立调试可另行开启[单轴大行程](docs/commissioning.md#单轴大行程)，默认关闭。
配置、使能与停止必须显式操作。反馈异常时先核实现场状态，按[停止与恢复](docs/commissioning.md#停止与恢复)
处理。软件停止不等同于硬件急停，未确认的动作不自动重发，禁止手动删除恢复标记。

## 构建与一键验收

已有本站源码时，在工位根目录执行：

```bash
bash scripts/bootstrap_controllers.sh --only dobot_control
bash scripts/build_ros.sh
source install/setup.bash
```

独立安装需匹配的 robot_application_toolkit 源码，包含共享指令、标准参数、命名 TCP、
标定、规划预检及支持停止恢复和只读退出的硬件插件。`scripts/check_toolkit.py` 在构建前
检查这些接口；仅安装同版本号的早期软件包可能缺少所需能力。首次安装示例：

```bash
sudo apt install ros-humble-controller-manager ros-humble-joint-trajectory-controller \
  ros-humble-joint-state-broadcaster ros-humble-forward-command-controller \
  ros-humble-ros2controlcli ros-humble-control-msgs ros-humble-robot-state-publisher \
  ros-humble-moveit-msgs python3-dev python3-venv pybind11-dev
bash scripts/bootstrap.sh ../robot_application_toolkit
bash scripts/build.sh ../robot_application_toolkit
source scripts/env.sh
```

从本包根目录运行离线检查或完整验收。完整验收包含离线检查，要求空闲的本机 DDS 域：

```bash
source .venv/bin/activate
bash scripts/test.sh  # 仅离线检查
# 首次浏览器测试需要 Playwright 及匹配版本的 Chromium
python -m playwright install chromium
ROS_DOMAIN_ID=204 ROS_LOCALHOST_ONLY=1 bash scripts/acceptance.sh
```

[验收与选速矩阵](docs/ros2-control.md#隔离验收)使用真实 controller_manager 和本机仿真或回环固件，不连接现场机器人。
