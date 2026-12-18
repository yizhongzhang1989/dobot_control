# 资料与验证边界

## 资料依据

| 资料 | 采用的内容与限制 |
| --- | --- |
| [越疆四轴 TCP/IP 协议，2024-04-19 中英文 PDF](https://github.com/Dobot-Arm/TCP-IP-Protocol-4AXis/tree/be74b056be664d1a1a0c95c89e4ecdf950ff3ecf) | 第 1、2、3、4、5 章：29999 设置和查询、30003 运动队列、30004 标称 8 ms、1440 字节，类型 2/4 为 M1 Pro，类型 1 为 MG400。模式 4 与型号码 4 是不同字段。ResetRobot 清队列；Pause 不清队列。 |
| [四轴 Python SDK](https://github.com/Dobot-Arm/TCP-IP-4Axis-Python/tree/b5f95647cfc44a60f92babf5a464d38dd1e4f72c) 和 [C++ SDK](https://github.com/Dobot-Arm/TCP-IP-4Axis-CPP/tree/cd019691216f83c89ca579c666154c5f7c2316b9) | LAN1、启用 TCP/IP 二次开发的前提、反馈字段布局。Python Demo 要求控制器至少 1.5.6.0；协议本身注明 1.5.5.0 起。没有运行厂商自动动作示例。 |
| [M1 Pro 官方 ROS 1 参考模型](https://github.com/Dobot-Arm/M1Pro-ROS/tree/561c9ceb55d7d94de9df6d684a05172330155354) | 两段 200 mm 水平臂、升降关节。其 URDF 把移动关节排在首位，不可直接按顺序解释控制器的四个反馈数。外观采用[原厂网格](model.md)。 |
| [Dobot 美国 M1 Pro 产品及下载页](https://shop.dobot.us/products/dobot-m1-pro) | 标称负载 1.5 kg、臂展 400 mm、重复定位 ±0.02 mm，均为产品规格。页面提供 DobotStudio Pro、STP 及手册。 |
| [CRStudio MG400/M1 Pro 用户手册 §4.6](https://shop.dobot.us/cdn/shop/files/Dobot_CRStudio_User_Guide_MG400_M1_Pro__V4.13.0_2.14.0_20240311_en_1.pdf?v=6202063583280977821) | 区分在线、远程 IO、Modbus、TCP/IP 二次开发模式。连接反馈口并不会切换模式。 |
| [Dobot.nu 产品规格](https://www.dobot.nu/en/product/dobot-m1-pro/) | 指令范围 J1 ±85°、J2 ±130°、J3 5–245 mm、J4 ±360°，标称最大速度 180°/s、180°/s、1000 mm/s、1000°/s。作为软件包络参考，不能代替具体固件版本的现场核实。 |
| [工具库新机器人接入](https://github.com/yizhongzhang1989/robot_application_toolkit/blob/dev/docs/new-robot.md)、[统一接口](https://github.com/yizhongzhang1989/robot_application_toolkit/blob/dev/docs/interface-v1.md)、[Piper](https://github.com/yizhongzhang1989/piper_control)、[Nero](https://github.com/yizhongzhang1989/nero_control) | 通过 RosControlServer、标准参数和状态快照接入；M1 Pro 使用共享指令，其他型号按各自能力处理。 |

**跨型号差异**：通用四轴协议部分表格把 J3 也标成角度，示例还包含负 J3；
M1 Pro 为升降轴，不能套用 MG400 示例。本实现按 M1 Pro 的直线轴和实测 QActual[2]
与 ToolVectorActual[2] 的一致性采用毫米。静态一致性不证明运动方向、刻度或零位已校准。
类型 4 在 1.7.0.0 对应的文档更新中列出，不能反推当前设备的具体固件版本。

## 实现和验收边界

- **伺服接口**：[越疆历史协议支持表](https://github.com/Dobot-Arm/TCP-IP-Protocol-4AXis/blob/6fedbaa39bb5b92ba750a0ed549e6cfa748ca0b6/README.md?plain=1#L2119-L2137)
  将 ServoJ / ServoP 列为 CR 专用；独立四轴文档没有这两项。官方 M1Pro-ROS 的
  [服务注册](https://github.com/Dobot-Arm/M1Pro-ROS/blob/561c9ceb55d7d94de9df6d684a05172330155354/bringup/src/robot.cpp#L104-L105)
  和 [ServoJ 实现](https://github.com/Dobot-Arm/M1Pro-ROS/blob/561c9ceb55d7d94de9df6d684a05172330155354/bringup/src/robot.cpp#L1388-L1399)
  也被注释。四轴手册第 5 页将 30003 运动指令归为队列指令；30004 的 8 ms 是反馈周期，
  不是位置指令周期。本包采用原生单轴点动和离散目标执行，不用队列运动模拟周期伺服。
  [第三方 MG400 的 ServoJ 提案](https://github.com/HarvestX/MG400_ROS2/pull/312)
  不代表 M1 Pro 支持相同指令。未找到覆盖所有固件补丁的能力表，不能反推固件内部实现。

- **通信**：30004 的 1440 字节帧反映设备测量时间。连续到包不代表位置有更新。
  实测可出现整包重复，因此分别跟踪收包与测量时效。规则见[反馈时序](ros2-control.md#原生反馈通道)。
- **运动**：真机使用 JointMovJ，直线预检通过后使用原生 MovL。正解一致不代表整段安全，笛卡尔逆解
  还可能选取其他肘位或腕部圈数。[预演](path-preview.md)不产生运动许可。
- **完成**：收到固件应答、浏览器断流、管理器退出都不能单独证明到位或停稳。
  应按[原动作编号查证](ros2-control.md#不中断记录程序的结果查询)，不重发未决动作。
- **速度**：SpeedJ 是指令倍率，实际速度受全局倍率、加速度、行程和负载影响。
  [原始采样](performance-metrics.md)和[分入口覆盖核对](commissioning.md#按部署离线核对真机档位)
  分别验证测量质量和调试组合，均不能替代全工作区或额定速度验收。

[隔离测试](ros2-control.md#隔离验收)使用仿真或回环固件。现场运行日志、截图、
动作编号和机器相关配置应保存在工作树外或本地忽略目录。
