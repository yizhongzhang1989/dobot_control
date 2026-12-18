# M1 Pro 关节路径预演

参考 [DobotStudio Pro 官方界面示例](https://github.com/Dobot-Arm/TCP-IP-4Axis-Python/blob/b5f95647cfc44a60f92babf5a464d38dd1e4f72c/picture/checkTcpMode.png)
（该图机型为 MG400）及 [MG400/M1 Pro 操作手册](https://shop.dobot.us/cdn/shop/files/Dobot_CRStudio_User_Guide_MG400_M1_Pro__V4.13.0_2.14.0_20240311_en_1.pdf?v=6202063583280977821)
第 3 章的三维视图、点动面板和第 6 章点位列表。顶部展示设备、用户/工具坐标号、
全局倍率和日志入口。全局倍率不是单次 SpeedJ 或实测速度。

## 网页和 ROS 2

在「运动控制 → 预演」填入实测值或编辑四轴绝对位置（°、°、mm、°），依次添加点位，
再点击「生成预演」。列表 P1 是从实测起点出发的第一段终点。
点点位编号可查看对应姿态，播放和拖动只改变虚拟姿态。曲线和实测模型仍来自真实反馈。
播放速度仅为可视化时间，不是实际控制器规划。数据失效暂停；实测起点变化或连接、
接管、坐标版本改变后需要重新检查。预演列表没有执行按钮，不会自动转为运动请求。

### 从法兰位姿查找关节解

在「按法兰位置选关节姿态」中，输入基座坐标系下法兰中心的 X、Y、Z（mm）与
偏航 R（°），或点击「填入当前法兰」。未编辑的实测字段保留原始精度。这里的位姿不含
活动 TCP 工具偏移。点击「查找姿态」列出范围内两种肘位和 J4 的各个绝对周次。
「实测附近」表示各轴都在当前反馈的到位容差内；其他解即使法兰朝向相同，也可能相差一整圈。
「选取」只填入目标关节，需另行添加点位并生成预演。列出的姿态仅是运动学解。
执行时的局部逆解不自动换肘或绕腕。

网页只读计算接口为 `POST /api/flange-preview`，请求体仅有
`{"xyzr_si":[0.3,0,0.15,0]}`（m、m、m、rad）。ROS 2 客户端
`client.preview_flange([0.3, 0, 0.15, 0])` 返回相同格式；
`candidates` 各项包含绝对关节 `positions`，不返回碰撞结论。
老版本网页服务未提供此接口时，页面隐藏该入口。

### 关节路径预演

只读网页也提供 `POST /api/joint-preview`，仅接受 `{"waypoints":[[...]]}`。
网页和 ROS 2 客户端均调用同一后端预演服务，起点和插值由该实例提供：

```python
from dobot_control.client import M1RosClient

with M1RosClient("/m1pro") as client:
    report = client.preview_joint_path(waypoints)  # 每行 rad, rad, m, rad
    print(report["segments"], report["motion_authorized"])  # 始终为 False
```

每段包含序号 `index`、终点采样编号 `end_sample` 和伸直奇异位形提示 `near_singularity`。
每段显示 32 个关节插值区间。该插值不代表固件实际的速度曲线或各轴同步方式。

## 接口边界

预演模型 `m1-joint-preview-v1` 只计算运动学数据。点位核对、法兰解和关节预演均标注
`collision_checked=false`。不再提供原来的 `clear`、碰撞状态、连杆对和间距字段；
客户端不能把缺少这些字段解释为无碰撞。上层负责根据机器人姿态、工具与安装环境检查自碰撞
和障碍物，必要时自行分段。单独使用 Dashboard 不会自动接入上层规划器。
