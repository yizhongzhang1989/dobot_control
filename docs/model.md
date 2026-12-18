# M1 Pro 三维显示

采用越疆 [M1Pro-ROS](https://github.com/Dobot-Arm/M1Pro-ROS/tree/561c9ceb55d7d94de9df6d684a05172330155354/m1pro_description) 的五个二进制 STL（48,598 个三角面），原始 URDF 注明由 SolidWorks to URDF Exporter 导出。
导入时核对了官方 main，提交为 561c9ceb55d7d94de9df6d684a05172330155354。
网格未经缩放或重新建模，版权和 [MIT 许可证](../dobot_control/assets/model/meshes/LICENSE-Dobot.txt) 随包安装。

本项目以肩部转轴为 XY 原点，法兰高度等于 J3 实测值，以固件关节顺序和旋向为准。
上游 CAD 的升降轴是第一个关节；其肩部相对底座沿 X 为 −3 + 123 = 120 mm，
法兰的名义零高度为 95.9 + 9.9745 − 80.81 = 25.0645 mm。
这些偏移仅写入 visual，未把 CAD 的额外轴倾角和零位旋转引入运动学。
J1、J2、J4 均绕 Z，水平连杆各 200 mm，J3 带动整条运动链。

| URDF 链节 | CAD 网格 | 局部 visual 偏移 (mm) |
|---|---|---|
| base_link | base_link.STL | −120, 0, −25.0645 |
| carriage | Link1.STL | −123, 0, 70.8355 |
| upper_arm | Link2.STL | 0, 0, 80.81 |
| forearm | Link3.STL | 0, 0, 80.81 |
| flange | Link4.STL | 0, 0, 80.81 |

WebGL 和无 WebGL 的软件渲染均使用原始网格。立柱色带按 CAD 坐标连续贴图，
不按三角面分别着色；软件渲染按像素判断前后遮挡。预览与实测共用几何。
外壳配色为示意；现场工装、线缆、工具、标签及不同批次外观不在这套网格中。
显示模型不代替[运动路径检查](path-preview.md)。更新模型后，带旧几何哈希的工具标定需要重新核对。
