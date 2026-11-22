# robomini_autoaim —— ROBOMINI 2027 机甲杯能量机关视觉自瞄

本仓库是「2027 年机甲杯-机器人对抗赛中期考核标准」**算法考核**部分的完整实现：

| 考核题目 | 分值 | 实现位置 |
|---|---|---|
| 1. 识别能量机关“待激活 / 已激活”灯效并标注 | 10 | `light_detector` + `autoaim_node` 标注图像 |
| 2. 调用相机并实时显示画面 | 10 | `camera_view_node`（OpenCV 实时窗口） |
| 3. 解算待激活靶位姿 + 计算枪管所需转角 | 10 | `pose_solver`（圆约束 + PnP）、`kinematics`（弹道/角度） |
| 4. 部署到官方仿真，击打各阶段能量机关 | 40 | `aim_controller` + `autoaim.launch.py` |

实现语言 **C++17**，依赖 **ROS 2 Jazzy + OpenCV**，未使用其他第三方库，**未修改官方下发的
`ros2_ws` / `gz_plugins` / `worlds` / `assets` 任何文件**。本包是独立工作区
`autoaim_ws`，只依赖官方包 `robomini_interfaces` 的接口定义。

---

## 1. 目录结构

```
autoaim_ws/
└── src/robomini_autoaim/
    ├── CMakeLists.txt
    ├── package.xml
    ├── msg/                        # 自定义调试消息
    │   ├── TargetObservation.msg   # 单靶观测/位姿
    │   ├── RuneObservation.msg     # 一帧全部靶
    │   └── AimStatus.msg           # 控制状态
    ├── include/robomini_autoaim/
    │   ├── common.hpp              # 向量/旋转/相机模型
    │   ├── kinematics.hpp          # 云台正运动学、弹道、能量机关几何
    │   ├── light_detector.hpp      # 灯条检测与灯效状态识别
    │   ├── pose_solver.hpp         # 靶位姿解算（圆约束 + PnP）
    │   └── aim_controller.hpp      # 目标跟踪、提前量、开火状态机
    ├── src/
    │   ├── kinematics.cpp
    │   ├── light_detector.cpp
    │   ├── pose_solver.cpp
    │   ├── aim_controller.cpp
    │   ├── autoaim_node.cpp        # 主节点（识别→位姿→瞄准→开火）
    │   └── camera_view_node.cpp    # 相机实时显示 / 录制
    ├── config/autoaim.yaml         # 全部参数（几何、检测、控制）
    ├── launch/autoaim.launch.py    # 启动自瞄 + 相机显示
    ├── launch/bringup.launch.py    # 可选：一并启动官方仿真
    └── scripts/run_demo.sh         # 一键演示脚本
```

## 2. 环境与构建

要求：Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic（官方仿真已按官方 README 构建完成）。

```bash
# 1) 官方仿真（只需一次）
cd <官方仿真根目录>
scripts/build.sh

# 2) 本算法包（独立工作区，不写入官方目录）
cd autoaim_ws
source /opt/ros/jazzy/setup.bash
source <官方仿真根目录>/ros2_ws/install/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 3. 运行

```bash
# 终端 A：官方仿真（保持官方 launch 不变）
source /opt/ros/jazzy/setup.bash
source <官方仿真根目录>/ros2_ws/install/setup.bash
ros2 launch robomini_sim sim.launch.py            # 默认蓝方、无 GUI、unlimited

# 终端 B：自瞄算法 + 相机实时显示
source /opt/ros/jazzy/setup.bash
source <官方仿真根目录>/ros2_ws/install/setup.bash
source autoaim_ws/install/setup.bash
ros2 launch robomini_autoaim autoaim.launch.py
```

常用启动参数：

```bash
ros2 launch robomini_autoaim autoaim.launch.py \
    side:=blue            # blue / red
    fire:=true            # false = 只识别/显示，不开火
    lead:=true            # 运动提前量
    display:=true         # OpenCV 实时窗口（需要 DISPLAY）
    record:=true \
    record_path:=/tmp/autoaim.mp4
```

调试命令：

```bash
ros2 topic echo /autoaim/aim_status --once     # 瞄准状态、像素误差、位姿
ros2 topic echo /autoaim/rune --once           # 每个靶的状态/世界位姿/PnP
ros2 run rqt_image_view rqt_image_view /autoaim/annotated
```

## 4. 接口与话题

| 方向 | 话题 | 类型 | 说明 |
|---|---|---|---|
| 订阅 | `/camera/image_raw` | `sensor_msgs/Image` | 官方相机 1280×720 |
| 订阅 | `/camera/camera_info` | `sensor_msgs/CameraInfo` | 内参（fx,fy,cx,cy） |
| 订阅 | `/gimbal_to_vision` | `robomini_interfaces/GimbalToVision` | 云台实测角/IMU/弹速 |
| 订阅 | `/rune/state`、`/score` | 官方裁判接口 | **仅用于 HUD 显示，不参与控制** |
| 发布 | `/vision_to_gimbal` | `robomini_interfaces/VisionToGimbal` | mode/角度/角速度 |
| 发布 | `/autoaim/annotated` | `sensor_msgs/Image` | 标注图像（窗口/录制用） |
| 发布 | `/autoaim/rune` | `robomini_autoaim/RuneObservation` | 灯效与位姿结果 |
| 发布 | `/autoaim/aim_status` | `robomini_autoaim/AimStatus` | 控制状态、误差、计数 |

## 5. 算法要点（详见 `docs/technical_report.md`）

1. **灯效识别**：按灯色做通道关系分割（蓝灯条 G≫R，场地蓝线 G≈R），连通域形状过滤，
   按灯条中心距离聚类；4 根全亮判为 `PENDING`，仅左右 2 根切向灯条亮判为 `ACTIVE`。
2. **位姿解算**：
   - 圆约束位姿：利用规则已知的靶心轨迹（半径 350 mm），一维搜索旋转角 θ，
     最小化灯条中心重投影误差（含灯条方向项，打破 90° 二义性）；
   - 通用 PnP：4 个共面灯条中心 + `cv::solvePnP`（IPPE，双解按法向/重投影筛选）作为独立校验。
3. **瞄准**：静止靶用“像素连续逼近（保持 60 px）+ 停稳后世界弹道修正”；运动靶 yaw 用像素伺服、
   pitch 用“预测目标位置 + 世界弹道”。所有云台指令经过死区（0.15°）+ 一阶平滑
   （0.10 s）+ 速度/加速度限幅，显著抑制抖动。
4. **角速度估计**：对位姿可信帧的 theta 做 0.6 s 线性回归，用位置斜率估计 omega；
   固定靶斜率低于阈值直接置 0，预测落点不再漂移；不写死任何转速。
5. **直接描点控制**：靶心按旋转方向外推到弹丸到达时刻得到预测落点；预测落点投影到当前
   相机得到实际描点；直接发布实际描点相对云台的 yaw/pitch/vel/acc。开火前要求实际描点
   连续稳定对准 10 帧，点射冷却 1.0 s。
6. **预测点稳定**：目标 θ/ω 用“按 ω 外推 + 停稳时慢修正”的估计，提前量只来自目标
   自身世界速度；绿色预测点按整形后的指令角投影，不跟随实际云台抖动。
7. **标注**：每个靶画物体坐标系三轴（X 切向红 / Y 法向绿 / Z 径向蓝）；PENDING/ACTIVE 用亮色，
   未点亮靶由 5 靶 72° 几何推出，用暗色轴 + `OFF` 标注。
8. **单发点射**：每次满足开火条件只发 1 颗，冷却 `shot_cooldown=0.5 s` 后再评估，
   不会短时间内连发两颗；未命中自动补射，命中则等待下一个待激活靶。
9. **部署**：从固定靶开始，命中后裁判自动切换阶段；节点仅依赖视觉，不读取
   `/rune/state` 做瞄准/开火决策。按队伍要求不处理 big；检测到 small 阶段
   官方状态机死局（4 已激活/1 熄灭/0 pending）或进入 big 时，程序自动停止。

## 6. 测试结果

在官方仿真（蓝方、`control_mode=auto`、`ammo_mode=unlimited`）上的实测：

| 阶段 | 命中 | 备注 |
|---|---|---|
| 固定靶 fixed | 5/5 | 全自动完成，自动进入下一阶段 |
| 随机固定靶 random_fixed | 5/5 | 全自动完成 |
| 小能量机关 small | 4/5 | 收紧门限后弹着点更靠中心；最后一个靶 3 s 超时（官方 bug），程序停止 |
| 大能量机关 big | 不处理 | 按队伍要求不实现，进入即停止程序 |

收紧开火门限后一次完整运行 `/score = 550`（fixed 150 + random_fixed 200 + small 200）。
fixed/random_fixed 弹着点从压边变为靠近靶心；small 为等收敛更容易触发官方 3 s 超时。
单发点射下约用弹 **15 发**、命中 14–15 次，相邻两发间隔约 0.9–1.8 s。
若更看重 small 完成率，可放宽 `fire_pixel_tolerance_moving` 到 60–65。
运动靶增益/速率进一步调高（0.45–0.5、2.2–2.5 rad/s）会因图像时延产生振荡，
small 命中反而下降，因此保留稳定参数。

> 官方状态机在 small 只剩最后一个靶且其 3 s 窗口超时时，会把它熄灭且不再选新靶
> （4 active / 1 off / 0 pending）。本节点检测到该死局并持续 0.8 s 后直接停止程序，
> 不修改官方仿真。

识别/位姿精度：静止时灯条中心重投影 RMS 约 **0.6–2 px**，PnP 与圆约束位姿靶心差
约 **0.6–2 cm**；图像处理约 **15–35 ms/帧**。

> `docs/` 中附有技术报告、运行截图与演示视频（`demo/`）。

## 7. 移植到实车

只需修改 `config/autoaim.yaml` 中标定量：

* `camera_offset`、`muzzle_offset`、`pitch_axis_z`、`pitch_link_z`、`yaw_offset_z`：云台/相机/枪口外参；
* `rune_radius`、`rune_hub`、`bar_offset`、`bar_face_offset`：能量机关几何（来自规则/制作图）；
* `bullet_speed` 用 `/gimbal_to_vision` 的实测弹速，或固定为实测均值；
* 灯色阈值在 `light_detector.cpp` 中按实际场馆灯光微调。

## 8. 许可

MIT（仅本算法包）。官方仿真、规则手册版权归赛事组委会所有。
