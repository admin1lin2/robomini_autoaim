# robomini_autoaim —— ROBOMINI 2027 机甲杯能量机关视觉自瞄

> 代码仓库：<https://github.com/admin1lin2/robomini_autoaim>

本仓库是「2027 年机甲杯-机器人对抗赛中期考核标准」**算法考核**部分的完整实现：

| 考核题目 | 分值 | 实现位置 |
|---|---|---|
| 1. 识别能量机关“待激活 / 已激活”灯效并标注 | 10 | `light_detector` + `autoaim_node` 标注图像 |
| 2. 调用相机并实时显示画面 | 10 | `camera_view_node`（OpenCV 实时窗口） |
| 3. 解算待激活靶位姿 + 计算枪管所需转角 | 10 | `pose_solver`（4 灯条排序 PnP）、`kinematics`（弹道/角度） |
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
    │   ├── pose_solver.hpp         # 靶位姿解算（4 灯条排序 PnP）
    │   └── aim_controller.hpp      # 目标跟踪、世界速度预测、开火状态机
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
2. **位姿解算（4 灯条排序 PnP）**：
   - 4 个灯条中心按像素 `x+y` 升序取点，模型四点固定为左上/右上/左下/右下，
     即靶面内边长为 `bar_offset/√2` 的正方形顶点；不再做单射分配、不再求圆约束极角；
   - 用 `cv::solvePnPGeneric`（IPPE，物点取灯条平面 `z=0`）+ LM 精化求靶心世界坐标；
     靶心 = 灯条平面中心 − 外法向 × `bar_face_offset`；
   - 只保留 Z 轴（靶面外法向，指向云台；用 PnP 的 Z 方向校验），X/Y 方向不作要求；
   - 目标 yaw/pitch 定义为“枪口 → 靶心”的方位角（不含弹道补偿）；
   - 若 `x+y` 读序与正方形顶点无法构成刚体对应（靶面滚转使中间两点交换，PnP 重投影超限），
     回退为“从 `x+y` 最小点起、按像素质心同向绕序”的固定绕序（仍不是最优单射）。
3. **图像/云台时间同步**：用 `scripts/sync_calib.py` 以真实靶角重标定图像内容对应的云台
   时刻，当前 `gimbal_state_delay=0.0`；位姿解算直接用图像时刻云台角，PnP 世界靶心
   在云台运动时不再产生 ~0.1 m 径向假漂移。
4. **预测落点**：静止靶 = 靶心世界坐标低通（0.30 s）；运动靶 = 靶心世界坐标 +
   靶心世界速度 × tImpact，其中
   `tImpact = imageAge(决策时刻) + latency(0.04) + flightTime + fireDelay`。
   * `imageAge` 在检测+位姿解算之后、控制决策前按仿真时间测量，自动包含图像传输与处理耗时；
   * `fireDelay` 为“开火指令 → 弹丸出膛”的仿真时延，由 `bullet_count` 反馈测量（首次用
     仿真速率×0.10 s 估算）；
   * 这两项都是墙钟延迟按仿真速率折算的仿真时间，随仿真快慢/launch 方式变化，必须计入；
     否则仿真跑得快时（如先独立起 sim 再起自瞄）预测落点会明显滞后；
   * 世界速度由 PnP 靶心世界坐标的 0.8 s 线性回归得到：至少 4 样本且**时间跨度 ≥0.55 s**
     （仿真帧间隔随渲染负载在 0.02–0.2 s 变化，只看样本数会把 PnP 质心噪声放大成假速度）；
     只在**云台已对准目标**（当前云台角与上一帧目标角误差和 <0.08 rad）且云台角速度
     <1.5 rad/s 时采样；0.15 m 跳变清窗；静止/运动判定带迟滞（0.14 / 0.07 m/s）；
     不写死任何转速。
5. **实际描点与开火**：预测落点按抛物线反解的 yaw/pitch 重投影到相机得到实际描点；
   当前画面里预测落点像素追上实际描点并连续稳定 10 帧后开火；预测落点像素/实际描点
   误差门限为静止 15 px、运动 45 px；单发点射、冷却 1.0 s、单靶最多 4 发、切换前 2.7 s
   停止开火。
6. **云台指令**：跟踪时直接发送抛物线反解的目标 yaw/pitch + 由世界速度差分的角速度/
   角加速度前馈；无目标搜索时用死区 + 一阶平滑 + 速度/加速度限幅的回中指令。
7. **标注（灯效识别结果）**：对**待激活**（4 灯亮）与**已激活**（2 灯亮）靶都画状态圆环 +
   标签——`PENDING / 4 bars lit`（绿）、`ACTIVE / 2 bars lit`（黄）；待激活靶额外画 PnP
   靶心与靶面 Z 轴（指向云台）；并画预测落点（橙，PRED）/实际描点（青，AIM）与连线；
   OFF 靶无灯条不绘制，右上角图例说明。HUD 显示世界坐标、PnP 误差、移动标志、发弹/命中计数。
8. **终止条件**：检测到 small 阶段官方状态机死局（4 已激活/1 熄灭/0 pending）持续
   0.8 s 时直接停止程序；**big 模式已解除限制、不再停止**，按通用瞄准链路继续跟踪/开火
   （未针对 big 做专门调参）。`/rune/state`、`/score` 仅用于 HUD 与停止监测，不参与瞄准/开火。

## 6. 测试结果

2026-12-18 全流程实测（蓝方、`control_mode=auto`、`ammo_mode=unlimited`；一次启动自动
fixed → random_fixed → small → big；含状态标注、切靶防飘与管线时延补偿）：

| 阶段 | 命中 | 用弹 | 阶段得分 | 累计 |
|---|---|---|---|---|
| fixed | 5/5 | 5 | 150（30/发） | 150 |
| random_fixed | 5/5 | 5 | 200（40/发） | 350 |
| small | 5/5 | 5 | 250（50/发） | 600 |
| big（解除限制抽测） | 4/4 | 4 | 240（60/发） | 840 |

`/score`（full_flow4）：`total=600`、`mode_hits=[5,5,5,0]`、`balls_fired=15`（15 发 15 中）；
`/score`（big_test1，运行 140 s 并在 big 继续）：`total=840`、`mode_hits=[5,5,5,4]`、
`balls_fired=19`，节点全程未因 big 停止（由测试脚本结束）；big 参数 a≈0.986、ω≈1.977 rad/s。

* 视频：`demo/full_flow4.mp4`（全流程至 600）、`demo/big_test1.mp4`（全流程并继续打 big，840 分）、
  `demo/small_fix3.mp4`（small 单独 5/5、250 分）；
* 切靶预测：fixed/random_fixed 阶段世界速度估计恒为 0（`|omega|` 均值/最大 0.00/0.00），
  切靶后预测落点不再乱飘；small 阶段 `|omega|` 均值 0.35、最大 0.97 rad/s（真实约 1.05）；
* small 单独复测 5/5（250 分）；fixed 25 s 抽测 4/4；big 不再停止（解除限制后抽测 4 发 4 中）；
* 独立启动 vs bringup（small 模式各 22 s）：两者均 3/3，且 `imageAge≈0.03 s`、
  `tImpact≈0.25 s`、`fireDelay≈0.02–0.03 s`、预测落点前移 ≈7.1–7.5 cm 一致
  （mm 级差异来自各自目标窗口相位），不再出现独立启动滞后；
* 识别/位姿精度：静止时灯条中心重投影 RMS 约 **0.05–0.2 px**；PnP 靶心重复性约 **1–2 cm**
  （含 1 px 量级检测噪声；图像/云台时间同步偏差会直接放大为径向误差）；
* 切靶预测乱飘的根因与修复：原世界速度回归只按 4 个样本、未约束时间跨度，仿真帧间隔随
  渲染负载变化（0.02–0.2 s），高帧率时 4 样本仅 ~0.1 s，PnP 质心噪声被放大成
  0.2–0.4 m/s 假速度；现要求**回归时间跨度 ≥0.55 s** 且**云台已对准目标**才采样；
* small 预测滞后的根因与修复：旧提前时间只含“回调开始时的图像年龄 + 固定 0.04 s”，
  漏掉检测/解算耗时与“开火指令→出膛”的发射管线时延；这两项是墙钟耗时，按仿真速率折算
  成仿真时间，独立启动（sim 跑得快）时可达 0.1–0.2 s 而 bringup 时很小，所以只在独立
  启动下明显滞后。现改为实测（决策时刻 imageAge + bullet_count 反馈测 fireDelay）。

> 官方状态机在 small 只剩最后一个靶且其 3 s 窗口超时时，会把它熄灭且不再选新靶
> （4 active / 1 off / 0 pending）。本节点检测到该死局并持续 0.8 s 后直接停止程序，
> 不修改官方仿真。

> `docs/` 中附有技术报告、运行截图与演示视频（`demo/`）。

## 7. 移植到实车

只需修改 `config/autoaim.yaml` 中标定量：

* `camera_offset`、`muzzle_offset`、`pitch_axis_z`、`pitch_link_z`、`yaw_offset_z`：云台/相机/枪口外参；
* `rune_radius`、`rune_hub`、`bar_offset`、`bar_face_offset`：能量机关几何（来自规则/制作图）；
* `bullet_speed` 用 `/gimbal_to_vision` 的实测弹速，或固定为实测均值；
* 灯色阈值在 `light_detector.cpp` 中按实际场馆灯光微调。

## 8. 许可

MIT（仅本算法包）。官方仿真、规则手册版权归赛事组委会所有。
