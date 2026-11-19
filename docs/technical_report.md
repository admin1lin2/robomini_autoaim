# ROBOMINI 2027 机甲杯 · 能量机关视觉自瞄技术报告

> 对应考核：2027 年机甲杯-机器人对抗赛中期考核 **算法方向**
>
> 实现：C++17 + ROS 2 Jazzy + OpenCV；未修改官方下发的 ROS 2 / Gazebo 仿真环境。
>
> 代码：`autoaim_ws/src/robomini_autoaim`　演示：`demo/autoaim_demo.mp4`

---

## 1. 任务与约束

算法考核包含四项：

1. 识别能量机关“待激活 / 已激活”两种灯效并在图像中标注；
2. 调用相机并实时显示相机画面；
3. 解算待激活靶的位姿，并计算枪管由当前朝向瞄准目标所需的转角；
4. 将算法部署到官方仿真环境，实现对各个阶段能量机关的击打。

规则手册 5.5.4 给出的灯效定义是全部算法逻辑的起点：

| 状态 | 灯条组合 | 是否可命中 |
|---|---|---|
| 未激活 / 未选中 | 上、下、左、右 4 条全灭 | 否 |
| 待激活 pending | 4 条全部点亮 | 是（当前唯一有效目标） |
| 已激活 active | 仅左、右 2 条（切向）点亮 | 否（本轮不再被选中） |

约束：

* 不能改动官方 `ros2_ws`、`gz_plugins`、`worlds`、`assets` 中任何源码或资源；
* 只使用官方给定的视觉↔云台接口（`/camera/*`、`/gimbal_to_vision`、`/vision_to_gimbal`）；
* 不依赖 `/rune/state`、`/score` 等裁判侧接口做控制（它们只用于 HUD 显示）；
* 除 ROS 2 / OpenCV 外不引入其他第三方库。

因此本实现把算法包放在**独立工作区** `autoaim_ws`，只依赖官方包 `robomini_interfaces`
的消息定义；官方仿真按原样启动。

---

## 2. 系统总体设计

![系统流水线](figures/architecture.png)

节点 `autoaim_node` 以相机图像为驱动，每帧执行：

```
图像 + 相机内参 + 图像时刻云台角
  → 颜色分割 / 形状过滤 / 灯条聚类
  → pending / active 灯效判定
  → 待激活靶位姿解算（圆约束 + PnP 校验）
  → 弹道 + 提前量 → 云台角
  → 开火状态机 → /vision_to_gimbal
```

`camera_view_node` 独立订阅 `/camera/image_raw` 与 `/autoaim/annotated`，用 OpenCV
窗口实时显示，并可把标注画面录制成 mp4。

---

## 3. 坐标系统与云台正运动学

### 3.1 世界与安装

* 世界系 Z 向上；蓝方在 `-Y` 侧，发射架 `base_link` 位于 `(0, -2.07, 0.31)`，朝向 `yaw=0`；
  红方在 `+Y` 侧，`yaw=π`。
* yaw 关节绕 Z，pitch 关节绕 X；枪管在 `pitch_link` 中沿 `+Y`。
* 相机 sensor 相对 `pitch_link` 为 `(0, 0.036, 0.075)`，偏航 90°，光轴沿 `pitch_link +Y`。

官方 SDF 中 `pitch_joint` 的 `<pose>` 是相对 **child link** 定义的，直接按“相对 parent”
计算会得到错误的云台末端位置。我们用 `gz model` / `/world/.../pose/info` 实测了
`pitch_link` 随俯仰角的位置，标定出：

```
pitch 轴在 yaw_link 系 z = 0.29
pitch_link 在 yaw_link 系 z = 0.145
```

于是

```
p_pitch = p_base + R_base·( [0,0,0.04]
          + Rz(yaw)·( [0,0,0.29] + Rx(pitch)·[0,0,-0.145] ) )
R_world_pitch = R_base·Rz(yaw)·Rx(pitch)
p_camera = p_pitch + R_world_pitch·[0, 0.036, 0.075]
p_muzzle = p_pitch + R_world_pitch·[0, 0.095, 0]
d_barrel = R_world_pitch·[0, 1, 0]
```

相机光学系（X 右 / Y 下 / Z 前）相对 pitch_link 的旋转为

```
R_pitch_optical = [1 0 0; 0 0 1; 0 -1 0]
```

### 3.2 标定验证

把已知靶心/灯条 3D 点用上述 FK 投影到图像，与检测到的灯条中心比较：

* 云台静止时，4 根灯条中心重投影 RMS **0.62 px**（`captures/static_check.py` 的结果）；
* 使用官方 `/rune/state` 的靶角作为真值做对照，可以确认 FK 与相机外参正确。

这一步是后续所有位姿/角度精度的基础。

---

## 4. 灯效识别（考核题目 1）

### 4.1 颜色模型

官方仿真的灯条材质是“本色 + 高发光”，蓝方灯条在图像中约为 BGR `(255,159,0)`；
而场地蓝色标线约为 `(248,0,0)`，其抗锯齿边缘约为 `(222,98,98)`。仅用“蓝通道高”
会把场地标线误检为灯条，因此采用**通道关系**而不是单通道阈值：

```
蓝方：B > 140 且 G > 35 且 G < 0.85·B 且 R < 0.6·B 且 G - R > 40
红方：R > 140 且 G > 25 且 G < 0.85·R 且 B < 0.6·R
```

其中 `G - R > 40` 是关键判据：灯条是青蓝色（G 明显大于 R），场地标线是纯蓝/灰蓝
（G≈R），可以稳定区分。红方灯条的 G/B 差异较小，实车可按场馆灯光再标定。

### 4.2 灯条与靶聚类

1. `findContours` + `minAreaRect`：按面积、长短边、长宽比、填充率过滤，得到灯条；
2. 按灯条中心距离做并查集聚类，阈值取 `3.2 × max(灯条长边)`（并限制在 28–110 px）；
3. 每个聚类内：
   * **≥3 根灯条** → `PENDING`（4 根全亮；遮挡时可能只看到 3 根）；
   * **2 根灯条** → `ACTIVE`（仅左右切向 2 根亮）。

聚类间距远小于相邻靶心间距（半径 350 mm、相邻 72°，弦长约 411 mm），不会把
相邻靶合并；灯条方向（长轴）也一并保留，供位姿解算打破 90° 二义性。

### 4.3 标注

`autoaim_node` 在图像上绘制：

* 灯条中心小圆点、靶中心十字、外接圆；
* `PENDING`（绿色）/ `ACTIVE`（黄色）标签；
* 距离、极角、重投影误差、PnP 偏差；
* 左上角 HUD：状态机、当前/目标云台角、瞄准偏差、弹道飞行时间、发弹/命中计数；
* 右上角图例。

![PENDING 识别与位姿解算（静止靶，重投影 1.25 px，PnP 偏差 0.6 cm）](figures/detection_pending.png)

![固定靶阶段同框：PENDING（4 根）与 ACTIVE（左右 2 根），左上角为状态/角度/弹道 HUD](figures/states_demo.png)

---

## 5. 待激活靶位姿解算（考核题目 3）

### 5.1 圆约束位姿解算

规则与官方模型给出：5 个靶心位于半径 `R=0.35 m` 的圆上，圆心
`hub=(0, ∓0.116, 0.928)`；每个靶面法向指向本方发射架；灯条中心在靶面内沿径向/切向
各偏移 `a=0.0475 m`，并向发射架方向前移 `0.007 m`。

于是靶心与灯条在世界系中只由**一个参数 θ**（靶心绕 hub 的极角）决定：

```
C(θ) = hub + R·[cosθ, 0, sinθ]
e_r   = [cosθ, 0, sinθ]      e_t = [-sinθ, 0, cosθ]
n     = [0, ∓1, 0]           （蓝/红）
bars  = C + n·0.007 ± a·e_r ，C + n·0.007 ± a·e_t
```

对 θ 做一维搜索（粗搜 3°，再局部细化），代价为观测灯条中心到模型灯条中心重投影的
平方距离；同时加入**灯条长轴方向一致性项**：

```
cost = Σ ( ||u_obs - u_model||² + w·Δangle² )，w = 6000 px²/rad²
```

方向项可以打破四根灯条构成的 90° 旋转对称，使 θ 唯一、稳定。跟踪阶段用上一帧 θ
作为先验做 ±0.35 rad 局部搜索；若局部代价明显偏大（目标切换/先验过期），自动回退全局搜索。
这既降低计算量，也避免运动过程中偶发的错误跳变。

### 5.2 独立 PnP 校验

把四根灯条中心视为共面特征点，取目标系

```
X = 切向，Y = 法向，Z = X×Y
```

模型点为 `(±a, 0.007, 0)`、`(0, 0.007, ±a)`。用 `cv::solvePnPGeneric`
（`SOLVEPNP_IPPE`）得到两组解，按“法向朝向相机（n·t<0）+ 重投影最小”筛选，
再用 `solvePnPRefineLM` 精化。

PnP 结果与圆约束结果的靶心差 `pose_delta` 一并输出到 `/autoaim/rune` 与 HUD，
作为位姿正确性的独立校验；静止时该差值通常为 **0.6–2 cm**。

### 5.3 输出

`/autoaim/rune`（`RuneObservation`）中每个靶包含：

* 灯效状态、灯条数、像素中心；
* 靶心世界坐标、法向、旋转矩阵（可转四元数）、极角 θ、距离；
* 圆约束重投影 RMS、PnP 结果与偏差。

---

## 6. 枪管转角与弹道解算

### 6.1 重力补偿

弹丸初速 `v` 由 `/gimbal_to_vision.bullet_speed` 给出（仿真 12 m/s），忽略空气阻力。
从枪口到目标的水平距离 `d`、高度差 `h`，平射解：

```
tanθ = ( v² - sqrt( v⁴ - g(g d² + 2 h v²) ) ) / (g d)
```

枪口位置随 pitch 变化，因此用 3~6 次迭代：先由当前枪口算方向/俯仰，再用新俯仰更新
枪口，直到收敛。输出云台 yaw/pitch、飞行时间与水平距离。

### 6.2 两种瞄准链路

* **静止靶（fixed / random_fixed）**：位姿可信时直接用世界坐标 + 弹道解算，
  精度最高；云台“停稳再更新指令”，避免图像时延导致极限环。
* **运动靶（small）**：yaw 用**像素误差视觉伺服**，pitch 用**预测目标位置 + 世界弹道**。
  期望像素由枪管/相机固连关系与弹道下坠决定：

  ```
  u_des = cx
  v_des = cy + fy·(dz + drop) / (R + dy)
  drop  = ½ g t_flight²
  ```

  yaw 以 `u_des` 为期望点做像素伺服，并叠加“平滑后的目标角速度 × 飞行时间”作为提前量；
  pitch 则把目标极角外推到“图像时延 + 伺服延迟 + 飞行时间”后的位置，再用世界坐标弹道
  解算。这样既保留了视觉伺服对 bearing 误差的鲁棒性，又避免了垂直方向像素伺服在
  目标快速上下移动时的过冲。

* **云台指令整形（抑制抖动）**：所有解算角都要经过 `updateShapedCommand()`：
  死区（0.15°）+ 一阶平滑（0.10 s）+ 速度限幅 + 加速度限幅（5 rad/s²）。
  它保证指令角速度连续、没有大角度跳变，从根上消除“每帧直接赋解算角”带来的抖动；
  速度前馈直接取整形后的指令角速度，不再叠加原始云台反馈速度。

---

## 7. 云台控制与自动打靶状态机

节点内部状态：

```
ACQUIRE  ── 无 pending ──> 搜索姿态（yaw≈0, pitch≈0.3，小幅扫描）
   │
   ▼ 检测到 pending
TRACK    ── 位姿/像素误差收敛 ──> FIRE
   │                                  │
   └──────── 目标切换/丢失 <──────────┘
```

关键门控：

1. **图像时刻云台角**：用 IMU 四元数（200 Hz）提取 pitch_link 姿态，按相机渲染时延
   在云台历史中查表，降低 20 Hz 关节状态量化误差；
2. **停稳再更新**（静止靶）：只有云台关节角速度足够小才更新指令，且指令角速度/角加速度
   双重限幅；
3. **指令整形**：死区 + 一阶平滑 + 速度/加速度限幅，避免云台“抖”和“冲”；
4. **开火判据**：静止靶“角度误差 + 像素误差 + 停稳 ≥ 3 帧”；运动靶“像素误差（扣除
   提前量残差）≥ 3 帧”；
5. **保护**：单靶最多 4 发；待激活靶 3 s 切换前停止开火；无目标时回搜索姿态；
6. **终止条件**（按队伍要求）：检测到官方状态机在 small 阶段出现“4 已激活 / 1 熄灭 /
   0 pending”的死局并持续 0.8 s，或进入 big 模式时，直接 `rclcpp::shutdown()`
   停止程序（不再空转）；launch 通过 `on_exit=Shutdown` 同步关闭显示节点。
7. 发弹数从 `/gimbal_to_vision.bullet_count` 读取，命中通过“原待激活靶位置出现 2 根
   已激活灯条”在视觉上确认。

`/rune/state`、`/score` 仅用于 HUD 显示和上述终止条件监测，不参与任何瞄准/开火决策。

---

## 8. 部署与实验

### 8.1 环境

* Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic 8.15
* 官方仿真：`ros2 launch robomini_sim sim.launch.py`（无 GUI、蓝方、auto 分值、unlimited 弹量）
* 算法：`ros2 launch robomini_autoaim autoaim.launch.py`
* 硬件：Lenovo Legion Y7000（GTX 1060，软件渲染/EGL），12 核

### 8.2 单帧性能

| 项目 | 数值 |
|---|---|
| 图像 | 1280×720，约 28–30 Hz |
| 灯条检测 | 3–6 ms |
| 圆约束位姿（局部搜索） | 8–20 ms |
| PnP | < 1 ms |
| 整帧处理 | 15–35 ms |

### 8.3 精度

| 指标 | 数值 |
|---|---|
| 灯条中心重投影 RMS（静止） | 0.6–2 px |
| 圆约束 vs PnP 靶心差 | 0.6–2 cm |
| 靶心距离误差（由圆约束保证） | < 1 cm |
| 静止靶命中 | 5/5（fixed）、5/5（random_fixed） |

### 8.4 实测结果

一次完整运行（`/score`）：

| 阶段 | 命中 | 用弹 | 说明 |
|---|---|---|---|
| fixed | 5/5 | ~5 | 全自动完成，裁判自动推进 |
| random_fixed | 5/5 | ~5 | 全自动完成 |
| small | 5/5 | ~10 | 运动靶，全自动完成；进入 big 后程序按配置停止 |
| big | 不处理 | – | 按队伍要求不实现，进入即停止程序 |

一次完整运行的 `/score` 为 **600**：fixed 5×30=150，random_fixed 5×40=200，
small 5×50=250。三个可控阶段均全自动完成。

静止靶“一发一中”主要来自：高精度圆约束位姿 + 世界坐标弹道 + 停稳后开火。
运动靶的关键改进是：yaw 像素伺服 + 平滑提前量，pitch 用预测位置的世界弹道解算；
同时对云台指令做死区/平滑/加速度限幅。由此 small 从 4/5 提升到 5/5，云台也不再
出现明显抖动。

需要说明：官方状态机在 small 阶段只剩最后一个未激活靶、且该靶 3 s 窗口超时时，
会把它熄灭且不再选新靶（4 active / 1 off / 0 pending），这是官方仿真侧的状态机行为；
本节点检测到该死局后按队伍要求直接停止程序，不修改官方仿真。

---

## 9. 不足与改进方向

1. **图像时延在线估计**：目前用固定时延查表；可在云台匀速运动时用“圆约束重投影误差
   最小”在线辨识渲染时延，进一步降低运动靶的相位误差。
2. **更稳的视觉伺服**：用像素域的卡尔曼滤波估计目标像素速度，替代一阶平滑差分；
   同时把云台伺服建模为一阶滞后，设计 Smith 预估器，进一步减小跟踪滞后。
3. **big 模式**：按队伍当前需求不实现；若要扩展，可把 `a sin(ωt)+b` 拟合成前馈，
   并复用本报告的预测/弹道框架。
4. **多线程**：检测与位姿解算分线程，缩短端到端时延；目前单线程约 15–35 ms。
5. **红方/实车标定**：红方灯条颜色与蓝方不同，实车还需要标定相机内参/畸变与云台外参。

---

## 10. 复现命令

```bash
# 构建
cd autoaim_ws
source /opt/ros/jazzy/setup.bash
source <官方仿真>/ros2_ws/install/setup.bash
colcon build --symlink-install
source install/setup.bash

# 运行
ros2 launch robomini_sim sim.launch.py                 # 终端 A
ros2 launch robomini_autoaim autoaim.launch.py         # 终端 B

# 只识别、不开火
ros2 launch robomini_autoaim autoaim.launch.py fire:=false

# 录制标注视频
ros2 launch robomini_autoaim autoaim.launch.py display:=false record:=true \
    record_path:=/tmp/autoaim.mp4

# 强制测试某个阶段
ros2 service call /rune/set_mode robomini_interfaces/srv/SetRuneMode \
    "{mode: small, a: 0.0, omega: 0.0}"
```

---

## 附录 A：主要参数（`config/autoaim.yaml`）

| 参数 | 含义 | 默认 |
|---|---|---|
| `camera_offset` | 相机在 pitch_link 系的位置 | `[0,0.036,0.075]` |
| `muzzle_offset` | 枪口在 pitch_link 系的位置 | `[0,0.095,0]` |
| `pitch_axis_z` / `pitch_link_z` | 俯仰轴/连杆 z 偏置 | 0.29 / 0.145 |
| `rune_radius` / `bar_offset` | 靶心圆半径 / 灯条偏移 | 0.35 / 0.0475 |
| `bullet_speed` / `gravity` | 弹速 / 重力 | 12 / 9.8 |
| `max_cmd_rate` | 云台指令角速度限幅 | 1.0 rad/s |
| `fire_pixel_tolerance` | 运动靶开火像素容差 | 38 px |
| `fire_tolerance_deg` | 静止靶角度容差 | 1.2° |
| `max_shots_per_target` | 单靶最大发弹 | 4 |

## 附录 B：文件与职责

| 文件 | 职责 |
|---|---|
| `light_detector.cpp` | 颜色分割、连通域、灯条/靶聚类、灯效判定 |
| `pose_solver.cpp` | 圆约束 θ 搜索、PnP、重投影误差 |
| `kinematics.cpp` | 云台 FK、相机/枪口、弹道、能量机关几何 |
| `aim_controller.cpp` | 目标跟踪、角速度、提前量、开火状态机 |
| `autoaim_node.cpp` | ROS 接口、主循环、HUD/标注、消息发布 |
| `camera_view_node.cpp` | 相机实时显示与录制 |
