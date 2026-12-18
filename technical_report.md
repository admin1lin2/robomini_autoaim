# ROBOMINI 2027 机甲杯 · 能量机关视觉自瞄技术报告

> 对应考核：2027 年机甲杯-机器人对抗赛中期考核 **算法方向**
>
> 实现：C++17 + ROS 2 Jazzy + OpenCV；未修改官方下发的 ROS 2 / Gazebo 仿真环境。
>
> 代码仓库：<https://github.com/admin1lin2/robomini_autoaim>　演示：`autoaim_demo.mp4`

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
  → 待激活靶位姿解算（4 灯条排序 PnP + 图像/云台同步）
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
相邻靶合并；灯条长轴方向一并保留。待激活靶关联见 5.1（像素 x+y 升序 + 固定模型点）。

### 4.3 灯效识别结果标注

`autoaim_node` 在图像上标注灯效识别结果（考核题目 1）：

* **待激活 PENDING（绿）**：4 根灯条全亮。靶面外接圆环 + 标签 `PENDING` + `4 bars lit`；
  另画 PnP 靶心十字与靶面 Z 轴（指向本方云台）；
* **已激活 ACTIVE（黄）**：仅 2 根切向灯条亮。同样画外接圆环 + `ACTIVE` + `2 bars lit`，
  不再画位姿轴（2 根灯条不足以解算完整位姿）；
* **未点亮 OFF**：无灯条，不在检测结果中；右上角图例注明 `OFF = 0 bars lit (not drawn)`；
* **预测落点（橙，PRED）/ 实际描点（青，AIM）**：仅对当前待激活靶绘制，连线即瞄准误差；
* 圆环半径按“灯条中心到像素质心的平均距离 × 靶面半径/灯条偏移”自适应估计，远近视距下
  都能贴合靶面；标签在图像边缘会自动夹紧；
* 左上角 HUD：状态机、当前/目标云台角、靶心世界坐标、距离、飞行时间、移动标志、
  PnP 重投影误差、发弹/命中计数。

圆环与 `PENDING/ACTIVE` 标签直接对应题目 1 的“识别两种灯效并标注识别结果”；PRED/AIM、
Z 轴和 HUD 为瞄准/位姿调试信息，不遮挡状态标注。

![左：fixed（4 个 ACTIVE + 1 个 PENDING）；右：small 跟踪——状态圆环/标签、Z 轴、PRED/AIM](figures/states_demo.png)

---

## 5. 待激活靶位姿解算（考核题目 3）

### 5.1 4 灯条数据关联

规则与官方模型给出：5 个靶心位于半径 `R=0.35 m` 的圆上，圆心 `hub=(0,∓0.116,0.928)`；
靶面法向始终指向本方发射架；4 根灯条中心在靶面内位于 `±径向`、`±切向` 偏移
`a=0.0475 m`，并沿法向朝发射架前移 `h=0.007 m`。这 4 个点恰好是一个正方形的四个顶点
（边长 `a√2`，相对径向/切向轴旋转 45°）。

程序不再对 θ 做一维搜索，也不再做“最优单射”分配：

1. 4 个观测灯条中心按像素 `x+y` 升序取点（并列时取 y 较小者）；
2. 模型 4 点固定为左上、右上、左下、右下：`(-s,+s,0)`、`(+s,+s,0)`、`(-s,-s,0)`、
   `(+s,-s,0)`，`s=a/√2`，Z 轴指向云台；
3. IPPE + LM 求位姿；若 `x+y` 读序因靶面滚转使中间两点交换而构成镜像对应（重投影超限），
   回退为“从 `x+y` 最小点起、按像素质心同向绕序”的固定绕序（左上、右上、右下、左下）。
   它只差一个绕靶面法向的固定旋转，不影响靶心与 Z 轴；回退是确定性的，不是最优单射。

> 早期版本使用圆约束 θ 一维搜索 + 最优单射分配；`bestTheta` 在云台晃动/图像时延时
> 不稳定，是位姿抖动的主要来源，已整体删除。

### 5.2 PnP、靶心与 Z 轴

模型点取灯条平面 `z=0`（IPPE 要求物点共面于 z=0；若把 `h` 写进模型点，IPPE 会产生
镜像/翻转解，实测重投影可达 10–36 px）。IPPE 给出两组解，取“点在相机前方 + 模型 Z 指向
相机（朝向云台）+ 重投影最小”的解，再用 `solvePnPRefineLM` 精化。

* **靶心**：PnP 原点在灯条平面，靶心（靶面中心）在灯条平面后方法向 `h` 处：
  `centerWorld = barPlaneCenter − outwardNormal × bar_face_offset`；
* **Z 轴**：取规则已知外法向（指向本方云台，即 `Rworld` 第三列），并用 PnP 得到的 Z 方向
  点积 >0.5 校验；X/Y 由 PnP 面内方向正交化得到，仅用于绘制/调试，不要求指向；
* **目标 yaw/pitch**：定义为“枪口 → 靶心”的方位角（`centerWorld` 与由相机位姿反推的枪口
  位置求 `atan2`），不含弹道补偿。

**图像/云台时间同步**：PnP 世界坐标对相机角与图像曝光时刻的同步非常敏感。用
`scripts/sync_calib.py`（已知真实靶角 + 4 灯条像素，反求图像内容对应的云台角）重标定后，
当前 `gimbal_state_delay=0.0`（图像与接收时刻云台角吻合在 0–20 ms 内）。此前的 `-0.06 s`
会让运动中的靶心沿径向产生约 0.1 m 的假位移，是 fixed 靶在云台运动时震荡的主因。

有效性门限：重投影 ≤5 px；靶心 `y` 与 `hub.y` 差 ≤0.20 m；距离 0.8–8 m；相机系深度
>0.5 m；PnP Z 与外法向点积 >0.5。不再使用环上极角/圆约束。

### 5.3 输出

`/autoaim/rune`（`RuneObservation`）中每个待激活靶包含：灯效状态、灯条数、像素质心；
PnP 靶心世界坐标、靶面旋转/外法向、距离；枪口→靶心方位 `yaw/pitch`；PnP 重投影 RMS；
`pnp_valid`；`theta` 字段保留但恒 0（不再由位姿解算输出；仅 `AimStatus.target_theta`
作为 HUD 显示由靶心世界坐标反算）。ACTIVE 靶只发布像素质心与状态，不再做环上极角投影。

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

### 6.2 瞄准链路（预测落点 → 实际描点）

1. **预测落点（世界坐标）**
   * 静止靶（fixed / random_fixed）：取本帧 PnP 靶心世界坐标的 0.30 s 低通（抑制检测噪声）；
   * 运动靶（small）：`impactWorld = centerWorld + worldVel × tImpact`，
     其中 `tImpact = imageAge(决策时刻) + latency(0.04) + flightTime + fireDelay`：
     `imageAge` 在检测/位姿解算之后、控制决策前按仿真时间测量（含图像传输与处理耗时）；
     `fireDelay` 为“开火指令→弹丸出膛”的仿真时延，由 `/gimbal_to_vision.bullet_count`
     增加时的样本时刻减开火时刻测得（EMA，首次按仿真速率×0.10 s 估算）。两者都是
     墙钟耗时按仿真速率折算的仿真时间，随仿真快慢/launch 方式变化；
   * `worldVel` 由 PnP 靶心世界坐标 `(x,z)` 的历史线性回归得到：窗口 0.8 s、至少 4 个样本
     且**时间跨度 ≥0.55 s**；只在位姿可信、云台已对准目标（当前云台角与上一帧目标角
     误差和 <0.08 rad）且云台角速度 <1.5 rad/s 时采样；相邻样本跳变 >0.15 m 清窗；
     最大 1.2 m/s；运动/静止判定带迟滞（进入 0.14 m/s、退出 0.07 m/s）；0.5 s 无更新
     则速度清零。不写死任何转速。
     > **切靶乱飘的教训**：仿真帧间隔随渲染负载变化（0.02–0.2 s）。若只按“4 个样本”
     > 回归，高帧率时 4 样本仅约 0.1 s，PnP 质心 1–2 cm 抖动会被放大成 0.2–0.4 m/s 的
     > 假世界速度，切靶/云台调转后预测落点乱飘（不同 launch 方式/不同帧率下表现不同）。
     > 现同时要求最小时间跨度 0.55 s 与云台对准门限：切靶阶段不采样，fixed/random_fixed
     > 阶段 `|omega|` 实测恒为 0，small 阶段仍能在稳定跟踪后得到 ~0.9 rad/s 的角速度。
     >
     > **small 预测滞后的教训（独立启动 vs bringup）**：旧实现用“图像回调开始时刻的
     > `imageAge` + 固定 `latency=0.04 s`”，漏掉了检测/解算处理耗时与“开火指令→弹丸
     > 出膛”的发射管线时延。这两项都是墙钟耗时，按仿真实时倍率折算为仿真时间：bringup
     > 时 sim+自瞄同启、CPU 渲染慢，折算后很小；先独立起 sim 再起自瞄（sim 跑得快）时
     > 折算后可达 0.1–0.2 s，预测落点因此明显滞后。现改为实测：`imageAge` 在决策时刻
     > 测量、`fireDelay` 由 `bullet_count` 反馈测量（首次按 simRate×0.10 s 估算）；
     > 两种启动方式实测 `imageAge≈0.03 s / tImpact≈0.25 s / fireDelay≈0.02–0.03 s`，
     > 提前量一致、small 均 3/3。
2. **目标 yaw/pitch**：对预测落点 + 枪口位置做抛物线平射解（3–6 次迭代），得
   `yawSet/pitchSet`。角速度/角加速度由“预测落点按 worldVel 前移 dt 再解一次抛物线”
   差分得到并限幅。
3. **实际描点**：把预测落点按 `(yawSet, pitchSet)` 的相机位姿重投影到当前相机，得 `expPx`
   （AIM）；预测落点在当前相机下的投影为 `predPx`（PRED）。
4. **云台指令**：跟踪时直接发布 `yawSet/pitchSet` + 角速度/角加速度前馈；
   无目标搜索时用回中/小幅扫描指令（死区 + 一阶平滑 + 速度/加速度限幅）。
5. **开火判据**：`pixelErr = |predPx − expPx| < 15 px`（静止）/`45 px`（运动），
   且位姿可信、跟踪 ≥5 帧、连续稳定 ≥10 帧；单发点射、冷却 1.0 s、单靶 ≤4 发；
   运动靶距切换 >2.7 s 时停止开火。

> **为何预测落点不再用环上 θ/ω**：2026-12-17 的同步问题定位表明，早期预测点落在靶后
> 的主要原因是 `thetaEst` 滞后 + 位置/角速度估计被图像-云台时延污染。改用 PnP 靶心世界
> 坐标 + 世界速度回归后，预测落点由目标自身运动决定（不依赖云台当前朝向），
> 实测 small 5/5。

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

1. **图像时刻云台角**：用 IMU 四元数（200 Hz）提取 pitch_link 姿态，按 `gimbal_state_delay`
   在云台历史中查表（重标定为 0.0），降低 20 Hz 关节状态量化误差并保证图像/云台时间一致；
   同时估计仿真速率（仿真时间/墙钟时间）用于首次开火的发射管线时延估算；
   节点记录开火时刻，`/gimbal_to_vision` 的 `bullet_count` 增加时用其样本时刻减开火时刻
   得到 `fireDelay`（EMA），用于运动靶提前时间；
2. **目标选择/切换**：选重投影最小的 pending；像素跳变 >180 px，或位姿可信且云台角速度
   <1.2 rad/s 时靶心世界坐标跳变 >0.30 m 视为目标切换；
3. **预测落点与描点**：见 6.2（静止靶靶心低通 0.30 s；运动靶世界速度外推）；
4. **开火门控**：`pixelErr < 15/45 px` + 位姿可信 + 跟踪 ≥5 帧 + 连续稳定 ≥10 帧；
   运动靶切换前 2.7 s 停火；单靶 ≤4 发；
5. **单发点射**：`single_shot=true`，每次满足条件只发 1 颗，随后强制冷却
   `shot_cooldown=1.0 s`（覆盖弹丸飞行 + 裁判判定 + 视觉确认）；
6. **保护**：无目标时回搜索姿态；待激活靶约 3 s 切换；单靶最多 4 发；
7. **终止条件**：small 阶段出现“4 已激活 / 1 熄灭 / 0 pending”死局并持续 0.8 s 时，直接
   `rclcpp::shutdown()` 停止程序（不再空转）；**big 模式已解除停止限制**，节点按通用瞄准
   链路继续跟踪/开火（未针对 big 做专门调参）；launch 通过 `on_exit=Shutdown` 同步关闭显示节点；
8. 发弹数从 `/gimbal_to_vision.bullet_count` 读取，命中通过“原待激活靶位置出现 2 根
   已激活灯条”在视觉上确认（阶段切换瞬间可能漏计，得分以 `/score` 为准）。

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
| 图像 | 1280×720；本机无 GPU 时 CPU 渲染（llvmpipe）约 8–10 Hz |
| 灯条检测 | 3–6 ms |
| 4 灯条排序 PnP（IPPE + LM，最多 2 次） | < 1 ms |
| 整帧处理 | 25–35 ms |

### 8.3 精度

| 指标 | 数值 |
|---|---|
| 灯条中心重投影 RMS（静止） | 0.05–0.2 px |
| PnP 靶心重复性（静止） | 约 1–2 cm（1 px 检测噪声下 1–8 cm） |
| 运动靶 PnP 靶心误差 | 取决于图像/云台时间同步；标定后约 1–3 cm |
| 位姿有效性 | 重投影 ≤5 px、平面 y 差 ≤0.20 m、Z 朝云台 |

### 8.4 实测结果

2026-12-18 全流程实测（blue、`control_mode=auto`、`ammo_mode=unlimited`；一次启动自动
fixed → random_fixed → small → big；含状态标注、切靶防飘与管线时延补偿）：

| 阶段 | 命中 | 用弹 | 阶段得分 | 累计 |
|---|---|---|---|---|
| fixed | 5/5 | 5 | 150（30/发） | 150 |
| random_fixed | 5/5 | 5 | 200（40/发） | 350 |
| small | 5/5 | 5 | 250（50/发） | 600 |
| big（解除限制抽测） | 4/4 | 4 | 240（60/发） | 840 |

`/score`（full_flow4）：`total=600`、`mode_hits=[5,5,5,0]`、`balls_fired=15`（15 发 15 中）；
`/autoaim/aim_status` 905 帧：FIRE 15 帧（每次开火 1 帧）、视觉命中计数 14（阶段切换漏计 1 次）。
`/score`（big_test1，运行 140 s 并在 big 继续）：`total=840`、`mode_hits=[5,5,5,4]`、
`balls_fired=19`；节点全程未因 big 停止（由测试脚本结束）；big 参数 a≈0.986、ω≈1.977 rad/s。

* 视频：`demo/full_flow4.mp4`（全流程至 600，含状态标注）；`demo/big_test1.mp4`（全流程并继续
  打 big，840 分）；`demo/small_fix3.mp4`（small 单独 5/5、250 分）；
* 切靶预测：fixed 阶段 `|omega|` 均值/最大 = 0.00/0.00，random_fixed = 0.00/0.00（切靶不再
  误判为运动，预测落点不乱飘）；small 阶段 `|omega|` 均值 0.35、最大 0.97 rad/s；
* 独立启动 vs bringup（small 各 22 s，display=true）：均 3/3=150 分；实测 `imageAge≈0.03 s`、
  `tImpact≈0.25 s`、`fireDelay≈0.02–0.03 s`、预测落点前移 7.1–7.5 cm 基本一致；
* fixed 25 s 抽测 4/4（120，时长不足）；small 单独复测 5/5；big 解除限制后抽测 4 发 4 中
  （+240，累计 840），节点在 big 中持续运行、不再停止；
* 运动靶：预测落点位于靶标运动方向前方（PRED 在靶心前方，开火时前移 ≈7.3 cm），AIM 为其
  重投影；云台提前指向预测落点，5 发 5 中。

静止靶“一发一中”来自：PnP 靶心 + fixed 靶心低通 + 世界坐标弹道 + 实际描点对齐；
运动靶“一发一中”来自：PnP 靶心 + 世界速度外推 + 抛物线 + 实际描点对齐。

需要说明：官方状态机在 small 阶段只剩最后一个未激活靶、且该靶 3 s 窗口超时时，
会把它熄灭且不再选新靶（4 active / 1 off / 0 pending），这是官方仿真侧的状态机行为；
本节点检测到该死局后按队伍要求直接停止程序，不修改官方仿真。

---

## 9. 不足与改进方向

1. **图像/云台时延在线估计**：`gimbal_state_delay` 仍为固定标定值 0.0；提前量里的
   `imageAge`（决策时刻）与 `fireDelay`（bullet_count 反馈）已实测。可在云台匀速运动时用
   “4 灯条重投影误差最小”在线辨识图像-云台时延，进一步降低 PnP 世界坐标残差。
2. **3 灯条遮挡**：当前要求 4 根灯条完整；可扩展 P3P，或在丢帧时短暂保持上一帧位姿。
3. **x+y 读序的镜像回退**：纯 x+y 读序在靶面滚转使中间两点交换时会成为镜像对应；
   当前用固定绕序回退（不做最优单射），可进一步做几何一致性选择。
4. **世界速度估计**：当前用 0.8 s 线性回归 + 最小时间跨度 0.55 s + 云台对准门限；可改用
   沿旋转圆的角速度/切向模型或卡尔曼滤波，降低运动方向相位滞后。
5. **big 模式**：已解除停止限制，通用世界速度+抛物线链路在 big 抽测 4/4（+240，累计 840）；
   big 的变速/变幅运动（`a≈0.986、ω≈1.977`）尚未专门建模，可把 `a sin(ωt)+b` 拟合成前馈
   以进一步提高命中率。
6. **多线程**：检测与位姿解算分线程，缩短端到端时延；目前单线程约 25–35 ms。
7. **红方/实车标定**：红方灯条颜色与蓝方不同，实车还需要标定相机内参/畸变、云台外参与
   图像时延。

---

## 10. 复现命令

代码仓库地址：<https://github.com/admin1lin2/robomini_autoaim>（提交包 `submission/` 即仓库根目录）。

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
| `gimbal_state_delay` | 图像内容对应的云台时刻偏移（重标定） | 0.0 s |
| `pose_gimbal_tau` | 位姿用相机角低通（0=直接用图像时刻角） | 0.0 s |
| `latency` | 处理/伺服额外时延 | 0.04 s |
| `fire_pixel_tolerance` / `_moving` | 静止/运动靶开火像素容差 | 15 / 45 px |
| `fire_stable_frames` | 连续稳定帧数 | 10 |
| `switch_guard` | 运动靶切换前停火时间 | 2.7 s |
| `shot_cooldown` | 单发点射冷却 | 1.0 s |
| `max_shots_per_target` | 单靶最大发弹 | 4 |
| `static_omega` | 静态/运动判定参考角速度（HUD 与兼容） | 0.12 rad/s |

## 附录 B：文件与职责

| 文件 | 职责 |
|---|---|
| `light_detector.cpp` | 颜色分割、连通域、灯条/靶聚类、灯效判定 |
| `pose_solver.cpp` | 4 灯条 x+y 排序 PnP（z=0 物点）、靶心/Z 轴/枪口方位、有效性门限 |
| `kinematics.cpp` | 云台 FK、相机/枪口、弹道、能量机关几何 |
| `aim_controller.cpp` | 靶心世界速度回归、预测落点、抛物线+重投影描点、开火状态机 |
| `autoaim_node.cpp` | ROS 接口、主循环、图像/云台同步、HUD/标注、消息发布 |
| `camera_view_node.cpp` | 相机实时显示与录制 |
