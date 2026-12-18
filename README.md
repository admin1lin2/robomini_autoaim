# ROBOMINI 2027 机甲杯 · 算法考核提交包

**代码仓库：<https://github.com/admin1lin2/robomini_autoaim>**

本包为「2027 年机甲杯-机器人对抗赛中期考核标准」**算法方向**的完整实现，
对应四道考核题：

1. 识别能量机关“待激活 / 已激活”灯效并在图像中标注识别结果；
2. 调用相机并实时显示相机画面；
3. 解算待激活靶位姿，计算枪管由当前朝向瞄准目标所需转角；
4. 部署到官方仿真，实现对各个阶段能量机关的击打。

实现：**C++17 + ROS 2 Jazzy + OpenCV**；未修改官方下发的 ROS 2 / Gazebo 仿真环境
（`ros2_ws`、`gz_plugins`、`worlds`、`assets` 均保持原样），算法包是独立工作区。

---

## 包内容

```
submission/                        ← Git 仓库根目录（版本管理，远程见上）
├── README.md                      本文件
├── technical_report.pdf           技术报告（含原理、公式、实验与截图）
├── technical_report.md            技术报告 Markdown 源
├── autoaim_demo.mp4               2026-12-18 全流程并在 big 继续（解除 big 限制，840 分）
├── autoaim_small_demo.mp4         small 阶段单独复测（5/5，250 分；含管线时延补偿）
├── screenshots/
│   ├── 01_fixed_states.png        fixed：3 个 ACTIVE + 1 个 PENDING 状态标注
│   ├── 02_random_fixed_states.png random_fixed：3 个 ACTIVE + 1 个 PENDING
│   ├── 03_small_states.png        small：4 个 ACTIVE + 1 个 PENDING + PRED/AIM
│   ├── 04_pending_zoom.png        待激活靶放大（状态 / Z 轴 / PRED / AIM）
│   ├── 05_states_overview.png     fixed 与 small 状态标注对比
│   ├── 06_small_hud.png           small 阶段 HUD（moving=yes / omega）
│   └── 07_big_states.png          big 阶段：状态标注 + PRED/AIM（已解除 big 限制）
└── robomini_autoaim/              算法包源码（Git 仓库中与提交包同版本）
    ├── src/ include/ msg/ config/ launch/ scripts/ tools/ docs/
    ├── CMakeLists.txt  package.xml  README.md
    └── docs/technical_report.md/.pdf、docs/figures/
```

## 构建

前置：官方仿真已按官方 README 构建完成；ROS 2 Jazzy、OpenCV 已安装。

```bash
mkdir -p ~/autoaim_ws/src
cp -r submission/robomini_autoaim ~/autoaim_ws/src/
cd ~/autoaim_ws
source /opt/ros/jazzy/setup.bash
source <官方仿真根目录>/ros2_ws/install/setup.bash   # 提供 robomini_interfaces
colcon build --symlink-install
source install/setup.bash
```

## 运行

```bash
# 终端 A：官方仿真（保持官方 launch 不变）
ros2 launch robomini_sim sim.launch.py

# 终端 B：自瞄 + 相机实时显示（默认 display:=true）
ros2 launch robomini_autoaim autoaim.launch.py

# 一键：官方仿真 + 自瞄
ros2 launch robomini_autoaim bringup.launch.py

# 只识别/显示，不开火
ros2 launch robomini_autoaim autoaim.launch.py fire:=false

# 录制标注视频
ros2 launch robomini_autoaim autoaim.launch.py display:=false record:=true \
    record_path:=/tmp/autoaim.mp4
```

> 注意：位姿解算依赖图像与云台角的时间同步；本包用 `scripts/sync_calib.py` 标定
> `gimbal_state_delay=0.0`（CPU 渲染环境）。若换 GPU/实车，需重新标定该时延，
> 否则 PnP 靶心在云台运动时会有径向偏差。

## 实测结果（官方仿真，蓝方，auto 分值，unlimited 弹量）

2026-12-18 一次启动全流程（auto_advance，含状态标注、切靶防飘与管线时延补偿）：

| 阶段 | 命中 | 用弹 | 阶段得分 | 累计 |
|---|---|---|---|---|
| fixed | 5/5 | 5 | 150（30/发） | 150 |
| random_fixed | 5/5 | 5 | 200（40/发） | 350 |
| small | 5/5 | 5 | 250（50/发） | 600 |
| big（解除限制抽测） | 4/4 | 4 | 240（60/发） | 840 |

* `/score`（full_flow4）：`total=600`、`mode_hits=[5,5,5,0]`、`balls_fired=15`（**15 发 15 中**）；
  `/score`（big_test1，运行 140 s）：`total=840`、`mode_hits=[5,5,5,4]`、`balls_fired=19`；
  节点在 big 中持续运行、不再停止（由测试脚本结束）；
* 视频：`autoaim_demo.mp4`（全流程并继续打 big，840 分）；`autoaim_small_demo.mp4`（small 单独 5/5、250 分）；
* 节点视觉命中计数在阶段切换时漏计 1 次（14/15），得分以裁判 `/score` 为准；
* 切靶预测：fixed/random_fixed 阶段世界速度估计恒为 0（`|omega|` 均值/最大 0.00/0.00），
  切靶后预测落点不再乱飘；small 阶段 `|omega|` 均值 0.35、最大 0.97 rad/s；
* 独立启动 vs bringup（small 各 22 s）：均 3/3；`imageAge≈0.03 s`、`tImpact≈0.25 s`、
  `fireDelay≈0.02–0.03 s`、预测落点前移 ≈7.1–7.5 cm 一致，无独立启动滞后；
* big 模式已解除限制：不再 `shutdown`，继续跟踪/开火；抽测 big 4/4（+240，累计 840）；
* 本机无 GPU 时仿真 CPU 渲染约 5–10 Hz、图像处理约 25–35 ms/帧。

## 算法要点（详见技术报告）

* **灯效识别与标注（题目 1）**：按灯色通道关系分割（蓝灯条 G≫R、场地蓝线 G≈R）+
  形状过滤 + 距离聚类；4 根全亮判 `PENDING`、仅 2 根切向亮判 `ACTIVE`。
  图像上对**两种状态都标注**：绿圈 + `PENDING / 4 bars lit`、黄圈 + `ACTIVE / 2 bars lit`；
  OFF 靶无灯条不绘制，右上角图例说明；待激活靶另画 PnP 靶心、靶面 Z 轴、PRED/AIM。
* **位姿（题目 3）**：4 灯条中心按像素 `x+y` 升序，模型固定为左上/右上/左下/右下
  （正方形顶点，`s=bar_offset/√2`），IPPE（物点 z=0）+ LM 求 PnP；靶心 = 灯条平面中心 −
  外法向 × `bar_face_offset`；只保留 Z 轴（靶面外法向朝云台）；`x+y` 读序无法构成刚体
  对应时回退固定绕序（非最优单射）；目标 yaw/pitch 为“枪口→靶心”方位角；
* **时间同步**：`scripts/sync_calib.py` 重标定 `gimbal_state_delay=0.0`，消除云台运动时
  PnP 世界坐标 ~0.1 m 的径向假漂移；
* **预测落点**：静止靶 = PnP 靶心 0.30 s 低通；运动靶 = 靶心 + 世界速度 ×
  `tImpact = imageAge(决策时刻) + latency(0.04) + flightTime + fireDelay`，其中
  `imageAge` 在检测/解算后按仿真时间测量（含处理耗时），`fireDelay` 由 `bullet_count`
  反馈测量（开火→出膛的仿真时延；首次按仿真速率×0.10 s 估算）——两项均随仿真速率/
  launch 方式变化，计入后独立启动与 bringup 的提前量一致；
  世界速度由 PnP 靶心世界坐标 0.8 s 回归：至少 4 样本且**时间跨度 ≥0.55 s**、**云台已
  对准目标**（误差和 <0.08 rad）且云台角速度 <1.5 rad/s 才采样，0.15 m 跳变清窗，
  速度迟滞 0.14/0.07 m/s（**切靶/调转阶段不采样，避免假速度使预测点乱飘**）；
* **实际描点与开火**：预测落点按抛物线反解的 yaw/pitch 重投影到相机；当前预测像素追上
  实际描点并连续稳定 10 帧后开火（静止 15 px / 运动 45 px），单发点射、冷却 1.0 s、
  单靶最多 4 发、运动靶切换前 2.7 s 停火；
* **终止**：small 官方死局（4 已激活/1 熄灭/0 pending）持续 0.8 s 时停止；**big 不再停止**，
  按通用瞄准链路继续跟踪/开火（未针对 big 专门调参）；
  `/rune/state`、`/score` 仅用于 HUD 与停止监测，不参与瞄准/开火。

## 已知问题

* 4 灯条关联要求 4 根完整；遮挡到 3 根时 pending 短暂消失（未实现 P3P）；
* `x+y` 读序在靶面滚转使中间两点交换时构成镜像对应，已用固定绕序回退；
* 图像/云台时延（`gimbal_state_delay`）为固定标定值，换渲染环境或实车需重新标定；
* 节点视觉命中计数在阶段切换瞬间可能漏计，得分以 `/score` 为准；
* big 模式未做专门调参（通用世界速度+抛物线链路抽测 4/4），变速/变幅运动可进一步加前馈。

## 版本管理

本目录为独立 Git 仓库（`main` 分支），远程仓库地址：
<https://github.com/admin1lin2/robomini_autoaim>。提交记录按“算法包源码 / 文档与截图 /
演示视频”分组，未导入旧的开发仓库历史。

## 说明

* 官方仿真与规则手册版权归赛事组委会/华南理工大学机器人未来创新实验室所有；
* 本包代码 MIT 许可，可自由修改用于备赛；
* 实车移植只需修改 `config/autoaim.yaml` 中的相机/云台/枪口外参、能量机关几何、
  弹速、灯色阈值与 `gimbal_state_delay`。
