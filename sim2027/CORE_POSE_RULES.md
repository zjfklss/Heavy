# RMUC2027 科技核心：位姿规则、仿真映射、相机覆盖

面向其他会话/同学：§1 是规则原文，§2 是仿真里怎么对应，§3–§5 是结论与图。任务条目见 `../任务总表.md`。最后更新 2026-12-06。

## 0. 结论速览

- **位置范围四级完全相同**：x∈[-100,0]、y∈[100,300]、z∈[500,700] mm（相对底座坐标系）。
- **姿态**：一级固定 θ=0°、φ=90°、α=0°；二/三/四级均为 θ∈[-90°,90°]、φ∈[0°,90°]、α∈[-45°,45°]。
- **平移要求**：一级无；二/三/四级「放入后平移 100 mm」。
- **旋转要求**：一/二级无；三/四级完成平移后绕 Q 轴、在顺逆时针各至多 90° 范围内以 **5° 精度**转到指定角度（角度由灯环颜色提示）。
- **仿真**：站体六个位姿关节与规则 1:1，但 `level_phi` 与规则 φ 互补；车 x/y/yaw、云台 yaw/pitch 可调；云台高度**真车可动，上限 1.00 m**（z_cam∈[0.50,1.00]，机械组确认；"固定 650 mm"是 2026 年的过期注释），仿真用 lift 关节参数化这段行程。
- **后置相机覆盖**（β = 视线与 MARK 法向夹角，门限 60°）：650 mm 基准高度下 φ<30° 掠射、确实是死角；云台抬到 1.00 m 后 **φ∈[0°,90°] 全部位姿可行**，最坏 β=36.9°。详见 §5 与 `docs/解算-车位可行域-结论与待办.md` §8。

## 1. 规则

### 1.1 出处

- 文件：`/home/ank/RM/UTF-8__RoboMaster 2027 机甲大师超级对抗赛比赛规则手册V1.0.0（20261015）.pdf`
- 章节：§5.4.3 科技核心-能量单元机制；表 5-10（印刷页 82）、表 5-11（同页）、图 5-7（Q 轴/P 轴）、图 5-10（球坐标系）
- 文本抽取：`pdftotext` → `/tmp/rm2027.txt`；相关页 300 dpi 图见 `/tmp/rm2027-08*.png`

### 1.2 表 5-10 科技核心位姿与难度等级关系

| 难度 | x (mm) | y (mm) | z (mm) | θ | φ | α | 平移要求 | 旋转要求 |
|---|---|---|---|---|---|---|---|---|
| 一级 | [-100,0] | [100,300] | [500,700] | 0° | 90° | 0° | 无平移要求 | 无旋转要求 |
| 二级 | [-100,0] | [100,300] | [500,700] | [-90°,90°] | [0°,90°] | [-45°,45°] | 放入后平移 100 mm | 无旋转要求 |
| 三级 | [-100,0] | [100,300] | [500,700] | [-90°,90°] | [0°,90°] | [-45°,45°] | 放入后平移 100 mm | 完成平移后，以 Q 轴为旋转轴，在绕 Q 轴顺逆时针各至多 90° 范围内以 5° 精度旋转到指定角度 |
| 四级 | [-100,0] | [100,300] | [500,700] | [-90°,90°] | [0°,90°] | [-45°,45°] | 放入后平移 100 mm | 同三级 |

- 单位：长度 mm，角度 °（原文明确）。
- 初始位姿（上电/复位时）：**x=-200、y=200、z=800、θ=0°、φ=90°、α=0°**（注意 x=-200 在范围外）。
- θ/φ/α 定义（图 5-10，逆时针为正）：φ 为 e⃗ 与 +Z' 的夹角，θ 为 e⃗ 在 X'Y' 平面投影与 +X' 的夹角，α 为绕 e⃗ 的旋转。e⃗ 即 MARK 法向。
- 每局红蓝双方在同一难度下位姿变化相同；三级与四级**位姿范围、平移和旋转要求相同**，区别在四级会移动对方核心。

### 1.3 四级难度的特殊约束

- 另一方核心 x'=x、y−y'≤400 mm、z'=z、旋转随机，装配方需完成双方核心的装配。
- 核心到位后，重装机器人须在 **45 s** 内完成装配。
- 装配优先级：一方未在尝试装配时，另一方选四级则核心立即移动；一方正在尝试一/二/三级时，另一方不可选四级；一方正在尝试四级时，另一方不可进入装配流程。
- 难度解锁（表 5-11）：比赛开始时双方仅可选一级；之后按条件逐级解锁。

### 1.4 装配步骤与完成判定

步骤 1–6 逐步推进，各难度需要的步骤：

- 一级：1、2、6
- 二级：1、2、3、6
- 三级：1、2、3、4、5、6
- 四级：同三级，且除步骤 1、4 外，每步完成后 **5 s 内**在另一核心同步完成一步

步骤 5（旋转到指定角度）细节（P86–87）：

- 转到正确位置并停留 **0.3–0.5 s** 才出现提示；
- 无外力时自然回到 0°，回位力矩最大 **0.3 N·m**；
- 停留超过 2 s 后机构以约 **0.5 N·m** 主动保持，此时可脱离。

## 2. 仿真映射（ore_sim）

### 2.1 站体

- 模型：`/home/ank/RM/装配/ore_sim/ore_sim/hkust_runtime/sim/arm_exchange_sim/model/model/exchange_station/exchange_station.xml`
- 场景：同目录上级 `model/arm_exchange_scene.xml`（include 站体与 `RM2026Arm.xml`）

E body 上的六个位姿关节：

| 关节 | 类型/轴 | 范围 | 对应规则 |
|---|---|---|---|
| `level_x` | slide x | [-0.1, 0] m | x |
| `level_y` | slide y | [0.1, 0.3] m | y |
| `level_z` | slide z | [0.5, 0.7] m | z |
| `level_theta` | hinge z | ±1.5708 | θ |
| `level_phi` | hinge `0 -1 0` | [0, 1.5708] | **φ_sim = 90° − φ_rule** |
| `level_alpha` | hinge（沿 e） | ±0.7854 | α |

装配三个铰链：`step3_slide` [0, 0.1] m（平移）、`p_axis` [0, 1.57] rad、`q_axis` ±1.57 rad。

几何事实：

- **E 的世界坐标 = qpos**（O_frame 在原点，E 是其子 body）。
- E 在站体坐标原点、M 在 E 的 −0.169 m；MARK 用 15 个 box 近似（`mark27_*`），贴片在 x=−0.098。
- 站体外形是 **2026 版 OBJ**（`ex_sta_dark` 等），板约 0.31×0.45×0.59 m，比 2027 核心（259×307 mm）大得多。**只有六个关节范围与规则 1:1，外形尺寸不可当 2027 参考。**
- `level_phi` 的零位是「竖直」，所以规则 φ=90° → sim phi=0；规则 φ=0° → sim phi=90°（仿真里 phi=90 时核心放平、MARK 朝上）。

### 2.2 接口

- 位姿设置：`/debug/scene/exchange_station/set_state`，消息 `ExchangeStationState`（x, y, z, theta, phi, alpha）
- 状态：`/sim/exchange_station/assembly`（18 个数，含耦合残差）
- 插件：`.../arm_exchange_sim/arm_exchange_sim/station.py`；`assembly_coupling` 把三个装配铰链运动学 slave 到模块（`_write_chain` 写 qpos/ctrl）
- 已有扫描脚本 `sweep_pose.py`（7 θ × 4 φ × 3 α = 84 个位姿）

### 2.3 任务节点现状（未实现的部分）

`.../host/arm_exchange_host/task_node.py`：

- 第 342 行：`if self.selected_exchange_level not in (1, 2, 3)` → **四级被丢弃**（只 warn）
- 第 401–406 行：Q 目标直接取 `/mcu/arm/ctrl_q` 的 `q_deg10`（MODE_TARGET/DELTA），**没有**「灯环随机指定角 + 5° 容差」
- 步骤 3/4/5 状态机已跑通（示例：P 90.2°、Q 30.00°）
- 铰链耦合残差实测：P 末端约 172 mm、Q 末端约 194 mm（需要留意）

## 3. 各级难度位姿边界图

生成脚本：`/home/ank/RM/装配/sim2027/render_boundary_sheets.py`

- 在容器内跑：`docker exec rm_hkust_sim bash -lc "source /workspace/RM/sim2027/env.sh; python3 /workspace/RM/sim2027/render_boundary_sheets.py"`
- 直接加载 `arm_exchange_scene.xml`（不走 ROS），逐位姿设六关节，`mujoco.Renderer` 自由相机出图，PIL 拼 4 列带标签 contact sheet
- 中文字体：宿主 `/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc` 拷进容器 `/tmp/`，`index=2`
- 相机参数：azimuth 128、elevation −8、distance 1.12、lookat (−0.05, 0.20, 0.72)、fovy 45、单幅 640×480
- 出图前把非站体子树（站体根 = E 的父 body `O_frame`）以及装配柱 `ex_col_*` 的 `geom_rgba` 置零，否则被机械臂挡住

产物（`/home/ank/RM/装配/sim2027/core_poses/`）：

| 文件 | 内容 |
|---|---|
| `L1_corners.png` | 一级：位置 8 角，姿态固定 θ=0/φ=90/α=0 |
| `L234_orient.png` | 二～四级：8 组姿态极值（θ=±90、φ=0/90、α=±45），位置取中心 x=−50、y=200、z=600 |
| `L234_corners.png` | 二～四级：8 个位置角 × θ=90、φ=0、α=45（最偏组合） |

## 4. 车与相机（仿真里可调）

底盘模型：`.../sim/arm_exchange_sim/model/model/arm/RM2026Arm.xml`（`chassis` body 在 `pos="0.15 0 0.3"`）

### 4.1 车的水平位置

| 关节 | 范围 |
|---|---|
| `chassis_x` | ±3 m（slide，不限位） |
| `chassis_y` | ±3 m |
| `chassis_yaw` | 不限（hinge） |

- 操作：`operator.py` 读 `/operator/input_state`，WASD 走车（0.4 m/s），Q/E 转向（1 rad/s）
- 禁止进入站体区域：`blocked_chassis_regions` = x[-1.5, 0]、y[-0.75, 0.75]（`ore_vis.yaml`）
- 状态：`/sim/state/chassis`（x, y, yaw）

### 4.2 相机云台（后方独立 2 自由度）

- 云台座：`parallel_camera_mount pos="0.25 0.20 0.35"`，绕 z 转 180°，yaw=0 时光轴指向车头（−x，即站体方向）
- 因此**仿真基准机位 z = 0.30 + 0.35 = 0.65 m**。真车云台可动，上限 **1.00 m**（z_cam∈[0.50,1.00]）；"真车固定 650 mm"是过期注释，勿再引用
- 关节：`second_camera_left_yaw/pitch`（右相机 `second_camera_right_*`），pitch 限 ±1.2 rad
- **sim-only 竖直升降**：`second_camera_left_lift` range [−0.15, 0.30]，把相机放到 0.50–0.95 m；模型注释明确写它只为“测一下更高是否有助于关键点覆盖”，真车没有
- 操作：HJKL 转云台（1 rad/s）；也可直接发 `/mcu/gimbal/control`（`ArmCtrlGimbalControlMsg` 的 yaw/pitch）；升降走 `/mcu/gimbal/lift`
- 相机：`second_camera`、`second_camera2`，640×640，fovy 60°（水平/垂直同为 60°）
- 状态：`/sim/state/gimbal`（yaw, pitch）、`/sim/state/gimbal_lift`

## 5. 视角覆盖分析

指标只有一个：**视线与 MARK 法向 e⃗ 的夹角 β**，外加 MARK 的像素尺寸。画面里核心歪斜（roll）不影响。本文件以前写的 γ 与 `docs/解算-车位可行域-结论与待办.md` 的 β 是同一个量（真实相机 / 仿真相机 / 生产检测器三条管线实测的是同一个角），统一叫 β，**门限 60°**。

β 由两个数决定：相机高出 MARK 面的高度 h、到 MARK 的水平距离 L，

**β = atan(L / h)**

常用表格按仰角 θ=atan(ΔH/d) 列（ΔH 从核心中心量、d 取水平距离，MARK 面≈核心中心时 θ≈90°−β），d=0.8 m 时：

| ΔH | θ | φ=0° 端 β | φ=90° 端 β |
|---|---|---|---|
| 0 | 0° | 90° | 0° |
| 0.2 m | 14° | 76° | 14° |
| 0.4 m | 27° | 63° | 27° |
| 0.6 m | 37° | 53° | 37° |
| 0.8 m | 45° | 45° | 45° |

像素：实际相机 640×640、fovy 60°（焦距 ≈554 px）。80 mm 的 MARK 在 d=0.8 m 约 55 px、1.2 m 约 37 px。要保证 5° 的角度精度，像素和 β 都要留余量。

结论：

- **650 mm 基准机位**（h≈0.15 m）下，L=0.4 m 已到 β=69°、L=0.5 m 到 74°。所以"φ<30° 的放平姿态看不见"只对 0.65 m 成立，不是几何定律。
- **云台抬到 1.00 m**（h≈0.50 m）后，同一位置 β 降到 39–45°，φ=0 从死角变成"可用但最紧"。
- 实测门限（真实车载相机 + 生产检测器）：β≤45° 旋转误差 ≤0.6°；54° ≤0.7°；64° ≤1.0°；76° 靠 11–12 个点仍能解；90° 只剩 5–6 点、判失败。取 60°。
- β≤60°、z_cam≤1.00 m、车面 3 cm 间隙下，φ∈[0°,80°]、θ∈[−90°,90°] 的 **130 格点全可行**，最坏 36.9°（φ=80°,θ=−90°），图 `docs/phi_theta_range_beta60.png`。
- φ=0 的可行窗口：车心距 0.15–0.25 m、z_cam 0.90–1.00、β 39–45°（E_z=0.7 时收到 ≤0.17 m）。
- 前提仍是**仿真相机 = 真机机位**；用假想的理想机位测出来的覆盖不能迁移。

## 6. 与任务总表的对应

本文件只保留规则↔仿真映射与几何结论。所有任务条目在 `../任务总表.md`，旧 §6 的条目映射：

| 旧条目 | 总表 ID |
|---|---|
| `task_node.py:342` 支持四级 | #14 |
| Q 指定角：灯环随机、±90°、5° 容差 | #08–#13 |
| 铰链耦合残差 P ~172 mm / Q ~194 mm | #15 |
| 站体换 2027 核心几何（现 2026 板偏大） | #25 |
| 侧停 ±90 臂-相机干涉、相机安装位姿 | #01 #27 |

## 7. 文件索引

| 用途 | 路径 |
|---|---|
| 规则 PDF | `/home/ank/RM/UTF-8__RoboMaster 2027 机甲大师超级对抗赛比赛规则手册V1.0.0（20261015）.pdf` |
| 站体模型 | `.../sim/arm_exchange_sim/model/model/exchange_station/exchange_station.xml` |
| 场景 | `.../sim/arm_exchange_sim/model/arm_exchange_scene.xml` |
| 底盘/云台 | `.../sim/arm_exchange_sim/model/model/arm/RM2026Arm.xml` |
| 站体插件 | `.../sim/arm_exchange_sim/arm_exchange_sim/station.py` |
| 操作插件 | `.../sim/arm_exchange_sim/arm_exchange_sim/operator.py` |
| 任务节点 | `.../host/arm_exchange_host/task_node.py` |
| 边界图脚本 | `/home/ank/RM/装配/sim2027/render_boundary_sheets.py` |
| 边界图 | `/home/ank/RM/装配/sim2027/core_poses/L1_corners.png` 等 |
| 跑仿真 | `/home/ank/RM/装配/sim2027/RUNBOOK.md` |
