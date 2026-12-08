# 重装半自动装配 · 交接文档

更新时间：2026-11-27 20:05（Asia/Shanghai）
用途：新对话直接读这一份，接着干。内容按「任务 → 环境 → 现状 → 下一步 → 坑」组织。

---

## 0. 一句话

RMUC2027 重装机器人的**半自动装配**：操作手把能量单元插到装配柱上，之后机器在「按住才动」的死人开关下自动完成步骤 3–5（沿 +Z 抬 100 mm、P 轴翻 90°、Q 轴转到目标角）。当前在港科大 `ore_sim` 仿真里做感知与任务验证，实车未装好。

## 1. 任务边界（已拍板）

- 打 **RMUC**，不是 RMUL。
- 机械组是**单臂**，只做 **L1–L3**；四级/双核心 5 s 同步、双相机、双目标全部砍掉。
- 半自动的职责划分：
  - 人：步骤 1 选难度、步骤 2 插入、步骤 6 确认；全程按住 dead-man。
  - 机器：步骤 3 抬升、步骤 4 P 轴翻转、步骤 5 Q 轴旋转。
- 人负责安全回路，不负责操作回路；dead-man 走遥控器/电控，不走终端无线链路。
- 先仿真跑通 + 大量训练/随机化，等机械电控调好再上实车。

## 2. 仓库与分支

- 主分支：`feature/heavy-ore-sim`
- 宿主路径（双层目录）：
  `/home/ank/RM/装配/ore_sim`
- 5 个 ROS2 包：`interfaces / core / mujoco_engine / sim / host`
- 港科 runtime 在 `ore_sim/hkust_runtime`，权重在 `hkust_runtime/weights/`
- 分支自带文档：`docs/交接说明.md`、`docs/重装自动对矿技术路线.md`

**必须记住**：这个分支的宿主路径含中文（`重装/装配…`），在容器里直接编译会让 `rosidl_generate_interfaces.cmake:240` 报 `list index: 1 out of range`。必须把分支 bind mount 到 ASCII 路径 `/workspace/ore_sim`，不能靠 symlink（CMake 会 canonicalize 回中文）。

## 3. 环境（当前可用）

### 3.1 容器

```bash
docker run -d --rm --name rm_hkust_sim \
  --ipc=host --net=host \
  -e DISPLAY=:1 -e MUJOCO_GL=glfw \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v /dev/dri:/dev/dri \
  -v /home/ank/RM:/workspace/RM \
  -v "/home/ank/RM/装配/ore_sim:/workspace/ore_sim" \
  -v "/home/ank/RM/装配/sim2027:/workspace/RM/sim2027" \
  osrf/ros:humble-desktop sleep infinity
```

**`--ipc=host` 必须有**（2026-11-27 踩坑）：容器默认 `IpcMode: private`，跨 IPC namespace 时 X11 的 MIT-SHM
共享内存段不可用，MuJoCo 大窗口每次 swap 都炸：

```text
X Error of failed request:  BadValue (integer parameter out of range for operation)
  Major opcode of failed request:  130 (MIT-SHM)
  Minor opcode of failed request:  3 (X_ShmPutImage)
[ERROR] [simulator-1]: process has died [pid 985, exit code 1]
```

320×240 的小窗测不出来（走不到 XSHM 路径），1600×900 立刻挂。加 `--ipc=host` 后正常。

宿主需要 `xhost +SI:localuser:root`（容器内是 root；`xhost +local:docker` 不生效，因为 socket 属主是 ank）；
`DISPLAY=:1` 与宿主一致。

容器是 `--rm` 的，宿主重启后要重建（2026-11-27 实测重建后一节都没丢，因为代码和依赖都在 bind mount 里）。
重建时可以**去掉 `--gpus all`**：宿主重启后 `nvidia-smi` 报 `Failed to initialize NVML`，而 MuJoCo 走 GLFW/X
软渲染（日志里 `libGL error: failed to load driver: nouveau` 无影响），感知跑 CPU，不需要 GPU。

### 3.2 依赖（容器 --rm 也不会丢）

- `/workspace/RM/sim2027/pylib`（606 MB）：numpy 1.26.4、mujoco 3.4.0、openvino 2025.4.1、opencv-contrib 4.10、scipy 1.15.3、PyYAML 6.0.2、glfw 2.10、pyopengl、readerwriterlock 等。
- pip 引导：`/workspace/RM/sim2027/piplib`（pip 26.3，用 `PYTHONPATH=piplib python3 -m pip`）。
- wheels 缓存：`/workspace/RM/sim2027/wheels`（numpy/opencv/openvino，131 MB）。
- `hppfcl` 在 `/workspace/RM/sim2027/pylib_extra`，但 import 失败（见 §5.6）。
- **`ompl` 2026-11-27 补装**到 `pylib`：`ompl-2.0.1-cp310-cp310-manylinux_2_17_x86_64.whl`
  （`PYTHONPATH=/workspace/RM/sim2027/piplib python3 -m pip install --no-deps --target /workspace/RM/sim2027/pylib <whl>`）。
  之前**完全没有**，`planning_node` 一进 approach 就死（见 §5.11）。

### 3.3 编译与启动

```bash
docker exec -it rm_hkust_sim bash
source /opt/ros/humble/setup.bash
source /workspace/RM/sim2027/env.sh      # 一句搞定：install_all + pylib + cmeel(hppfcl) + DISPLAY/MUJOCO_GL
cd /workspace/ore_sim/ore_sim/hkust_runtime
```

`/home/ank/RM/装配/sim2027/env.sh` 的内容（手动时照抄）：

```bash
source /workspace/ore_sim/ore_sim/hkust_runtime/install_all/setup.bash
export PYTHONPATH=/workspace/RM/sim2027/pylib_extra/cmeel.prefix/lib/python3.10/site-packages:/workspace/RM/sim2027/pylib:$PYTHONPATH
export LD_LIBRARY_PATH=/workspace/RM/sim2027/pylib_extra/cmeel.prefix/lib:$LD_LIBRARY_PATH
export DISPLAY=:1
export MUJOCO_GL=glfw
```

注意 `LD_LIBRARY_PATH` 那行不能少：cmeel 的 boost/assimp/octomap 都在 `pylib_extra/cmeel.prefix/lib` 里。

编译（5 包，约 7.75 s）：

```bash
colcon build --symlink-install \
  --build-base build_all --install-base install_all \
  --base-paths runtime/interfaces runtime/core runtime/sim runtime/host \
  --packages-select arm_exchange_interfaces arm_exchange_core mujoco_engine arm_exchange_sim arm_exchange_host \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

仿真 + 感知：

```bash
ros2 launch arm_exchange_host sim_host.launch.py \
  enable_perception:=true camera_view:=false \
  sim_config_path:=/workspace/RM/sim2027/ore_headless.yaml
```

注意：
- `enable_visualization: false` 只隐藏窗口，`mujoco_engine/simulator.py:339` 仍然无条件建 GLFW 上下文；**没有 X 就 `GLFW init failed`**，无头也要 DISPLAY + X11 socket。
- `planning_node` / `task_node` 会因缺 `hppfcl` 立刻退出，属预期；sim 与 perception 不受影响。

抓帧：`/home/ank/RM/装配/sim2027/grab_ore.py`（必须用 `qos_profile_sensor_data`，默认 QoS 会报 `incompatible ... RELIABILITY`），存 `ore_frame.png`。

### 3.3.1 带画面启动（2026-11-27 新增，用户要求"跑仿真时把画面开出来"）

```bash
/home/ank/RM/装配/sim2027/start_full_vis.sh     # 宿主执行
```

它做的事：按 `arm_exchange_sim.launch.py|mujoco_engine/simulator|ros2 launch arm_exchange|perception_node|planning_node|task_node`
在容器内 pgrep/kill -9（3 轮），再 `docker exec -d` 起
`ros2 launch arm_exchange_host sim_host.launch.py enable_perception:=true camera_view:=true sim_config_path:=/workspace/RM/sim2027/ore_vis.yaml`，
日志 `/home/ank/RM/装配/sim2027/host_vis.log`，等到 `Published first camera frame` 返回。
（脚本最后那句 `grep: /workspace/RM/sim2027/host_vis.log: 没有那个文件或目录` 是脚本自身的路径笔误，无害。）

- `ore_vis.yaml` = `ore_headless.yaml` + `enable_visualization: true` + 窗口 1600×900。
- 两个窗：`MuJoCo Arm Exchange Sim`（`debug_cam`，鼠标左拖转视角/右拖平移/滚轮缩放）+ `second_camera_perception`（感知叠加）。
- **窗口置顶/摆位**：客户端窗口被 mutter reparent 进 `mutter-x11-frames`，直接 `XRaiseWindow(0x3400007)` 无效。
  必须先 `DISPLAY=:1 xwininfo -root -tree | grep mutter-x11-frames` 取 frame id（每次重启都变），
  再 ctypes 调 libX11：`XMoveResizeWindow(frame,...)`，并对 root 发 `_NET_ACTIVE_WINDOW`
  （`XClientMessageEvent(type=33, format=32, l[0]=2)`，mask `0x180000`）。摆位约定：MuJoCo @(0,0) 1600×900、
  相机窗 @(1630,0)。
- 截图：宿主只有 `xwd`（PIL 读不了 XWD），用自写解析（`>25I` 头 100B + colormap + `>u4` 像素，按 RGB mask 移位）存 PNG。
  合成图 `/home/ank/RM/装配/sim2027/sim_windows.png`。

## 4. 当前状态

### 4.1 已经跑通

- sim 空场景：20 bodies、5 plugins、双目 640×640 `bayer_rggb8`。
- 感知端到端：`perception warmup complete: repeat=1 elapsed=37.1ms detections=1 crops=1`。
- `/host/perception/exchange_station_pose` 正常发布。
- **2026-11-27 晚：任务 A 的 L1→L2→L3 状态机整条跑通**（详见 §4.3.2；A1/A4/A5 合格，A2/A3 有偏差，
  装配站三铰链未参与）。
- **2026-11-27：全栈起来了** —— `ros2 launch arm_exchange_host sim_host.launch.py enable_perception:=true` 下
  `ros2 node list` 同时有 `arm_exchange_mujoco_simulator / arm_exchange_perception / arm_exchange_planning /
  arm_exchange_task`；perception warmup 44.6 ms、detections=1；task 打印 `state=IDLE level=3`。

### 4.2 2027 MARK 已进仿真（近似）

- 位置：`ore_sim/hkust_runtime/sim/arm_exchange_sim/model/model/exchange_station/exchange_station.xml`
- 做法：在 E body 里加 15 个 box geom（`mark27_*`），按规则图 5-8 拼出 80×80 暗色底板、四角 L 块、中心 20×20 白框、棕色 hub，放在 x=-0.0985。
- **这是几何近似，不是真纹理**；真实 2027 MARK 的缺口细节还没还原。
- MuJoCo 3.4 + GLFW 下 texture 路线失败：材质绑定成功（`geom_matid=[0]`、`mat_texid=0`）、UV 成功（per-vertex 0..1），渲染仍是纯色。已试 box/mesh、512×512、`texuniform=false`，均无效。纹理路线暂时放弃。

### 4.3 2026 权重在 2027 风格图案上的实测

2026 的 YOLO+LiteHRNet 对近似 2027 MARK **12 点全出**（离线跑 `det_dbg.py`）：

```text
TL 570.09 309.30 0.957    TR 638.29 311.05 0.965
BL 570.09 377.51 0.992    BR 640.04 377.51 0.930
ring 647.04 347.78 0.781
```

位姿 vs sim TF（arm_base → exchange_station）：

| | x | y | z |
|---|---|---|---|
| TF 真值 | 0.200 | -0.200 | 0.299 |
| 感知 | 0.189 | -0.199 | 0.299 |

x 偏 10.8 mm。**这次测量不可靠**，原因：
1. MARK 在画面右边缘（角点 x ≈ 638–640，图宽 640），方形被压窄，PnP 有尺度偏置；
2. 底板放在 -0.0985，比 2026 MARK 面向前移约 2.5 mm；
3. 2026 HRNet 在 2027 图案上的角点峰值本身有偏置。

结论只能说「能检测、位姿大致正确」，还不能判断 2027 几何精度。

### 4.3.1 位姿扫描统计（84 pose × 3 轮，2026-11-25 跑完）

脚本 `/home/ank/RM/装配/sim2027/sweep_pose.py`（`--mode sweep|probe|state|jacobian`，容器内跑，sim 需在跑），
分析 `/home/ank/RM/装配/sim2027/analyze_sweep.py`。扫 θ∈{-90,-60,-30,0,30,60,90} × φ∈{0,30,60,90} × α∈{-45,0,45}；
每个 pose 通过 `/debug/scene/exchange_station/set_state` 设位姿、等 6 帧、检测、SQPnP(RANSAC)，再与 TF `arm_base→exchange_station` 比。

**站点位姿必须落在 MJCF 关节限位内**（`level_x[-0.1,0]`、`level_y[0.1,0.3]`、`level_z[0.5,0.7]`）。
第一轮把 y 设成 -0.13（超限）后限位把 qpos 顶回 0.1，位移持续若干帧 → 同一命令位姿三次测得 ring u=690/332/515，
45/84 个 pose 的检出结果随机翻转。脚本已加 `check_state()` 硬校验，越界直接 `SystemExit`。

三个配置的对比（同一网格、同一 sim）：

| 配置 | 检出 | 12 点全出 | t 中位 | t p90 | rot 中位 | \|α\| 中位 |
|---|---|---|---|---|---|---|
| 640×640 f=554 未瞄准（`sweep_legal12.csv`） | 74/84 | 45 | 5.94 mm | 12.42 | 0.92° | 0.32° |
| 640×640 f=554 云台居中（`sweep_aim12.csv`） | 81/84 | 72 | **4.54 mm** | 10.90 | 0.81° | 0.36° |
| 2048×1152 f=2363≈真机@1m，RANSAC 3 px（`sweep_fovy12.csv`） | 79/84 | 33 | 7.02 mm | 13.24 | 0.83° | 0.38° |
| 同上，RANSAC 13 px（`sweep_fovy12r.csv`） | 79/84 | 36 | **4.91 mm** | 8.65 | **0.64°** | 0.28° |
| 5 点对照（2048，`sweep_fovy5.csv`） | 79/84 | — | 13.34 mm | 24.13 | 1.60° | 0.51° |

居中：规则限位内**做不到**把 MARK 摆到 (320,320)（最靠左是 x=-0.1,y=0.1 → u=531.9；y 全行程 0.2 m 只值 171 px）。
改用云台：`/mcu/gimbal/control`（`ArmCtrlGimbalControlMsg{camera=0,yaw,pitch}`）一次发布即持久，
**yaw=+0.368 rad → ring 从 (541,320) 移到 (326,320)**；符号是 +yaw 让画面内容左移（-600 px/rad @f=554）。
最佳合法静态位姿 `x=-0.1, y=0.11, z=0.625`（MARK 63 px、ring(541,319)）。

结论（与原文档的推断相反，已实测修正）：

1. **分辨率不是瓶颈，keypoint 头才是**。640 下 reproj 中位 1.41 px@f=554 = **2.5 mrad**；
   2048 下 5.84 px@f=2363 = **2.5 mrad** —— 角残差一样。即误差来自 HRNet（输入固定 256×256）的角定位精度，
   与相机分辨率无关。**原来"6 mm 是悲观上界、真机应 1–1.5 mm"的推断不成立**，真机角分辨率下仍是 **~5 mm / 0.6–0.9°**。
2. **`ransac_reprojection_error_px: 3.0` 是绝对像素门限**，在 1080p 下等于 13 px@f=2363，会误杀内点：
   3 px 门限 7.02 mm → 13 px 门限 4.91 mm。上真机要按 f 缩放（或直接改成角门限 ≈3 px@554 = 5.4 mrad）。
3. **云台居中值得做**：5.94 → 4.54 mm（画面内点更多、MARK 更大 57→63 px）。
4. **12 点必须保留**：4.9 mm vs 5 点 13.3 mm（2.7 倍）。
5. **部分可见会把旋转解成垃圾**：只给 5 点时有 pose 的 rot 到 11–14°。`min_visible_keypoints=5` 太松；
   **2026-12-06 定稿（任务 #16）**：该参数已删除，`detector.py` 要求 12 点全部过
   `visibility_score_threshold` 才出 pose，缺任一点（含 ring）整帧 `RuntimeError`，不再按点数放行。
6. **残存失败模式**：接近侧立（θ=90°，投影面积 <1300 px²、宽 ~11 px）被拒识 —— 属合理拒识，
   侧视 60–90° 内有零星 partial。

注意真机 Heavy-main 水平视场只有 30.3°（1920 宽 @f=3546），比上面 2048 复现配置的 46.8° 还窄：
1 m 处只能同时看到 ~0.54 m，站体转到侧向时 aux 点很容易出画 → 真机上 12/12 会比我这里更少见。

7. **误差里有一部分是"近似 MARK"本身带来的**：三轴残差里 `ex` 恒占大头（3.7–5.6 mm，其余 1–3 mm），
   方向沿板法向。底板放在 x=-0.098（对象点按 -0.1），加上 15 个 box 的 L 块边沿比规则图的白色块胖一圈，
   会把角点检测往"看起来是角"的位置拉。换真 CAD/纹理后这一项可能变好也可能变差，不能当成张量偏置提前补偿。

一句话：**2026 权重在 2027 近似 MARK 上「能用但偏弱」**：正面到 60° 斜视 ~5 mm / 0.8°，
分辨率不再是借口，要提升只能改 keypoint 模型或补数据；侧立档应拒识。

### 4.3.2 任务 A 实测：L1→L2→L3 首次全链路（2026-11-27 晚）

> **一句话**：状态机 11 次迁移全通、A1/A4/A5 合格；A2 偏 2.4 mm、A3 偏 11°；根因是
> ① 装配站三铰链从来没被驱动过（全程机械臂搬模块）② type3 的 roll 采样让 P 段多转了 11°。
> **2026-11-27 20:15 更新**：② 已闭环（见「P0-a 复核」，A3=90.2°、A2=+104.5 mm），① 仍开放（P0-b）。

驱动：`/home/ank/RM/装配/sim2027/task_drive.py --level 3 --q-deg 30`（`reset_task.py` 回 IDLE 后再跑）。
数据：`/home/ank/RM/装配/sim2027/logs/task_A_L3_112916.csv`（1182 行，20 ms 采样，含 task_state、关节、TCP、station 位姿、
装配铰链 + 能量单元位姿）。分析：`analyze_run.py`。

**状态机整条通了**（t 秒）：

```text
IDLE .06 → PLANNING_APPROACH .16 → EXECUTING_APPROACH .37 → READY_TO_EXCHANGE 2.46
→ PLANNING_TYPE3 3.56 → SLIDE_EXECUTING 3.92 → SLIDE_ADJUST 10.04
→ PLANNING_TYPE3 11.06 → P_EXECUTING 12.49 → P_ADJUST 18.74 → Q_MANUAL_ADJUST 19.76
```

**验收数字**（换成「能量单元自身位姿相对 station」量，不用 TCP 差分——TCP 会引入夹爪/工具系偏置）：

| 拍 | 目标 | 实测 | 判定 |
|---|---|---|---|
| A1 approach | 到 READY_TO_EXCHANGE | 2.46 s，TCP `[0.097,-0.109,0.322]`，station `[0.247,-0.110,0.321]` | ✅ |
| A2 抬升 | 100 mm（`slide_z_mag: 0.104`） | 沿插入轴 **+106.4 mm**（欧氏 107.5） | ⚠️ 偏 2.4 mm（对 104）/ 6.4 mm（对 100） |
| A3 P 翻转 | 90°±1°（目标 `0.5*pi`，`task_node.py:379`） | 模块姿态旋转 **101.2°** | ❌ 多 ~11° |
| A4 Q 自转 | 30°±1° | **29.2°** | ✅ |
| A5 死人开关 | advance=false 保持 | 先 settle 1.5 s 再测 2 s，漂移 **0.51 mm**，`host_state=7`(HOST_Q_MANUAL) | ✅ |

station 位姿（感知，`arm_base`）：pos `[0.24717,-0.11036,0.32143]`，朝向 ≈绕 z 转 180°，即 station 系 `x→-x`、`z→世界 z`（插入轴就是竖直的）。
量测口径：`R_station^T @ (p_module - p_station)`。
（上表是 2026-11-27 19:29 旧口径；P0-a 修好后的数字见下面「P0-a 复核」，A2/A3 均按「轨迹结束」重测。）

**两个真问题（留给下一轮）**：

1. **装配站三个铰链全程没动**。`/sim/exchange_station/assembly` 实测：`step3_slide` 最大 0.22 mm、
   `p_axis` 最大 0.003°、`q_axis` 恒 0；而能量单元世界 z 从 0.369 被抬到 0.979 m。即
   **"插入/抬升/翻转/自转"全是机械臂在空中搬一个焊在夹爪上的模块**，装配站只是刚性布景。
   根因：`ctrl_m_axis/ctrl_p_axis/ctrl_q_axis`（`exchange_station.xml:104-106`，position kp 4000/3000/3000）
   没有任何代码驱动，ctrl 默认 0 把铰链锁死；`station.py` 的 `StationPlugin` 只写 `level_*` 六个关节。
   §7.1 风险 2（"抬升/翻转靠接触力带动？"）现在有结论了：**当前仿真根本没建模这件事**。
   两条路：(a) 让 station 铰链跟随任务装配状态（仿真侧耦合，改动小，但等于自证）；
   (b) 把三个铰链改成被动关节 + 与模块的接触，真正靠臂推着走（要重做约束/接触，工作量大）。
   **P0-b 复核（2026-11-27 晚）**：已按 (a) 落地——`station.py` 新增 `assembly_coupling`（配置默认 `true`），
   把三铰链运动学 slave 到模块（`_write_chain` 直接写 qpos/qvel/ctrl），追不上的部分作为 `slip` 残差报 warn：
   `assembly column cannot follow the module: slip=171.8 mm (dx=156.7 dy=-7.2 dz=-70.1) rot=6.1 deg chain=[0.000, 90.0 deg, 1.2 deg]`。
   即铰链现在**会动**，但 P 段模块被臂举着走，柱只能复现其中 3 个自由度，残差最大 ~172 mm——这是保真度问题，不是没接线。
2. ~~**A3 多出 11°**~~（**已解决，见下「P0-a 复核」**）。P 段目标就是纯 90°，可疑点是 type3 规划对每个状态采样 roll 网格
   （`type3.py:115` `np.arange(0,360,roll_sample_step_deg)`，`type3.py:390` `roll_free = config.get("roll_free", True)`，
   `system_config.yaml` 里 `joint_path.roll_sample_step_deg: 5.0`），相邻段 roll 变化会叠进整体姿态旋转。
   验证方法：临时 `roll_free: false`（或锁 roll）重跑，比对 A3 数字；若确认，验收口径要么收紧 roll 连续性，
   要么按「P 轴自身角度」而非「整体姿态变化」判。

**P0-a 复核（2026-11-27 20:15 起，已闭环）**

A3 的 101.2° = 90 + 5（规划 roll 漂移）+ 8（测试自己按住 advance 打满 P_ADJUST 微调上限）。
两条独立来源，都已修：

1. **type3 的 roll 会自由漂**。`_search` 里 roll 变化代价只写在 best-effort 分支
   （`if allow_invalid: transition += roll_weight * min(|Δroll|, n_rolls-|Δroll|)`），
   strict 模式换 roll 零代价，DP 就在 72 档里漂：slide 计划 roll 320°→330°，
   P 计划 330°→295°（−35°）。模块姿态严格跟计划走 → P 段多 5°，且 P 终点模块 z 轴斜 62°
   （物理上不成立：P 是单轴铰链，roll 该守恒）。
   修法不是给代价函数打补丁，而是承认「模块绕插入轴的滚转由装配柱/键槽决定，
   不是规划自由度」：`joint_path.roll_sample_step_deg: 5.0 → 360.0`，`self.rolls=[0.0]`
   单样本网格 ⇒ 全程锁 roll=0。100/100 节点仍 strict IK 通过（`roll_count=1`、
   `best_effort=False`，repair 根本没跑）。
2. **接近段在别处选 roll**。`planning_node.py:348 _select_approach_goal` 原先是 1° 步长的
   全周搜索，选到 `goal_roll=5.602507 rad`（=−39°），与 type3 的 roll=0 差 39°，
   第一个 type3 航点要把腕子拧回来。改成 `rolls = self.type3_planner.rolls`
   （接近段与装配段同一 roll 集合）后，READY→slide 只剩 3.4°（是两段规划位姿本身的差）。
3. **测试口径**。`task_drive.py` 的 A2/A3 原来在 ADJUST 状态里继续按住 advance 1 s 再取数，
   `_tick_stage_adjust` 会以 30°/s、30 mm/s 一路加到上限（+8° / +30 mm）。现在改成：
   进 ADJUST 立刻取「轨迹结束」快照 → 松 advance → settle 1.5 s → 取 settled，两个数都打印；
   驱动开头还会先松死人开关回 IDLE（上一轮残留 Q_MANUAL_ADJUST 时 enable 拉不起来）。

修好后的实测（`logs/task_A_L3_121419.csv`，栈重启后、config 为真值 trim 0.03 m/8°）：

| 拍 | 目标 | 实测（轨迹结束） | settled（含人工微调） | 判定 |
|---|---|---|---|---|
| A2 抬升 | 104 mm | **+104.5 mm** | +115.1 mm（微调 +10.6） | ✅ |
| A3 P 翻转 | 90°±1° | **90.2°** | 98.2°（=90+8° 上限打满） | ✅ |
| A4 Q 自转 | 30°±1° | **30.00°** | — | ✅ |
| A5 死人开关 | 2 s 漂移 | **0.05 mm** | — | ✅ |

模块姿态复核（`cmp_runs.py`）：P 终点 x 轴 `(-0.003,0.003,1.0)` 竖直、z 轴 `(-1,0.006,-0.003)`，
即绕世界 y 的**纯 90° 翻转**，绕自身轴的残余 ≤0.7°，无 roll 漂移。
另跑一次把 trim 上限压到 0.05°/0.1 mm 的对照（`logs/task_A_L3_121204.csv`）：
A2 +103.2 mm、A3 90.27°，与上面一致 ⇒ 数字不是微调凑出来的。

**验收口径（2026-11-27 20:40 修正）**：A2/A3 的瞬时「轨迹结束」采样会被伺服滞后污染
（同一配置六次跑，A3 落在 85.0–90.9°）。可信口径 = 「伺服收敛后的稳态度 − 微调量」：
- trim 关到 0.05°/0.1 mm（`logs/task_A_L3_121204.csv`）：A3 稳态 **90.27°**、A2 稳态 +0.1032 m；
- trim 保留 8°/30 mm（`logs/task_A_L3_121419.csv`、`123300.csv`）：A3 稳态 98.15–98.23° = 90.2 + 8（微调打满）。

两口径互相印证 ⇒ P 轴实际到 **90.2 ± 0.2°**，roll 无漂移。轨迹末瞬时值只作参考，不作判定。
ADJUST 状态下按住死人开关产生的 slide +30 mm / P +8° 是「人工微调」量，单独记、不算偏差。
站铰链（P0-b）是否真动，与本条无关——本条只证明**机械臂**把模块抬了 104 mm、翻了 90°。

**已知的测量陷阱**（都踩过）：
- 用 TCP 世界系差分算 A2 会得到 132 mm（TCP 与插入轴的几何关系 + 工具系），必须投影到 station 轴。
- A5 若在 advance 刚置 false 时立刻测，臂还在收敛，会得到 40 mm 假阳性漂移；必须先 settle 1.5 s。
- 一次性消息（`/sim/mcu/arm_enabled`、`/mcu/arm/ctrl_start`）在 DDS 刚建 match 时发会静默丢失，必须重复发 ≥1 s（10 Hz）。

**P0-b 复核（方案 (a)「运动学耦合 + 残差指标」，2026-11-27 20:40 已落）**

实现（`sim/arm_exchange_sim/arm_exchange_sim/station.py`，配置见 `simulation_config.yaml` 的 `StationPlugin` 段）：
`StationPlugin` 订阅 `/host/task_state`，一旦进入 `SLIDE_READY|SLIDE_EXECUTING|SLIDE_ADJUST|P_READY|P_EXECUTING|P_ADJUST|Q_MANUAL_ADJUST`
就 latch 模块（`energy_unit`）在 E 系的位姿，之后每 tick 把模块实测位姿**闭式**分解成柱三关节：

- `p = atan2(-z_col[0], z_col[2])`（模块 z 轴俯仰 = p 铰链角）、`rest = R_pᵀ·ΔR`、`q = atan2(rest[1,0], rest[0,0])`；
- `T = C⁻¹·Δ·C`（`C` = E 系里 M 的位姿，含 -0.169 平移的共轭），`slide = t_z − 0.108(1−cos p)`，三者按 `jnt_range` 夹紧；
- 关节**直接写 qpos**（同时写 ctrl、qvel=0）。只用 position 执行器不行：qvel 清零后伺服以几度/秒爬行，实测 8 s 才到 26°。
- 残差 = 三关节解释不了的部分：`slip = 实测平移 − C·T(链)·C⁻¹ 的平移`（mm）+ 剩余旋转角（deg），
  进遥测末尾两列（`/sim/exchange_station/assembly` 共 18 个数）→ CSV 的 `asm_resid_mm` / `asm_resid_deg` / `asm_coupled`。

自测（`check_fit.py`）：6 组 on-manifold 目标往返误差 0；超行程 `(0.164,1.588,0)` → 夹到 `(0.1,1.5708)` 并如实报 65.9 mm / 1.01°；
模块自转 2° + 3 mm → 报 9.17 mm。

实测（`logs/task_A_L3_123300.csv`，栈 12:33 重启）：
- A2 +0.1071 m、A4 q=30.00、A5 0.07 mm、状态链全通；日志 `assembly coupling latched at state=SLIDE_EXECUTING`。
- 柱读数跟着模块走：SLIDE_ADJUST `[0.100, 0.0°, −0.03°]` → P_ADJUST `[0.000, 89.03°, 0.50°]` → Q 末 `[0.000, 89.95°, −30.78°]`。
  即 **P 翻 90°、Q 转 30° 柱子 1:1 跟随**（q 为负是因为 Q 铰链轴在翻转后指向 −z）。
- **残差**：slide 段 4.1 mm / 0.15°；P 末 **172.6 mm / 0.40°**（dx=159.5 dy=−2.3 dz=−68.9 mm）；Q 末 **193.8 mm / 6.9°**。
  回滚几何实验后再跑一次复核（`logs/task_A_L3_124323.csv`）：柱读数 SLIDE `[0.100, 0.02°, −0.03°]` → P `[0.000, 89.95°, 0.59°]`
  → Q 末 `[0.000, 89.95°, −30.74°]`，残差 P 171.3 mm → Q 192.4 mm，A2 +0.1131 m、A3 轨迹末 90.29°/稳态 98.16°
  ⇒ 与 123300 一致，耦合可复现。

诊断：模块 P 段轨迹**不是绕柱铰链的弧**。铰链角解得很准（89.0–90.0°），但平移差 173 mm：
其中 −69 mm 是「要 164 mm 行程、柱只有 100 mm」（`step3_slide` range 0..0.1），另 ~160 mm 是横向，任何 (slide,p,q) 都摆不出来。
候选原因（**未验证**）：规划器的装配流形 `_poses`（`type3.py:546`）用 `r_p=0.170 / phi=0.5686 / r_q=0.130` 建柱轴，
而 `exchange_station.xml` 的 p 铰链在 `(0,0,0.108)`；且规划用的站位姿来自感知
（本轮锁到 `[0.246,−0.110,0.321]`、四元数≈单位、同时 `/host/perception/status` 报
`perception_failed: RANSAC produced fewer than four PnP inliers`），而仿真里 E 系在**世界原点**
（`where_e3.py` 实测 E=(0,0,0)、M=(−0.169,0,0)、pillar_bottom=(0,0,0)），两者差 0.4–0.6 m。
⇒ 下一步要先把「规划用的站位姿」与「模型里的柱」对齐（或让感知直接吐柱系），再看残差能否掉到 mm 级。

结论：方案 (a) 只保证**旋转**上柱子跟模块一致；平移上模块相对柱孔最大脱离 **194 mm**。
要验证真装配仍得走 (b)（被动铰链 + 碰撞），或先把站位/流形对齐让残差归零。

**对齐尝试（2026-11-27 20:41，负结果，config 已回滚）**：把规划流形改成站模型的几何
（`type3.exchange_trajectory` 的 `r_p: 0.108`、`r_q: 0.0`、`phi: 1.5708`，即「模块座在 E 原点、枢轴在 E 局部
`(0,0,0.108)` 正上方」）后重跑：slide 段正常（A2 +0.1049 m、plan 100/100），但 **P 段规划直接失败**——
`graph built valid_nodes=62/100 ik_valid_nodes=62/100 first_zero_step=62`、`message=type3 planner found no path`，
task 进 `ERROR`（`release to operator: type3 planning failed`）。
⇒ 说明 r_p=0.170/0.130/0.5686 这组数**是被可达性反推出来的**（改成 0.108 后臂在第 62 个采样点之后无 IK），
不是随手填的。所以要消残差只能反方向：**把仿真站模型改到规划的几何**（p 铰链移到位、q 铰链加偏置），
或拿 2027 真站 CAD 替换整个站模型——不能反过来拿站模型改规划。
旁证：站模型里 p 铰链在 E 局部 `(-0.169,0,0.108)`（M 的 `body_pos=-0.169` + 关节 `pos=0,0,0.108`），
从模块座（E 原点）看过去半径 0.2005 m、方位 **-0.568 rad**——`phi=0.5686` 与它精确吻合，说明 φ 确实来自这套几何，
只有 `r_p`（0.170 vs 0.2005）和 `r_q`（0.130 vs 0）对不上。

### 4.4 其他已知数据

- 像素预算（Heavy-main K 3546.6/3545.4/730.98/572.93）：1.0 m 258 px/0.31 mm；1.5 m 177 px/0.45 mm；2.0 m 135 px/0.59 mm。
- PnP 噪声（合成，5° 视角）：9 点 1 px → median 1.7 mm / p95 4.7 mm；5 点（4 角+ring）1 px → 4.2/12.4 mm。**12 点模型必须保留**。
- 2026 关键点：MARK 四角 `(-0.1, ±0.04, ±0.04)`，ring `(0,0,0)`；对象系 `+x=e、+y=右、+z=上`，单位米。
- 2027 规则：MARK 80×80、内框 20、L 块 30×30（22/8）；柱 Ø36/插入 100 mm 来自 `技术方案.md` 对 2026 的延续，不是 2027 正文逐条给出。
- 装配流程：插入 100 mm → +Z 100 mm → P 90° → Q α → 确认；Q 目标角读灯环（协议不下发）。
- 2027 官方资产（**已下载并核对，2026-11-27**）：`https://github.com/hxyulin/rm-map-tools/releases/tag/rm2027-assets-20261015`
  —— 5 个文件全部到位：`rm2027-glb-optimized.zip`（144 MB）、`rm2027-cad-step.zip`（209 MB）、
  `rm2027-simulators.zip`（201 MB）、`docs-viewer-models.zip`（186 MB）、`SHA256SUMS.txt`。
  已解压到 `/home/ank/RM/装配/sim2027/rm2027/{glb,simu,step}/energy-unit2027/`、
  `.../docs-viewer-models/models/{energy-unit2027,rmuc2027,rmul2027-1v1,rmul2027-3v3}/`。
  核对结论：
  1. `energy-unit2027/arena.glb`（657 KB / 7762 tri）+ `arena-collision.glb`（3104 tri），
     `bbox_local_m` = x ±0.0475、y 0..0.15、z ±0.0474671 → **Ø95 × 高 150 mm**，与仓库现用
     `model/model/field_assets/Energy_Unit.STL` 完全一致，**不需要替换**。
  2. `articulation.json` 写明 `"No 2026 joint bindings or reconstructed geometry transferred."`，
     `simu/*/model.sdf` 里 joints=0 / movable_joints=0；`semantic-rules.json` 每个件 roles 都只有 `["assembly"]`。
  3. `rmuc2027` 只有 16 个整体件（floor / centre-platform / ramp / road / resource-zone / fortress / fan / base / full-map），
     **没有独立的装配柱（科技核心）资产**；GLB 节点名只有 `source_<id>_<n>`，无语义。
  → 2027 官方包**只能当外观/碰撞体**，box 近似 MARK + 自建装配铰链的路线保持不动。版权属 DJI/RoboMaster（`NOTICE.md`）。
  4. 本机 pylib 里**没有 trimesh**；要读 GLB 得自己写最小解析器（JSON chunk + POSITION/indices accessor）或先装 trimesh。

### 4.5 2026-11-27 这一轮做了什么

1. **容器重建**：宿主重启把 `--rm` 容器清了，重建镜像/挂载不变；这次去掉 `--gpus all`（NVML 挂了，MuJoCo 走 X 软渲染，感知跑 CPU）。
2. **hppfcl 装通**（原 §5.6 的阻塞）：PyPI 的 cmeel 依赖链一起装即可，不需要 conda。命令与验证写进 §5.6；环境变量收进 `sim2027/env.sh`（§3.3）。
3. **全栈起来**：`sim + perception + planning + task` 四个节点同时活，planning 打印 IK 分支参数、task 进入 `IDLE level=3`。
4. **状态机接口梳理**（为下一轮驱动做准备，见 §7.1）：把"操作手按键"对应的 6 个话题和 1 条状态迁移链读清楚了，列成表。
5. **2027 官方资产地址查实**（§4.4）：确认 GitHub release 里 5 个文件的实际内容和大小。

### 4.6 2026-11-27 晚：任务 A 打通（工具与结论）

> 仓库里的未提交改动：`station.py`（装配铰链遥测 + 耦合，见下）。其余全是 `/home/ank/RM/装配/sim2027/` 下的宿主脚本。
> （2026-11-27 21:30 追加：相机云台那次改动见 §4.7，已单独提交。）

1. **ompl 补齐** → approach 能出解（`BIT* cost 1.6665`，`sparse_steps=2 dense_steps=2001`）。见 §3.2 / §5.11。
2. **写驱动器** `sim2027/task_drive.py`（拍次驱动 + 20 ms 采样 CSV）、`reset_task.py`（回 IDLE）、`analyze_run.py`。
3. **给 sim 加装配铰链遥测**：`sim/arm_exchange_sim/arm_exchange_sim/station.py` 里 `StationPlugin.setup()` 建
   `/sim/exchange_station/assembly`（`Float64MultiArray`，0.02 s），数据 = `[step3_slide_m, p_axis_rad, q_axis_rad,
   energy_unit_x, y, z, R(3×3 行主序 9 个)]`；`symlink-install` 下改完直接生效，不用重编译。
   坑：`msg.data += [列表]` 会报 `TypeError: can only extend array with array (not "list")`，要先拼 Python list 再赋值。
4. **两条驱动脚本的 bug 已修**（新会话别重犯）：
   `ArmMCU2HostMsg` 没有 `host_state` 字段（要订阅 `/host/arm/host_output`）；`wait_state()` 不能在刚发 start 后
   因读到上一拍 `IDLE` 就 abort（只对 `ERROR` abort）。
5. **结论**：状态机全通，A3/A2 数字有偏差、装配铰链没动 → 见 §4.3.2。

### 4.7 2026-11-27 21:00 相机云台：从"跟着臂走的平板"改成"底盘固定二轴云台"

> **来源**：用户指出实车相机在机械臂**后方一个独立云台上**，可独立左右/上下转，不随 joint1 旋转。
> 旧实现是 mocap 平板 `parallel_camera_mount` 由 `CameraMountPlugin` 每帧挪到「link2 末端 O2E + [0,0,0.18]」，
> 姿态补偿回 F1（只跟 joint1 yaw）——与实车不符，且相机永远贴在臂上。

**改动**

1. `model/model/arm/RM2026Arm.xml`：`parallel_camera_mount` 从 worldbody 的 mocap 子树移到 `<body name="chassis">` 下，
   `pos="0.25 0.20 0.35"`（臂座后方 250 mm、侧偏 +y 200 mm、离地 650 mm；世界系 `(0.40, 0.20, 0.65)`），
   `euler="0 0 π"` → yaw=0 时光轴朝车头 -x。euler 必须写**精确 π**：写 3.14159 会残留 2.65e-6 rad 倾角，单测断言不过。
   左相机 `second_camera_left_mount` 挪到云台轴线上（原来 ±0.13 并联双机），右相机留在 `0 -0.13 0`（未使用）。
   云台 yaw/pitch 关节名与 `cam_left_yaw/cam_left_pitch` 执行器不变，`/mcu/gimbal/control` 照旧驱动。
2. `arm_exchange_sim/tf.py`：删 `camera_reduced_frame` 节点和 `arm_base -> camera_reduced_frame` 链，
   改为静态发 `chassis -> second_camera_*_mount`（`invert(_body_matrix(chassis)) @ _body_matrix(mount)`）；
   动态仍发 `world->base_link`、`world->exchange_station`、`mount->link`（云台关节）。
   `on_compile_callback` 里补一句 `mujoco.mj_forward`，否则静态变换拿不到编译后的 body 位姿。
3. 删 `arm_exchange_sim/camera_mount.py`（147 行，`CameraMountPlugin` + `ParallelMountKinematics` 全作废），
   并清掉配置里所有 `CameraMountPlugin` 与 tf 的 `camera_mount:` 块：仓库 `config/simulation_config.yaml`、
   `tools/ore_sim2027/{ore_headless,ore_fovy}.yaml`，宿主 `sim2027/{ore_vis,ore_headless,ore_fovy,headless}.yaml`。
4. 单测换成 `test_camera_gimbal_is_chassis_mounted`：挂载链含 chassis 不含 link1、joint1=1.0 时
   `cam_xpos/cam_xmat` 不变、位置 `[0.4, 0.2, 0.65]`、光轴 `-rot[:,2] ≈ (-1,0,0)`（朝车头）。

**验证**

- `tf2_echo chassis second_camera_left_mount` = `[0.250, 0, 0.050]` 绕 z 180°；`pytest test` → 3 passed。
- 350 mm 高时相机正对第一节臂背面，交换站完全不在画面；**650 mm + 侧偏 200 后站和白色定位框完整可见**。
- 换视角没让感知退化：`/host/perception/exchange_station_pose` = `(0.2497, -0.1124, 0.3208)`，
  仿真真值 `base_link->exchange_station` z=0.324；旧视角是 `(0.2472, -0.1104, 0.3214)` —— 同一水平（1～3 mm）。

**任务 A 复跑**（`sim2027/logs/task_A_gimbal650.csv`，11 次迁移全通，IDLE→…→Q_MANUAL_ADJUST）：

| 拍 | 目标 | 实测 | 判定 |
|---|---|---|---|
| A1 approach | 到 READY_TO_EXCHANGE | 4.92 s | ✅ |
| A2 抬升 | 100 mm | 轨迹末 **+103.2 mm** | ✅ |
| A3 P 翻转 | 90°±1° | **89.63°** | ✅ |
| A4 Q 自转 | 30°±1° | **30.00°** | ✅ |
| A5 死人开关 | 保持不漂 | 2 s 漂 **0.22 mm**，`host_state=7` | ✅ |

**两个坑**

- 离线渲染（`MjModel.from_xml_path` 直接加载 scene）**不跑 `StationPlugin`**，站的三铰链停在 qpos=0，
  跟运行中的姿态不一样；要对比就从运行中的仿真抓帧（`sim2027/grab_ore.py`），别用渲染图。
- 宿主机 `python3 -m py_compile` 会被 cwd 里的 `operator.py` 遮蔽 stdlib 报错；编译和单测都在容器里做
  （`docker exec rm_hkust_sim ...`），容器内仓库路径是 `/workspace/ore_sim/ore_sim/hkust_runtime/...`（注意双层 `ore_sim`）。

**遗留**：`250/200/650` 是估的，等实车量出来换三个数（改 `RM2026Arm.xml:42` 一行 + 单测一处断言）；
默认俯仰仍是 0°（水平），实车对站大约要 -10°～-15°，靠发 `/mcu/gimbal/control` 压。

## 5. 已知阻塞与坑

1. **中文路径**：见 §2，必须 ASCII 挂载。
2. **PYTHONPATH**：写 `pylib:$PYTHONPATH`，覆盖会丢 ROS 的 `ament_package`。
3. **无头**：仍要 DISPLAY + X11 socket（GLFW 无条件初始化）。
4. **`--symlink-install` 冲突**：已有实体目录时会失败，换全新 `build_all`/`install_all` 即可。
5. **杀进程**：`pkill -x simulator` 有时不生效，按 PID `kill -9`；`pkill -f` 会误杀执行命令的 shell（exit 143）。
6. ~~**hppfcl 缺失**~~ **已解决（2026-11-27）**：不用 conda，PyPI 的 cmeel 家族直接装齐依赖即可：

   ```bash
   PYTHONPATH=/workspace/RM/sim2027/piplib python3 -m pip install --no-cache-dir --upgrade \
     --target /workspace/RM/sim2027/pylib_extra \
     "hpp-fcl==2.4.4" "cmeel-boost~=1.83.0" cmeel-assimp cmeel-octomap cmeel-qhull "eigenpy>=3.1,<4"
   ```

   装完 `pylib_extra/cmeel.prefix/lib` 下会有 boost 1.83 等 82 个库；只要 `PYTHONPATH` 指到
   `cmeel.prefix/lib/python3.10/site-packages`、`LD_LIBRARY_PATH` 指到 `cmeel.prefix/lib`（见 §3.3 的 env.sh）
   就能 `import hppfcl`，`planning_node` / `task_node` 正常启动（实测：planning 打印
   `ik_branch=7 ... roll_count=72 best_effort_ik=True`，task 进入 `state=IDLE level=3`）。
   注意 `pylib` 必须排在 cmeel site-packages 之后（cmeel 里也带了一份 numpy 1.26.4，两边同版本无所谓，但别让 cmeel 抢 ROS 依赖）。
7. **MuJoCo texture**：3.4/GLFW 下不可用，别再花时间；要么用几何近似，要么等 CAD 的 UV 资产。
8. **站点位姿必须落在 MJCF 关节限位内**：`station.initial_state` 或 `set_state` 超限时，qpos 被限位顶回、
   位移持续若干帧，画面每帧都不同（表现为同一位姿的检测结果随机翻转、GT 与检测差几百 px）。
   限位写在 `exchange_station.xml` 的 `level_*` joint `range` 与 actuator `ctrlrange`；sweep 脚本已加 `check_state()`。
9. **云台**：`/mcu/gimbal/control`（`ArmCtrlGimbalControlMsg{camera,yaw,pitch}`，camera 0=left）写一次即持久；
   `+yaw` 让画面内容左移。pitch 有限幅（见 `operator.py` 的 `_publish_gimbal_control_from_keys`）。
10. **重启 sim**：宿主 shell 里 `pkill -f` 会自杀；用 `/home/ank/RM/装配/sim2027/restart_sim.sh <yaml> [yaw]`，
    它走 `docker exec ... pgrep/cpkg` 取 PID、`kill -9`、再 `docker exec -d` 重启并等 `Published first camera frame`。
    带窗口的整栈启停用 `start_full_vis.sh`（§3.3.1）。
11. **MIT-SHM / 容器 IPC**：容器不带 `--ipc=host` 时，MuJoCo 大窗口一 swap 就
    `X Error ... Major opcode 130 (MIT-SHM) / Minor opcode 3 (X_ShmPutImage)` 然后 simulator 进程 exit 1；
    小窗（320×240）测不出来。见 §3.1。
12. **ompl 缺失**（2026-11-27 修）：现象是 `task_node` 进 `PLANNING_APPROACH` 后
    `[ERROR] [planning_node-3]: process has died`，堆栈为
    `arm_exchange_core/planning/type2.py:24 in plan_joint_path_bitstar → import ompl.base as ob → ModuleNotFoundError`。
    装法见 §3.2（whl 装进 `pylib`，它已在 `env.sh` 的 PYTHONPATH 里）。
13. **`sim2027/logs/` 属 root**：容器内跑脚本写进去没问题，宿主 ank 直接写会被拒；
    宿主侧重定向到 `/tmp` 再拷。CSV 因此都在容器路径 `/workspace/RM/sim2027/logs/`（=宿主 `sim2027/logs/`）。
14. **装配铰链锁死是"默认行为"不是 bug**：`ctrl_m_axis/ctrl_p_axis/ctrl_q_axis` 没有驱动源，
    MuJoCo 的 position 执行器 ctrl 默认 0 → 铰链被 kp 4000 硬按在 0。想让它动必须先决定驱动方式（§4.3.2 / §8）。

## 6. 关键文件

| 用途 | 路径 |
|---|---|
| 分支根 | `/home/ank/RM/装配/ore_sim` |
| 感知检测 | `ore_sim/hkust_runtime/core/arm_exchange_core/perception/detector.py` |
| PnP | `ore_sim/hkust_runtime/core/arm_exchange_core/perception/pose.py` |
| 感知节点 | `ore_sim/hkust_runtime/host/arm_exchange_host/perception_node.py` |
| 配置 | `ore_sim/hkust_runtime/core/arm_exchange_core/system_config.yaml` |
| station XML | `ore_sim/hkust_runtime/sim/arm_exchange_sim/model/model/exchange_station/exchange_station.xml` |
| 2027 MARK 纹理 | `/home/ank/RM/装配/sim2027/mark2027_texture.png`（800×800，从规则图 5-8 抠） |
| 调试脚本 | `/home/ank/RM/装配/sim2027/{probe_mark2027.py, grab_ore.py, det_dbg.py, tex_test*.py}` |
| 无头配置 | `/home/ank/RM/装配/sim2027/ore_headless.yaml` |
| 环境脚本 | `/home/ank/RM/装配/sim2027/env.sh`（source 一次拿到全部 PYTHONPATH/LD_LIBRARY_PATH） |
| 扫描/分析脚本 | `/home/ank/RM/装配/sim2027/{sweep_pose.py, analyze_sweep.py, gimbal_aim.py, restart_sim.sh}` |
| 真机分辨率副本 | `/home/ank/RM/装配/sim2027/model_fovy/`（`model/arm/RM2026Arm.xml` 的 `second_camera` 改 fovy=27.4）+ `/home/ank/RM/装配/sim2027/ore_fovy.yaml`（2048×1152） |
| 任务 A 驱动器 | `/home/ank/RM/装配/sim2027/task_drive.py`（`--level/--q-deg/--stop-at/--csv`） |
| 复位 / 分析 | `/home/ank/RM/装配/sim2027/{reset_task.py, analyze_run.py}` |
| 带画面整栈启动 | `/home/ank/RM/装配/sim2027/{start_full_vis.sh, ore_vis.yaml, host_vis.log, sim_windows.png}` |
| 相机云台（模型） | `ore_sim/hkust_runtime/sim/arm_exchange_sim/model/model/arm/RM2026Arm.xml`（`parallel_camera_mount` 挂在 `chassis` 下） |
| 相机云台（TF） | `ore_sim/hkust_runtime/sim/arm_exchange_sim/arm_exchange_sim/tf.py`（`chassis -> second_camera_*_mount`） |
| 云台渲染/扫描 | `/home/ank/RM/装配/sim2027/{render_gimbal.py, render_gimbal_options.py, gimbal_overview.png, gimbal_options*.png, ore_frame.png}` |
| 换云台后的任务 A 数据 | `/home/ank/RM/装配/sim2027/logs/task_A_gimbal650.csv` |
| 任务 A 数据 | `/home/ank/RM/装配/sim2027/logs/task_A_L3_*.csv`（容器内路径 `/workspace/RM/sim2027/logs/`） |
| 2027 官方资产（已解压） | `/home/ank/RM/装配/sim2027/rm2027/` |

配置里已改：`system_config.yaml` 第 102/104 行 `yolo_device`/`hrnet_device` 由 GPU 改 CPU；detector 段在 `perception.pipeline.keypoint_detector`。

权重：`hkust_runtime/weights/{yolo_v10.12_openvino_model, litehrnet30_v11.0_openvino_model}`（后者实际是 v9.1，名字待核）。

## 7. 下一步（按优先级）

**当前最优先 = 把 §7.1 任务 A 的两个遗留问题解决**（状态机已全通，数字见 §4.3.2）：

- ~~**P0-a｜A3 的 +11°**~~ —— **已闭环（§4.3.2「P0-a 复核」，commit 31a9c14）**：实测拆成
  5°（type3 roll 自由漂）+ 8°（测试自己按住 advance 打满 P_ADJUST 微调上限）。
  修法：`roll_sample_step_deg: 360.0` 锁单一 roll（论证：绕插入轴的滚转由装配柱决定，不是规划自由度）
  + 接近段 roll 改用 type3 的 roll 集合。修后 A2=+104.5 mm、A3=90.2°，口径按「轨迹结束」定稿。
- **P0-b｜装配站三铰链**（**方案 (a) 已落，残差待收**）：§4.3.2「P0-b 复核」。柱三关节现在按模块实测位姿 1:1 跟随
  （P 90°、Q −30.8° 都对），但残差 P 末 172.6 mm、Q 末 193.8 mm ⇒ 模块实际不是绕柱孔转的。
  下一步：对齐「规划用的站位姿」与「模型里的柱」（感知 RANSAC 当前是 failed，报的位姿与 E 系差 0.4–0.6 m），
  残差能掉到 mm 级才算 (a) 站得住；否则只能上 (b) 被动铰链 + 接触。
- 之后：把 CSV/结论按 HANDOFF 要求归档（§4.3.2 已写）、再做下面 1–3 的次要项。

下面 1–3 是已排期但可以让位的次要项。

1. ~~摆到画面中心 + 扫位姿统计~~ —— **已完成（§4.3.1）**：云台 yaw=+0.368 居中，640 与真机分辨率（2048/f=2363）
   各扫 84 pose；结论是 5 mm / 0.6–0.9°、分辨率不是瓶颈。
2. **云台联动的动态测试**（用户点名"后面再测"）：现在只做了静态瞄准。要验证的是
   `/mcu/gimbal/control` 在跟踪过程中的时延/超调、以及 yaw/pitch 与图像速度的关系（实测 -600 px/rad@f=554、
   -2366 px/rad@f=2363），为"边转云台边解位姿"给定标定常数。
3. **PnP 门限改造**：`ransac_reprojection_error_px` 从绝对 px 改成角门限（或按 f 缩放）；
   点数量门限**已定稿（任务 #16）**：`min_visible_keypoints` 删除，12 点全检（含 ring），缺一整帧作废。
4. ~~补 hppfcl~~ **已完成**（§4.5 / §5.6）。下一步就是 **§7.1 的任务 A**：驱动状态机真跑 L1→L2→L3。
5. **2027 真资产**：官方 CAD 下来后替换 box 近似；或等 CAD 的 MARK UV 再修纹理路线。
6. **数据/训练**：误差瓶颈已确认是 keypoint 头角精度（2.5 mrad），要提升只能换头/补数据：
   Blender 合成 3–5k + 自动标注；实车后做手眼/延迟/力控标定。

### 7.1 任务 A：仿真里把 L1→L2→L3 跑通（**状态机已通，剩物理保真度**，实测见 §4.3.2）

**为什么做**：感知、规划、任务三个节点已经都在跑，但从没有人真正走过完整流程。官方 2027 资产明确"不含关节绑定"，
所以装配动作只能靠这套状态机验证——这是离"能上实车"最近的一步。

**目标**：用 ROS 消息模拟操作手（选难度 / 按住死人开关 / 确认），让 `task_node` 走完
`选难度 → 接近 → 确认插入 → 抬升 100 mm → P 轴翻 90° → Q 轴转到目标角 → 确认`，
记录每步的状态序列、耗时、关节轨迹，并检查有没有撞限位、死人开关是否真的生效。

**接口（已核对 `task_node.py` 源码）**：

| 方向 | 话题 | 类型 | 作用 |
|---|---|---|---|
| 发 | `/sim/mcu/arm_enabled` | `std_msgs/Bool` | 使能。不发 true 时 task_node 一律不执行控制（会先缓存 level 等使能） |
| 发 | `/mcu/arm/ctrl_start` | `ArmCtrlStartMsg{uint8 level}` | 步骤 1，选难度 1/2/3 |
| 发 | `/mcu/arm/ctrl_advance` | `ArmCtrlAdvanceMsg{bool active}` | **死人开关**：false 时轨迹停在原地保持（`_tick_stage_playback` 直接 return） |
| 发 | `/mcu/arm/ctrl_enter` | `std_msgs/Empty` | 步骤 2/4/5 的"确认"（插入完成 / 抬升确认 / P 确认） |
| 发 | `/mcu/arm/ctrl_q` | `ArmCtrlQMsg{mode,q_deg10}` | Q 目标角，`q_deg10` 单位 0.1°；MODE_TARGET=0 / MODE_DELTA=1 |
| 收 | `/host/task_state` | `std_msgs/String` | 状态机当前状态 |
| 收 | `/host/arm/host_output` | `ArmHost2MCUMsg{host_state,position[6],velocity[6]}` | 下发的关节指令 |
| 收 | `/mcu/arm/state` | `ArmMCU2HostMsg{enabled,position[6],velocity[6]}` | MCU 回报（sim 的 `arm.py` 插件发布） |

状态迁移（`_on_ctrl_start` / `_on_ctrl_enter` 实证）：
`IDLE --start(level)--> WAITING_PERCEPTION --approach 规划执行--> READY_TO_EXCHANGE`
`--enter-->` L1 停在此；L2/L3 → `SLIDE` 规划执行 → `SLIDE_ADJUST` `--enter-->` L2 停在此；L3 → `P_EXECUTING` → `P_ADJUST`
`--enter--> Q_MANUAL_ADJUST --ctrl_q-->` 转到目标角。

**分 4 拍，每拍单独验收**：

| 拍 | 做什么 | 通过标准 |
|---|---|---|
| A1 | 使能 + `start(level=1)`，advance=true | 状态到 `READY_TO_EXCHANGE`，不报 ERROR（这一步真正检验 approach 规划 + IK 收敛） |
| A2 | 重来一次 level=2，到 READY 后 `ctrl_enter` | slide 轨迹播完进入 `SLIDE_ADJUST`；抬升到 100 mm 误差 <2 mm；关节不越限 |
| A3 | level=3，`enter` 过 slide 后再 `enter` | P 轴到 90°±1°，翻转过程无穿模/越限 |
| A4 | 在 `Q_MANUAL_ADJUST` 发 `ctrl_q` 目标 30° | Q 到位 ±1°，稳定 <1 s |
| A5 | 任一执行中把 advance 设 false | 关节指令停止前进（保持当前点），恢复 true 后继续 —— 证明死人开关有效 |

**已知风险（按可能性排序）**：
1. **approach 规划 IK 不收敛**：站台位姿 + 臂 home 位姿可能超出工作空间。先扫 5–10 组合法站台位姿，挑能收敛的再做后续。
2. **抬升/翻转到底是谁在动**：`exchange_station.xml` 里 M body 的 `step3_slide` / `p_axis` / `q_axis` 是装配铰链，
   我们发的是机械臂 6 关节指令。如果铰链需要靠接触力带动（而不是我们直接驱动），A2 可能"命令发了但铰链没动"——
   这是本轮要先确认的第一件事，决定后面是改 XML 驱动方式还是改任务实现。
3. **感知误差进规划**：站台 pose 有 ~5 mm 偏差，插入间隙小时可能撞。做法是同一场景跑两遍（感知位姿 vs TF 真值），
   分开看"感知误差"和"规划问题"，别混在一起调。
4. **臂跟不上轨迹**：sim 的 arm 有 PID + 力矩限幅（`torque_limit=[80,80,60,30,20,20]`），快速时间参数化会掉队，
   表现为到位慢。先看 A1 的跟踪误差再决定是否放慢 `FixedDurationParameterizer`。

**产物（已交付）**：`sim2027/task_drive.py`（`--level/--q-deg/--stop-at/--csv`；`--advance-pattern` 未实现，
死人开关是固定「走完 Q 后置 false 测保持」）、CSV 在 `sim2027/logs/task_A_L3_<HHMMSS>.csv`、
结论已写进 §4.3.2。**未做**：rosbag（用 CSV 代替）、A1/A2/A3 分拍单独跑（现在是 L3 一条链覆盖全部，L2 停点未单独验）。

## 8. 待用户确认

- ~~2027 官方资产在哪下~~ **已解决（§4.4）**：用户已下载并核对，结论是"只能当外观/碰撞体"，
  能量单元尺寸与现用 STL 一致、无独立装配柱资产、joints 全空 → **box 近似 MARK 继续用**。
- **新问题（等答复）**：装配站 `step3_slide/p_axis/q_axis` 三个铰链要不要真的动起来？
  现在它们被 position 执行器锁在 0，全程由机械臂搬模块（§4.3.2 问题 1）。
  选项：(a) 仿真侧耦合（铰链跟随任务的 slide/p/q，改动小、快，但等于自己证明自己）；
  (b) 改被动关节 + 模块接触（像真机那样靠臂推，工作量大，但结论能指导真机）。
  现状：三个铰链已有遥测 `/sim/exchange_station/assembly`（`station.py`，commit 31a9c14），
  改 (a)/(b) 前后都能直接用同一份遥测比对「铰链到底动没动、动多少」。
- **新问题（等答复）**：A3 验收口径按「模块整体姿态变化」（现测 101.2°，含 roll 漂移）
  还是按「P 轴自身角度」（设计上就是 90°）判？
- 是否接受 box 近似 MARK 作为现阶段评测资产（真纹理暂时做不出来）。
- **相机云台的真实外参（等实车测量）**：现按「臂座后方 250 / 侧偏 +y 200 / 离地 650」mm 摆，
  实车三个数报给就换（`RM2026Arm.xml:42` + 单测一处）。
- **默认俯仰要不要设 -10°**？现在是水平 0°，实车对站大概要 -10°～-15°（`/mcu/gimbal/control` 可压）。
- 装配柱跟随的 slip（P 段最大 172 mm）要不要专门查一轮，还是等真机接触模型一起做。
- hppfcl 走 conda 还是源码。
- 2027 官方 CAD 是否由我下载（用户此前说不会下）。
- ~~要不要先花一轮把相机 fovy 调到真机角分辨率再复测？~~ **已做（§4.3.1）**：结果推翻"分辨率能救精度"的假设。
- 新问题：既然角精度卡在 2.5 mrad，**要不要现在就换 keypoint 头 / 补数据**，还是等 2027 真 CAD 到位再一起做？
- 真机视场只有 30.3°，1 m 处 0.54 m 宽，站体侧向时 aux 点易出画：**真机上是否接受"12 点不全"降级到 5 点（~13 mm）**，
  还是要求操作手一直把整站框进画面？
