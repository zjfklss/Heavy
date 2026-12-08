# 仿真跑起来（从零到出结果）

适用：Linux 桌面 + Docker。读完第 0 节就知道要装什么，第 3 节开始就能出结果。

## 最快：一条命令

```bash
bash ~/RM/装配/sim2027/demo.sh
```

不用 `export` 任何变量，也不用先 `cd`；脚本自己找仓库根。第一次会自动建容器、起栈、跑 A1–A5。

> **路径约定**
> - 这台机器上仓库就在 `~/RM/装配`，下面所有命令都按这个路径写，**复制就能跑**。
> - 换机器/换目录时，把命令里的 `~/RM/装配` 换成你的克隆路径即可；命令里路径不加引号，`~` 才会展开。
> - 容器里固定是 `/workspace/RM/...` 和 `/workspace/ore_sim/...`，与你在宿主把仓库放哪无关。
> - 文中标注「容器内」的命令要先 `docker exec -it rm_hkust_sim bash` 进去。

## 0. 一次性安装（新成员）

| 需要什么 | 检查方法 | 怎么装 |
|---|---|---|
| Docker | `docker ps` 不报错 | `sudo apt install docker.io`，并把用户加进 docker 组 |
| 图形界面 | `echo $DISPLAY` 有值 | 登录桌面即可；远程 `ssh -X` 也能跑但慢 |
| 核显设备 | `ls /dev/dri` 有 renderD128 | 没有也能跑，只是更慢（软件渲染） |
| ROS 镜像 | `docker images osrf/ros` | `docker pull osrf/ros:humble-desktop`（约 5 GB） |
| Python 依赖 | — | 见 0.2（一次约 3–5 分钟） |
| 感知权重 | — | 见 0.3（不在仓库里） |

### 0.1 起容器

```bash
xhost +SI:localuser:root          # 让容器里的 root 能连上你的 X
docker run -d --rm --name rm_hkust_sim --ipc=host --net=host \
  -e DISPLAY=${DISPLAY:-:1} -e MUJOCO_GL=glfw \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw -v /dev/dri:/dev/dri \
  -v ~/RM/装配:/workspace/RM \
  -v ~/RM/装配/ore_sim:/workspace/ore_sim \
  osrf/ros:humble-desktop sleep infinity
```

三个参数不能省：`--ipc=host`（MuJoCo 大窗走共享内存，少了会崩）、`/dev/dri`（渲染）、
两个 `-v`（代码和依赖都在挂载里，容器是 `--rm` 的，重启后重建即可，数据不丢）。

### 0.2 装 Python 依赖

```bash
docker exec -it rm_hkust_sim bash
# ---- 以下在容器内 ----
PYTHONPATH=/workspace/RM/sim2027/piplib python3 -m pip install --no-cache-dir \
  --target /workspace/RM/sim2027/pylib \
  numpy==1.26.4 PyYAML==6.0.2 mujoco==3.4.0 glfw==2.10.0 readerwriterlock==1.0.9 \
  opencv-contrib-python==4.10.0.84 openvino==2025.4.1 scipy pyopengl ompl==2.0.0

PYTHONPATH=/workspace/RM/sim2027/piplib python3 -m pip install --no-cache-dir --upgrade \
  --target /workspace/RM/sim2027/pylib_extra \
  "hpp-fcl==2.4.4" "cmeel-boost~=1.83.0" cmeel-assimp cmeel-octomap cmeel-qhull "eigenpy>=3.1,<4"

exit
```

> `piplib` 是随仓库带的 pip 引导（系统 python3.10 没有 pip）。第二条装的是 hppfcl 的 cmeel 依赖链，
> 装完 `pylib_extra/cmeel.prefix/lib` 下应有 80 多个 `.so`。`env.sh` 已经把这些路径都配好了，不用动。

### 0.3 放感知权重

从队里网盘/群文件拿两个 OpenVINO 模型目录，放到：

```
~/RM/装配/ore_sim/ore_sim/hkust_runtime/weights/
├── yolo_v10.12_openvino_model/
└── litehrnet30_v11.0_openvino_model/
```

缺权重的表现：仿真照常跑，感知节点报错、检测不到 MARK。权重不进 git（`.gitignore` 已忽略）。

## 1. 编译（首次或改了 C++ 才做）

```bash
docker exec rm_hkust_sim bash -lc '
source /opt/ros/humble/setup.bash && source /workspace/RM/sim2027/env.sh &&
cd /workspace/ore_sim/ore_sim/hkust_runtime &&
colcon build --symlink-install --build-base build_all --install-base install_all \
  --base-paths interfaces core sim host \
  --packages-select arm_exchange_interfaces arm_exchange_core mujoco_engine arm_exchange_sim arm_exchange_host \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3'
```

约 3 秒，5 个包。Python 代码是 symlink-install，改完不用重编；改了 C++（`mujoco_engine` 等）才重跑。

## 2. 一键跑（推荐）

```bash
bash ~/RM/装配/sim2027/demo.sh
```

这一条会：起容器（没起的话）→ 起栈（MuJoCo 窗口 + 感知窗口）→ 复位到 IDLE → 跑 A1–A5 → 打印结果和 csv 路径。

变体：

```bash
bash ~/RM/装配/sim2027/demo.sh --restart     # 强制重启整栈
bash ~/RM/装配/sim2027/demo.sh --q-deg 45    # 换 Q 手调角（默认 30°）
bash ~/RM/装配/sim2027/demo.sh --capture     # 同时按 4 fps 录 MuJoCo 窗到 _cap/live/
```

看到两个窗口就对了：`MuJoCo Arm Exchange Sim`（3D，鼠标拖动转视角）和 `second_camera_perception`（相机 + 检测框）。

## 3. 分步跑

```bash
# 起栈（带画面）
bash ~/RM/装配/sim2027/start_full_vis.sh

# 只跑任务（容器内），--stop-at ready|slide|p|q 可停在任意阶段
docker exec rm_hkust_sim bash -lc "source /opt/ros/humble/setup.bash; source /workspace/RM/sim2027/env.sh; \
  python3 -u /workspace/RM/sim2027/task_drive.py --level 3 --q-deg 30 --csv /workspace/RM/sim2027/logs/myrun.csv"

# 复位（Q 状态下必须先复位才能再 start）
docker exec rm_hkust_sim bash -lc "source /opt/ros/humble/setup.bash; source /workspace/RM/sim2027/env.sh; \
  python3 /workspace/RM/sim2027/reset_task.py"
```

csv 落在容器内 `/workspace/RM/sim2027/logs/`，宿主对应 `~/RM/装配/sim2027/logs/`（该目录属 root，宿主只能读）。

## 4. 出图和视频

```bash
# csv 离线渲染成回放视频（10 fps，固定机位，带阶段字幕）
docker exec rm_hkust_sim bash -lc "source /workspace/RM/sim2027/env.sh; \
  python3 /workspace/RM/sim2027/replay_video.py /workspace/RM/sim2027/logs/myrun.csv /workspace/RM/sim2027/_cap/out"

# 把 demo.sh --capture 录的帧合成 mp4/gif
docker exec rm_hkust_sim bash -lc "source /workspace/RM/sim2027/env.sh; \
  python3 /workspace/RM/sim2027/make_video.py"
```

容器里没装 ffmpeg，用的是 `cv2.VideoWriter` + PIL；xwd 帧必须用容器里的 python 解析
（`pylib` 是 3.10 的 numpy，宿主 3.12 导不进来）。

## 5. 出问题先看这四条

1. **窗口没出来**：`xhost +SI:localuser:root` 做了吗？`DISPLAY` 对吗？看 `~/RM/装配/sim2027/host_vis.log`。
2. **MuJoCo 崩溃/闪退**：容器少了 `--ipc=host`，或 `/dev/dri` 没挂。
3. **跑完不结束、任务卡住**：上一次 `docker exec` 被 Ctrl-C 不会杀容器里的 `task_drive.py`，
   `pkill -9 -f task_drive.py` 再跑。`demo.sh` 每次会自己清。
4. **感知没反应**：`/host/perception/status` 只在看到目标时才发，模块停在装配柱里时静默是正常的；
   存活看 `/host/task_state`。真挂了多半是权重没放（0.3）。

还有两条历史坑：装配柱跟随 Q 角时会有约 26 mm 滑移提示（L3 演示不影响）；
站点位姿超 `exchange_station.xml` 关节限位时 qpos 会被顶回，表现为每帧检测结果乱跳。

## 6. 文档索引

| 文件 | 内容 |
|---|---|
| `STATUS.md`（仓库根） | 先读：当前状态、已确认结论、外部阻塞 |
| `任务总表.md`（仓库根） | **唯一任务台账**：优先级/状态/依赖/验收 |
| `HANDOFF_ore_sim.md`（仓库根） | 2025-11 交接细节（历史背景，路径已按新布局更新） |
| `sim2027/CORE_POSE_RULES.md` | 科技核心位姿规则（表 5-10）、仿真关节映射、难度边界图 |
| `sim2027/docs/解算-*.md` | 车位/云台可行域结论与已撤回的错误 |
| `sim2027/docs/借鉴-*.md` | 港科大/中南报告对照与优化项论证 |
| `sim2027/docs/待办-步骤5-*.md` | 步骤 5 刻度灯视觉闭环的规则事实与拆解 |
