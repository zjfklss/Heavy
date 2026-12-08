# RM2027 重装自动对矿（装配工作区）

RoboMaster 2027「重装机器人」能量单元装配：仿真验证、科技核心位姿解算、车位/云台可行域分析。

## 目录

| 路径 | 内容 |
|---|---|
| `STATUS.md` | **先读这个**：当前状态、已确认结论、外部阻塞、目录布局 |
| `任务总表.md` | **唯一任务台账**：所有任务的优先级/状态/依赖/验收；新增任务只写这里 |
| `sim2027/` | 运行外壳：起栈/复位/跑任务脚本，相机视野与解算分析工具，扫描数据与截图，结论文档 |
| `ore_sim/` | 仿真与运行时源码（MuJoCo 场景、`RM2026Arm.xml`、感知 PnP、规划、轨迹、host 节点） |
| `技术方案.md` | 2027 赛季公开方案调研 |
| `HANDOFF_ore_sim.md` | 2025-11 仿真栈交接细节 |

## 环境：你需要自己装的东西

仓库里**不含**运行环境，第一次上手按顺序装：

| # | 装什么 | 命令 / 位置 | 大小 |
|---|---|---|---|
| 1 | Docker + ROS 镜像 | `docker pull osrf/ros:humble-desktop` | ~5 GB |
| 2 | 图形与渲染 | 桌面登录，确认 `echo $DISPLAY`、`ls /dev/dri` 正常 | — |
| 3 | Python 依赖（numpy/mujoco/openvino/opencv/scipy/ompl） | `--target $ROOT/sim2027/pylib`，命令见 `sim2027/RUNBOOK.md` §0.2 | ~2.5 GB |
| 4 | hppfcl 依赖链（cmeel） | `--target $ROOT/sim2027/pylib_extra`，同 §0.2 | ~370 MB |
| 5 | 感知权重 | 两个 OpenVINO 模型目录 → `ore_sim/ore_sim/hkust_runtime/weights/` | ~44 MB |

权重不在仓库里（`.gitignore` 忽略），找队里要。缺权重只是感知起不来，仿真本身能跑。
`$ROOT` 指你克隆仓库的目录，例如 `export ROOT=$HOME/RM/装配`。

## 复现流程（新机器上从零到出结果）

```bash
export ROOT=$HOME/RM/装配        # 你的克隆路径
cd "$ROOT"

# 1) 起容器并装依赖（只需一次，见 RUNBOOK §0.1–0.3）
# 2) 编译（只需一次，约 3 秒，见 RUNBOOK §1）
# 3) 一键跑 L3 装配演示
bash "$ROOT/sim2027/demo.sh"

# 4) 出视频（可选）
docker exec rm_hkust_sim bash -lc "source /workspace/RM/sim2027/env.sh; \
  python3 /workspace/RM/sim2027/replay_video.py /workspace/RM/sim2027/logs/<csv> /workspace/RM/sim2027/_cap/out"
```

完整的参数说明、分步跑法、常见故障见 `sim2027/RUNBOOK.md`。

| 验证点 | 预期 |
|---|---|
| `demo.sh` 起栈后 | 出现 `MuJoCo Arm Exchange Sim` 和 `second_camera_perception` 两个窗口 |
| 任务跑完 | 终端打印 `state=...` 和 csv 路径；csv 在 `sim2027/logs/` |
| 感知 | 相机窗口里 MARK 被框住；`/host/perception/status` 有输出 |

## 不随仓库分发的内容

- Python 3.10 运行环境（`sim2027/pylib*`、`piplib`、`wheels/`）——按上面第 3、4 条自装
- 截图/录像/日志/扫描中间产物（`_cap/`、`logs/`、`core_poses/`、`latch_shots/`）——运行时生成
- 感知权重（`ore_sim/ore_sim/hkust_runtime/weights/`）——找队里要
- 官方 CAD 与规则 PDF——团队网盘

## 上游

`ore_sim/` 基于香港科技大学 RM2026 装配仿真工程（HKUST RoboMaster），
在其上做了相机云台挂载、臂模型、规划节点与解算相关的本地修改。
