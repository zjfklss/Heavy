# sim2027 目录说明

装配仿真栈的入口与布局。
> 本目录在仓库根 `装配/` 下；容器内挂到 `/workspace/RM/sim2027`，源码在 `../ore_sim`（`/workspace/ore_sim`）。
怎么跑见 `RUNBOOK.md`，核心位姿规则见 `CORE_POSE_RULES.md`，结论与拆解见 `docs/`，**任务状态只查 `../任务总表.md`**。

## 入口（留在根目录，RUNBOOK/demo.sh 直接引用）

| 文件 | 用途 |
|---|---|
| `demo.sh` / `start_full_vis.sh` / `restart_sim.sh` / `capture_live.sh` / `env.sh` | 起栈、重启、录屏、环境变量 |
| `task_drive.py` | 按难度等级驱动 A1..A5，写 `logs/task_*.csv` |
| `reset_task.py` | 把任务踢回 IDLE |
| `replay_video.py` / `make_video.py` / `xwd2png.py` | 由 csv 离线渲染回放 / xwd 帧合成视频 |
| `ore_vis.yaml` / `ore_headless.yaml` / `headless.yaml` | 起栈用的仿真配置 |

## 子目录

| 目录 | 内容 |
|---|---|
| `tools/` | 可复用的带 CLI 工具：`sweep_view.py`（相机视野扫描）、`render_latch.py`、`render_core_poses.py`、`render_boundary_sheets.py`、`grab_frame.py`、`grab_ore.py`、`gimbal_aim.py`、`render_gimbal*.py`、`camera_view_control.py` |
| `probes/` | 一次性调试/分析脚本（probe_*、car_range*、check_*、analyze_*、tex_*、where_e* 等），多数吃绝对路径 `/workspace/RM/sim2027/...`，从本目录跑即可 |
| `data/` | 扫描结果 csv、`system_config.*.yaml` 配置变体、`ore_fovy.yaml` |
| `assets/` | 截图/渲染图 png、`uv.obj`、`mark2027_plate.obj` |
| `log_archive/` | 根目录散落的运行日志（`logs/` 属 root，ank 不可写，故另设） |
| `_cap/` | 现场截图与录屏（`_cap/live/`） |
| `core_poses/`、`latch_shots/`、`model_fovy/` | 各脚本的输出目录（root 所有） |
| `pylib*/`、`piplib/`、`wheels/`、`bin/`、`rm2027/`、`uv.tar.gz`、`pip.whl` | Python 3.10 运行环境与依赖轮子，勿动 |

## 约定

- 新脚本先进 `probes/`，验证有用再升到 `tools/`。
- 数据不进根目录：csv 进 `data/`，图进 `assets/`，日志进 `log_archive/`（容器写的仍在 `logs/`）。
