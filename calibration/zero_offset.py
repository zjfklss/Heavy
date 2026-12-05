#!/usr/bin/env python3
"""由实弹落点偏差计算 yaw_offset / pitch_offset 的下一档建议值。

用法：
  python3 calibration/zero_offset.py --distance 6.0 --right 12 --down 5
  python3 calibration/zero_offset.py --distance 6.0 --right 12 --down 5 --yaw-now 1.0 --pitch-now 0.1

符号约定（与 configs/hero.yaml 一致）：
  弹着点偏右 -> right > 0 -> yaw_offset 往正方向调
  弹着点偏左 -> right < 0 -> yaw_offset 往负方向调
  弹着点偏下 -> down   > 0 -> pitch_offset 往正方向调
  弹着点偏上 -> down   < 0 -> pitch_offset 往负方向调

为什么右偏对应 yaw_offset 为正：R_camera2gimbal 的相机 +x（图像右）落在云台 -y，
yaw 绕 +z 增大把光轴转向云台 +y，即图像左。所以 yaw 增大 = 左转；弹偏右要把
指令往左带，yaw_offset 取正。

原理：视觉按"目标相对云台轴心的方位角"发指令，弹丸实际沿枪口方向飞。
若枪口相对云台轴心有固定安装偏差，云台反馈与指令可以完全一致（yaw_err≈0），
但弹着点仍会稳定偏向一侧。这个固定偏差只能靠 yaw_offset/pitch_offset 补偿。
"""
import argparse
import math

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--distance", type=float, required=True, help="靶标水平距离，单位 m")
parser.add_argument("--right", type=float, default=0.0, help="落点相对靶心的横向偏差，右为正，单位 cm")
parser.add_argument("--down", type=float, default=0.0, help="落点相对靶心的纵向偏差，下为正，单位 cm")
parser.add_argument("--yaw-now", type=float, default=0.0, help="当前 configs/hero.yaml 的 yaw_offset，单位度")
parser.add_argument("--pitch-now", type=float, default=0.0, help="当前 configs/hero.yaml 的 pitch_offset，单位度")
args = parser.parse_args()

if not math.isfinite(args.distance) or args.distance <= 0:
    parser.error("--distance 必须是正数")

# 横向偏差对应的角度：yaw 增大=左转，右偏要把指令往左带，故 yaw_offset 取正
yaw_delta = math.degrees(math.atan2(args.right / 100.0, args.distance))
# 纵向偏差对应的角度：下偏意味着需要抬高枪口（pitch 抬头为正，pitch_offset 增大）
pitch_delta = math.degrees(math.atan2(args.down / 100.0, args.distance))
yaw_next = args.yaw_now + yaw_delta
pitch_next = args.pitch_now + pitch_delta

print(f"横向偏差 {args.right:+.1f} cm @ {args.distance:.2f} m -> yaw 修正 {yaw_delta:+.3f} deg")
print(f"纵向偏差 {args.down:+.1f} cm @ {args.distance:.2f} m -> pitch 修正 {pitch_delta:+.3f} deg")
print(f"建议写入 configs/hero.yaml：")
print(f"  yaw_offset:   {yaw_next:.3f}")
print(f"  pitch_offset: {pitch_next:.3f}")
print("改完重新编译 hero 并重启；再打一轮量偏差，重复本步骤收敛。")
