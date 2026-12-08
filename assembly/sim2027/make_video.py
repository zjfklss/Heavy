"""Assemble captured XWD frames into MP4 + GIF + keyframes (run inside container)."""
import glob
import sys

import numpy as np
import cv2
from PIL import Image

sys.path.insert(0, "/workspace/RM/sim2027")
import xwd2png

SRC = sys.argv[1] if len(sys.argv) > 1 else "/workspace/RM/sim2027/_cap/live"
OUT = sys.argv[2] if len(sys.argv) > 2 else "/workspace/RM/sim2027/_cap"

files = sorted(glob.glob(f"{SRC}/f*.xwd"))
print("frames", len(files))

frames = []
for p in files:
    buf, meta = xwd2png.load(p)
    rgb = xwd2png.to_rgb(buf, meta)
    frames.append(rgb)

h, w = frames[0].shape[:2]
small = [cv2.resize(f, (960, 540), interpolation=cv2.INTER_AREA) for f in frames]

# mp4 at the capture cadence (~3.6 fps), real time
vw = cv2.VideoWriter(f"{OUT}/demo_l3.mp4", cv2.VideoWriter_fourcc(*"mp4v"), 3.6, (960, 540))
for f in small:
    vw.write(cv2.cvtColor(f, cv2.COLOR_RGB2BGR))
vw.release()

# gif 640x360
imgs = [Image.fromarray(cv2.resize(f, (640, 360), interpolation=cv2.INTER_AREA)) for f in frames]
imgs[0].save(f"{OUT}/demo_l3.gif", save_all=True, append_images=imgs[1:], duration=278, loop=0, optimize=True)
print("mp4/gif done")

# keyframes: every 10th frame saved as png for picking
for i in range(0, len(frames), 5):
    Image.fromarray(frames[i]).save(f"{OUT}/k{i:03d}.png")
print("wrote stills")
