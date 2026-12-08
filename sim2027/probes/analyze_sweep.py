"""Summarise sweep_view.csv: where does the camera see the most keypoints and
pose the station most accurately?

Run inside the sim container:
    python3 /workspace/RM/sim2027/analyze_sweep.py
"""
from __future__ import annotations

import csv
import math
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

CSV = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("/workspace/RM/sim2027/logs/sweep_view.csv")
OUT = Path("/workspace/RM/sim2027/_cap/sweep_view_summary.png")

FIELDS = (
    "station_z_m",
    "lift_m",
    "camera_z_m",
    "yaw_deg",
    "pitch_deg",
    "det_ok",
    "n_visible",
    "yolo_score",
    "t_err_mm",
    "rot_err_deg",
    "reproj_px",
)


def load(path: Path) -> list[dict]:
    rows = []
    with path.open() as handle:
        for raw in csv.DictReader(handle):
            row = {}
            for key, value in raw.items():
                if key in FIELDS:
                    try:
                        row[key] = float(value)
                    except ValueError:
                        row[key] = float("nan")
                else:
                    row[key] = value
            rows.append(row)
    return rows


def mean(values):
    values = [v for v in values if not math.isnan(v)]
    return float(np.mean(values)) if values else float("nan")


def group(rows, *keys):
    buckets = defaultdict(list)
    for row in rows:
        buckets[tuple(row[key] for key in keys)].append(row)
    return buckets


def main() -> None:
    rows = load(CSV)
    zs = sorted({row["station_z_m"] for row in rows})
    lifts = sorted({row["lift_m"] for row in rows})
    pitches = sorted({row["pitch_deg"] for row in rows})
    yaws = sorted({row["yaw_deg"] for row in rows})
    print(f"rows={len(rows)} z={zs} lifts={lifts} pitches={pitches} yaws={yaws}")

    live_z = min(zs, key=lambda z: abs(z - 0.625))
    live = [row for row in rows if row["station_z_m"] == live_z]
    print(f"\n== station_z={live_z} (live task pose) ==")

    # Marginal effect of lift, averaged over yaw and pitch.
    by_lift = group(live, "lift_m")
    print("\nlift | n_visible mean (min..max) | t_err mean | rot_err mean | det_ok")
    lift_stats = []
    for lift in lifts:
        bucket = by_lift.get((lift,), [])
        n = mean([row["n_visible"] for row in bucket])
        nmin = min(row["n_visible"] for row in bucket)
        nmax = max(row["n_visible"] for row in bucket)
        t = mean([row["t_err_mm"] for row in bucket])
        rot = mean([row["rot_err_deg"] for row in bucket])
        ok = mean([row["det_ok"] for row in bucket])
        lift_stats.append((lift, n, nmin, nmax, t, rot, ok))
        print(f"{lift:+.2f} | {n:5.2f} ({nmin:.0f}..{nmax:.0f}) | {t:7.2f} mm | {rot:6.2f} deg | {ok:.2f}")

    by_pitch = group(live, "pitch_deg")
    print("\npitch | n_visible mean | t_err mean | rot_err mean")
    pitch_stats = []
    for pitch in pitches:
        bucket = by_pitch.get((pitch,), [])
        n = mean([row["n_visible"] for row in bucket])
        t = mean([row["t_err_mm"] for row in bucket])
        rot = mean([row["rot_err_deg"] for row in bucket])
        pitch_stats.append((pitch, n, t, rot))
        print(f"{pitch:+5.0f} | {n:5.2f} | {t:7.2f} mm | {rot:6.2f} deg")

    by_yaw = group(live, "yaw_deg")
    print("\nyaw | n_visible mean | t_err mean")
    yaw_stats = []
    for yaw in yaws:
        bucket = by_yaw.get((yaw,), [])
        n = mean([row["n_visible"] for row in bucket])
        t = mean([row["t_err_mm"] for row in bucket])
        yaw_stats.append((yaw, n, t))
        print(f"{yaw:+5.0f} | {n:5.2f} | {t:7.2f} mm")

    # Heatmaps: lift x pitch.
    heat_n = np.full((len(pitches), len(lifts)), np.nan)
    heat_t = np.full((len(pitches), len(lifts)), np.nan)
    by_pair = group(live, "lift_m", "pitch_deg")
    for pi, pitch in enumerate(pitches):
        for li, lift in enumerate(lifts):
            bucket = by_pair.get((lift, pitch), [])
            heat_n[pi, li] = mean([row["n_visible"] for row in bucket])
            heat_t[pi, li] = mean([row["t_err_mm"] for row in bucket])

    print("\nmean n_visible (rows=pitch, cols=lift)")
    print("pitch\\lift " + " ".join(f"{lift:+.2f}" for lift in lifts))
    for pi, pitch in enumerate(pitches):
        print(f"{pitch:+5.0f}    " + " ".join(f"{heat_n[pi, li]:5.1f}" for li in range(len(lifts))))

    print("\nmean t_err_mm (rows=pitch, cols=lift)")
    print("pitch\\lift " + " ".join(f"{lift:+.2f}" for lift in lifts))
    for pi, pitch in enumerate(pitches):
        print(f"{pitch:+5.0f}    " + " ".join(f"{heat_t[pi, li]:5.1f}" for li in range(len(lifts))))

    # Best individual views at the live station height.
    usable = [row for row in live if row["det_ok"] == 1 and not math.isnan(row["t_err_mm"])]
    usable.sort(key=lambda row: (-row["n_visible"], row["t_err_mm"]))
    print("\ntop views at live z (n_visible desc, t_err asc):")
    for row in usable[:10]:
        print(
            f"  lift={row['lift_m']:+.2f} pitch={row['pitch_deg']:+4.0f} yaw={row['yaw_deg']:+4.0f}"
            f" n={row['n_visible']:.0f} t={row['t_err_mm']:5.2f}mm rot={row['rot_err_deg']:5.2f}deg"
        )

    baseline = [row for row in live if row["lift_m"] == 0.0 and row["pitch_deg"] == 0.0 and row["yaw_deg"] == 0.0]
    if baseline:
        row = baseline[0]
        print(
            f"\nbaseline lift=0 pitch=0 yaw=0: n={row['n_visible']:.0f} "
            f"t={row['t_err_mm']:.2f}mm rot={row['rot_err_deg']:.2f}deg"
        )

    # Figures.
    fig, axes = plt.subplots(2, 2, figsize=(12, 9))
    ax = axes[0][0]
    ax.errorbar(
        [s[0] for s in lift_stats],
        [s[1] for s in lift_stats],
        yerr=[
            [s[1] - s[2] for s in lift_stats],
            [s[3] - s[1] for s in lift_stats],
        ],
        marker="o",
        capsize=3,
    )
    ax.set_xlabel("camera lift (m)")
    ax.set_ylabel("keypoints >= 0.6 (mean, min..max)")
    ax.set_title(f"station z={live_z:.3f}: visibility vs lift")
    ax.grid(alpha=0.3)

    ax = axes[0][1]
    ax.plot([s[0] for s in lift_stats], [s[4] for s in lift_stats], marker="o")
    ax.set_xlabel("camera lift (m)")
    ax.set_ylabel("PnP t error (mm, mean)")
    ax.set_title("pose translation error vs lift")
    ax.grid(alpha=0.3)

    ax = axes[1][0]
    im = ax.imshow(heat_n, aspect="auto", origin="lower", cmap="viridis")
    ax.set_xticks(range(len(lifts)), [f"{v:+.2f}" for v in lifts], rotation=45)
    ax.set_yticks(range(len(pitches)), [f"{v:+.0f}" for v in pitches])
    ax.set_xlabel("lift (m)")
    ax.set_ylabel("pitch (deg)")
    ax.set_title("mean keypoints >= 0.6")
    fig.colorbar(im, ax=ax)

    ax = axes[1][1]
    im = ax.imshow(heat_t, aspect="auto", origin="lower", cmap="magma")
    ax.set_xticks(range(len(lifts)), [f"{v:+.2f}" for v in lifts], rotation=45)
    ax.set_yticks(range(len(pitches)), [f"{v:+.0f}" for v in pitches])
    ax.set_xlabel("lift (m)")
    ax.set_ylabel("pitch (deg)")
    ax.set_title("mean PnP t error (mm)")
    fig.colorbar(im, ax=ax)

    fig.tight_layout()
    fig.savefig(OUT, dpi=130)
    print(f"\nfigure -> {OUT}")


if __name__ == "__main__":
    main()
