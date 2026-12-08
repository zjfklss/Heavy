"""Summarise a sweep CSV produced by sweep_pose.py --mode sweep.

Usage:
    python3 analyze_sweep.py sweep_legal12.csv [--width 640 --height 640] [--image 1280x720]
"""
import argparse
import csv
import math
import statistics as st


def num(row, key):
    try:
        return float(row[key])
    except (KeyError, TypeError, ValueError):
        return float("nan")


def quant(vals, p):
    if not vals:
        return float("nan")
    s = sorted(vals)
    return s[min(len(s) - 1, int(p * len(s)))]


def describe(rows, label):
    if not rows:
        print(f"  {label:24s} n= 0")
        return
    t = [num(r, "t_err_mm") for r in rows]
    rot = [num(r, "rot_err_deg") for r in rows]
    alpha = [abs(num(r, "objx_err_deg")) for r in rows]
    rep = [num(r, "reproj_all_px") for r in rows]
    ex = [abs(num(r, "ex_mm")) for r in rows]
    ey = [abs(num(r, "ey_mm")) for r in rows]
    ez = [abs(num(r, "ez_mm")) for r in rows]
    print(
        f"  {label:24s} n={len(rows):2d} | t med {st.median(t):5.2f} p90 {quant(t, .9):6.2f} max {max(t):6.1f} | "
        f"rot med {st.median(rot):4.2f} p90 {quant(rot, .9):5.2f} | a med {st.median(alpha):4.2f} p90 {quant(alpha, .9):5.2f} | "
        f"rep med {st.median(rep):4.2f} | ex {st.median(ex):4.1f} ey {st.median(ey):4.1f} ez {st.median(ez):4.1f}"
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--image", default="640x640", help="rendered image size, e.g. 1280x720")
    args = ap.parse_args()
    W, H = (int(v) for v in args.image.lower().split("x"))

    for path in args.csv:
        rows = list(csv.DictReader(open(path)))
        solved = [r for r in rows if r["det_ok"] == "1" and not math.isnan(num(r, "t_err_mm"))]
        full12 = [r for r in solved if int(num(r, "n_visible")) >= 12]
        partial = [r for r in solved if int(num(r, "n_visible")) < 12]

        print(f"== {path}")
        print(
            f"  poses={len(rows)}  detected={sum(r['det_ok'] == '1' for r in rows)}  "
            f"solvable={len(solved)}  full12={len(full12)}  partial={len(partial)}"
        )
        describe(solved, "all solvable")
        describe(full12, "12/12 visible")
        describe(partial, "partial (<12)")

        print("  per-theta detection:")
        by_theta = {}
        for r in rows:
            key = int(num(r, "theta_deg"))
            b = by_theta.setdefault(key, [0, 0, 0])
            b[0] += 1
            b[1] += int(r["det_ok"] == "1")
            b[2] += int(int(num(r, "n_visible")) >= 12)
        for k in sorted(by_theta):
            tot, ok, n12 = by_theta[k]
            print(f"    theta {k:+4d}: det {ok:2d}/{tot:2d}  12/12 {n12:2d}")

        if full12:
            print("  worst 5 (12/12 only):")
            for r in sorted(full12, key=lambda r: -num(r, "t_err_mm"))[:5]:
                print(
                    f"    th={r['theta_deg']:>4s} ph={r['phi_deg']:>3s} al={r['alpha_deg']:>4s} t={num(r, 't_err_mm'):6.1f} "
                    f"rot={num(r, 'rot_err_deg'):5.2f} ex={num(r, 'ex_mm'):+6.1f} ey={num(r, 'ey_mm'):+6.1f} ez={num(r, 'ez_mm'):+5.1f}"
                )
        if partial:
            print("  worst 5 (partial):")
            for r in sorted(partial, key=lambda r: -num(r, "t_err_mm"))[:5]:
                print(
                    f"    th={r['theta_deg']:>4s} ph={r['phi_deg']:>3s} al={r['alpha_deg']:>4s} n={r['n_visible']:>2s} "
                    f"t={num(r, 't_err_mm'):6.1f} rot={num(r, 'rot_err_deg'):5.2f} rep={num(r, 'reproj_all_px'):5.2f}"
                )

        fails = [r for r in rows if r["det_ok"] != "1"]
        if fails:
            print(f"  {len(fails)} failures:")
            for r in fails:
                cu, cv = num(r, "gt_cu"), num(r, "gt_cv")
                inside = 0 <= cu < W and 0 <= cv < H
                print(
                    f"    th={r['theta_deg']:>4s} ph={r['phi_deg']:>3s} al={r['alpha_deg']:>4s} "
                    f"gt=({cu:6.1f},{cv:6.1f}) in_frame={int(inside)} area={num(r, 'gt_area_px2'):6.0f} "
                    f"status={r['status'][:55]}"
                )


if __name__ == "__main__":
    main()
