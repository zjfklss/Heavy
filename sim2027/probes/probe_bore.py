"""Probe the sim model: where is the station bore vs the module at the latch pose?

Loads the real sim scene, replays the arm joints from a task CSV, and prints the
module pose relative to the station E frame and to the column bore frame.
"""
from __future__ import annotations

import csv
import sys

import mujoco
import numpy as np

SCENE = "/workspace/ore_sim/ore_sim/hkust_runtime/sim/arm_exchange_sim/model/arm_exchange_scene.xml"


def load():
    return mujoco.MjModel.from_xml_path(SCENE)


def pose(model, data, name):
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
    if bid < 0:
        return None
    return data.xpos[bid].copy(), data.xmat[bid].reshape(3, 3).copy()


def main(csv_path):
    model = load()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    print("bodies:")
    for i in range(model.nbody):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, i)
        print(f"  {i:3d} {name:28s} pos={data.xpos[i].round(4)}")

    for idx in range(model.ngeom):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, idx)
        if name and ("col" in name or "mark" in name or "sta" in name):
            print(f"  geom {name:24s} aabb={data.geom_xpos[idx].round(4)} rbound={model.geom_rbound[idx]:.4f}")

    # replay arm joints from CSV
    rows = [r for r in csv.DictReader(open(csv_path))]
    joints = ["q1", "q2", "q3", "q4", "q5", "q6"]
    jnames = [f"joint{i}" for i in range(1, 7)]
    adr = []
    for j in jnames:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)
        if jid < 0:
            raise SystemExit(f"missing joint {j}")
        adr.append(int(model.jnt_qposadr[jid]))
    print("joint qpos adr:", adr)

    out = []
    for r in rows:
        try:
            qs = [float(r[j]) for j in joints]
        except (KeyError, ValueError):
            continue
        if not all(np.isfinite(qs)):
            continue
        for a, q in zip(adr, qs):
            data.qpos[a] = q
        mujoco.mj_forward(model, data)
        pe, Re = pose(model, data, "E")
        pb, Rb = pose(model, data, "pillar_bottom")
        eu, Ru = pose(model, data, "energy_unit")
        rel = Re.T @ (eu - pe)
        rel_bore = Rb.T @ (eu - pb)
        out.append((float(r["t_s"]), r.get("state", ""), rel, rel_bore, Re.T @ Ru))

    print(f"replayed {len(out)} samples")
    for k in (0, len(out) // 4, len(out) // 2, 3 * len(out) // 4, len(out) - 1):
        t, st, rel, rel_bore, Rrel = out[k]
        print(f"t={t:6.2f} {st:16s} eu_in_E={rel.round(4)} eu_in_bore={rel_bore.round(4)}")

    # relative pose of module w.r.t. bore at each sample; report spread
    b = np.array([o[3] for o in out])
    print("bore-frame module pos: mean", b.mean(0).round(4), "std", b.std(0).round(4),
          "range", (b.max(0) - b.min(0)).round(4))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "/workspace/RM/sim2027/logs/task_A_L3_123300.csv")
