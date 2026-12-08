"""Round-trip the assembly chain fit: known (d,p,q) -> delta -> solve -> (d,p,q)."""
import sys
import numpy as np

sys.path.insert(0, "/workspace/ore_sim/ore_sim/hkust_runtime/sim/arm_exchange_sim")
from arm_exchange_sim.station import StationPlugin, assembly_module_delta

OFFSET = np.array([-0.169, 0.0, 0.0])


class Shim:
    coupling_roll_arm_m = 0.1
    _chain_limits = np.array([[0.0, 0.1], [0.0, 1.5708], [-1.5708, 1.5708]])
    _m_frame_offset = OFFSET


shim = Shim()
for target in [(0.0, 0.0, 0.0), (0.104, 0.0, 0.0), (0.104, 1.5708, 0.0),
               (0.104, 1.5708, 0.5236), (0.05, 0.8, -0.6)]:
    delta = assembly_module_delta(*target, OFFSET)
    chain, residual = StationPlugin._solve_chain(shim, delta[:3, 3], delta[:3, :3], np.zeros(3))
    print(f"target={np.round(target, 4)} -> fit={np.round(chain, 4)} "
          f"err={np.round(chain - np.array(target), 5)} "
          f"resid={np.linalg.norm(residual[:3]) * 1000:.3f} mm "
          f"{np.rad2deg(np.linalg.norm(residual[3:]) / 0.1):.3f} deg")

# module inside the bore but tilted by 2 deg about a non-hinge axis (fidelity metric)
from arm_exchange_sim.station import assembly_chain_transform
import math
delta = assembly_module_delta(0.104, 1.5708, 0.5236, OFFSET)
extra = np.eye(4)
a = math.radians(2.0)
extra[:3, :3] = np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
delta = extra @ delta
chain, residual = StationPlugin._solve_chain(shim, delta[:3, 3], delta[:3, :3], np.zeros(3))
print(f"2deg tilt -> fit={np.round(chain, 4)} resid={np.linalg.norm(residual[:3]) * 1000:.2f} mm "
      f"{np.rad2deg(np.linalg.norm(residual[3:]) / 0.1):.2f} deg")
