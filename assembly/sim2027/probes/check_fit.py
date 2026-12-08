"""Round-trip the closed-form column decomposition."""
import sys
import numpy as np

sys.path.insert(0, "/workspace/ore_sim/ore_sim/hkust_runtime/sim/arm_exchange_sim")
from arm_exchange_sim.station import StationPlugin, assembly_module_delta, _rotvec

OFFSET = np.array([-0.169, 0.0, 0.0])
LIMITS = np.array([[0.0, 0.1], [0.0, 1.5708], [-1.5708, 1.5708]])


class Shim:
    _m_frame_offset = OFFSET


for target in [(0.0, 0.0, 0.0), (0.1, 0.0, 0.0), (0.1, 1.5708, 0.0),
               (0.1, 1.5708, 0.5236), (0.05, 0.8, -0.6), (0.164, 1.5884, 0.0)]:
    delta = assembly_module_delta(*target, OFFSET)
    chain, slip, rot = StationPlugin._fit_column(
        Shim(), delta[:3, 3], delta[:3, :3], LIMITS
    )
    print(f"target={np.round(target, 4)} -> fit={np.round(chain, 4)} "
          f"slip={np.linalg.norm(slip) * 1000:6.2f} mm rot={rot:5.2f} deg")

# off-manifold: module rolled 2 deg about its own z (in-bore twist) + 3 mm lateral
from arm_exchange_sim.station import assembly_chain_transform
import math
base = assembly_module_delta(0.104, 1.5708, 0.5236, OFFSET)
twist = np.eye(4)
a = math.radians(2.0)
twist[:3, :3] = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
twist = base @ twist
twist[:3, 3] += np.array([0.003, 0.0, 0.0])
chain, slip, rot = StationPlugin._fit_column(Shim(), twist[:3, 3], twist[:3, :3], LIMITS)
print(f"twist 2deg + 3mm   -> fit={np.round(chain, 4)} slip={np.linalg.norm(slip) * 1000:.2f} mm "
      f"rot={rot:.2f} deg")
