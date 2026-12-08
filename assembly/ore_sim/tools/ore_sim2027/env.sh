# source me inside the container (after: source /opt/ros/humble/setup.bash)
source /workspace/ore_sim/ore_sim/hkust_runtime/install_all/setup.bash
export PYTHONPATH=/workspace/RM/sim2027/pylib_extra/cmeel.prefix/lib/python3.10/site-packages:/workspace/RM/sim2027/pylib:$PYTHONPATH
export LD_LIBRARY_PATH=/workspace/RM/sim2027/pylib_extra/cmeel.prefix/lib:$LD_LIBRARY_PATH
export DISPLAY=:1
export MUJOCO_GL=glfw
