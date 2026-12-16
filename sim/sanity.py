import numpy as np
import mujoco

m = mujoco.MjModel.from_xml_path("models/balancer.xml")
d = mujoco.MjData(m)
chassis = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "chassis")

def pitch(d):
    """Tilt of the chassis about the y axis. Positive = top leaning toward +x."""
    R = d.xmat[chassis].reshape(3, 3)
    return np.arctan2(R[0, 2], R[2, 2])

def reset(tilt=0.0):
    mujoco.mj_resetData(m, d)
    d.qpos[3:7] = [np.cos(tilt / 2), 0, np.sin(tilt / 2), 0]
    mujoco.mj_forward(m, d)

print("MuJoCo", mujoco.__version__, "| total mass:", round(m.body_mass.sum(), 3), "kg")

# Test A: zero torque, small initial tilt. It should fall over.
print("\nTest A: no control, start at 3 deg")
reset(tilt=0.05)
for i in range(500):                       # 1 s
    mujoco.mj_step(m, d)
    if i % 50 == 0:
        print(f"t={d.time:.2f}  pitch={np.degrees(pitch(d)):7.1f} deg")

# Test B: constant positive torque on both wheels from upright.
print("\nTest B: +0.05 N*m on both wheels")
reset(tilt=0.0)
d.ctrl[:] = 0.05
for i in range(250):                       # 0.5 s
    mujoco.mj_step(m, d)
    if i % 50 == 0:
        print(f"t={d.time:.2f}  x={d.qpos[0]:6.3f} m  pitch={np.degrees(pitch(d)):7.1f} deg")