import time
import numpy as np
import mujoco
import mujoco.viewer

# Change this value (in N*m) to test different wheel torques.
# Note: actuator ctrlrange in your XML is -0.3 to 0.3.
TORQUE = 0.05
STEPS = 5500  # 500 * 0.002 s = 1.0 s of simulated motion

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

with mujoco.viewer.launch_passive(m, d) as viewer:
    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    viewer.cam.trackbodyid = chassis
    viewer.cam.distance = 0.8
    viewer.cam.elevation = -15
        
    print(f"\nDriving with {TORQUE:+.3f} N*m on both wheels from upright")
    reset(tilt=0.0)
    d.ctrl[:] = TORQUE
    viewer.sync()

    for i in range(STEPS):
        if not viewer.is_running():
            break
        mujoco.mj_step(m, d)
        viewer.sync()
        time.sleep(m.opt.timestep)
        if i % 50 == 0:
            print(f"t={d.time:.2f}  x={d.qpos[0]:6.3f} m  pitch={np.degrees(pitch(d)):7.1f} deg")

    # Keep the window open after the run finishes until you close it.
    while viewer.is_running():
        viewer.sync()
        time.sleep(0.05)