import time
import numpy as np
import mujoco
import mujoco.viewer

m = mujoco.MjModel.from_xml_path("models/balancer.xml")
d = mujoco.MjData(m)
chassis = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "chassis")

drive_left = 0
drive_right = 0

def key_callback (keycode):
    global drive_left
    global drive_right

    if keycode == ord("q") or keycode == ord("Q"):
        drive_left = 200
        print("Left Wheel Active")

    if keycode == ord("p") or keycode == ord("P"):
        drive_right = 200
        print("Right Wheel Active")        

    if keycode == 265: #ord("w") or keycode == ord("W"): incase you wantto switch to wasd
        drive_right = 200  
        drive_left = 200
        print("Forward drive")

with mujoco.viewer.launch_passive(m, d, key_callback=key_callback) as viewer:  #
    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    viewer.cam.trackbodyid = chassis
    viewer.cam.distance = 0.8
    viewer.cam.elevation = -15

    while viewer.is_running():
        step_start = time.time()

        d.ctrl[:] = [0, 0]

        if drive_left > 0:
            d.ctrl[0] = 1
            drive_left -= 1

        if drive_right > 0:
            d.ctrl[1] = 1
            drive_right -= 1        

        mujoco.mj_step(m, d)
        viewer.sync()

        if i%50 == 0:
            print(f"x={d.qpos[0]:6.3f} m")

        time_until_next_step = m.opt.timestep - (time.time() - step_start)
        if time_until_next_step > 0:
            time.sleep(time_until_next_step)