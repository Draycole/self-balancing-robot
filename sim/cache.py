'''old controller with distance data from encoders
def error():
    x = d.sensordata[3] + d.sensordata[4]
    return x

def error_rate():
    dx = d.sensordata[5] + d.sensordata[6]
    return dx
'''


import time
import numpy as np
import mujoco
import mujoco.viewer

m = mujoco.MjModel.from_xml_path("models/balancer.xml")
d = mujoco.MjData(m)

chassis = mujoco.mj_name2id(
    m, mujoco.mjtObj.mjOBJ_BODY, "chassis"
)

KP, KD = 10, 2

drive_left = 0
drive_right = 0

# Initial position
previous_x = d.xpos[chassis][0]


# Position error relative to world origin
def error():
    x = d.xpos[chassis][0]
    return -x


# Derivative of position error
def error_rate():
    global previous_x

    x = d.xpos[chassis][0]

    dx = (x - previous_x) / m.opt.timestep

    previous_x = x

    return -dx


# Position PD controller
def controller():
    e = error()
    de = error_rate()

    tau = KP * e + KD * de

    u = np.clip(tau / 2, -0.3, 0.3)

    return u


# Keyboard callback
def key_callback(keycode):
    global drive_left
    global drive_right

    if keycode == ord("q") or keycode == ord("Q"):
        drive_left = 200
        print("Left Wheel Active")

    if keycode == ord("p") or keycode == ord("P"):
        drive_right = 200
        print("Right Wheel Active")

    if keycode == 265:
        drive_left = 200
        drive_right = 200
        print("Forward drive")


with mujoco.viewer.launch_passive(
    m, d, key_callback=key_callback
) as viewer:

    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    viewer.cam.trackbodyid = chassis
    viewer.cam.distance = 0.8
    viewer.cam.elevation = -15

    while viewer.is_running():

        step_start = time.time()

        # 1. Calculate PD controller output
        u = controller()

        # 2. Keyboard control contribution
        keyboard = np.array([0.0, 0.0])

        if drive_left > 0:
            keyboard[0] = 1
            drive_left -= 1

        if drive_right > 0:
            keyboard[1] = 1
            drive_right -= 1

        # 3. Combine both control contributions
        d.ctrl[:] = np.array([u, u]) + keyboard

        # 4. Advance simulation
        mujoco.mj_step(m, d)

        # 5. Display position and control output
        x = d.xpos[chassis][0]

        print(
            f"x = {x:.3f} m | "
            f"PD = {u:.3f}"
        )

        viewer.sync()

        # Maintain simulation timing
        time_until_next_step = (
            m.opt.timestep - (time.time() - step_start)
        )

        if time_until_next_step > 0:
            time.sleep(time_until_next_step)
