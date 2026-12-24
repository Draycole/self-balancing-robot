import time
import numpy as np
import mujoco
import mujoco.viewer

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

#init
m = mujoco.MjModel.from_xml_path("models/balancer.xml")
d = mujoco.MjData(m)

chassis = mujoco.mj_name2id(
    m,
    mujoco.mjtObj.mjOBJ_BODY,
    "chassis"
)


# inner (angle) PID gains [optimal 0.34, 0.022, 0.028]
KP, KD, KI = 0.34, 0.022, 0.028

# outer (position) PD gains 
KP_X = 0.39          #og -0.3
KD_X = .31         #og -0.08

# max chassis lean
MAX_LEAN = 0.12   # radians


# ============================================================
# sim setup
# ============================================================

CTRL_EVERY = 5
DT_CTRL = CTRL_EVERY * m.opt.timestep

FALL_ANGLE = 0.8
START_TILT = 0.05

push_steps_left = 0
push_steps_right = 0

PUSH_FORCE_X = 2.5


# ============================================================
# controller setup
# ============================================================

integral = 0.0

previous_x = 0.0
previous_theta_ref = 0.0

x_ref = 0.0


def pitch():

    R = d.xmat[chassis].reshape(3, 3)

    return np.arctan2(R[0, 2], R[2, 2])


def pitch_rate():

    return d.sensordata[1]


def position():

    return d.xpos[chassis][0]


def reset(tilt):

    global integral
    global previous_x
    global previous_theta_ref

    mujoco.mj_resetData(m, d)

    d.qpos[3:7] = [
        np.cos(tilt / 2),
        0,
        np.sin(tilt / 2),
        0
    ]

    mujoco.mj_forward(m, d)

    integral = 0.0

    # Reinitialise derivative calculations
    previous_x = position()
    previous_theta_ref = 0.0


# ============================================================
# outer pd controller
# ============================================================

def position_controller():

    global previous_x

    x = position()

    # position error
    e_x = x_ref - x

    # estimate world X velocity
    dx = (x - previous_x) / DT_CTRL

    # derivative of position error
    de_x = -dx

    previous_x = x

    # calculate desired chassis pitch
    theta_ref = KP_X * e_x + KD_X * de_x

    # limit requested pitch
    theta_ref = np.clip(
        theta_ref,
        -MAX_LEAN,
        MAX_LEAN
    )

    return theta_ref



def pitch_reference_rate(theta_ref):

    global previous_theta_ref

    theta_ref_dot = (
        theta_ref - previous_theta_ref
    ) / DT_CTRL

    previous_theta_ref = theta_ref

    return theta_ref_dot


# inner pid angle controlz

def angle_controller(theta_ref, theta_ref_dot):

    global integral

    th = pitch()
    thd = pitch_rate()

    # angle tracking error
    e_theta = th - theta_ref

    # derivative of angle tracking error
    de_theta = thd - theta_ref_dot

    # integral
    integral += e_theta * DT_CTRL

    # PID calculation
    tau = (
        KP * e_theta
        + KD * de_theta
        + KI * integral
    )

    # convert total torque into actuator commands
    u = np.clip(tau / 2, -0.3, 0.3)

    d.ctrl[:] = u

    return tau


# ============================================================
# keyboard disturbances
# ============================================================

def key_callback(keycode):

    global push_steps_left
    global push_steps_right

    if keycode == ord("p") or keycode == ord("P"):

        push_steps_left = 20
        print("Positive X push triggered!")

    if keycode == ord("q") or keycode == ord("Q"):

        push_steps_right = 20
        print("Negative X push triggered!")


# ============================================================
# logging
# ============================================================

log = {
    "t": [],
    "x": [],
    "pitch": [],
    "theta_ref": [],
    "tau": []
}

plot_time = 0.0


# ============================================================
# load sim
# ============================================================

reset(START_TILT)

# remember initial world position
x_ref = position()

with mujoco.viewer.launch_passive(
    m, d, key_callback=key_callback
) as viewer:

    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    viewer.cam.trackbodyid = chassis
    viewer.cam.distance = 0.8
    viewer.cam.elevation = -15

    while viewer.is_running():

        t_start = time.time()

        # ----------------------------------------------------
        # A. CLEAR EXTERNAL DISTURBANCES
        # ----------------------------------------------------

        d.xfrc_applied[:, :] = 0.0

        if push_steps_left > 0:

            d.xfrc_applied[chassis, 0] = PUSH_FORCE_X

            push_steps_left -= 1

        if push_steps_right > 0:

            d.xfrc_applied[chassis, 0] = -PUSH_FORCE_X

            push_steps_right -= 1


        # ----------------------------------------------------
        # B. OUTER POSITION CONTROLLER
        # ----------------------------------------------------

        theta_ref = position_controller()


        # ----------------------------------------------------
        # C. DESIRED PITCH RATE
        # ----------------------------------------------------

        theta_ref_dot = pitch_reference_rate(theta_ref)


        # ----------------------------------------------------
        # D. INNER ANGLE CONTROLLER
        # ----------------------------------------------------

        tau = angle_controller(
            theta_ref,
            theta_ref_dot
        )


        # ----------------------------------------------------
        # E. ADVANCE PHYSICS
        # ----------------------------------------------------

        for _ in range(CTRL_EVERY):

            mujoco.mj_step(m, d)


        # ----------------------------------------------------
        # F. LOGGING
        # ----------------------------------------------------

        plot_time += DT_CTRL

        x = position()
        th = pitch()

        log["t"].append(plot_time)
        log["x"].append(x)
        log["pitch"].append(np.degrees(th))
        log["theta_ref"].append(np.degrees(theta_ref))
        log["tau"].append(tau)


        # ----------------------------------------------------
        # G. FALL DETECTION
        # ----------------------------------------------------

        if abs(th) > FALL_ANGLE:

            print(
                f"Robot fell at t={plot_time:.2f} s. Resetting."
            )

            reset(START_TILT)

            # Clear pending disturbances
            push_steps_left = 0
            push_steps_right = 0

        viewer.sync()


        # ----------------------------------------------------
        # H. REAL-TIME SIMULATION
        # ----------------------------------------------------

        sleep = DT_CTRL - (time.time() - t_start)

        if sleep > 0:

            time.sleep(sleep)


# ============================================================
# plot
# ============================================================

fig, ax = plt.subplots(
    4, 1,
    sharex=True,
    figsize=(10, 9)
)

ax[0].plot(log["t"], log["x"])
ax[0].axhline(x_ref, linestyle="--")
ax[0].set_ylabel("Position (m)")

ax[1].plot(log["t"], log["pitch"])
ax[1].set_ylabel("Actual pitch (deg)")

ax[2].plot(log["t"], log["theta_ref"])
ax[2].set_ylabel("Desired pitch (deg)")

ax[3].plot(log["t"], log["tau"])
ax[3].set_ylabel("Total torque")
ax[3].set_xlabel("Time (s)")

for a in ax:
    a.grid(True)

plt.tight_layout()

plt.savefig("cascaded-pid-graph.png", dpi=120)

print("Saved cascaded-pid-graph.png")
