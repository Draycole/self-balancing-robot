import time
import numpy as np
import mujoco
import mujoco.viewer
import matplotlib
matplotlib.use("Agg")                 # save plots to file (safe in WSL)
import matplotlib.pyplot as plt

m = mujoco.MjModel.from_xml_path("models/balancer.xml")
d = mujoco.MjData(m)
chassis = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "chassis")

# ---- tunable gains (torque is the TOTAL across both wheels) ----
KP, KD, KI = 0.3, 0, 0.01   #10, .2, .01 --#0.6, 0.02, 0
CTRL_EVERY = 5                        # 5 physics steps of 2 ms -> controller at 100 Hz
DT_CTRL = CTRL_EVERY * m.opt.timestep
FALL_ANGLE = 0.8                  # ~45 deg    # rad; i'm going to assume it's fallen beyond this
START_TILT = 0.05      #og = 0.05               # rad (~3 deg)

# ---- push perturbation settings ----
push_steps_left = 0
push_steps_right = 0
PUSH_FORCE_X = 2.5                    # N along world +x (-2.5 for -x)

def pitch():
    R = d.xmat[chassis].reshape(3, 3)
    return np.arctan2(R[0, 2], R[2, 2])

def pitch_rate():
    return d.sensordata[1]            # gyro y-axis: rate of pitch

def reset(tilt):
    mujoco.mj_resetData(m, d)
    d.qpos[3:7] = [np.cos(tilt / 2), 0, np.sin(tilt / 2), 0]
    mujoco.mj_forward(m, d)

def key_callback(keycode):
    global push_steps_left
    global push_steps_right
    if keycode == ord("p") or keycode == ord("P"):
        push_steps_left = 20          # 20 * 0.01 s = 0.20 s push
        print("Left Push triggered!")

    if keycode == ord("q") or keycode == ord("Q"):
        push_steps_right = 20          # 20 * 0.01 s = 0.20 s push
        print("Right Push triggered!")

integral = 0.0
def controller():
    global integral
    th, thd = pitch(), pitch_rate()
    integral += th * DT_CTRL
    tau = KP * th + KD * thd + KI * integral
    u = np.clip(tau / 2, -0.3, 0.3)   # split between the two motors, respect limit
    d.ctrl[:] = u
    return tau

log = {"t": [], "pitch": [], "x": [], "tau": []}

reset(START_TILT)
with mujoco.viewer.launch_passive(m, d, key_callback=key_callback) as viewer:
    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    viewer.cam.trackbodyid = chassis
    viewer.cam.distance = 0.8
    viewer.cam.elevation = -15

    while viewer.is_running():
        t_start = time.time()

        d.xfrc_applied[:, :] = 0.0
        
        if push_steps_left > 0:
            d.xfrc_applied[chassis, 0] = PUSH_FORCE_X
            push_steps_left -= 1

        if push_steps_right > 0:
            d.xfrc_applied[chassis, 0] = -PUSH_FORCE_X
            push_steps_right -= 1

        tau = controller()
        for _ in range(CTRL_EVERY):
            mujoco.mj_step(m, d)

        log["t"].append(d.time)
        log["pitch"].append(np.degrees(pitch()))
        log["x"].append(d.qpos[0])
        log["tau"].append(tau)

        if abs(pitch()) > FALL_ANGLE:
            print(f"Fell at t={d.time:.2f} s. Resetting.")
            integral = 0.0
            reset(START_TILT)

            '''
            #reactivate block to kill simulation on first fall
            print(f"Robot fell at t={d.time:.2f} s. Simulation stopped.")
            break
            '''
        viewer.sync()
        sleep = DT_CTRL - (time.time() - t_start)   # keep it real-time
        if sleep > 0:
            time.sleep(sleep)


# ---- after closing the viewer: save a plot ----
fig, ax = plt.subplots(3, 1, sharex=True, figsize=(9, 7))
ax[0].plot(log["t"], log["pitch"]);  ax[0].set_ylabel("pitch (deg)")
ax[1].plot(log["t"], log["x"]);      ax[1].set_ylabel("x position (m)")
ax[2].plot(log["t"], log["tau"]);    ax[2].set_ylabel("total torque (N·m)")
ax[2].set_xlabel("time (s)")
for a in ax: a.grid(True)
plt.tight_layout()
plt.savefig("pid-graph.png", dpi=120)
print("Saved pid-graph.png")
