import time
import numpy as np
import mujoco
import mujoco.viewer

m = mujoco.MjModel.from_xml_path("models/balancer.xml")
d = mujoco.MjData(m)
chassis = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "chassis")

with mujoco.viewer.launch_passive(m, d) as viewer:  #, key_callback=key_callback
    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    viewer.cam.trackbodyid = chassis
    viewer.cam.distance = 0.8
    viewer.cam.elevation = -15

    d.ctrl = [2.0, 5.0]   

    while viewer.is_running():   
        mujoco.mj_step(m, d)
        viewer.sync()  