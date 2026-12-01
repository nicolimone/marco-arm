import mujoco
import numpy as np

model = mujoco.MjModel.from_xml_path("sim/marco.xml")
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, 0)
mujoco.mj_forward(model, data)
pos = data.site("tip").xpos

target = np.array([0.25, 0.0, 0.10])
dist = np.linalg.norm(pos - target)


print(pos)
print(dist*100)