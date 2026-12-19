"""R1.2 · watch the trained policy in the MuJoCo viewer. Close the window to stop."""
import time
import numpy as np
import mujoco
import mujoco.viewer
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import VecNormalize
from marco_env import MarcoEnv

venv = make_vec_env(MarcoEnv, n_envs=1, env_kwargs={"xml_path": "marco.xml"}, seed=7)
venv = VecNormalize.load("runs/r12/vecnormalize.pkl", venv)
venv.training = False
model = PPO.load("runs/r12/ppo_marco")
marco = venv.venv.envs[0].unwrapped      # the MarcoEnv inside, to show it in the viewer

obs = venv.reset()
with mujoco.viewer.launch_passive(marco.model, marco.data) as viewer:
    while viewer.is_running():
        action, _ = model.predict(obs, deterministic=True)
        obs, _, done, _ = venv.step(action)
        # green ball on the target (the viewer does not know about it otherwise)
        viewer.user_scn.ngeom = 1
        mujoco.mjv_initGeom(viewer.user_scn.geoms[0], mujoco.mjtGeom.mjGEOM_SPHERE,
                            np.array([0.01, 0, 0]), marco.target, np.eye(3).flatten(),
                            np.array([0, 1, 0, 0.6], dtype=np.float32))
        viewer.sync()
        time.sleep(0.02)                 # one step = 20 ms of simulation: real speed