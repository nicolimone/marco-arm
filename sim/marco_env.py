import numpy as np
import mujoco
import gymnasium as gym
from gymnasium import spaces

class MarcoEnv(gym.Env):
    def __init__(self, xml_path, max_steps=100, frame_skip=10, locked=(0, 3), smooth = 0.0):
        super().__init__()
        self.max_steps = max_steps
        self.frame_skip = frame_skip
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)
        self.min = self.model.actuator_ctrlrange[:4,0]
        self.max = self.model.actuator_ctrlrange[:4,1]

        # locked joints (R1.2): joint index -> fixed angle in radians, taken from the 'neutral' keyframe
        # 0 = base, 3 = wrist. To unlock a joint, leave it out: MarcoEnv(xml, locked=(3,)) frees the base
        self.locked = {j: self.model.key_ctrl[0, j] for j in locked}

        self.smooth = smooth

        self.action_space = spaces.Box(low=-1, high=+1, shape=(4,), dtype=np.float32)
        self.observation_space = spaces.Box(low=-np.inf, high=+np.inf, shape=(14,), dtype=np.float32)


    def _get_obs(self):
        angles = self.data.qpos[:4]
        velocities = self.data.qvel[:4]
        tip_pos = self.data.site("tip").xpos
        tip_to_target = tip_pos - self.target
        obs = np.concatenate([angles, velocities, self.target, tip_to_target], dtype=np.float32)
        return obs
    



    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        self.steps = 0

        self.prev_action = np.zeros(4)

        while True:
            possible_angles = self.np_random.uniform(self.min, self.max)
            for j, a in self.locked.items():      # the target must be reachable with the locked joints
                possible_angles[j] = a
            self.data.qpos[:4] = possible_angles
            mujoco.mj_forward(self.model, self.data)
            candidate = self.data.site("tip").xpos.copy()
            if candidate[2] > 0.02 and np.linalg.norm(candidate[:2])>0.09:
                break

        self.target = candidate
        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        mujoco.mj_forward(self.model, self.data)

        info = {}

        return self._get_obs(), info


    def step(self, action):

#   1. translate: action (4 numbers in -1..1) -> angles, with self.min and self.max
        angles = self.min + (action + 1)/2*(self.max - self.min)

#   1b. locked joints: whatever the agent sends for them, they keep their fixed angle
        for j, a in self.locked.items():
            angles[j] = a

#   2. write the angles in the first 4 values of self.data.ctrl   (ctrl[4], the gripper, stays as it is)
        self.data.ctrl[:4] = angles

#   3. advance the physics: mj_step, self.frame_skip times
        for _ in range(self.frame_skip):
            mujoco.mj_step(self.model, self.data)

#   4. self.steps += 1
        self.steps += 1

#   5. obs from _get_obs
        obs = self._get_obs()

#   6. reward = minus the distance between the tip and self.target   (as in tip.py)
        reward = - np.linalg.norm(self.data.site("tip").xpos - self.target)

        reward -= self.smooth * np.sum((action - self.prev_action)**2)   # changing the action costs
        self.prev_action = np.array(action)

#   7. terminated = False   (decided: never, for now)
        terminated = False

#      truncated = True when self.steps reaches self.max_steps
        truncated = self.steps >= self.max_steps

        info = {}

#   8. return the 5 values, info empty
        return obs, reward, terminated, truncated, info
