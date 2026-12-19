"""R1.2 · how good is the trained policy? Final tip distance over 50 episodes, vs a random agent."""
import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import VecNormalize
from marco_env import MarcoEnv

env = make_vec_env(MarcoEnv, n_envs=1, env_kwargs={"xml_path": "marco.xml"}, seed=123)
env = VecNormalize.load("runs/r12/vecnormalize.pkl", env)
env.training = False      # do not update the statistics during the test
env.norm_reward = False   # we want the real rewards
model = PPO.load("runs/r12/ppo_marco")

def final_distance(policy, n=50):
    out = []
    obs = env.reset()
    while len(out) < n:
        action = policy(obs)
        obs, reward, done, info = env.step(action)
        if done[0]:
            out.append(-reward[0] * 100)        # last reward = - distance in m -> cm
    return np.array(out)

trained = final_distance(lambda o: model.predict(o, deterministic=True)[0])
random_ = final_distance(lambda o: np.random.uniform(-1, 1, (1, 4)))
for name, d in [("random", random_), ("PPO", trained)]:
    print(f"{name:7s} final distance: mean {d.mean():.1f} cm, under 2 cm in {np.mean(d < 2) * 100:.0f}% of episodes")