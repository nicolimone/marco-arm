"""R1.2 · Marco learns to bring the tip to a random target, with shoulder and elbow only
(base and wrist locked by MarcoEnv). Run from the sim folder:  python train_r12.py"""
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import VecNormalize
from marco_env import MarcoEnv

torch.set_num_threads(1)   # small networks: one CPU thread is faster than many

# 1. eight copies of Marco, each with its own random target
env = make_vec_env(MarcoEnv, n_envs=8, env_kwargs={"xml_path": "marco.xml", "smooth": 0.01}, seed=0)

# 2. normalize observations and rewards (running mean and std of each number)
env = VecNormalize(env, norm_obs=True, norm_reward=True, gamma=0.99)

# 3. PPO: actor and critic, two layers of 64 neurons each (the default network)
model = PPO("MlpPolicy", env, n_steps=256, batch_size=256, gamma=0.99,
            learning_rate=3e-4, seed=0, verbose=1)

# 4. train, then save the network AND the normalization statistics
model.learn(total_timesteps=400_000)
model.save("runs/r12/ppo_marco")
env.save("runs/r12/vecnormalize.pkl")