#!/usr/bin/env python3
"""Train a policy that moves the arm to a target pose (SAC or PPO, CPU).

Examples (from the repository root):
  rl_arm/.venv/bin/python -m rl_arm.train --task grasp --name grasp --steps 3000000
  rl_arm/.venv/bin/python -m rl_arm.train --task present --name present --steps 3000000
  rl_arm/.venv/bin/python -m rl_arm.train --name reach_pos --no-orientation --steps 300000
  rl_arm/.venv/bin/python -m rl_arm.train --name reach_pose --steps 1000000
  rl_arm/.venv/bin/python -m rl_arm.train --name reach_pose2 --resume rl_arm/runs/reach_pos/final.zip

Follow training:  rl_arm/.venv/bin/tensorboard --logdir rl_arm/runs
"""
import argparse
import json
from pathlib import Path

import torch
from stable_baselines3 import PPO, SAC
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback, EvalCallback
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import SubprocVecEnv

from .env import ArmReachEnv
from .env_postal import PostalSkillEnv

RUNS = Path(__file__).resolve().parent/'runs'


class SaveLatest(BaseCallback):
    """Overwrite runs/<name>/latest.zip regularly, for `rl_arm.watch` (live viewer)."""
    def __init__(self, path, every):
        super().__init__()
        self.path, self.every, self.last = path, every, 0

    def _on_step(self):
        if self.num_timesteps-self.last >= self.every:
            self.last = self.num_timesteps
            tmp = self.path.with_name('latest_tmp')
            self.model.save(tmp)
            tmp.with_suffix('.zip').replace(self.path)
        return True


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--name', required=True)
    p.add_argument('--task', choices=['reach', 'grasp', 'present', 'insert'], default='reach')
    p.add_argument('--algo', choices=['sac', 'ppo'], default='sac')
    p.add_argument('--steps', type=int, default=1_000_000)
    p.add_argument('--envs', type=int, default=8)
    p.add_argument('--no-orientation', action='store_true', help='position only (easier first stage)')
    p.add_argument('--no-randomize', action='store_true', help='disable servo gain/damping randomization')
    p.add_argument('--resume', type=Path, help='continue from a saved model (.zip)')
    p.add_argument('--seed', type=int, default=0)
    p.add_argument('--threads', type=int, default=4, help='PyTorch CPU threads')
    a = p.parse_args()

    torch.set_num_threads(a.threads)
    out = RUNS/a.name
    out.mkdir(parents=True, exist_ok=True)
    if a.task == 'reach':
        env_cls, env_kwargs = ArmReachEnv, dict(orientation=not a.no_orientation, randomize=not a.no_randomize)
    else:
        env_cls, env_kwargs = PostalSkillEnv, dict(task=a.task, randomize=not a.no_randomize)
        (out/'config.json').write_text(json.dumps(dict(vars(a), env=env_kwargs), default=str, indent=1))
    env = make_vec_env(env_cls, a.envs, seed=a.seed, env_kwargs=env_kwargs, vec_env_cls=SubprocVecEnv)
    eval_env = make_vec_env(env_cls, 1, seed=a.seed+1000, env_kwargs=env_kwargs)

    if a.resume:
        model = (SAC if a.algo == 'sac' else PPO).load(a.resume, env=env, tensorboard_log=str(RUNS))
    elif a.algo == 'sac':
        model = SAC('MlpPolicy', env, learning_rate=3e-4, buffer_size=1_000_000, batch_size=512,
                    gamma=0.97, tau=0.005, train_freq=1, gradient_steps=2, learning_starts=10_000,
                    policy_kwargs=dict(net_arch=[256, 256, 256]), tensorboard_log=str(RUNS), seed=a.seed, verbose=1)
    else:
        model = PPO('MlpPolicy', env, n_steps=1024, batch_size=1024, n_epochs=10, gamma=0.97, gae_lambda=0.95,
                    learning_rate=3e-4, ent_coef=0.0, policy_kwargs=dict(net_arch=[256, 256]),
                    tensorboard_log=str(RUNS), seed=a.seed, verbose=1)

    callbacks = [
        EvalCallback(eval_env, n_eval_episodes=30, eval_freq=max(20_000//a.envs, 1), best_model_save_path=str(out),
                     log_path=str(out), deterministic=True),
        SaveLatest(out/'latest.zip', 10_000),
        CheckpointCallback(save_freq=max(100_000//a.envs, 1), save_path=str(out/'checkpoints'), name_prefix='model'),
    ]
    model.learn(a.steps, callback=callbacks, tb_log_name=a.name, reset_num_timesteps=not a.resume, progress_bar=False)
    model.save(out/'final')
    print('saved', out/'final.zip', '| best:', out/'best_model.zip')


if __name__ == '__main__':
    main()
