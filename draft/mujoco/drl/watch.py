#!/usr/bin/env python3
"""Watch a training run live in the MuJoCo viewer.

Plays episodes in a loop with the policy currently being trained: the file
`runs/<name>/latest.zip` (written by train.py every ~10k steps) is reloaded
as soon as it changes. Training is not slowed down (separate process).

  rl_arm/.venv/bin/python -m rl_arm.watch grasp          # name of the run (rl_arm/runs/grasp)
  rl_arm/.venv/bin/python -m rl_arm.watch reach_pos --model best_model.zip
"""
import argparse
import json
import time
from pathlib import Path

import mujoco.viewer

from .env import ArmReachEnv
from .env_postal import PostalSkillEnv
from .evaluate import load

RUNS = Path(__file__).resolve().parent/'runs'


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('run')
    p.add_argument('--model', default='latest.zip')
    p.add_argument('--speed', type=float, default=1.0, help='playback speed (1 = real time)')
    a = p.parse_args()
    run = RUNS/a.run
    cfg = json.loads((run/'config.json').read_text())['env']
    cfg['randomize'] = False
    env = (PostalSkillEnv if 'task' in cfg else ArmReachEnv)(**cfg)
    path = run/a.model
    while not path.exists():
        print('waiting for', path)
        time.sleep(5)
    policy, mtime, episode = load(path), path.stat().st_mtime, 0
    with mujoco.viewer.launch_passive(env.model, env.data) as viewer:
        while viewer.is_running():
            if path.stat().st_mtime != mtime:
                time.sleep(1)  # let the file finish writing
                policy, mtime = load(path), path.stat().st_mtime
                print('reloaded', path.name, time.strftime('%H:%M:%S'))
            obs, _ = env.reset(seed=episode)
            episode += 1
            done = False
            while not done and viewer.is_running():
                t = time.time()
                action, _ = policy.predict(obs, deterministic=True)
                obs, _, term, trunc, info = env.step(action)
                done = term or trunc
                viewer.sync()
                time.sleep(max(0, 0.05/a.speed-(time.time()-t)))
            print(f"episode {episode}: {'SUCCESS' if info['success'] else 'collision' if info['collision'] else 'timeout'}"
                  f"  final error {info['pos_err']*1000:.0f} mm")
            time.sleep(0.5)


if __name__ == '__main__':
    main()
