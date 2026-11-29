#!/usr/bin/env python3
"""Evaluate a trained policy: success rate, time to target, smoothness, collisions.

  rl_arm/.venv/bin/python -m rl_arm.evaluate rl_arm/runs/reach_pose/best_model.zip
  rl_arm/.venv/bin/python -m rl_arm.evaluate MODEL --viewer          # live 3D view (needs a display, WSLg ok)
  MUJOCO_GL=egl rl_arm/.venv/bin/python -m rl_arm.evaluate MODEL --gif out.gif
  rl_arm/.venv/bin/python -m rl_arm.evaluate MODEL --goal 0.05 0.30 0.15   # one chosen target (m, robot frame)
"""
import argparse
import json
from pathlib import Path

import numpy as np
from stable_baselines3 import PPO, SAC

from .env import ArmReachEnv
from .env_postal import PostalSkillEnv


def load(path):
    try:
        return SAC.load(path, device='cpu')
    except Exception:
        return PPO.load(path, device='cpu')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('model', type=Path)
    p.add_argument('--episodes', type=int, default=100)
    p.add_argument('--viewer', action='store_true')
    p.add_argument('--gif', type=Path)
    p.add_argument('--goal', type=float, nargs=3)
    p.add_argument('--seed', type=int, default=12345)
    p.add_argument('--camera', default='overview', help="GIF camera: 'overview' or 'kiwi' (what the Kiwi camera sees)")
    a = p.parse_args()
    cfg_path = a.model.with_suffix('.config.json')   # saved models (rl_arm/models/)
    if not cfg_path.exists():
        cfg_path = a.model.parent/'config.json'      # training runs (rl_arm/runs/<name>/)
    env_kwargs = json.loads(cfg_path.read_text())['env'] if cfg_path.exists() else {}
    env_kwargs['randomize'] = False
    cls = PostalSkillEnv if 'task' in env_kwargs else ArmReachEnv
    env = cls(render_mode='human' if a.viewer else None, **env_kwargs)
    policy = load(a.model)
    episodes = 1 if a.goal else (3 if a.gif else a.episodes)
    stats, frames = [], []
    for ep in range(episodes):
        options = {'goal': a.goal} if a.goal else None
        if a.goal and env.orientation:
            print('note: --goal sets a position; orientation target = identity')
        obs, info = env.reset(seed=a.seed+ep, options=options)
        start_err, qs, done = info['pos_err'], [], False
        while not done:
            action, _ = policy.predict(obs, deterministic=True)
            obs, _, term, trunc, info = env.step(action)
            qs.append(env.data.qpos[env.qadr].copy())
            done = term or trunc
            if a.gif and ep < 3:
                frames.append((env.render(a.camera) if cls is PostalSkillEnv else env.render()) if env.render_mode != 'human' else None)
            if a.viewer:
                import time
                time.sleep(0.05)
        q = np.array(qs)
        jerk = np.abs(np.diff(q, 3, axis=0)).mean()/0.05**3 if len(q) > 3 else 0
        stats.append(dict(success=info['success'], collision=info['collision'], steps=env.steps,
                          start_err=start_err, pos_err=info['pos_err'], rot_err=info.get('rot_err', info.get('angle_err', 0)), jerk=jerk))
    s = {k: np.mean([x[k] for x in stats]) for k in stats[0]}
    ok = [x for x in stats if x['success']]
    print(f"episodes {episodes} | success {s['success']*100:.0f}% | collision {s['collision']*100:.0f}% | "
          f"final pos err {s['pos_err']*1000:.1f} mm | rot err {s['rot_err']:.3f} rad | "
          f"time to target {np.mean([x['steps'] for x in ok])*0.05 if ok else float('nan'):.2f} s | "
          f"mean |jerk| {s['jerk']:.1f} rad/s3")
    if a.gif and frames:
        from PIL import Image
        imgs = [Image.fromarray(f) for f in frames if f is not None]
        imgs[0].save(a.gif, save_all=True, append_images=imgs[1:], duration=50, loop=0)
        print('wrote', a.gif)


if __name__ == '__main__':
    main()
