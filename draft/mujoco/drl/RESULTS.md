# Saved policies (snapshot 2026-11-15)

Best models (by evaluation reward) copied from `rl_arm/runs/<skill>/best_model.zip` while training was still running
(SAC, CPU, 5 parallel envs). Evaluation on 15 episodes, deterministic policy, no randomization.

| Policy | Training steps | Success | Collisions | Position error | Orientation error (beyond tolerance) |
|---|---|---|---|---|---|
| `grasp` | ~402675 | 0% | 0% | 10.6 mm (target < 4 mm) | 66° (jaws not perpendicular to the letter) |
| `present` | ~395860 | 0% | 0% | 5.3 mm (target < 2 cm) | 47° (name face not towards the camera) |
| `insert` | ~389845 | 0% | 27% | 146 mm | 29° |
| `reach_pos` (position only) | 500 000 | 16% | 1% | 48 mm | — |

**Reading:** the policies learned to bring the gripper / letter to the right place, smoothly and mostly without
collisions, but not yet to orient it. Next step: give orientation more weight in the reward (it is 20% today),
and train longer. `insert` (base + arm) is the least advanced.

## Use

```bash
# watch (3D window)
rl_arm/.venv/bin/python -m rl_arm.evaluate rl_arm/models/present.zip --viewer --episodes 5
# numbers
rl_arm/.venv/bin/python -m rl_arm.evaluate rl_arm/models/present.zip --episodes 20
```
`evaluate` reads the environment settings from `<model>.config.json` next to the model.
