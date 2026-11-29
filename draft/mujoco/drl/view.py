#!/usr/bin/env python3
"""Open the MuJoCo 3D viewer on the complete robot model.

  rl_arm/.venv/bin/python -m rl_arm.view            # interactive: move joints with the sliders (Control panel, right)
  rl_arm/.venv/bin/python -m rl_arm.view --save rl_arm/robot.xml   # export MJCF to open with `python -m mujoco.viewer --mjcf=...`

Viewer tips: left drag = rotate, right drag = pan, scroll = zoom, double-click = select a body,
Ctrl+right drag on a selected body = push it. Tab / Shift+Tab hide the side panels.
Collision geometry (orange) = group 3: toggle it in the left panel, Rendering > Geom groups.
"""
import argparse

import mujoco
import mujoco.viewer

from .model import build_spec


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--save', help='write the compiled model as MJCF XML instead of opening the viewer')
    a = p.parse_args()
    spec = build_spec()
    model = spec.compile()
    if a.save:
        with open(a.save, 'w') as f:
            f.write(spec.to_xml())
        print('wrote', a.save)
        return
    mujoco.viewer.launch(model)


if __name__ == '__main__':
    main()
