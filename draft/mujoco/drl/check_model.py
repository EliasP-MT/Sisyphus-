#!/usr/bin/env python3
"""Sanity checks for the MuJoCo model built from the complete STEP.

- recovers the joint angles of the arm in the CAD assembly (fits link centroids),
- checks that the CAD pose and the zero pose are collision-free,
- renders snapshots (needs an OpenGL backend: MUJOCO_GL=egl or osmesa).

Usage: rl_arm/.venv/bin/python -m rl_arm.check_model [--png out.png]
"""
import argparse

import mujoco
import numpy as np
from scipy.optimize import least_squares

from .model import ARM_JOINTS, arm_ids, build_model, manifest


def cad_pose(model):
    """Joint angles that best match the STEP link centroids (least squares)."""
    info = manifest()
    data = mujoco.MjData(model)
    qadr, _, _, limits = arm_ids(model)
    geoms = {}
    for g in range(model.ngeom):
        name = model.body(model.geom_bodyid[g]).name
        if name in info['arm_link_centroids_m'] and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            geoms[name] = g
    names = sorted(geoms)
    target = np.array([info['arm_link_centroids_m'][n] for n in names])

    def residual(q):
        data.qpos[:] = 0
        data.qpos[qadr] = q
        mujoco.mj_kinematics(model, data)
        return (data.geom_xpos[[geoms[n] for n in names]]-target).ravel()

    fit = least_squares(residual, np.zeros(7), bounds=(limits[:, 0], limits[:, 1]))
    err = np.linalg.norm(fit.fun.reshape(-1, 3), axis=1)
    return fit.x, dict(zip(names, err))


def contacts(model, q):
    data = mujoco.MjData(model)
    qadr, *_ = arm_ids(model)
    data.qpos[qadr] = q
    mujoco.mj_forward(model, data)
    return [(model.geom(c.geom1).name, model.geom(c.geom2).name, round(float(c.dist), 4)) for c in data.contact[:data.ncon]]


def render(model, q, path, camera='overview'):
    data = mujoco.MjData(model)
    qadr, *_ = arm_ids(model)
    data.qpos[qadr] = q
    mujoco.mj_forward(model, data)
    with mujoco.Renderer(model, 720, 960) as r:
        r.update_scene(data, camera)
        from PIL import Image
        Image.fromarray(r.render()).save(path)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--png', help='snapshot of the CAD pose')
    a = p.parse_args()
    model = build_model()
    info = manifest()
    print(f"model: {model.nbody} bodies, {model.ngeom} geoms, {model.nu} actuators, floor z={info['floor_z_m']:.3f} m")
    print('arm mount (m):', np.round(info['arm_mount']['xyz_m'], 4), f"ICP rms {info['arm_mount']['icp_rms_m']*1000:.2f} mm")
    q, err = cad_pose(model)
    print('CAD pose (rad):', dict(zip(ARM_JOINTS, np.round(q, 3))))
    print('centroid error per link (mm):', {k: round(v*1000, 1) for k, v in err.items()})
    print('contacts at zero pose:', contacts(model, np.zeros(7)) or 'none')
    print('contacts at CAD pose:', contacts(model, q) or 'none')
    if a.png:
        render(model, q, a.png)
        print('wrote', a.png)


if __name__ == '__main__':
    main()
