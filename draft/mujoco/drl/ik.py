"""Inverse kinematics with collision checks, and pools of valid start states for the postal skills.

The pools make each skill start where the previous one ends:
  grasp   -> random free arm poses
  present -> letter just pulled out of the dispenser, held with a feasible grasp
  insert  -> letter presented to the camera
They are cached in `assets/pools.npz` (rebuilt when the task geometry changes).
"""
import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from . import tasks
from .model import arm_ids, build_model

HERE = Path(__file__).resolve().parent
POOLS = HERE/'assets/pools.npz'
GRIP_OPEN, GRIP_CLOSED = 2.0, 0.0


def task_model(task, params=None):
    p = dict(tcp_offset=tasks.GRIP_OFFSET, **(params or {}))
    if task == 'grasp':
        p['letter'] = 'dispenser'
    elif task in ('present', 'insert'):
        p['letter'] = 'held'
        p['mailbox'] = task == 'insert'
        p['mobile_base'] = task == 'insert'
    return build_model(p)


def rot_err(current, goal):
    return Rotation.from_matrix(goal @ current.T).as_rotvec()


class Kin:
    """Kinematics helper bound to one model/data pair."""
    def __init__(self, model):
        self.m, self.d = model, mujoco.MjData(model)
        self.qadr, self.dadr, self.act, self.lim = arm_ids(model)
        self.tcp = model.site('tcp').id
        self.gb = model.body('Gripper_Base_v1_1').id
        j = lambda n: model.jnt_qposadr[model.joint(n).id]
        self.grip_q = [j('rev_motor_08'), j('rev_motor_08_1'), j('rev_motor_08_2')]
        self.letter = model.body('letter').id if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'letter') >= 0 else None
        self.letter_site = model.site('letter_center').id if self.letter is not None else None
        self.mailbox = model.body('mailbox').id if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'mailbox') >= 0 else None

    def set_q(self, q, grip=GRIP_CLOSED, forward=False):
        d = self.d
        d.qpos[:] = 0
        d.qvel[:] = 0
        d.qpos[self.qadr] = q
        d.qpos[self.grip_q] = [grip, -0.0115*grip, 0.0115*grip]
        (mujoco.mj_forward if forward else mujoco.mj_kinematics)(self.m, d)

    def free(self, q, grip=GRIP_CLOSED):
        self.set_q(q, grip, forward=True)
        return self.d.ncon == 0

    def tcp_pose(self):
        return self.d.site_xpos[self.tcp].copy(), self.d.site_xmat[self.tcp].reshape(3, 3).copy()

    def letter_pose(self):
        return self.d.site_xpos[self.letter_site].copy(), self.d.site_xmat[self.letter_site].reshape(3, 3).copy()

    def gripper_pose(self):
        return self.d.xpos[self.gb].copy(), self.d.xmat[self.gb].reshape(3, 3).copy()

    # --- object placement
    def place_letter(self, center, mat):
        """Static letter (dispenser model) or held letter: pose given in the gripper frame."""
        self.m.body_pos[self.letter] = center
        self.m.body_quat[self.letter] = Rotation.from_matrix(mat).as_quat()[[3, 0, 1, 2]]

    def place_mailbox(self, slot, yaw):
        self.m.body_pos[self.mailbox] = slot
        self.m.body_quat[self.mailbox] = [np.cos(yaw/2), 0, 0, np.sin(yaw/2)]

    def held_transform(self, letter_center, letter_mat):
        """Letter pose in the gripper-base frame for the current arm configuration."""
        p, r = self.gripper_pose()
        return r.T @ (letter_center-p), r.T @ letter_mat

    # --- solvers
    def penetration(self):
        """Penetration depths of the current contacts (for collision-aware least squares)."""
        mujoco.mj_collision(self.m, self.d)
        depth = np.zeros(8)
        n = min(self.d.ncon, 8)
        if n:
            depth[:n] = np.sort(np.maximum(-self.d.contact.dist[:self.d.ncon], 0))[::-1][:n]
        return depth

    def bank(self, n=40000, seed=1):
        """Random arm poses with their gripper-base pose, used as IK seeds."""
        if getattr(self, '_bank', None) is None:
            rng = np.random.default_rng(seed)
            q = rng.uniform(self.lim[:, 0]+.05, self.lim[:, 1]-.05, (n, 7))
            pos, mat = np.zeros((n, 3)), np.zeros((n, 3, 3))
            for i in range(n):
                self.set_q(q[i])
                pos[i], mat[i] = self.gripper_pose()
            self._bank = q, pos, mat
        return self._bank

    def seeds(self, offset_pos, offset_mat, center, mat, k):
        """Bank poses whose (gripper-frame) point `offset_pos` lands closest to `center` with orientation `mat`."""
        q, pos, gm = self.bank()
        p = pos+np.einsum('nij,j->ni', gm, offset_pos)
        cost = np.linalg.norm(p-center, axis=1)
        if mat is not None:
            r = np.einsum('nij,jk->nik', gm, offset_mat)
            cost += 0.05*np.arccos(np.clip((np.einsum('nij,ij->n', r, mat)-1)/2, -1, 1))
        return q[np.argsort(cost)[:k]]

    def _solve(self, residual, seeds, grip, check):
        for q0 in seeds:
            sol = least_squares(lambda q: np.r_[residual(q), 3*self.penetration()], q0,
                                bounds=(self.lim[:, 0]+.05, self.lim[:, 1]-.05), max_nfev=150)
            if check(sol.x) and self.free(sol.x, grip):
                return sol.x
        return None

    def ik_letter(self, center, mats, rng, tries=12, pos_tol=.004, rot_tol=.05, w=0.08):
        """Arm pose that puts the held letter at `center` with one of the orientations `mats`."""
        hp, hm = self.m.body_pos[self.letter].copy(), Rotation.from_quat(self.m.body_quat[self.letter][[1, 2, 3, 0]]).as_matrix()
        for mat in [mats[i] for i in rng.permutation(len(mats))]:
            def residual(q):
                self.set_q(q)
                p, r = self.letter_pose()
                return np.r_[p-center, w*rot_err(r, mat)]

            def check(q):
                self.set_q(q)
                p, r = self.letter_pose()
                return np.linalg.norm(p-center) < pos_tol and np.linalg.norm(rot_err(r, mat)) < rot_tol
            seeds = self.seeds(hp, hm, center, mat, 3*tries)[rng.permutation(3*tries)[:tries]]
            q = self._solve(residual, seeds, GRIP_CLOSED, check)
            if q is not None:
                return q
        return None

    def grasp_error(self, center, mat, region):
        """Distance of the grip point to the grasp region and jaw-axis misalignment with the letter normal."""
        p, r = self.tcp_pose()
        local = mat.T @ (p-center)
        dists = local-np.clip(local, region[:, :, 0], region[:, :, 1])
        return dists[np.argmin(np.linalg.norm(dists, axis=1))], np.cross(r[:, 0], mat[:, 2])   # zero when the jaws close along the letter normal (either sign)

    def ik_grasp(self, center, mat, region, rng, tries=12, target=None):
        if target is None:
            box = region[rng.integers(len(region))]
            target = rng.uniform(box[:, 0], box[:, 1])
        world_target = center+mat @ target

        def residual(q):
            self.set_q(q, GRIP_OPEN)
            p, r = self.tcp_pose()
            return np.r_[mat.T @ (p-center)-target, 0.05*np.cross(r[:, 0], mat[:, 2])]

        def check(q):
            self.set_q(q, GRIP_OPEN)
            dist, axis = self.grasp_error(center, mat, region)
            return np.linalg.norm(dist) < .003 and np.linalg.norm(axis) < .1
        seeds = self.seeds(np.asarray(tasks.GRIP_OFFSET), None, world_target, None, 4*tries)[rng.permutation(4*tries)[:tries]]
        return self._solve(residual, seeds, GRIP_OPEN, check)


# ----------------------------------------------------------------------------- pools
def _signature():
    cfg = dict(letter=tasks.LETTER, disp=tasks.DISPENSER, cam={k: v for k, v in tasks.CAMERA.items() if k != 'max_face_deg'},
               grip=tasks.GRIP_OFFSET)  # the mailbox is not used to build the pools
    return hashlib.sha256(json.dumps(cfg, sort_keys=True).encode()).hexdigest()[:16]


def build_pools(n=60, seed=0, verbose=True, reuse_grasps=None):
    """`reuse_grasps`: dict of existing grasp/present arrays (only the insert start states are recomputed)."""
    rng = np.random.default_rng(seed)
    g = Kin(task_model('grasp'))
    h = Kin(task_model('present'))
    out = {k: [] for k in ['grasp_q', 'held_pos', 'held_mat', 'present_start_q', 'insert_start_q', 'insert_held']}
    if reuse_grasps is not None:
        for key in ['grasp_q', 'held_pos', 'held_mat', 'present_start_q']:
            out[key] = list(reuse_grasps[key])
    tries = 0
    while len(out['present_start_q']) < n and tries < 20*n:
        tries += 1
        goal = tasks.grasp_goal(rng)
        g.place_letter(goal['letter_center'], goal['letter_mat'])
        q = g.ik_grasp(goal['letter_center'], goal['letter_mat'], goal['region'], rng, tries=6)
        if q is None:
            continue
        g.set_q(q, GRIP_OPEN)
        hp, hm = g.held_transform(goal['letter_center'], goal['letter_mat'])
        # pull the letter out of the gate and lift it a little: start of "present"
        h.place_letter(hp, hm)
        lifted = goal['letter_center']+np.array([0, .10, .04])
        q2 = h.ik_letter(lifted, [goal['letter_mat']], rng, tries=6)
        if q2 is None:
            continue
        out['grasp_q'].append(q)
        out['held_pos'].append(hp)
        out['held_mat'].append(hm)
        out['present_start_q'].append(q2)
        if verbose and len(out['grasp_q']) % 25 == 0:
            print(f'  grasp/present pool {len(out["grasp_q"])}/{n} ({tries} tries)')
    m = len(out['grasp_q'])
    if m < 10:
        raise RuntimeError(f'only {m} feasible grasps: check DISPENSER / LETTER in tasks.py')
    # Presented poses: collision-free bank poses where the held letter is fully in the image and its
    # name face is within the allowed angle (sampling is more robust than IK for this loose goal).
    q_bank, pos, gm = h.bank(n=150000)
    c, f, u = tasks.camera_axes()
    max_face = np.deg2rad(tasks.CAMERA['max_face_deg'])
    for k in rng.permutation(m):
        h.place_letter(out['held_pos'][k], out['held_mat'][k])
        lc = pos+np.einsum('nij,j->ni', gm, out['held_pos'][k])
        lm = np.einsum('nij,jk->nik', gm, out['held_mat'][k])
        ok = np.where(np.arccos(np.clip(-(lm[:, :, 2] @ f), -1, 1)) < max_face)[0]
        found = 0
        for j in rng.permutation(ok):
            if tasks.in_view(lc[j], lm[j]) and h.free(q_bank[j]):
                out['insert_start_q'].append(q_bank[j])
                out['insert_held'].append(k)
                found += 1
                if found >= 3:
                    break
        if len(out['insert_start_q']) >= n:
            break
    if verbose:
        print(f'  pools: {m} grasps, {len(out["insert_start_q"])} presented poses')
    arrays = {k: np.asarray(v) for k, v in out.items()}
    np.savez(POOLS, signature=_signature(), **arrays)
    return arrays


def load_pools():
    if POOLS.exists():
        data = np.load(POOLS)
        if str(data['signature']) == _signature():
            return {k: data[k] for k in data.files if k != 'signature'}
    print('building start-state pools (one time, a few minutes)...')
    return build_pools()
