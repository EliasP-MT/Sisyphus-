"""Gymnasium environments for the three postal skills (one policy per skill).

  PostalSkillEnv(task='grasp')    open gripper, pinch the letter near an edge that sticks out of the gate
  PostalSkillEnv(task='present')  letter held: show the name face to the Kiwi camera, fully in the image
  PostalSkillEnv(task='insert')   letter held: waypoint in front of the slot, then push it more than half in
                                  (long edge first). The base can move: 3 extra actions (vx, vy, yaw rate,
                                  robot frame), as the holonomic Kiwi would after a rough docking.

Same control interface as `ArmReachEnv`: 20 Hz joint-target deltas, any collision ends
the episode. Start states come from `ik.load_pools()` so each skill starts where the
previous one ends. Goals and tolerances are in `tasks.py`.
"""
import gymnasium as gym
import mujoco
import numpy as np
from gymnasium import spaces

from . import tasks
from .env import rot6d
from .ik import GRIP_CLOSED, GRIP_OPEN, Kin, load_pools, task_model

BASE_LIMITS = np.array([0.15, 0.15, 0.6])   # m/s, m/s, rad/s
REWARD = dict(position=2.0, angle=0.5, action_rate=0.05, action=0.01, limits=0.05, base=0.02,
              waypoint=3.0, success=15.0, collision=10.0)
TOL = dict(grasp=dict(pos=.004, angle=np.deg2rad(10)),
           present=dict(pos=.02, angle=0.0),     # angles already include the allowed tolerance
           insert=dict(pos=.008, angle=0.0, pre_pos=.015))


class PostalSkillEnv(gym.Env):
    metadata = {'render_modes': ['rgb_array', 'human'], 'render_fps': 20}

    def __init__(self, task='grasp', max_steps=None, control_dt=0.05, max_delta=0.05, randomize=True,
                 render_mode=None, reward=None):
        assert task in ('grasp', 'present', 'insert')
        self.task = task
        self.model = task_model(task)
        self.k = Kin(self.model)
        self.data = self.k.d
        self.pools = load_pools() if task != 'grasp' else None   # grasp starts from random free poses
        self.qadr, self.dadr, self.act, self.limits = self.k.qadr, self.k.dadr, self.k.act, self.k.lim
        self.cmd_low, self.cmd_high = self.limits[:, 0]+.05, self.limits[:, 1]-.05
        self.grip_act = self.model.actuator('rev_motor_08').id
        self.substeps = int(round(control_dt/self.model.opt.timestep))
        self.mobile = task == 'insert'
        self.max_steps = max_steps or (200 if self.mobile else 120)
        self.max_delta, self.randomize = max_delta, randomize
        if self.mobile:
            j = lambda n: self.model.joint(n).id
            self.base_qadr = np.array([self.model.jnt_qposadr[j(n)] for n in ('base_x', 'base_y', 'base_yaw')])
            self.base_dadr = np.array([self.model.jnt_dofadr[j(n)] for n in ('base_x', 'base_y', 'base_yaw')])
            self.base_act = np.array([self.model.actuator(n).id for n in ('base_x', 'base_y', 'base_yaw')])
        self.w = {**REWARD, **(reward or {})}
        self.nominal = dict(kp=self.model.actuator_gainprm[self.act, 0].copy(),
                            damping=self.model.dof_damping[self.dadr].copy())
        self.goal_site = self.model.site('goal').id
        self.render_mode = render_mode
        self._renderer = self._viewer = None
        n_act = 10 if self.mobile else 7
        self.action_space = spaces.Box(-1, 1, (n_act,), np.float32)
        self.observation_space = spaces.Box(-np.inf, np.inf, (42+n_act+(7 if self.mobile else 0),), np.float32)

    # ------------------------------------------------------------------ reset
    def _random_free_q(self, grip):
        q, *_ = self.k.bank()
        for i in self.np_random.permutation(len(q))[:400]:
            if self.k.free(q[i], grip):
                return q[i].copy()
        raise RuntimeError('no free start pose')

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        rng, P = self.np_random, self.pools
        if self.randomize:
            m = self.model
            m.actuator_gainprm[self.act, 0] = self.nominal['kp']*rng.uniform(.7, 1.3, 7)
            m.actuator_biasprm[self.act, 1] = -m.actuator_gainprm[self.act, 0]
            m.dof_damping[self.dadr] = self.nominal['damping']*rng.uniform(.7, 1.3, 7)
        self.phase = 0
        if self.task == 'grasp':
            self.grip = GRIP_OPEN
            self.goal = tasks.grasp_goal(rng)
            self.k.place_letter(self.goal['letter_center'], self.goal['letter_mat'])
            q0 = self._random_free_q(self.grip)
        elif self.task == 'present':
            self.grip = GRIP_CLOSED
            i = rng.integers(len(P['present_start_q']))
            self.k.place_letter(P['held_pos'][i], P['held_mat'][i])
            q0 = P['present_start_q'][i]
            self.goal = tasks.present_goal(rng)
        else:
            self.grip = GRIP_CLOSED
            i = rng.integers(len(P['insert_start_q']))
            h = P['insert_held'][i]
            self.k.place_letter(P['held_pos'][h], P['held_mat'][h])
            q0 = P['insert_start_q'][i]
            for _ in range(50):   # a docking pose where the arm does not already touch the box
                self.goal = tasks.insert_goal(rng)
                self.k.place_mailbox(self.goal['slot'], self.goal['yaw'])
                if self.k.free(q0, self.grip):
                    break
        noisy = np.clip(q0+rng.normal(0, .02, 7), self.cmd_low, self.cmd_high)
        q0 = noisy if self.k.free(noisy, self.grip) else np.clip(q0, self.cmd_low, self.cmd_high)
        self.k.set_q(q0, self.grip, forward=True)
        self.cmd = q0.copy()
        self.data.ctrl[self.act] = self.cmd
        self.data.ctrl[self.grip_act] = self.grip
        if self.mobile:
            self.data.ctrl[self.base_act] = 0
        self.prev_action = np.zeros(self.action_space.shape[0])
        self.steps = self.hold = 0
        self._measure()
        return self._obs(), self._info()

    # ------------------------------------------------------------------ errors
    def _measure(self):
        """Position target, position error vector and angle errors (rad, beyond tolerance) for the task."""
        k, g = self.k, self.goal
        self.tcp_pos, self.tcp_mat = k.tcp_pose()
        self.obj_pos, self.obj_mat = k.letter_pose()
        if self.task == 'grasp':
            dist, axis = k.grasp_error(g['letter_center'], g['letter_mat'], g['region'])
            self.target = self.tcp_pos-g['letter_mat'] @ dist
            self.err = self.target-self.tcp_pos
            self.angles = np.array([np.arcsin(min(1, np.linalg.norm(axis))), 0, 0])
            self.in_view = True
        elif self.task == 'present':
            c, f, u = tasks.camera_axes()
            n = self.obj_mat[:, 2]
            face = np.arccos(np.clip(-n @ f, -1, 1))
            right = np.cross(f, u)
            ang = np.arctan2(self.obj_mat[:, 0] @ u, self.obj_mat[:, 0] @ right)   # text direction in the image
            roll = abs((ang+np.pi/4) % (np.pi/2)-np.pi/4)                         # to the nearest 90 deg
            tol = np.deg2rad(tasks.CAMERA['max_face_deg'])
            # Target = nearest point of the camera-axis segment (22-36 cm, slightly above the axis):
            # any distance in the range is fine, a fixed point was often unreachable.
            lo, hi = tasks.CAMERA['distance']
            d = np.clip((self.obj_pos-c) @ f, lo, hi)
            self.target = c+d*f+0.015*u
            self.err = self.target-self.obj_pos
            self.angles = np.array([max(0, face-tol), 0, 0])   # text rotation is free: the OCR handles it
            self.in_view = tasks.in_view(self.obj_pos, self.obj_mat)
        else:
            m = tasks.MAILBOX
            inward = g['inward']
            tilt = np.arccos(min(1, abs(self.obj_mat[2, 2])))
            w = self.obj_mat[:, 1]
            wh = w-w[2]*np.array([0, 0, 1])
            yaw = np.arccos(min(1, abs(wh @ inward)/(np.linalg.norm(wh)+1e-9)))
            self.target = g['pre_center'] if self.phase == 0 else g['letter_center']
            self.err = self.target-self.obj_pos
            self.angles = np.array([max(0, tilt-np.deg2rad(m['max_tilt_deg'])), max(0, yaw-np.deg2rad(m['max_yaw_deg'])), 0])
            self.in_view = True
        self.model.site_pos[self.goal_site] = self.target

    # ------------------------------------------------------------------ step
    def step(self, action):
        action = np.clip(np.asarray(action, float), -1, 1)
        self.cmd = np.clip(self.cmd+action[:7]*self.max_delta, self.cmd_low, self.cmd_high)
        self.data.ctrl[self.act] = self.cmd
        if self.mobile:   # robot-frame velocity command -> world-frame planar joints
            v = action[7:]*BASE_LIMITS
            yaw = self.data.qpos[self.base_qadr[2]]
            c, s_ = np.cos(yaw), np.sin(yaw)
            self.data.ctrl[self.base_act] = [c*v[0]-s_*v[1], s_*v[0]+c*v[1], v[2]]
        collided = False
        for _ in range(self.substeps):
            mujoco.mj_step(self.model, self.data)
            if self.data.ncon:
                collided = True
                break
        self.steps += 1
        self._measure()
        w, tol = self.w, TOL[self.task]
        pos_err, ang_err = np.linalg.norm(self.err), self.angles.sum()
        # Positive closeness reward (max 1 per step): ending an episode early by crashing loses future
        # reward, which a pure penalty (-error) did not do (the first grasp run learned to crash on purpose).
        # Multi-scale terms so the reward still points the way from 40 cm away and is sharp near the goal.
        r = (0.3*(1-np.tanh(pos_err/0.4))+0.3*(1-np.tanh(pos_err/0.08))+0.2*(1-np.tanh(pos_err/0.015))
             + 0.2*(1-np.tanh(ang_err/0.2)))
        if self.task == 'present' and self.in_view:
            r += 0.2
        if self.task == 'insert':
            r = 0.5*r+0.5*self.phase   # being past the waypoint is always worth more
        r -= w['action_rate']*np.sum((action-self.prev_action)**2)+w['action']*np.sum(action[:7]**2)
        if self.mobile:
            r -= w['base']*np.sum(action[7:]**2)
        q = self.data.qpos[self.qadr]
        near = np.clip(0.15-np.minimum(q-self.limits[:, 0], self.limits[:, 1]-q), 0, None)
        r -= w['limits']*np.sum(near/0.15)
        if self.task == 'insert' and self.phase == 0 and pos_err < tol['pre_pos'] and ang_err == 0:
            self.phase = 1
            r += w['waypoint']
            self._measure()
            pos_err = np.linalg.norm(self.err)
        in_tol = pos_err < tol['pos'] and ang_err <= tol['angle'] and self.in_view and (self.task != 'insert' or self.phase == 1)
        slow = np.linalg.norm(self.data.qvel[self.dadr]) < 0.3 and (not self.mobile or np.linalg.norm(self.data.qvel[self.base_dadr]) < .05)
        self.hold = self.hold+1 if in_tol and slow else 0
        success = self.hold >= 3
        if success:   # worth more than hovering near the goal until the time limit
            r += w['success']+(self.max_steps-self.steps)
        if collided:
            r -= w['collision']
        self.prev_action = action
        info = self._info()
        info.update(success=success, is_success=success, collision=collided)
        if self.render_mode == 'human':
            self.render()
        return self._obs(), float(r), success or collided, self.steps >= self.max_steps, info

    # ------------------------------------------------------------------ observation
    def _obs(self):
        q = self.data.qpos[self.qadr]
        mid, half = self.limits.mean(1), (self.limits[:, 1]-self.limits[:, 0])/2
        return np.concatenate([
            (q-mid)/half, 0.1*self.data.qvel[self.dadr],
            self.tcp_pos, rot6d(self.tcp_mat), self.obj_pos, rot6d(self.obj_mat),
            self.target, self.err, self.angles, [self.phase], self.prev_action]
            + ([self.data.qpos[self.base_qadr[:2]], [np.cos(self.data.qpos[self.base_qadr[2]]), np.sin(self.data.qpos[self.base_qadr[2]])],
                self.data.qvel[self.base_dadr]] if self.mobile else [])).astype(np.float32)

    def _info(self):
        return dict(pos_err=float(np.linalg.norm(self.err)), angle_err=float(self.angles.sum()),
                    phase=self.phase, in_view=self.in_view)

    # ------------------------------------------------------------------ rendering
    def render(self, camera='overview'):
        if self.render_mode == 'human':
            if self._viewer is None:
                import mujoco.viewer
                self._viewer = mujoco.viewer.launch_passive(self.model, self.data)
            self._viewer.sync()
            return None
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.model, 480, 640)
        self._renderer.update_scene(self.data, camera)
        return self._renderer.render()

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
        if self._viewer is not None:
            self._viewer.close()
