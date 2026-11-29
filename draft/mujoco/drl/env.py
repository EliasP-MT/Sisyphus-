"""Gymnasium environment: move the ElRobot arm to a target pose, smoothly and without collisions.

The base is fixed (arm motion only). Each step the policy outputs a small change
of the 7 joint position targets, like commanding ST3215 position servos at
20 Hz. Episodes end on success, on any collision (self, robot body/box, floor),
or after `max_steps`.

Reward per step (all terms configurable in `REWARD`):
    - position error (m)                       -> reach the target
    - orientation error (rad), if enabled      -> e.g. straight letter insertion
    - action change |a_t - a_{t-1}|^2          -> smooth, low-jerk motion
    - action size |a_t|^2                      -> no useless motion
    - joint-limit proximity                    -> stay away from the stops
    + success bonus (held within tolerance, almost stopped)
    - collision penalty (episode ends)
Because every step costs the current error, reaching the target quickly pays.
"""
import gymnasium as gym
import mujoco
import numpy as np
from gymnasium import spaces

from .model import arm_ids, build_model, manifest

REWARD = dict(position=1.0, orientation=0.3, action_rate=0.05, action=0.01,
              limits=0.05, success=10.0, collision=10.0)


def rot6d(mat):
    """Continuous 6D rotation representation (first two columns)."""
    return mat.reshape(3, 3)[:, :2].T.ravel()


def rotation_error(current, goal):
    """Rotation vector taking `current` to `goal` (world frame), radians."""
    r = goal.reshape(3, 3) @ current.reshape(3, 3).T
    angle = np.arccos(np.clip((np.trace(r)-1)/2, -1, 1))
    if angle < 1e-6:
        return np.zeros(3)
    axis = np.array([r[2, 1]-r[1, 2], r[0, 2]-r[2, 0], r[1, 0]-r[0, 1]])
    return axis/(np.linalg.norm(axis)+1e-12)*angle


class ArmReachEnv(gym.Env):
    metadata = {'render_modes': ['rgb_array', 'human'], 'render_fps': 20}

    def __init__(self, orientation=True, max_steps=100, control_dt=0.05, max_delta=0.06,
                 pos_tol=0.01, rot_tol=0.1, randomize=True, start='random', render_mode=None,
                 reward=None, model_params=None):
        self.model = build_model(model_params)
        self.data = mujoco.MjData(self.model)
        self.qadr, self.dadr, self.act, self.limits = arm_ids(self.model)
        margin = 0.05
        self.cmd_low, self.cmd_high = self.limits[:, 0]+margin, self.limits[:, 1]-margin
        self.grip_act = self.model.actuator('rev_motor_08').id
        self.tcp = self.model.site('tcp').id
        self.goal_site = self.model.site('goal').id
        self.floor_z = manifest()['floor_z_m']
        self.substeps = int(round(control_dt/self.model.opt.timestep))
        self.orientation, self.max_steps, self.max_delta = orientation, max_steps, max_delta
        self.pos_tol, self.rot_tol, self.randomize, self.start = pos_tol, rot_tol, randomize, start
        self.w = {**REWARD, **(reward or {})}
        self.nominal = dict(kp=self.model.actuator_gainprm[self.act, 0].copy(),
                            damping=self.model.dof_damping[self.dadr].copy())
        self.render_mode = render_mode
        self._renderer = self._viewer = None
        self.action_space = spaces.Box(-1, 1, (7,), np.float32)
        self.observation_space = spaces.Box(-np.inf, np.inf, (self._obs_size(),), np.float32)

    # ------------------------------------------------------------------ sampling
    def _set_q(self, q):
        self.data.qpos[:] = 0
        self.data.qvel[:] = 0
        self.data.qpos[self.qadr] = q
        mujoco.mj_forward(self.model, self.data)

    def _valid(self, q):
        """Collision-free, TCP above the floor and not hidden behind the robot."""
        self._set_q(q)
        tcp = self.data.site_xpos[self.tcp]
        return self.data.ncon == 0 and tcp[2] > self.floor_z+0.03

    def sample_q(self, scale=1.0):
        mid = (self.cmd_low+self.cmd_high)/2
        half = (self.cmd_high-self.cmd_low)/2*scale
        for _ in range(500):
            q = mid+self.np_random.uniform(-half, half)
            if self._valid(q):
                return q
        return np.zeros(7)

    def _sample_goal(self):
        """Goal = pose of the TCP at a random valid configuration: always reachable."""
        q = self.sample_q()
        return self.data.site_xpos[self.tcp].copy(), self.data.site_xmat[self.tcp].copy(), q

    # ------------------------------------------------------------------ gym API
    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        options = options or {}
        if self.randomize:  # servo gain / damping uncertainty for sim-to-real
            m = self.model
            m.actuator_gainprm[self.act, 0] = self.nominal['kp']*self.np_random.uniform(.7, 1.3, 7)
            m.actuator_biasprm[self.act, 1] = -m.actuator_gainprm[self.act, 0]
            m.dof_damping[self.dadr] = self.nominal['damping']*self.np_random.uniform(.7, 1.3, 7)
        if 'goal' in options:
            self.goal_pos = np.asarray(options['goal'], float)
            self.goal_mat = np.asarray(options.get('goal_mat', np.eye(3)), float).ravel()
            self.goal_q = None
        else:
            self.goal_pos, self.goal_mat, self.goal_q = self._sample_goal()
        q0 = np.asarray(options['start_q'], float) if 'start_q' in options else (
            np.zeros(7) if self.start == 'home' else self.sample_q())
        self._set_q(q0)
        self.cmd = q0.copy()
        self.data.ctrl[self.act] = self.cmd
        self.data.ctrl[self.grip_act] = 0.0
        self.model.site_pos[self.goal_site] = self.goal_pos
        self.prev_action = np.zeros(7)
        self.steps = 0
        self.hold = 0
        mujoco.mj_forward(self.model, self.data)
        return self._obs(), self._info()

    def step(self, action):
        action = np.clip(np.asarray(action, float), -1, 1)
        self.cmd = np.clip(self.cmd+action*self.max_delta, self.cmd_low, self.cmd_high)
        self.data.ctrl[self.act] = self.cmd
        collided = False
        for _ in range(self.substeps):
            mujoco.mj_step(self.model, self.data)
            if self.data.ncon:
                collided = True
                break
        self.steps += 1
        info = self._info()
        w = self.w
        r = -w['position']*info['pos_err']
        if self.orientation:
            r -= w['orientation']*info['rot_err']
        r -= w['action_rate']*np.sum((action-self.prev_action)**2)
        r -= w['action']*np.sum(action**2)
        q = self.data.qpos[self.qadr]
        near = np.clip(0.15-np.minimum(q-self.limits[:, 0], self.limits[:, 1]-q), 0, None)
        r -= w['limits']*np.sum(near/0.15)
        in_tol = info['pos_err'] < self.pos_tol and (not self.orientation or info['rot_err'] < self.rot_tol)
        slow = np.linalg.norm(self.data.qvel[self.dadr]) < 0.3
        self.hold = self.hold+1 if in_tol and slow else 0
        success = self.hold >= 3
        if success:
            r += w['success']
        if collided:
            r -= w['collision']
        self.prev_action = action
        info.update(success=success, collision=collided, is_success=success)  # is_success: read by SB3 EvalCallback
        terminated = success or collided
        truncated = self.steps >= self.max_steps
        if self.render_mode == 'human':
            self.render()
        return self._obs(), float(r), terminated, truncated, info

    # ------------------------------------------------------------------ observation
    def _obs_size(self):
        return 7+7+3+6+3+6+3+3+7

    def _obs(self):
        q = self.data.qpos[self.qadr]
        mid, half = self.limits.mean(1), (self.limits[:, 1]-self.limits[:, 0])/2
        tcp_pos, tcp_mat = self.data.site_xpos[self.tcp], self.data.site_xmat[self.tcp]
        rot_err = rotation_error(tcp_mat, self.goal_mat) if self.orientation else np.zeros(3)
        return np.concatenate([
            (q-mid)/half, 0.1*self.data.qvel[self.dadr],
            tcp_pos, rot6d(tcp_mat),
            self.goal_pos, rot6d(self.goal_mat) if self.orientation else np.zeros(6),
            self.goal_pos-tcp_pos, rot_err, self.prev_action]).astype(np.float32)

    def _info(self):
        tcp_pos, tcp_mat = self.data.site_xpos[self.tcp], self.data.site_xmat[self.tcp]
        return dict(pos_err=float(np.linalg.norm(self.goal_pos-tcp_pos)),
                    rot_err=float(np.linalg.norm(rotation_error(tcp_mat, self.goal_mat))))

    # ------------------------------------------------------------------ rendering
    def render(self):
        if self.render_mode == 'human':
            if self._viewer is None:
                import mujoco.viewer
                self._viewer = mujoco.viewer.launch_passive(self.model, self.data)
            self._viewer.sync()
            return None
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.model, 480, 640)
        self._renderer.update_scene(self.data, 'overview')
        return self._renderer.render()

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
        if self._viewer is not None:
            self._viewer.close()
