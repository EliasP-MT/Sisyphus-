"""Fast checks of the robot model and the RL environment (no training).

  rl_arm/.venv/bin/python -m unittest rl_arm.test_env -v
"""
import unittest

import numpy as np
from gymnasium.utils.env_checker import check_env

from .check_model import cad_pose, contacts
from .env import ArmReachEnv, rotation_error
from .model import build_model, manifest


class ModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = build_model()

    def test_registration_is_tight(self):
        self.assertLess(manifest()['arm_mount']['icp_rms_m'], 0.002)

    def test_cad_pose_is_zero_pose_and_free(self):
        q, err = cad_pose(self.model)
        self.assertLess(np.abs(q).max(), 0.05)
        self.assertLess(np.median(list(err.values())), 0.002)
        self.assertEqual(contacts(self.model, q), [])

    def test_folding_into_the_box_collides(self):
        # shoulder pitched hard towards the letter box must touch something
        hits = [contacts(self.model, np.array([b, s, 0, 0, 0, 0, 0])) for b in (1.2, 1.5) for s in (-1.5, 1.5)]
        self.assertTrue(any(hits))


class EnvTest(unittest.TestCase):
    def test_gym_api(self):
        check_env(ArmReachEnv(), skip_render_check=True)

    def test_goals_are_reachable_and_free(self):
        env = ArmReachEnv()
        for seed in range(20):
            env.reset(seed=seed)
            env._set_q(env.goal_q)
            self.assertEqual(env.data.ncon, 0)
            self.assertLess(np.linalg.norm(env.data.site_xpos[env.tcp]-env.goal_pos), 1e-9)

    def test_start_at_goal_succeeds(self):
        # stiff servos: no gravity sag, so holding the goal command must count as success
        env = ArmReachEnv(randomize=False, model_params=dict(kp=1000))
        env.reset(seed=3)
        env.reset(seed=3, options=dict(goal=env.goal_pos, goal_mat=env.goal_mat, start_q=env.goal_q))
        for _ in range(10):
            *_, term, _, info = env.step(np.zeros(7))
            if term:
                break
        self.assertTrue(info['success'])

    def test_rotation_error(self):
        from scipy.spatial.transform import Rotation
        a, b = Rotation.random(random_state=1), Rotation.from_rotvec([0, 0, 0.3])
        err = rotation_error(a.as_matrix().ravel(), (b*a).as_matrix().ravel())
        np.testing.assert_allclose(err, [0, 0, 0.3], atol=1e-6)




class PostalTest(unittest.TestCase):
    def test_skills_api(self):
        from .env_postal import PostalSkillEnv
        for task in ('grasp', 'present', 'insert'):
            check_env(PostalSkillEnv(task=task), skip_render_check=True)

    def test_pool_grasps_are_valid(self):
        from . import tasks
        from .ik import GRIP_OPEN, Kin, load_pools, task_model
        pools, k = load_pools(), Kin(task_model('present'))
        for i in range(5):  # held letter + lifted start pose: collision-free
            k.place_letter(pools['held_pos'][i], pools['held_mat'][i])
            self.assertTrue(k.free(pools['present_start_q'][i]))
        self.assertGreater(len(pools['insert_start_q']), 10)


if __name__ == '__main__':
    unittest.main()
