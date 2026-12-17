"""Physics/API regressions. Run: python -m unittest discover -s rl -p 'test_*.py'."""
import unittest
from pathlib import Path
import tempfile

from gymnasium.utils.env_checker import check_env
import mujoco
import numpy as np

from bittle_env import BittleEnv


class BittleEnvTests(unittest.TestCase):
    def setUp(self):
        self.env = BittleEnv(reset_noise_scale=0)
        self.env.reset(seed=7)

    def tearDown(self):
        self.env.close()

    def test_gym_api_and_seeded_reset(self):
        check_env(self.env, skip_render_check=True)
        self.env.reset_noise_scale = 0.02
        first, _ = self.env.reset(seed=12)
        second, _ = self.env.reset(seed=12)
        np.testing.assert_array_equal(first, second)
        self.assertEqual(first.shape, (33,))
        self.assertTrue(self.env.observation_space.contains(first))

    def test_zero_action_stands_for_full_episode(self):
        for _ in range(self.env.max_episode_steps):
            obs, reward, terminated, truncated, _ = self.env.step(np.zeros(8))
            self.assertFalse(terminated)
            self.assertTrue(np.isfinite(reward) and np.isfinite(obs).all())
        self.assertTrue(truncated)
        self.assertTrue(self.env._foot_contact().all())
        self.assertAlmostEqual(self.env.data.time, 10.0, places=6)
        self.assertLess(abs(self.env.data.xpos[self.env.torso_id, 0]), 0.01)

    def test_control_uses_joint_mapping_and_stance_offset(self):
        self.env.frame_skip = 1
        q = self.env._joint_qpos()
        action = np.linspace(-0.3, 0.3, 8, dtype=np.float32)
        target = self.env.default_pose + action * self.env.action_scale
        expected = np.clip(self.env.kp * (target - q), -self.env.torque_limit, self.env.torque_limit)
        self.env.step(action)
        np.testing.assert_allclose(self.env.data.ctrl[self.env.act_ids], expected, atol=1e-7)
        np.testing.assert_array_equal(self.env.act_ids, [4, 5, 0, 1, 6, 7, 2, 3])

    def test_velocity_tracking_is_in_body_frame(self):
        root = self.env.root_qpos_adr
        # Rotate +90 degrees yaw; world +Y becomes local +X.
        self.env.data.qpos[root+3:root+7] = [np.sqrt(0.5), 0, 0, np.sqrt(0.5)]
        self.env.data.qvel[:3] = [0, 0.15, 0]
        mujoco.mj_forward(self.env.model, self.env.data)
        np.testing.assert_allclose(self.env.sensor_linvel.data, [0.15, 0, 0], atol=1e-8)
        self.assertAlmostEqual(self.env._reward_terms(0)["tracking_linear"], 2.0, places=7)

    def test_touchdown_reward_is_not_continuous_air_reward(self):
        self.env.foot_air_time[:] = 0.3
        self.env.sensor_linvel.data[:] = [0.15, 0, 0]
        self.assertFalse(self.env._foot_contact().any())
        self.assertEqual(self.env._reward_terms(0)["touchdown"], 0)
        for _ in range(100):
            self.env.step(np.zeros(8))
        self.assertTrue(self.env._foot_contact().all())
        self.env.foot_air_time[:] = 0.2
        self.env.prev_foot_contact[:] = False
        self.env.sensor_linvel.data[:] = [0.15, 0, 0]
        self.assertGreater(self.env._reward_terms(0)["touchdown"], 0)
        self.assertEqual(self.env._reward_terms(0)["touchdown"], 0)

    def test_fall_and_time_limit_are_distinct(self):
        self.env.max_episode_steps = 2
        self.assertEqual(self.env.step(np.zeros(8))[2:4], (False, False))
        self.assertEqual(self.env.step(np.zeros(8))[2:4], (False, True))
        root = self.env.root_qpos_adr
        self.env.data.qpos[root+3:root+7] = [0, 1, 0, 0]
        mujoco.mj_forward(self.env.model, self.env.data)
        self.assertTrue(self.env._is_terminated())

    def test_random_rollouts_are_finite(self):
        rng = np.random.default_rng(5)
        for _ in range(1000):
            obs, reward, terminated, truncated, _ = self.env.step(rng.uniform(-1, 1, 8))
            self.assertTrue(np.isfinite(obs).all() and np.isfinite(reward))
            self.assertLessEqual(np.max(np.abs(self.env.data.ctrl)), self.env.torque_limit + 1e-8)
            if terminated or truncated:
                self.env.reset()

    def test_rejects_invalid_actions_and_old_model(self):
        for action in (np.zeros(7), np.full(8, np.nan)):
            with self.assertRaises(ValueError):
                self.env.step(action)
        with self.assertRaisesRegex(ValueError, "Missing ROS joints"):
            BittleEnv(xml_path=Path(__file__).with_name("bittle_8dof.xml"))

    def test_snapshot_preserves_custom_mass_and_torque(self):
        custom = BittleEnv(torso_mass=0.25, torque_limit=0.20)
        try:
            with tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / "scene.xml"
                path.write_text(custom.model_xml, encoding="utf-8")
                restored = BittleEnv(xml_path=path, torso_mass=0.25, torque_limit=0.20)
                try:
                    self.assertAlmostEqual(restored.model.body_mass[restored.torso_id], 0.25)
                    np.testing.assert_allclose(restored.model.actuator_ctrlrange, np.tile([-0.2, 0.2], (8, 1)))
                    np.testing.assert_allclose(restored.model.body_inertia, custom.model.body_inertia)
                finally:
                    restored.close()
        finally:
            custom.close()


if __name__ == "__main__":
    unittest.main()
