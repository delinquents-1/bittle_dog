"""Flat-ground Bittle locomotion, MuJoCo + Gymnasium.

33 observations: joint offsets, scaled joint velocities, scaled local gyro,
projected gravity, velocity command, previous action. No base linear velocity.
Joint feedback is a simulation assumption; real servos may not expose it.
"""
from pathlib import Path
import xml.etree.ElementTree as ET

import gymnasium as gym
from gymnasium import spaces
import mujoco
import numpy as np

from build_training_model import DEFAULT_SOURCE, DEFAULT_POSE, JOINT_NAMES, LEGS, build_training_xml


class BittleEnv(gym.Env):
    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": 50}
    JOINT_NAMES = JOINT_NAMES
    POLICY_VERSION = "ros-flat-v1"

    def __init__(self, xml_path=None, frame_skip=10, render_mode=None,
                 target_speed=0.15, max_episode_steps=500, reset_noise_scale=0.02,
                 kp=1.2, kd=0.04, torque_limit=0.35, torso_mass=0.22):
        super().__init__()
        if not isinstance(frame_skip, int) or frame_skip < 1:
            raise ValueError("frame_skip must be a positive integer")
        if not isinstance(max_episode_steps, int) or max_episode_steps < 1 or reset_noise_scale < 0:
            raise ValueError("Invalid episode length/reset noise")
        if (min(kp, kd, torque_limit, torso_mass) <= 0 or
                not np.isfinite([kp, kd, torque_limit, torso_mass, target_speed, reset_noise_scale]).all()):
            raise ValueError("Gains, torque and mass must be positive; speed must be finite")
        if render_mode not in (None, *self.metadata["render_modes"]):
            raise ValueError(f"Unsupported render mode: {render_mode}")
        source = Path(xml_path) if xml_path else DEFAULT_SOURCE
        source_xml = source.read_text(encoding="utf-8")
        tree = ET.fromstring(source_xml)
        if tree.find(".//freejoint") is not None:
            missing = set(JOINT_NAMES) - {j.get("name") for j in tree.findall(".//joint")}
            if missing:
                raise ValueError(f"Missing ROS joints: {sorted(missing)}")
            for mesh in tree.findall("asset/mesh"):
                mesh.set("file", str((source.resolve().parent / mesh.get("file")).resolve()))
            self.model_xml = ET.tostring(tree, encoding="unicode")
        else:
            self.model_xml = build_training_xml(source, torso_mass)
        # Keep custom physics in the XML snapshot as well as in memory.
        tree = ET.fromstring(self.model_xml)
        inertial = tree.find(".//body[@name='torso']/inertial")
        if inertial is None or "diaginertia" not in inertial.attrib:
            raise ValueError("Training scene requires a torso with explicit diagonal inertia")
        mass_scale = torso_mass / float(inertial.get("mass"))
        inertial.set("mass", str(torso_mass))
        inertial.set("diaginertia", " ".join(str(float(v) * mass_scale) for v in inertial.get("diaginertia").split()))
        for motor in tree.findall("actuator/motor"):
            motor.attrib.update(ctrllimited="true", ctrlrange=f"{-torque_limit} {torque_limit}")
        ET.indent(tree, space="  ")
        self.model_xml = ET.tostring(tree, encoding="unicode")
        self.model = mujoco.MjModel.from_xml_string(self.model_xml)
        self.data = mujoco.MjData(self.model)
        self.frame_skip = frame_skip
        self.dt = float(self.model.opt.timestep * frame_skip)
        self.metadata = {**type(self).metadata, "render_fps": round(1 / self.dt)}
        self.render_mode = render_mode
        self.max_episode_steps = max_episode_steps
        self.reset_noise_scale = reset_noise_scale
        self.target_speed = float(target_speed)
        self.kp, self.kd, self.torque_limit = kp, kd, torque_limit
        self.nu, self.nq, self.nv = self.model.nu, self.model.nq, self.model.nv
        if (self.nq, self.nv, self.nu) != (15, 14, 8):
            raise ValueError("Expected a floating base and eight actuated hinges")

        def ids(kind, names):
            result = np.array([mujoco.mj_name2id(self.model, kind, n) for n in names])
            if np.any(result < 0):
                raise ValueError(f"Model is missing required names from {names}")
            return result

        self.joint_ids = ids(mujoco.mjtObj.mjOBJ_JOINT, self.JOINT_NAMES)
        self.act_ids = ids(mujoco.mjtObj.mjOBJ_ACTUATOR, [n + "_m" for n in self.JOINT_NAMES])
        if not np.array_equal(self.model.actuator_trnid[self.act_ids, 0], self.joint_ids):
            raise ValueError("Actuator transmissions do not match the policy joint order")
        self.model.actuator_ctrlrange[self.act_ids] = [-torque_limit, torque_limit]
        self.jqpos_adr = self.model.jnt_qposadr[self.joint_ids]
        self.jdof_adr = self.model.jnt_dofadr[self.joint_ids]
        self.joint_ranges = self.model.jnt_range[self.joint_ids].copy()
        self.torso_id = int(ids(mujoco.mjtObj.mjOBJ_BODY, ["torso"])[0])
        root_id = int(ids(mujoco.mjtObj.mjOBJ_JOINT, ["root"])[0])
        self.root_qpos_adr = int(self.model.jnt_qposadr[root_id])
        self.foot_geom_ids = ids(mujoco.mjtObj.mjOBJ_GEOM, [f"{leg}_foot" for leg in LEGS])
        self.floor_id, self.body_geom_id = ids(mujoco.mjtObj.mjOBJ_GEOM, ["floor", "body_collision"])
        self.sensor_gyro = self.data.sensor("gyro")
        self.sensor_linvel = self.data.sensor("linvel")
        self.default_pose = np.asarray(DEFAULT_POSE, dtype=np.float32)
        self.action_scale = np.tile([0.6, 0.7], 4).astype(np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, (8,), dtype=np.float32)
        self.observation_space = spaces.Box(-np.inf, np.inf, (33,), dtype=np.float32)
        self.cmd = np.array([target_speed, 0, 0], dtype=np.float32)
        self.last_action = np.zeros(8, dtype=np.float32)
        self.prev_action = self.last_action.copy()
        self.foot_air_time = np.zeros(4)
        self.prev_foot_contact = np.zeros(4, dtype=bool)
        self.step_count = 0
        self._renderer = self._viewer = None
        self.data.qpos[self.jqpos_adr] = self.default_pose
        self.data.qpos[self.root_qpos_adr + 2] = 0
        mujoco.mj_forward(self.model, self.data)
        foot_bottom = self.data.geom_xpos[self.foot_geom_ids, 2] - self.model.geom_size[self.foot_geom_ids, 0]
        self.nominal_height = float(-np.min(foot_bottom) + 0.002)

    def _joint_qpos(self):
        return self.data.qpos[self.jqpos_adr].copy()

    def _joint_qvel(self):
        return self.data.qvel[self.jdof_adr].copy()

    def _projected_gravity(self):
        rotation = self.data.xmat[self.torso_id].reshape(3, 3)
        return rotation.T @ np.array([0.0, 0.0, -1.0])

    def _get_obs(self):
        return np.concatenate([
            self._joint_qpos() - self.default_pose, 0.05 * self._joint_qvel(),
            0.25 * self.sensor_gyro.data, self._projected_gravity(), self.cmd, self.last_action,
        ]).astype(np.float32)

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        mujoco.mj_resetData(self.model, self.data)
        noise = self.np_random.uniform(-self.reset_noise_scale, self.reset_noise_scale, 8)
        self.data.qpos[self.jqpos_adr] = np.clip(self.default_pose + noise,
                                               self.joint_ranges[:, 0], self.joint_ranges[:, 1])
        self.data.qpos[self.root_qpos_adr + 2] = self.nominal_height
        mujoco.mj_forward(self.model, self.data)
        bottom = self.data.geom_xpos[self.foot_geom_ids, 2] - self.model.geom_size[self.foot_geom_ids, 0]
        self.data.qpos[self.root_qpos_adr + 2] += 0.002 - float(np.min(bottom))
        mujoco.mj_forward(self.model, self.data)
        self.last_action.fill(0)
        self.prev_action.fill(0)
        self.foot_air_time.fill(0)
        self.prev_foot_contact = self._foot_contact()
        self.step_count = 0
        self.cmd = np.array([self.target_speed, 0, 0], dtype=np.float32)
        return self._get_obs(), {}

    def step(self, action):
        action = np.asarray(action, dtype=np.float32)
        if action.shape != (8,) or not np.all(np.isfinite(action)):
            raise ValueError("Action must contain eight finite joint commands")
        self.prev_action = self.last_action.copy()
        self.last_action = np.clip(action, -1, 1).copy()
        target = np.clip(self.default_pose + self.action_scale * self.last_action,
                         self.joint_ranges[:, 0], self.joint_ranges[:, 1])
        torque_squared = 0.0
        for _ in range(self.frame_skip):
            tau = np.clip(self.kp * (target - self._joint_qpos()) - self.kd * self._joint_qvel(),
                          -self.torque_limit, self.torque_limit)
            self.data.ctrl[self.act_ids] = tau
            torque_squared += float(tau @ tau)
            mujoco.mj_step(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        self.step_count += 1
        terminated = self._is_terminated()
        terms = self._reward_terms(torque_squared / self.frame_skip)
        terms["fall"] = -2.0 if terminated else 0.0
        reward = float(sum(terms.values()) * self.dt)
        truncated = self.step_count >= self.max_episode_steps
        info = {
            "cmd": self.cmd.copy(), "base_velocity": self.sensor_linvel.data.copy(),
            "base_height": float(self.data.xpos[self.torso_id, 2]),
            "foot_contacts": self._foot_contact(), "reward_terms": terms,
        }
        if self.render_mode == "human":
            self.render()
        return self._get_obs(), reward, bool(terminated), bool(truncated), info

    def _foot_contact(self):
        result = np.zeros(4, dtype=bool)
        for c in self.data.contact[:self.data.ncon]:
            if c.dist > 0:
                continue
            other = c.geom2 if c.geom1 == self.floor_id else c.geom1 if c.geom2 == self.floor_id else -1
            result |= self.foot_geom_ids == other
        return result

    def _reward_terms(self, mean_torque_squared):
        velocity, gyro = self.sensor_linvel.data, self.sensor_gyro.data
        gravity = self._projected_gravity()
        contact = self._foot_contact()
        self.foot_air_time += self.dt
        touchdown = contact & ~self.prev_foot_contact
        moving = float(abs(self.cmd[0]) > 0.02 and velocity[0] * np.sign(self.cmd[0]) > 0.03)
        air = float(np.sum(np.clip(self.foot_air_time - 0.08, 0, 0.20) * touchdown))
        self.foot_air_time[contact] = 0
        self.prev_foot_contact = contact
        slip = 0.0
        for gid in self.foot_geom_ids[contact]:
            foot_velocity = np.zeros(6)
            mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_GEOM,
                                    int(gid), foot_velocity, 0)
            slip += float(foot_velocity[3:5] @ foot_velocity[3:5])
        return {
            "tracking_linear": 2.0 * float(np.exp(-np.sum((velocity[:2] - self.cmd[:2])**2) / 0.02)),
            "tracking_yaw": 0.5 * float(np.exp(-(gyro[2] - self.cmd[2])**2 / 0.25)),
            "upright": 0.2 * float(-gravity[2]),
            "tilt": -0.5 * float(gravity[:2] @ gravity[:2]),
            "vertical_velocity": -2.0 * float(velocity[2]**2),
            "roll_pitch_rate": -0.05 * float(gyro[:2] @ gyro[:2]),
            "height": -10.0 * float((self.data.xpos[self.torso_id, 2] - self.nominal_height)**2),
            "torque": -0.1 * mean_torque_squared,
            "joint_velocity": -0.0002 * float(np.sum(self._joint_qvel()**2)),
            "action_rate": -0.03 * float(np.sum((self.last_action - self.prev_action)**2)),
            "pose": -0.05 * float(np.sum((self._joint_qpos() - self.default_pose)**2)),
            "foot_slip": -0.5 * slip,
            "touchdown": 0.5 * moving * air,
            "flight": -0.2 * float(not np.any(contact)),
        }

    def _is_terminated(self):
        if not np.all(np.isfinite(self.data.qpos)) or not np.all(np.isfinite(self.data.qvel)):
            return True
        height = self.data.xpos[self.torso_id, 2]
        if height < 0.4 * self.nominal_height or height > 2.0 * self.nominal_height:
            return True
        if self._projected_gravity()[2] > -0.55:
            return True
        return any(c.dist <= 0 and {int(c.geom1), int(c.geom2)} == {int(self.floor_id), int(self.body_geom_id)}
                   for c in self.data.contact[:self.data.ncon])

    def render(self):
        if self.render_mode == "rgb_array":
            if self._renderer is None:
                self._renderer = mujoco.Renderer(self.model, height=480, width=640)
            self._renderer.update_scene(self.data, camera="preview")
            return self._renderer.render()
        if self.render_mode == "human":
            if self._viewer is None:
                import mujoco.viewer as mj_viewer
                self._viewer = mj_viewer.launch_passive(self.model, self.data)
            if self._viewer.is_running():
                self._viewer.sync()

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
        if self._viewer is not None:
            self._viewer.close()
            self._viewer = None
