"""Train flat-ground Bittle walking. Run from any directory: python rl/train.py."""
import argparse
from datetime import datetime, timedelta, timezone
import json
from pathlib import Path

import mujoco
import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback, EvalCallback
from stable_baselines3.common.env_checker import check_env
from stable_baselines3.common.logger import configure
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv

from bittle_env import BittleEnv
from policy_io import policy_files

HERE = Path(__file__).resolve().parent


class TrainingMetrics(BaseCallback):
    """Expose reward components and measured velocity in progress.csv."""
    def _on_rollout_start(self):
        self.values = {}

    def _on_step(self):
        for info in self.locals["infos"]:
            for name, value in info.get("reward_terms", {}).items():
                self.values.setdefault("reward/" + name, []).append(value)
            if "base_velocity" in info:
                self.values.setdefault("robot/forward_velocity", []).append(info["base_velocity"][0])
                self.values.setdefault("robot/height", []).append(info["base_height"])
        return True

    def _on_rollout_end(self):
        for name, values in self.values.items():
            self.logger.record(name, float(np.mean(values)))


def make_env(kwargs, seed, monitor_path=None):
    def factory():
        env = BittleEnv(**kwargs)
        env.reset(seed=seed)
        return Monitor(env, filename=str(monitor_path) if monitor_path else None)
    return factory


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--total-timesteps", type=int, default=1_000_000,
                        help="Additional timesteps when resuming")
    parser.add_argument("--num-envs", type=int, default=4)
    parser.add_argument("--subproc", action="store_true", help="Use separate CPU worker processes")
    parser.add_argument("--n-steps", type=int, default=1024)
    parser.add_argument("--batch-size", type=int, default=256)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--threads", type=int, default=1)
    parser.add_argument("--target-speed", type=float, default=None)
    parser.add_argument("--xml", type=Path, default=None, help="Original ROS MJCF or saved training scene")
    parser.add_argument("--torso-mass", type=float, default=None)
    parser.add_argument("--torque-limit", type=float, default=None)
    parser.add_argument("--kp", type=float, default=None)
    parser.add_argument("--kd", type=float, default=None)
    parser.add_argument("--max-episode-steps", type=int, default=None)
    parser.add_argument("--run-dir", type=Path)
    parser.add_argument("--resume", type=Path)
    parser.add_argument("--save-freq", type=int, default=50_000)
    parser.add_argument("--eval-freq", type=int, default=50_000)
    parser.add_argument("--eval-episodes", type=int, default=5)
    parser.add_argument("--tensorboard", action="store_true", help="Requires tensorboard package")
    args = parser.parse_args()
    for name in ("total_timesteps", "num_envs", "n_steps", "batch_size", "threads", "save_freq", "eval_freq", "eval_episodes"):
        if getattr(args, name) < 1:
            parser.error(f"--{name.replace('_', '-')} must be positive")
    if not args.resume and (args.n_steps * args.num_envs < 2 or args.batch_size < 2
                            or args.n_steps * args.num_envs % args.batch_size):
        parser.error("n_steps * num_envs must be >= 2 and divisible by batch_size (>= 2)")
    if args.resume and args.xml is not None:
        parser.error("--resume uses the saved scene; omit --xml")
    return args


def main():
    args = parse_args()
    torch.set_num_threads(args.threads)
    env_kwargs = dict(frame_skip=10, target_speed=0.15, max_episode_steps=500,
                      reset_noise_scale=0.02, kp=1.2, kd=0.04, torque_limit=0.35, torso_mass=0.22)
    resume_path = None
    if args.resume:
        resume_path, config, source = policy_files(args.resume)
        env_kwargs = config["env"].copy()
    else:
        source = args.xml
    for name in ("target_speed", "torso_mass", "torque_limit", "kp", "kd", "max_episode_steps"):
        value = getattr(args, name)
        if value is not None:
            if args.resume and value != env_kwargs[name]:
                raise ValueError(f"Cannot change {name} while resuming; use a fresh training run")
            env_kwargs[name] = value
    # Validate the exact model before creating files or launching workers.
    probe = BittleEnv(xml_path=source, **env_kwargs)
    try:
        check_env(probe, warn=True, skip_render_check=True)
        scene_xml = probe.model_xml
        print(f"Model: nq={probe.nq}, nv={probe.nv}, nu={probe.nu}, "
              f"mass={probe.model.body_mass.sum():.3f} kg, control={1/probe.dt:.0f} Hz")
    finally:
        probe.close()
    stamp = datetime.now(timezone(timedelta(hours=8))).strftime("%Y%m%d_%H%M%S_%f")
    run_dir = (args.run_dir or HERE / "runs" / f"flat_{stamp}").resolve()
    if run_dir.exists() and any(run_dir.iterdir()):
        raise FileExistsError(f"Use a new or empty run directory: {run_dir}")
    run_dir.mkdir(parents=True, exist_ok=True)
    scene = run_dir / "scene.xml"
    scene.write_text(scene_xml, encoding="utf-8")
    config = dict(policy_version=BittleEnv.POLICY_VERSION, env=env_kwargs,
                  joint_names=list(BittleEnv.JOINT_NAMES), args=vars(args),
                  versions=dict(mujoco=mujoco.__version__, torch=torch.__version__))
    (run_dir / "config.json").write_text(json.dumps(config, indent=2, default=str), encoding="utf-8")
    kwargs = {**env_kwargs, "xml_path": scene}
    vec_class = SubprocVecEnv if args.subproc else DummyVecEnv
    env = eval_env = None
    try:
        env = vec_class([make_env(kwargs, args.seed + i, run_dir / f"train_{i}") for i in range(args.num_envs)])
        env.seed(args.seed)
        eval_env = vec_class([make_env(kwargs, args.seed + 1000)])
        eval_env.seed(args.seed + 1000)
        if resume_path:
            model = PPO.load(resume_path, env=env, device="cpu")
        else:
            model = PPO("MlpPolicy", env, n_steps=args.n_steps, batch_size=args.batch_size,
                        n_epochs=10, gamma=0.99, gae_lambda=0.95, learning_rate=3e-4,
                        clip_range=0.2, ent_coef=0.005, vf_coef=0.5, max_grad_norm=0.5,
                        policy_kwargs=dict(net_arch=dict(pi=[128, 128], vf=[128, 128]), log_std_init=-0.7),
                        seed=args.seed, verbose=1, device="cpu")
        formats = ["stdout", "csv"] + (["tensorboard"] if args.tensorboard else [])
        model.set_logger(configure(str(run_dir), formats))
        callbacks = [
            TrainingMetrics(),
            CheckpointCallback(save_freq=max(args.save_freq // args.num_envs, 1),
                               save_path=str(run_dir / "checkpoints"), name_prefix="ppo"),
            EvalCallback(eval_env, best_model_save_path=str(run_dir / "best"),
                         log_path=str(run_dir / "eval"), eval_freq=max(args.eval_freq // args.num_envs, 1),
                         n_eval_episodes=args.eval_episodes, deterministic=True),
        ]
        print(f"Training output: {run_dir}\nCtrl+C saves the current policy.")
        try:
            model.learn(total_timesteps=args.total_timesteps, callback=callbacks,
                        reset_num_timesteps=not bool(resume_path))
        except KeyboardInterrupt:
            print("Interrupted; saving current policy.")
        finally:
            model.save(run_dir / "policy.zip")
            print(f"Saved: {run_dir / 'policy.zip'}")
    finally:
        if env is not None:
            env.close()
        if eval_env is not None:
            eval_env.close()


if __name__ == "__main__":
    main()
