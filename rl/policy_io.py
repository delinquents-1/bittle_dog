"""Load the exact environment settings that belong to a saved policy."""
import json
from pathlib import Path

from bittle_env import BittleEnv


def policy_files(model_path):
    path = Path(model_path).resolve()
    if path.suffix != ".zip":
        path = Path(str(path) + ".zip")
    if not path.is_file():
        raise FileNotFoundError(path)
    for parent in (path.parent, path.parent.parent):
        config_path = parent / "config.json"
        if config_path.is_file():
            config = json.loads(config_path.read_text(encoding="utf-8"))
            if config.get("policy_version") != BittleEnv.POLICY_VERSION:
                raise ValueError("Policy observation/action version is incompatible; retrain it")
            scene = parent / "scene.xml"
            if not scene.is_file():
                raise FileNotFoundError(scene)
            return path, config, scene
    raise ValueError(
        "Missing run config.json. Legacy bittle_8dof_ppo/gait_test policies use a different "
        "model and action definition; train a new policy with rl/train.py."
    )


def load_policy_env(model_path, render_mode=None, reset_noise_scale=0.0):
    from stable_baselines3 import PPO
    path, config, scene = policy_files(model_path)
    kwargs = {**config["env"], "xml_path": scene, "reset_noise_scale": reset_noise_scale, "render_mode": render_mode}
    env = BittleEnv(**kwargs)
    try:
        policy = PPO.load(path, device="cpu")
        if policy.observation_space != env.observation_space or policy.action_space != env.action_space:
            raise ValueError("Policy spaces do not match the saved environment")
    except BaseException:
        env.close()
        raise
    return policy, env
