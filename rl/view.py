"""Preview the standing robot or play a policy with its saved environment."""
import argparse
import time

import mujoco.viewer
import numpy as np

from bittle_env import BittleEnv
from policy_io import load_policy_env


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", nargs="?", help="Path to a new run's policy.zip")
    args = parser.parse_args()
    if args.model:
        policy, env = load_policy_env(args.model)
    else:
        policy, env = None, BittleEnv(reset_noise_scale=0)
    try:
        obs, _ = env.reset(seed=42)
        with mujoco.viewer.launch_passive(env.model, env.data) as viewer:
            viewer.cam.distance = 0.45
            viewer.cam.azimuth = 135
            viewer.cam.elevation = -20
            while viewer.is_running():
                start = time.perf_counter()
                action = policy.predict(obs, deterministic=True)[0] if policy else np.zeros(8)
                obs, _, terminated, truncated, _ = env.step(action)
                viewer.cam.lookat[:] = env.data.xpos[env.torso_id]
                viewer.sync()
                if terminated or truncated:
                    obs, _ = env.reset()
                time.sleep(max(0, env.dt - (time.perf_counter() - start)))
    finally:
        env.close()


if __name__ == "__main__":
    main()
