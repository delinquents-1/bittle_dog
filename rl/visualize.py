"""Evaluate a saved policy; export metrics, trajectories and an HTML animation."""
import argparse
import csv
from datetime import datetime, timedelta, timezone
import html
import json
from pathlib import Path
import struct
import zlib

import numpy as np

from policy_io import load_policy_env


def save_png(array, path):
    height, width = array.shape[:2]

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xffffffff)

    raw = b"".join(b"\x00" + row[:, :3].tobytes() for row in array)
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
                     + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))


def write_html(output, frames, frame_ms, metrics):
    rows = "".join("<tr>" + "".join(f"<td>{html.escape(str(v))}</td>" for v in row.values()) + "</tr>" for row in metrics)
    headings = "".join(f"<th>{html.escape(k)}</th>" for k in metrics[0])
    page = '''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<title>Bittle 平地直行评估</title><style>
body{font:16px system-ui;max-width:1100px;margin:30px auto;background:#18202b;color:#eee;padding:20px}
img{width:640px;max-width:100%}table{border-collapse:collapse;font-size:13px}td,th{border:1px solid #586275;padding:8px}
button{padding:8px 20px;margin:10px}p{color:#bec8d6}
</style><h1>Bittle 平地直行评估</h1><p>动画为第一回合；所有回合的数据见下表、metrics.json 和 trajectory.csv。</p>
<img id="frame"><br><button id="play">暂停 / 播放</button><span id="time"></span>
<table><thead><tr>__HEADINGS__</tr></thead><tbody>__ROWS__</tbody></table>
<p>terminated 表示跌倒等失败条件；truncated 表示到达回合时限。</p>
<script>const frames=__FRAMES__, ms=__MS__;let i=0,playing=true;
const img=document.getElementById('frame'),label=document.getElementById('time');
document.getElementById('play').onclick=()=>playing=!playing;
function draw(){img.src=frames[i];label.textContent=`${(i*ms/1000).toFixed(2)} s`;}
draw();setInterval(()=>{if(playing){i=(i+1)%frames.length;draw();}},ms);
</script></html>'''
    page = page.replace("__HEADINGS__", headings).replace("__ROWS__", rows)
    page = page.replace("__FRAMES__", json.dumps(frames)).replace("__MS__", str(frame_ms))
    (output / "result.html").write_text(page, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", help="New training run's policy.zip or best/best_model.zip")
    parser.add_argument("--episodes", type=int, default=5)
    parser.add_argument("--steps", type=int, default=None, help="Defaults to the saved episode limit")
    parser.add_argument("--seed", type=int, default=1000)
    parser.add_argument("--reset-noise-scale", type=float, default=0.02)
    parser.add_argument("--frame-every", type=int, default=4)
    parser.add_argument("--no-render", action="store_true")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if args.episodes < 1 or args.frame_every < 1 or (args.steps is not None and args.steps < 1):
        parser.error("episodes, steps and frame-every must be positive")
    policy, env = load_policy_env(args.model, render_mode=None if args.no_render else "rgb_array",
                                  reset_noise_scale=args.reset_noise_scale)
    try:
        stamp = datetime.now(timezone(timedelta(hours=8))).strftime("%Y%m%d_%H%M%S_%f")
        output = (args.out or Path(__file__).parent / "visualization" / stamp).resolve()
        if output.exists() and any(output.iterdir()):
            raise FileExistsError(f"Use a new or empty output directory: {output}")
        output.mkdir(parents=True, exist_ok=True)
        metrics, trajectories, frames = [], [], []
        dt = env.dt
        steps = args.steps or env.max_episode_steps
        for episode in range(args.episodes):
            obs, _ = env.reset(seed=args.seed + episode)
            start = env.data.xpos[env.torso_id].copy()
            total_reward, velocity_error = 0.0, []
            for step in range(steps):
                # Capture at t=0, dt*frame_every, ... (no timestamp offset).
                if episode == 0 and not args.no_render and step % args.frame_every == 0:
                    filename = f"frame_{len(frames):04d}.png"
                    save_png(env.render(), output / filename)
                    frames.append(filename)
                action, _ = policy.predict(obs, deterministic=True)
                obs, reward, terminated, truncated, info = env.step(action)
                position = env.data.xpos[env.torso_id].copy()
                total_reward += reward
                velocity_error.append(float((info["base_velocity"][0] - env.cmd[0])**2))
                trajectories.append([episode, (step + 1)*dt, *position, *info["base_velocity"], reward])
                if terminated or truncated:
                    break
            duration = (step + 1) * dt
            displacement = position - start
            metrics.append(dict(episode=episode, seed=args.seed + episode, duration_s=round(duration, 3),
                                x_m=round(float(displacement[0]), 4), y_m=round(float(displacement[1]), 4),
                                mean_world_vx=round(float(displacement[0] / duration), 4),
                                target_vx=float(env.cmd[0]), tracking_rmse=round(float(np.sqrt(np.mean(velocity_error))), 4),
                                episode_reward=round(total_reward, 4), terminated=terminated,
                                truncated=truncated, evaluation_limit=(not terminated and not truncated)))
            print(json.dumps(metrics[-1], ensure_ascii=False))
        (output / "metrics.json").write_text(json.dumps(metrics, indent=2), encoding="utf-8")
        with (output / "trajectory.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(["episode", "time_s", "x", "y", "z", "local_vx", "local_vy", "local_vz", "reward"])
            writer.writerows(trajectories)
        if frames:
            write_html(output, frames, dt * args.frame_every * 1000, metrics)
        print(f"Evaluation output: {output}")
    finally:
        env.close()


if __name__ == "__main__":
    main()
