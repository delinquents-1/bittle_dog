# Bittle：MuJoCo 平地直行训练

本阶段目标：在平地保持机身稳定并跟踪 **0.15 m/s 的机体前向速度**。
使用 `bittle_from_ros_no_head_tail.mjcf.xml` 的几何、关节变换和腿部惯量；训练算法为 Stable-Baselines3 PPO。

## 快速开始

建议使用 Python 3.11，在项目根目录执行。可先创建独立 Conda 环境：

```powershell
conda create -n bittle-rl python=3.11
conda activate bittle-rl
python -m pip install -r rl/requirements.txt
python rl/view.py
```

如果使用之前已安装依赖的本机环境，可直接执行：

```powershell
conda activate robo_selfrise
python rl/view.py
```

不加载策略时，零动作保持默认站姿。项目路径和 Conda 环境名可以自行选择。
源模型通过相对路径引用 `assets/meshes/`，新建训练环境不依赖官方下载目录。

已验证版本：Python 3.11、MuJoCo 3.17.0、Gymnasium 1.4.0、SB3 2.9.2、CPU PyTorch 2.15.0。

先做一次短程训练，确认本机流程正常：

```powershell
python rl/train.py --total-timesteps 4096 --num-envs 2 --n-steps 256 --batch-size 128 --eval-freq 2048 --save-freq 2048 --eval-episodes 2
```

开始正式训练：

```powershell
python rl/train.py --total-timesteps 1000000 --num-envs 4 --subproc
```

`--subproc` 在独立 CPU 进程运行各环境；不加时在同一进程轮流步进，启动开销较小。
Windows 已通过多进程运行验证。小型 PPO 网络默认用 CPU，PyTorch 线程数默认为 1。
一百万步是起始预算，不保证在该步数内得到合格步态。

脚本打印本次输出目录，例如 `rl/runs/flat_.../`。以下命令中的 `你的运行目录` 要替换为实际目录：

```powershell
python rl/view.py rl/runs/你的运行目录/policy.zip
python rl/visualize.py rl/runs/你的运行目录/best/best_model.zip --episodes 5
```

`visualize.py` 输出第一回合的 PNG 动画及 `result.html`，同时输出所有回合的
`metrics.json`、`trajectory.csv`。不需要画面时：

```powershell
python rl/visualize.py rl/runs/你的运行目录/policy.zip --episodes 5 --no-render
```

评估默认每回合加入 ±0.02 rad 的初始关节扰动，并记录种子；使用
`--reset-noise-scale 0` 可查看完全一致的初始状态。策略预测始终为确定性预测。
`--steps` 可设置评估截断长度，默认采用训练的回合时限。

继续训练（新建输出目录，读取原模型的环境及 PPO 参数）：

```powershell
python rl/train.py --resume rl/runs/你的运行目录/policy.zip --total-timesteps 1000000 --num-envs 4 --subproc
```

也可以从 `checkpoints/ppo_50000_steps.zip` 恢复。恢复时 `--total-timesteps` 表示**额外步数**，
PPO 的 `n_steps`、batch size 等超参数沿用存档；随机数生成器和回合状态不会逐位续接。
策略和价值网络、优化器状态会恢复。按 Ctrl+C 会保存当前 `policy.zip` 并关闭环境。

## 代码与模型

原始 ROS MJCF 的底座固定在世界坐标，没有地面、IMU、足部定义和关节限位。
训练入口会从该模型构建完整仿真场景；`bittle_8dof.xml` 是旧模型参考，不用于当前训练。

- `build_training_model.py`：保留原始文件，在内存中生成浮动机身、地面、IMU、足端球形碰撞、腿部胶囊碰撞和机身碰撞盒。
- `bittle_env.py`：映射真实关节名称，按执行器 ID 写入力矩；采用站姿偏移动作、子步 PD、限位/力矩裁剪和 50 Hz 控制。
- 速度奖励使用局部 `velocimeter`。原来的 `framelinvel` 默认返回世界坐标速度，不能直接当作机体速度。
- 持续离地奖励改为有实际前进时才发放、且有上限的落脚奖励；加入脚滑、姿态、动作变化和控制力矩惩罚。
- `train.py`：可配置训练规模/物理参数、种子、并行环境；定期保存和评估，导出分项奖励及速度日志。
- `policy_io.py`、`view.py`、`visualize.py`：使用每次训练保存的模型场景和配置进行回放与评估。

仓库保留完整 ROS MJCF、URDF 和旧八自由度 MJCF，便于模型对照。
当前 ROS 转换模型的 STL 位于 [assets/meshes](assets/meshes/)，来源及许可见 [assets/README.md](assets/README.md)。
旧环境的策略动作含义不同，不能用于当前环境或直接续训。
加载器会拒绝缺少训练配置的旧策略；仓库不附带训练策略、脚本备份或运行日志。

## 控制与观测

动作顺序固定为 FL 髋/膝、FR 髋/膝、RL 髋/膝、RR 髋/膝。

| 腿 | ROS 关节名（髋 / 膝） | 默认站姿 rad（髋 / 膝） |
|---|---|---|
| FL | `shlfs_joint` / `shlft_joint` | -1.0 / 2.0 |
| FR | `shrfs_joint` / `shrft_joint` | -1.0 / 2.0 |
| RL | `shlrs_joint` / `shlrt_joint` | 1.0 / 2.0 |
| RR | `shrrs_joint` / `shrrt_joint` | 1.0 / 2.0 |

后髋轴是 -Y，前髋轴是 +Y，因此站姿符号不同。
`目标关节角 = 默认站姿 + 动作 × [0.6, 0.7]`，随后按关节范围裁剪。
零动作即站立。物理步长 2 ms，每动作 10 个物理步，控制周期 20 ms。

33 维观测依次为：8 维关节角相对站姿偏移、8 维关节速度 ×0.05、3 维机体角速度 ×0.25、
3 维机体重力方向、3 维速度指令、8 维上一动作。机身线速度只用于计算奖励。
角度单位是 rad，线速度 m/s，角速度 rad/s。奖励分项按每秒定义，总奖励乘控制周期。
默认回合最长 500 步（10 秒）；跌倒/机身触地为 `terminated`，到时为 `truncated`。

## 训练输出与判断标准

每次运行生成独立目录，不覆盖旧结果：

```text
config.json           环境参数、策略接口版本、关节顺序、命令行参数
scene.xml             本次训练实际使用的模型场景
policy.zip            最后保存的策略
checkpoints/          定期检查点（默认每 50,000 个总环境步）
best/best_model.zip   评估奖励最高的策略（第一次评估后才存在）
eval/evaluations.npz  评估奖励与回合长度
progress.csv          PPO 指标、分项奖励、实际前进速度、机身高度
train_*.monitor.csv   各环境的回合奖励及长度
```

可选 `--tensorboard` 写 TensorBoard 日志，需要额外安装 `tensorboard`。
源 MJCF 的 mesh 路径相对 `rl/`；生成并保存的 `scene.xml` 使用绝对 mesh 路径。
迁移训练成果到其他电脑时，需修正快照中的路径并保留原物理参数。
回放时保留 zip、`config.json` 和 `scene.xml` 的相对目录关系。

不要只看回合奖励变大或能站满 10 秒。应检查：

1. `mean_world_vx` 逐渐接近 0.15 m/s，`tracking_rmse` 下降。
2. 10 秒内有持续正向位移，侧移 `y_m` 小。
3. 多个初始扰动下较少出现 `terminated=true`。
4. 动画中脚在正常迈步，机身不靠滑动、蹦跳或翻滚前进。

## 当前物理假设

以下是训练起点，未经过实机辨识，可通过命令行修改增益、质量和力矩：

- 固定在机身的部分质量估计为 0.22 kg，保留原模型腿部质量后总重约 0.316 kg。
- `kp=1.2`、`kd=0.04`、单关节力矩上限 0.35 N·m。
- 前髋范围 [-1.8, -0.2]、后髋 [0.2, 1.8]、膝 [0.3, 2.8] rad，需对照实际机械限位确认。
- 碰撞仅与地面发生；当前阶段没有自碰撞、地形变化、外部推力或系统性域随机化。
- 关节角度/速度在仿真中可直接读取。实机舵机是否提供这些反馈需另行确认；IMU 重力估计也不能直接等同于动态加速度计读数。

例如 `--torso-mass 0.20 --torque-limit 0.30 --kp 1.0 --kd 0.04` 可创建不同物理参数的全新实验。
恢复训练时不允许更改这些参数，以保持策略含义一致。

## 验证

```powershell
python -m unittest discover -s rl -p 'test_*.py' -v
```

九项检查覆盖 Gymnasium API、种子复现、10 秒站立、执行器映射、机体系速度、落脚奖励、
跌倒/时限区别、随机动作稳定性、不兼容输入以及自定义物理参数的场景保存/恢复。
本机还执行了短程 PPO 训练、检查点保存/恢复、多进程训练和离屏渲染。
训练结果仅存放在各自运行生成的 `rl/runs/` 中，不随 Git 仓库发布。
