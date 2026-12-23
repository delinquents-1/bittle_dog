# 目录结构与仓库维护

当前仓库保留 MuJoCo 训练与评估代码、仿真模型及其依赖、自绘 PCB 原理图和少量参考资料。
文件范围由根目录 `.gitignore` 管理；忽略规则不会删除本地文件，也不会自动移除已提交的文件。

## 核心文件

| 路径 | 用途 |
|---|---|
| `rl/bittle_env.py` | Gymnasium 环境、观测、控制与奖励 |
| `rl/build_training_model.py` | 从 ROS 转换模型生成训练场景 |
| `rl/train.py` | PPO 训练、检查点、评估及续训 |
| `rl/policy_io.py`、`rl/view.py`、`rl/visualize.py` | 策略加载、MuJoCo 回放与离屏评估 |
| `rl/test_bittle_env.py`、`rl/requirements.txt`、`rl/README.md` | 测试、依赖和训练说明 |
| `rl/bittle_from_ros_no_head_tail.mjcf.xml` | 当前训练的源模型 |
| `rl/assets/` | 87 个 STL、资源来源说明与原有许可 |
| `firmware/` | ESP32 单路/八路独立舵机调试、IMU、OLED/电池监测、WiFi AP 网页与姿态控制、离线测试 |
| `desktop/` | 八路独立串口调试上位机、协议测试、校准点导出与使用说明 |
| `SCH_Schematic1_2026-11-25.pdf` | 作者自绘 PCB 原理图 |
| `README.md`、`docs/`、`.gitignore` | 项目说明、来源与收录规则 |

当前训练源模型使用 `rl/assets/meshes/` 中的 35 个 STL，合计约 12.41 MiB。
完整 MJCF 和 URDF 参考模型使用其余网格，全部 87 个 STL 合计约 37.08 MiB。
克隆项目后保持 `rl/` 与其 `assets/` 的相对结构，即可加载当前模型；无需下载整个官方 ROS 仓库。

## 仍保留的参考文件

| 路径 | 用途 |
|---|---|
| `rl/bittle_from_ros.urdf`、`rl/bittle_from_ros.mjcf.xml` | ROS 转换及完整模型参考 |
| `rl/bittle_8dof.xml` | 旧模型；不兼容模型的回归测试仍读取此文件 |
| `rl/view_ros_urdf.py` | 原始外观核对工具，从 `rl/` 目录运行；不用于策略回放 |
| `rl/model_preview.png` | 模型预览图 |
| `Pi_StandOffRegular.3mf` | 支架打印参考，不是训练依赖 |
| `NonCodeFiles-master/stl/` | 旧八自由度模型使用的打印网格和上游来源说明 |

`NonCodeFiles-master/stl/Bittle & BittleX/` 当前收录七个 STL，其中六个被旧 MJCF 引用。
`Bittle_SideShoulder.stl` 是额外保留的肩部打印参考，当前训练和测试均不使用。
FreeCAD 装配实验和三张根目录几何分析图已从仓库移除，不属于当前使用流程。

## 本地生成与忽略目录

| 路径 | 处理方式 |
|---|---|
| `rl/runs/` | 训练日志、策略和检查点，默认仅本地保存；重要实验需另行备份 |
| `rl/visualization/` | 评估 PNG、HTML、轨迹和指标，可重新生成 |
| `rl/legacy_backup/`、旧策略 zip | 历史实验文件，不上传 |
| `rl/bittle_training.xml` | 可重新生成的场景，不上传 |
| `__pycache__/` 等缓存 | 自动生成，不上传 |
| `.codegraph/`、`.vscode/` | 本地工具目录，不上传 |
| `official_ros_model/` 及 Git 备份目录 | 必需 STL 和许可已提取到 `rl/assets/`，下载目录不上传 |
| `freecad/` | 已弃用的装配实验目录，整体忽略 |
| 官方打印资源库中未放行的模型与媒体 | 不属于当前发布范围 |

以前保存的训练场景可能仍引用本地官方目录的绝对路径。在确认快照路径之前，
不要仅因为目录已被 Git 忽略就删除本地原始资源；新建训练环境使用的是 `rl/assets/`。

## 分享预训练策略

仓库默认不附带策略。可以把验证通过的训练成果整理为 GitHub Release 附件，
或单独放置到 `pretrained/`。加载器需要匹配的 `policy.zip`（或 `best/best_model.zip`）、
`config.json` 和 `scene.xml`，不能只提供 zip。

保存的 `scene.xml` 中可能包含本机绝对路径。分享前需将其改为相对于场景文件的资源路径，
或针对目标电脑修正路径，并验证策略加载；应保留原场景的质量、控制与碰撞参数。
源模型中的相对资源路径不会自动改写历史训练快照。

## 提交整理后的改动

在项目根目录逐行执行：

```powershell
git status --short
git add .
git --no-pager diff --cached --stat
```

确认包含本次文档修改及预期删除记录，没有训练结果或官方下载目录后再提交：

```powershell
git commit -m "Update documentation for repository cleanup"
git push origin main
```

Git 会记录已跟踪文件的删除；单纯新增忽略规则不会取消跟踪。
不需要移动官方目录中的 `.git`。第三方资源的许可及来源见 [THIRD_PARTY_ASSETS.md](THIRD_PARTY_ASSETS.md)。
