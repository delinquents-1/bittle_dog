# GitHub 仓库文件取舍

检查日期：2026-12-18。规则目标是保留可运行代码、模型依赖、设计成果及必要来源说明。
已新增根目录 `.gitignore`；它只影响 Git 收录范围，不删除本地文件。
本次没有暂存、提交或推送文件。

## 建议提交

| 文件/目录 | 理由 |
|---|---|
| `rl/bittle_env.py`、`build_training_model.py`、`train.py` | 环境、训练场景生成和 PPO 训练入口 |
| `rl/policy_io.py`、`view.py`、`visualize.py` | 策略加载、MuJoCo 回放及评估 |
| `rl/test_bittle_env.py`、`requirements.txt`、`README.md` | 验证、依赖和使用说明 |
| `rl/bittle_from_ros_no_head_tail.mjcf.xml` | 当前训练的源 MJCF，必须保留 |
| `rl/assets/` | 三个 ROS 转换模型引用的 87 个 STL、来源说明和原有许可 |
| 上游 README、LICENSE 与 `docs/THIRD_PARTY_ASSETS.md` | 记录模型来源及原有版权 |
| `SCH_Schematic1_2026-11-25.pdf` | 作者自绘 PCB 原理图，已明确纳入提交范围，约 234 KiB |
| 根目录 `README.md`、`.gitignore`、`docs/` | 项目入口与仓库维护说明 |

当前训练源模型使用其中 35 个 STL，合计约 12.41 MiB。
原来引用官方目录的路径已统一改为 `rl/assets/meshes/`。
现在可以整体忽略 `official_ros_model/`；必须提交提取后的 `rl/assets/`。

## 有参考价值，默认保留

| 文件/目录 | 用途和限制 |
|---|---|
| `rl/bittle_from_ros.urdf`、`bittle_from_ros.mjcf.xml` | 原始转换/完整模型，便于对照和重新裁剪；非当前训练入口 |
| `rl/bittle_8dof.xml` | 旧模型参考；目前有一项不兼容模型回归测试直接读取此文件，不能只删它而不调整测试 |
| `rl/view_ros_urdf.py` | 原始外观核对工具；现脚本依赖从 `rl/` 运行，不是 PPO 回放入口 |
| `NonCodeFiles-master/stl/Bittle & BittleX/` 中规则放行的七个 STL | 六个供旧 MJCF 使用，另一个 `Bittle_SideShoulder.stl` 供 FreeCAD 宏使用；不是当前 ROS 模型的依赖 |
| `freecad/bittle_mg90s_quick_assembly.FCMacro` | 机械改装/装配参考；有绝对路径及仓库外的 SG90 模型依赖，尚不能在新电脑直接完整复现 |
| `bittle_servo_geometry.png`、`bittle_servo_section.png`、`model_topviews.png`、`rl/model_preview.png` | 几何分析与模型展示参考，可在文档中引用 |
| 根目录 `Pi_StandOffRegular.3mf` | 支架工程/打印参考，约 7.15 MiB；与下载目录同名文件内容不同，暂不视为可删除重复项 |

这些参考文件不是“完全没用”。如果未来只发布仿真最小仓库，可再统一移出旧模型及它的依赖，
同时修改对应测试和文档；当前先保留以免破坏参考工作。

## 默认不提交，但应保留重要训练成果的备份

| 路径 | 原因 |
|---|---|
| `.codegraph/`、`.vscode/` | 本地索引和编辑器配置，可重新生成 |
| `**/__pycache__/`、`*.pyc`、测试/类型检查缓存 | 自动生成 |
| `rl/runs/` | 训练日志、完整检查点及本机场景快照，适合本地归档；不宜每次训练都写入 Git |
| `rl/visualization/` | 可重新导出的 PNG 序列、HTML 动画和评估数据 |
| `rl/legacy_backup/` | 改动前脚本备份；正式版本由 Git 历史管理 |
| `rl/bittle_8dof_ppo.zip`、`rl/gait_test*.zip` | 旧环境策略，与当前动作定义不兼容 |
| `rl/bittle_training.xml` | 生成的训练场景，可用脚本重新构建 |
| `freecad/1.FCMacro` | 实际大小为 0 字节，没有脚本内容 |
| `NonCodeFiles-master/gif/`、`img/`、Nybble 模型及未引用的配件 | 下载资源库的演示媒体/其他机器人资源；当前训练、模型及宏没有引用 |
| `official_ros_model/`、`official_ros_model.git-backup/` | 官方下载目录及移动失败可能产生的部分 Git 备份；已提取必需网格和许可，不上传 |

`NonCodeFiles-master/` 整体约 347.78 MiB，没有必要全部进入本项目。
现在只放行本项目引用的七个 STL 和来源 README。
官方下载目录中的上游 Git 元数据不属于本项目资源，也无需继续移动或删除。

## 预训练策略如何分享

可以把一次验证通过的策略作为 GitHub Release 附件，或者单独整理到 `pretrained/`。
模型本身约 0.52 MiB，无需仅因文件大小引入 Git LFS。
**不要只发 zip**，当前加载器还要求匹配的 `config.json` 和 `scene.xml`。

当前 `scene.xml` 使用 `D:/Bittle_robot/...` 等绝对 mesh 路径，直接分享现有训练目录，
换电脑后会加载失败。发布前应把路径改为基于场景目录的相对路径，并验证完整加载；
不能随意替换成新生成的不同物理参数场景。
本次未自动复制策略或改写已有训练结果。`rl/runs/` 仍保留在本地。

## 首次上传

当前顶层仓库已关联 `https://github.com/delinquents-1/bittle_dog.git`。
下载的官方目录及其 Git 备份已整体忽略，不需要再执行 `Move-Item`，也不需要管理员权限移动该目录。

在项目根目录逐行执行：

```powershell
Set-Location D:\Bittle_robot
git add .
git diff --cached --stat
```

清单中应有 `rl/assets/meshes/` 下的 STL、原理图 PDF 和训练代码；
不应有 `official_ros_model/`、Git 备份目录、训练日志或动画帧。确认后执行：

```powershell
git commit -m "Add Bittle simulation training and PCB schematic"
git push -u origin main
```

如果之前已把 `official_ros_model` 暂存为仓库引用，`.gitignore` 不会自动取消已暂存项，
应先检查 `git ls-files --stage official_ros_model`；当前检查时顶层暂存区为空。

PCB PDF 和根目录机械参考文件没有被忽略。模型网格为复制提取，原始资源仍保留在本地。
