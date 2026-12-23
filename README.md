# Bittle 机器狗复刻与 MuJoCo 强化学习

项目包含 Bittle 机器狗的 MuJoCo 模型、PPO 平地直行训练代码和自绘 PCB 原理图。

- [训练、回放和评估说明](rl/README.md)
- [ESP32、SG90S 与 IMU 首次调试](firmware/README.md)
- [OLED 电池电压与三轴数据](firmware/OLED.md)
- [开机站立、WiFi 热点与手机网页复位](firmware/WEB_CONTROL.md)
- [串口调试上位机：八路独立滑块与同时保持](desktop/README.md)
- [PCB 原理图：SCH_Schematic1_2026-11-25.pdf](SCH_Schematic1_2026-11-25.pdf)
- [目录结构与仓库维护说明](docs/REPOSITORY_CONTENTS.md)
- [第三方模型来源](docs/THIRD_PARTY_ASSETS.md)

## 仿真训练

建议使用 Python 3.11，在项目根目录执行：

```powershell
python -m pip install -r rl/requirements.txt
python rl/view.py
python rl/train.py --total-timesteps 1000000 --num-envs 4 --subproc
```

当前训练从 `rl/bittle_from_ros_no_head_tail.mjcf.xml` 生成带浮动机身、地面和传感器的场景。
该模型依赖仓库内的 `rl/assets/meshes/`，必需 STL 及其许可已从官方资源中单独提取。
下载的 `official_ros_model/` 目录不上传，也不需要移动其中的 `.git`。

训练结果输出到本地 `rl/runs/`，默认不进入 Git。回放自己的训练结果：

```powershell
python rl/view.py rl/runs/你的运行目录/best/best_model.zip
```

仓库默认不携带预训练策略；查看模型站姿可直接运行 `python rl/view.py`。
发布预训练模型时，应同时提供策略、配置与可迁移的场景，详见仓库文件说明。

## 目录结构

```text
rl/                         仿真模型、训练、回放、评估及测试
  assets/                   官方模型提取的 STL、来源与许可
firmware/                   ESP32 调试固件、IMU、OLED 与电池监测
desktop/                    串口调试上位机、滑块控制与校准点导出
docs/                       仓库维护与第三方资源说明
NonCodeFiles-master/stl/     旧模型使用的打印资源及来源说明
SCH_Schematic1_2026-11-25.pdf 自绘 PCB 原理图
Pi_StandOffRegular.3mf       支架打印参考
```

训练模型预览见 [model_preview.png](rl/model_preview.png)。

## 硬件资料

`SCH_Schematic1_2026-11-25.pdf` 是本项目作者绘制的 PCB 原理图。
PDF 用于查阅；当前项目根目录尚未包含可编辑的 PCB/原理图工程及生产文件。

保留的 [Pi_StandOffRegular.3mf](Pi_StandOffRegular.3mf) 是支架打印参考，不是强化学习运行依赖。

第三方模型保留原有版权与许可说明；本项目的修改不改变其原有许可。
