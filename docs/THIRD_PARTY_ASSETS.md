# 第三方模型来源

## ROS Bittle 模型

- 上游：[PetoiCamp/ros_opencat](https://github.com/PetoiCamp/ros_opencat)
- 仓库实际发布资源：`rl/assets/meshes/`
- 提取资源时记录的上游提交：`85962928970ee47f38d53cad56f8e304863a87f5`
- 主要资源：`petoi_ROS_model_docs/bittle_ros/bittle_description/`
- 随资源保存的许可：[LICENSE.ros_opencat](../rl/assets/LICENSE.ros_opencat)、[LICENSE.bittle_description](../rl/assets/LICENSE.bittle_description)。
  两者均为本地已有的 MIT 许可文本，保留各自的版权声明。

`rl/bittle_from_ros.urdf`、`rl/bittle_from_ros.mjcf.xml` 及
`rl/bittle_from_ros_no_head_tail.mjcf.xml` 是本项目中保留的转换/裁剪模型。
原始模型的几何、关节及资源来源仍属于上游。

当前无头尾 MJCF 的 35 个 mesh 资源合计约 12.41 MiB。
现有 ROS URDF、完整 MJCF 也引用其他 mesh，故提取三个转换模型引用的 87 个 STL，
合计约 37.08 MiB，保存于 `rl/assets/meshes/`。转换模型已改为相对路径，
无需提交上游 ROS 代码或其 Git 元数据。

## Petoi 打印资源

- 来源参考：[PetoiCamp/NonCodeFiles](https://github.com/PetoiCamp/NonCodeFiles)
- 本地下载目录：`NonCodeFiles-master/`
- 保留说明：[上游资源 README](../NonCodeFiles-master/stl/README.md)
- 当前保留范围：旧八自由度 MJCF 引用的六个 STL，以及肩部打印参考 `Bittle_SideShoulder.stl`。

这些打印资源不用于当前 ROS 模型的 PPO 训练。旧模型文件仍作为回归测试输入保留，
对应依赖与当前训练的 `rl/assets/meshes/` 分开存放。

本地下载目录根部未发现适用于全部资源的统一 LICENSE 文件；不能据 ROS 目录中的 MIT
许可推断这些打印资源也采用 MIT。若进一步分发或采用这些部件，应以各资源的原始发布说明为准。
未将无关配件子目录的许可声明套用到本项目保留的 STL 上。

`Pi_StandOffRegular.3mf` 与下载目录中的同名文件 SHA-256 不同，不能据文件名视为相同副本。
根目录版本作为支架打印参考保留；是否有设计修改以及其具体来源需要作者进一步记录。
