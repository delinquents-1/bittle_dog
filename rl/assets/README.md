# Bittle 仿真网格资源

这些 STL 从本地官方 ROS 模型提取，内容未修改。

- 来源：[PetoiCamp/ros_opencat](https://github.com/PetoiCamp/ros_opencat)
- 上游提交：`85962928970ee47f38d53cad56f8e304863a87f5`
- 原目录：`petoi_ROS_model_docs/bittle_ros/bittle_description/meshes/`
- 保留原有许可：[LICENSE.ros_opencat](LICENSE.ros_opencat)、[LICENSE.bittle_description](LICENSE.bittle_description)。

`meshes/` 收录本项目三个 ROS 转换模型实际引用的 87 个 STL，合计约 37.08 MiB。
当前无头尾训练源模型使用其中 35 个，其他文件用于完整 MJCF 和 URDF 参考模型。
模型使用相对于 `rl/` 的路径 `assets/meshes/...`。

新建训练环境不再依赖 `official_ros_model/` 下载目录。
以前训练保存的 `rl/runs/*/scene.xml` 仍可能含官方目录的绝对路径，
因此先保留本地下载目录；已有策略的跨机器发布另需处理这些快照路径。
