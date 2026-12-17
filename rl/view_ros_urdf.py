# -*- coding: utf-8 -*-
"""
查看由 ROS xacro 转出的 URDF 模型（仅用于外观/结构核对）。

运行：
    python view_ros_urdf.py
"""
import time
import sys
import mujoco
import mujoco.viewer


DEFAULT_MODEL_PATH = "bittle_from_ros_no_head_tail.mjcf.xml"


def main():
    model_path = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_MODEL_PATH
    model = mujoco.MjModel.from_xml_path(model_path)
    data = mujoco.MjData(model)
    print(f"Loaded: {model_path}")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            mujoco.mj_step(model, data)
            viewer.sync()
            time.sleep(model.opt.timestep)


if __name__ == "__main__":
    main()
