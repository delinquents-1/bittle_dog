"""Build a floating-base training scene from the original ROS MJCF.

SI units. Collision primitives, torso mass and inertia are initial estimates.
The source mesh transforms and moving-leg inertias are preserved.
"""
from pathlib import Path
import argparse
import xml.etree.ElementTree as ET

import mujoco

DEFAULT_SOURCE = Path(__file__).with_name("bittle_from_ros_no_head_tail.mjcf.xml")
LEGS = ("FL", "FR", "RL", "RR")
# Policy order differs from the source actuator order (FR, RR, FL, RL).
JOINT_NAMES = (
    "shlfs_joint", "shlft_joint", "shrfs_joint", "shrft_joint",
    "shlrs_joint", "shlrt_joint", "shrrs_joint", "shrrt_joint",
)
DEFAULT_POSE = (-1.0, 2.0, -1.0, 2.0, 1.0, 2.0, 1.0, 2.0)


def build_training_xml(source_path=DEFAULT_SOURCE, torso_mass=0.22):
    if torso_mass <= 0:
        raise ValueError("torso_mass must be positive")
    source_path = Path(source_path).resolve()
    root = ET.parse(source_path).getroot()
    if root.find(".//freejoint") is not None:
        raise ValueError("Expected the original fixed-base ROS MJCF")
    joints = {j.get("name"): j for j in root.findall(".//joint")}
    missing = set(JOINT_NAMES) - joints.keys()
    if missing:
        raise ValueError(f"Missing ROS joints: {sorted(missing)}")
    for mesh in root.findall("asset/mesh"):
        mesh.set("file", str((source_path.parent / mesh.get("file")).resolve()))
    root.find("compiler").attrib.update(angle="radian", inertiafromgeom="false")
    option = root.find("option")
    if option is None:
        option = ET.SubElement(root, "option")
    option.attrib.update(timestep="0.002", gravity="0 0 -9.81", integrator="implicitfast")
    world = root.find("worldbody")
    torso = ET.Element("body", name="torso", pos="0 0 0.08")
    ET.SubElement(torso, "freejoint", name="root")
    scale = torso_mass / 0.22
    ET.SubElement(torso, "inertial", pos="0 0 0.025", mass=str(torso_mass),
                  diaginertia=" ".join(str(x * scale) for x in (0.00013, 0.00031, 0.00042)))
    for child in list(world):
        world.remove(child)
        torso.append(child)
    world.append(torso)
    for geom in torso.iter("geom"):
        geom.attrib.update(contype="0", conaffinity="0", mass="0", group="1", rgba="0.78 0.80 0.84 1")
    # Floor-only collisions avoid spurious convex-mesh contacts in folded links.
    collision = dict(contype="2", conaffinity="1", mass="0", group="3",
                     friction="0.8 0.005 0.0001", condim="3", solref="0.008 1", rgba="0.2 0.5 0.8 0.3")
    ET.SubElement(torso, "geom", name="body_collision", type="box",
                  pos="0 0 0.025", size="0.064 0.040 0.014", **collision)
    ET.SubElement(torso, "site", name="imu", pos="0 0 0.025", size="0.002")
    bodies = {b.get("name"): b for b in torso.iter("body")}
    for i, leg in enumerate(LEGS):
        hip_joint, knee_joint = (joints[n] for n in JOINT_NAMES[2*i:2*i+2])
        hip_joint.attrib.update(type="hinge", limited="true",
                                range="0.2 1.8" if leg.startswith("R") else "-1.8 -0.2",
                                damping="0.015", armature="0.0001")
        knee_joint.attrib.update(type="hinge", limited="true", range="0.3 2.8", damping="0.015", armature="0.0001")
        hip_body = next(b for b in bodies.values() if hip_joint in list(b))
        knee_body = next(b for b in bodies.values() if knee_joint in list(b))
        side = 1 if leg.endswith("L") else -1
        # Endpoints measured from source transforms and the shank STL.
        ET.SubElement(hip_body, "geom", name=f"{leg}_thigh_collision", type="capsule",
                      fromto=f"0 0 0 -0.044433 {-side*0.00142} -0.011906", size="0.004", **collision)
        ET.SubElement(knee_body, "geom", name=f"{leg}_shank_collision", type="capsule",
                      fromto=f"0 {side*0.013} 0 0.048 {side*0.013} -0.003", size="0.003", **collision)
        ET.SubElement(knee_body, "geom", name=f"{leg}_foot", type="sphere",
                      pos=f"0.050 {side*0.013} -0.004", size="0.005", **collision)
    ET.SubElement(world, "geom", name="floor", type="plane", size="5 5 0.1",
                  contype="1", conaffinity="2", friction="0.8 0.005 0.0001", rgba="0.22 0.26 0.30 1")
    ET.SubElement(world, "light", pos="0 -1 2", dir="0 0 -1", diffuse="0.8 0.8 0.8")
    ET.SubElement(world, "camera", name="preview", mode="trackcom",
                  pos="0.32 -0.35 0.24", xyaxes="0.738 0.675 0 -0.30 0.33 0.895")
    for motor in root.find("actuator"):
        motor.attrib.update(gear="1", ctrllimited="true", ctrlrange="-0.35 0.35")
    sensor = ET.SubElement(root, "sensor")
    ET.SubElement(sensor, "gyro", name="gyro", site="imu")
    ET.SubElement(sensor, "accelerometer", name="accel", site="imu")
    # velocimeter is LOCAL; framelinvel without a reference frame is WORLD.
    ET.SubElement(sensor, "velocimeter", name="linvel", site="imu")
    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=DEFAULT_SOURCE)
    parser.add_argument("--output", type=Path, default=DEFAULT_SOURCE.with_name("bittle_training.xml"))
    parser.add_argument("--torso-mass", type=float, default=0.22)
    args = parser.parse_args()
    xml = build_training_xml(args.source, args.torso_mass)
    model = mujoco.MjModel.from_xml_string(xml)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(xml, encoding="utf-8")
    print(f"Saved {args.output.resolve()} (nq={model.nq}, nv={model.nv}, nu={model.nu})")


if __name__ == "__main__":
    main()
