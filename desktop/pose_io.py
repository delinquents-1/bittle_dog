"""Validate recorded hardware pose points without opening a serial port."""
import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path

from controller import MIN_US, MAX_US, PINS

ROOT = Path(__file__).resolve().parent.parent
MAPPING = ROOT / "firmware" / "servo_calibration.csv"


def read_pose_points(path, mapping=None):
    """Require exactly one real, matching point per joint; never guess duplicates."""
    if mapping is None:
        with MAPPING.open(encoding="utf-8-sig", newline="") as stream:
            mapping = {int(row["connector"][1:]): row for row in csv.DictReader(stream)}
    if set(mapping) != set(PINS):
        raise ValueError("接口映射必须包含 H1～H8")
    result = {}
    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        required = {"time", "mode", "connector", "joint", "gpio", "commanded_pulse_us", "measured_angle_deg", "note"}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError("CSV 字段不完整，请使用上位机导出的校准点文件")
        for number, row in enumerate(reader, start=2):
            try:
                connector = row["connector"]
                if connector not in {f"H{n}" for n in PINS}:
                    raise ValueError("无效接口")
                index = int(connector[1:])
                if index in result:
                    raise ValueError(f"{connector} 存在重复记录，请先选定唯一姿态点")
                expected = mapping[index]
                if row["mode"] != "hardware":
                    raise ValueError("只允许导入实机 hardware 记录，不能将演示数据用于实机")
                if row["joint"] != expected["joint"] or int(row["gpio"]) != PINS[index] or int(expected["gpio"]) != PINS[index]:
                    raise ValueError("关节名称或 GPIO 与接口映射不一致")
                pulse = int(row["commanded_pulse_us"])
                if not MIN_US <= pulse <= MAX_US:
                    raise ValueError(f"脉宽超出 {MIN_US}～{MAX_US} μs")
                timestamp = datetime.fromisoformat(row["time"])
                if timestamp.utcoffset() is None:
                    raise ValueError("时间必须包含时区")
                angle = float(row["measured_angle_deg"]) if row["measured_angle_deg"].strip() else None
                if angle is not None and not math.isfinite(angle):
                    raise ValueError("实测角度必须是有限数值")
                result[index] = dict(connector=connector, joint=row["joint"], gpio=PINS[index],
                                     policy_index=int(expected["policy_index"]), ros_joint=expected["ros_joint"],
                                     pulse_us=pulse, recorded_at=row["time"], measured_angle_deg=angle, note=row["note"] or "")
            except (ValueError, TypeError, KeyError, AttributeError) as exc:
                raise ValueError(f"第 {number} 行无效：{exc}") from exc
    missing = set(PINS) - result.keys()
    if missing:
        raise ValueError("缺少姿态点：" + "、".join(f"H{n}" for n in sorted(missing)))
    return result


def pose_document(points, source_name):
    return dict(format_version=1, kind="single_pose_reference", name="user_tuned_reference",
                source_csv=source_name, units="microseconds", angle_mapping_calibrated=False,
                whole_robot_load_test_verified=False,
                policy_order=[points[n] for n in sorted(points, key=lambda n: points[n]["policy_index"])])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    points = read_pose_points(args.csv)
    document = pose_document(points, args.csv.name)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(document, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"Validated eight hardware pose points; saved {args.output}. No serial port opened.")


if __name__ == "__main__":
    main()
