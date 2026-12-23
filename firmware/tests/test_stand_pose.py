"""Offline checks for the generated target pose and source CSV validation."""
import importlib.util
import csv
from pathlib import Path
import tempfile
import unittest

FIRMWARE = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("generate_stand_pose", FIRMWARE / "generate_stand_pose.py")
generator = importlib.util.module_from_spec(spec)
spec.loader.exec_module(generator)


class StandPoseTests(unittest.TestCase):
    def test_checked_in_header_matches_sources_and_connector_targets(self):
        self.assertEqual(generator.HEADER.read_text(encoding="utf-8"), generator.render())
        self.assertIn("{2060, 500, 1400, 970, 1550, 840, 1540, 1800}", generator.render())

    def test_only_target_and_pin_mapping_are_generated(self):
        result = generator.render()
        self.assertNotIn("STAND_START", result)
        self.assertIn("STAND_PINS[8] = {13, 23, 14, 25, 18, 26, 19, 27}", result)

    def test_invalid_target_csv_cannot_generate_firmware_pose(self):
        with generator.TARGET.open(encoding="utf-8-sig", newline="") as stream:
            reader = csv.DictReader(stream)
            fields = reader.fieldnames
            rows = list(reader)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "target.csv"

            def render(values):
                with path.open("w", encoding="utf-8", newline="") as stream:
                    writer = csv.DictWriter(stream, fieldnames=fields)
                    writer.writeheader()
                    writer.writerows(values)
                return generator.render(target=path)

            self.assertEqual(render(rows), generator.render())
            for values in (rows[:-1], rows + [rows[0]]):
                with self.subTest(count=len(values)), self.assertRaises(ValueError):
                    render(values)
            for field, value in [("mode", "demo"), ("gpio", "33"), ("joint", "wrong"),
                                 ("commanded_pulse_us", "499"), ("commanded_pulse_us", "2501"),
                                 ("commanded_pulse_us", "1500.5")]:
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    render([{**rows[0], field: value}] + rows[1:])


if __name__ == "__main__":
    unittest.main()
