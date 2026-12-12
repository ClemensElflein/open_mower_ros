"""Check YardForce wiring and panel events against the shipped input profiles."""

import unittest
from pathlib import Path

import yaml


PROFILES = Path(__file__).resolve().parents[1] / "params" / "hardware_specific"


def load(model, filename="inputs.yaml"):
    return yaml.safe_load((PROFILES / ("YardForce" + model) / filename).read_text())


class YardForceInputs(unittest.TestCase):
    def test_play_and_home_require_wired_carrier(self):
        for model in ("500", "SA650", "500_OEM", "500B_OEM", "SA_OEM"):
            with self.subTest(model=model):
                settings = load(model, "params_v2.yaml")["ll"]["services"]["input"]
                inputs = load(model)["gpio"]
                buttons = {i["line"]: i for i in inputs if i["line"] in ("GPIO8", "GPIO9")}
                self.assertEqual(set(buttons), {"GPIO8", "GPIO9"})
                for button in buttons.values():
                    if model.endswith("_OEM"):
                        self.assertNotIn("optional_group", button)
                    else:
                        self.assertEqual(button["optional_group"], "cover_ui_gpio")
                        self.assertNotIn("cover_ui_gpio", settings.get("enabled_groups", []))
                for sensor in inputs:
                    if "emergency" in sensor:
                        self.assertNotIn("optional_group", sensor)


if __name__ == "__main__":
    unittest.main()
