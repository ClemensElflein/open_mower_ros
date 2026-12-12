"""Check YardForce wiring and panel events against the shipped input profiles."""

import unittest
from pathlib import Path

import yaml


PROFILES = Path(__file__).resolve().parents[1] / "params" / "hardware_specific"


def load(model, filename="inputs.yaml"):
    return yaml.safe_load((PROFILES / ("YardForce" + model) / filename).read_text())


class YardForceInputs(unittest.TestCase):
    def test_sa_stock_and_modified_keys_fit_firmware(self):
        for model in ("SA650", "SA_OEM"):
            with self.subTest(model=model):
                inputs = load(model)
                self.assertLessEqual(sum(map(len, inputs.values())), 30)
                buttons = [i["button_id"] for i in inputs["yf_cover_ui"] if i.get("channel") == "button"]
                for key in ("H4", "H6", "H8", "H10", "SETUP", "MON", "TUE", 37, 38, 39):
                    self.assertEqual(buttons.count(key), 1)

    def test_sa800pro_delayed_buttons(self):
        panel = load("SA800Pro")["yf_cover_ui"]
        keys = {key["button_id"]: key.get("actions", {}) for key in panel if key.get("channel") == "button"}
        self.assertEqual(set(keys), {"LOCK", "PLAY", "HOME", "MON", "TUE", 34})
        # Enter sends only LOCK. Start and Home send LOCK followed by a short press.
        for state in ("idle", "mowing", "paused", "docking", "undocking", "area_recording"):
            self.assertEqual(keys["LOCK"][state + "/long"], "mower_logic/reset_emergency")
        self.assertNotIn("idle/short", keys["LOCK"])
        self.assertEqual(keys["PLAY"]["idle/short"], "mower_logic:idle/start_mowing")
        self.assertEqual(keys["PLAY"]["mowing/short"], "mower_logic:mowing/pause")
        self.assertEqual(keys["PLAY"]["paused/short"], "mower_logic:mowing/continue")
        for state in ("mowing", "paused"):
            self.assertEqual(keys["HOME"][state + "/short"], "mower_logic:mowing/abort_mowing")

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
