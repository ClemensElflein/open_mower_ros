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

    def test_play_and_home_only_on_stock_panel_profiles(self):
        # GPIO8/9 carry the stock panel's Play/Home keys. They only exist on the carrier from v1.2 on
        # and are only wired through the stock panel connectors; a mixed profile runs an OM panel whose
        # keys arrive over UART. Adding them there would read floating pins on pre-v1.2 carriers.
        for model in ("500", "SA650", "SA800Pro"):
            lines = {i["line"] for i in load(model)["gpio"]}
            self.assertNotIn("GPIO8", lines)
            self.assertNotIn("GPIO9", lines)
        for model in ("500_OEM", "500B_OEM", "SA_OEM"):
            inputs = load(model)["gpio"]
            buttons = {i["line"]: i for i in inputs if i["line"] in ("GPIO8", "GPIO9")}
            self.assertEqual(set(buttons), {"GPIO8", "GPIO9"})


if __name__ == "__main__":
    unittest.main()
