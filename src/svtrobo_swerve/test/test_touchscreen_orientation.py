"""Offline regressions: physical hotplug recovery must not alter remote outputs."""
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch

SCRIPT = Path(__file__).resolve().parents[3] / "scripts/watch_touchscreen_orientation.py"
SPEC = importlib.util.spec_from_file_location("touchscreen_orientation", SCRIPT)
orientation = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(orientation)


def layout(rotation="normal", extra="Virtual-1-1 connected primary 1920x1080+0+0 (normal left inverted right x axis y axis)"):
    actual = "" if rotation == "normal" else rotation
    return f"""Screen 0: minimum 320 x 200, current 1920 x 1080, maximum 16384 x 16384
DP-1 connected 1920x1080+0+0 {actual} (normal left inverted right x axis y axis) 476mm x 268mm
    EDID:
        {orientation.PANEL_ID}
        1c130103812f1a782e3585a656489a24
DP-2 disconnected (normal left inverted right x axis y axis)
{extra}
"""


def props(rotation="normal", product="10176, 2137"):
    return f"""Coordinate Transformation Matrix (182): {', '.join(map(str, orientation.MATRICES[rotation]))}
Device Product ID (307): {product}
Device Node (306): "/dev/input/event5"
"""


class TouchscreenOrientationTests(unittest.TestCase):
    def fake_run(self, rotation="normal", touch_rotation="normal", extra=None, product="10176, 2137"):
        calls = []
        def command(*args):
            calls.append(args)
            if args == ("xrandr", "--props"):
                return layout(rotation) if extra is None else layout(rotation, extra)
            if args == ("xinput", "list", "--short"):
                return "wch.cn TouchScreen id=10 [slave pointer]\nToDesk Virtual Mouse id=20 [slave pointer]"
            if args == ("xinput", "list-props", "10"):
                return props(touch_rotation, product)
            return ""
        return calls, command

    def test_actual_rotation_not_capability_list(self):
        for expected in ("normal", "inverted", "left", "right"):
            outputs, _ = orientation.parse_layout(layout(expected))
            self.assertEqual(outputs["DP-1"]["rotation"], expected)

    def test_recovers_only_physical_panel_and_input(self):
        calls, run = self.fake_run()
        with patch.object(orientation, "run", run):
            orientation.reconcile("inverted")
        writes = [c for c in calls if "--rotate" in c or "set-prop" in c]
        self.assertEqual(len(writes), 2)
        self.assertEqual(writes[0], ("xrandr", "--output", "DP-1", "--rotate", "inverted"))
        self.assertEqual(writes[1][2], "10")
        self.assertFalse(any("20" in c or "Virtual-1-1" in c for c in writes))

    def test_stable_poll_is_read_only(self):
        calls, run = self.fake_run("inverted", "inverted")
        with patch.object(orientation, "run", run):
            self.assertEqual(orientation.reconcile("inverted"), "orientation already correct")
        self.assertFalse(any("--rotate" in c or "set-prop" in c for c in calls))

    def test_touch_reset_does_not_rotate_display_again(self):
        calls, run = self.fake_run("inverted", "normal")
        with patch.object(orientation, "run", run):
            orientation.reconcile("inverted")
        self.assertFalse(any("--rotate" in c for c in calls))
        self.assertTrue(any("set-prop" in c for c in calls))

    def test_rejects_additional_physical_monitor(self):
        calls, run = self.fake_run(extra="HDMI-1 connected 1920x1080+0+0 (normal left inverted right x axis y axis)")
        with patch.object(orientation, "run", run), self.assertRaises(ValueError):
            orientation.reconcile("inverted")
        self.assertFalse(any("--rotate" in c or "set-prop" in c for c in calls))

    def test_rejects_noncloned_virtual_output(self):
        outputs, screen = orientation.parse_layout(layout(extra="Virtual-1-1 connected 1280x720+0+0 (normal left inverted right x axis y axis)"))
        with self.assertRaises(ValueError):
            orientation.validate_panel(outputs, screen)

    def test_rejects_replacement_panel_identity(self):
        outputs, screen = orientation.parse_layout(layout().replace(orientation.PANEL_ID, "0" * 32))
        with self.assertRaises(ValueError):
            orientation.validate_panel(outputs, screen)

    def test_rejects_wrong_touch_identity(self):
        calls, run = self.fake_run(product="1, 2")
        with patch.object(orientation, "run", run), self.assertRaises(ValueError):
            orientation.reconcile("inverted")
        self.assertFalse(any("--rotate" in c or "set-prop" in c for c in calls))


if __name__ == "__main__":
    unittest.main()
