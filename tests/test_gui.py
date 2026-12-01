"""No ROS or hardware needed. Tk integration uses a hidden window."""
import ast
import queue
import sys
import time
import unittest
from pathlib import Path

GUI = Path(__file__).resolve().parents[1] / "jetson_code/COSRM-pkg-master/arm_gui"
sys.path.insert(0, str(GUI))
from arm_gui.model import RateMeter, validate_count, validate_targets
from arm_gui.transport import RosTransport


class ModelTests(unittest.TestCase):
    def test_counts_and_targets(self):
        for n in (1, 4, 9, 31):
            self.assertEqual(validate_count(str(n)), n)
            self.assertEqual(validate_targets(["4000"] * n, n), [4000] * n)
        for n in ("0", "32", "4.5", "abc"):
            with self.assertRaises(ValueError): validate_count(n)
        for targets in ([""], ["abc"], ["-1"], ["10001"], ["1.5"], []):
            with self.assertRaises(ValueError): validate_targets(targets, 1)

    def test_measured_rate_and_expiry(self):
        rate = RateMeter(now=0)
        for i in range(1, 101): rate.add(i / 50)
        self.assertEqual(rate.rate(2), 50)
        self.assertEqual(rate.rate(3), 25)
        self.assertEqual(rate.rate(4), 0)

    def test_stop_priority_without_hardware(self):
        worker = RosTransport(queue.Queue())
        worker.send("angles", [1000])
        worker.send("control", (0, 4))
        worker.send("control", (1, 9))
        self.assertEqual(worker.commands.get_nowait()[2:], ("control", (1, 9)))

    def test_python_syntax(self):
        for path in GUI.rglob("*.py"):
            ast.parse(path.read_text(encoding="utf-8"), filename=str(path))


class GuiTests(unittest.TestCase):
    def test_dynamic_rows_and_ack_feedback_gates(self):
        import tkinter as tk
        from arm_gui.app import ArmGui
        root = tk.Tk()
        root.withdraw()
        try:
            gui = ArmGui(root, demo=True)
            self.assertEqual(len(gui.target_vars), 9)
            gui.count_var.set("31")
            gui.apply_count()
            gui.tick()
            self.assertEqual(len(gui.target_vars), 31)
            self.assertEqual(str(gui.send_button["state"]), "disabled")
            self.assertTrue(all(x.get() == "" for x in gui.target_vars))
            gui.copy_current()
            self.assertEqual(gui.target_vars[0].get(), "3500")
            gui.control_action(3)
            gui.tick()
            self.assertEqual(str(gui.send_button["state"]), "normal")
            gui.control_action(1)
            gui.tick()
            self.assertEqual(str(gui.send_button["state"]), "disabled")
            gui.demo = False  # Stop synthetic feedback; do not start a ROS worker.
            now = time.monotonic()
            gui.control_wait = True
            gui.request_sequence = 8
            control = dict(gui.control, sequence=8, pending=False, state=0, motion_allowed=True)
            gui.events.put(("control", control, now))
            gui.tick()
            self.assertTrue(gui.control_wait)  # Old status cannot acknowledge a new request.
            gui.events.put(("control", dict(control, sequence=9), now))
            gui.tick()
            self.assertFalse(gui.control_wait)
            self.assertEqual(str(gui.send_button["state"]), "normal")
            gui.feedback_time = now - 2
            gui.tick()
            self.assertEqual(str(gui.send_button["state"]), "disabled")
            self.assertEqual(str(gui.copy_button["state"]), "disabled")
            gui.events.put(("control", dict(control, sequence=10, count=4, configured=True, state=3, motion_allowed=False), now))
            gui.events.put(("feedback", ([1] * 31, [0] * 31), now))
            gui.tick()
            self.assertEqual(len(gui.target_vars), 4)
            self.assertFalse(gui.fresh())  # Discard old-count feedback after reconfiguration.
            gui.events.put(("feedback", ([1, 2, 3, 4], [-1] * 4), time.monotonic()))
            gui.tick()
            self.assertTrue(gui.fresh())
            gui.copy_current()
            self.assertEqual([v.get() for v in gui.target_vars], ["1", "2", "3", "4"])
            root.update_idletasks()
        finally:
            root.destroy()


if __name__ == "__main__":
    unittest.main()
