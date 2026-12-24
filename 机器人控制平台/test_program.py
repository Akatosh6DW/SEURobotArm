"""V1.2 compiler and native simulator tests. No EtherCAT device is opened."""
import json
from pathlib import Path
import time
import unittest

import test_controller as support
from panel_server import preview
from program import Cursor, compile_program, preview_rows

row, out = support.row, support.set_output


class CompilerTest(unittest.TestCase):
    def test_wait_only_preview_follows_branch_and_single_step(self):
        data = dict(steps=[
            row("loop", "REPEAT", count=2, body=[
                row("gate", "WAITDI", port=3, on=False, timeout=500),
                row("branch", "IF", source="DI", port=3, on=False,
                    then=[row("delay", "WAIT", ms=12.5)],
                    **{"else": [row("skip", "WAIT", ms=900)]})])])
        sample = dict(inputs=8, io_ready=True)
        plan = preview(data, sample)
        self.assertEqual(plan["paths"], [])
        self.assertEqual(plan["waitMs"], 25)
        self.assertEqual((plan["inputWaits"], plan["unboundedWaits"]), (2, 0))
        self.assertIn("DI3 = OFF，超时 500 ms", plan["trace"][1])
        self.assertEqual(sample["inputs"], 8)
        single = preview(dict(data, onlyId="delay"), sample)
        self.assertEqual((single["waitMs"], single["inputWaits"]), (12.5, 0))

    def test_nested_entry_and_line_numbers(self):
        branch = row("if", "IF", source="DI", on=True, port=0,
                     then=[row("bad", "MOVEJ")],
                     **{"else": [out("a", 1), out("b", 2)]})
        data = dict(steps=[row("loop", "REPEAT", count=5, body=[branch, out("c", 3)]),
                           out("d", 4)])
        with self.assertRaisesRegex(ValueError, "第 3 行"):
            compile_program(data)
        tail = compile_program(dict(data, startId="a"))
        self.assertEqual([(r["id"], r["line"]) for r in tail],
                         [("a", 4), ("b", 5), ("c", 6), ("d", 7)])
        self.assertEqual([r["id"] for r in compile_program(dict(data, onlyId="b"))], ["b"])

    def test_reject_recursive_calls_and_invalid_repeat(self):
        data = {"steps": [row("main", "CALL", routine="A")], "routines": [
            {"id": "A", "steps": [row("one", "CALL", routine="B")]},
            {"id": "B", "steps": [row("two", "CALL", routine="A")]}]}
        with self.assertRaisesRegex(ValueError, "第 3 行.*递归"):
            compile_program(data)
        with self.assertRaisesRegex(ValueError, "循环次数"):
            compile_program(dict(steps=[row("repeat", "REPEAT", count=1.5, body=[out("x", 0)])]))

    def test_repeat_lazy_and_override(self):
        r = row("m", "MOVEJREL", delta=[1, 0, 0, 0, 0, 0], speed=12)
        for i in range(8):
            r = row(str(i), "REPEAT", count=10000, body=[r])
        cursor = Cursor(compile_program(dict(steps=[r], override=0.25)))
        for _ in range(8):
            cursor.enter(cursor.take(), {})
        a, b = cursor.take(), cursor.take()
        self.assertIs(a, b)
        self.assertEqual(a["speed"], 3)
        self.assertEqual(len(cursor.frames), 8)

    def test_preview_workpiece_changeover_and_independent_outputs(self):
        data = dict(steps=[
            out("zero", 0), out("one", 1), out("pick", 8), out("release", 9),
            row("released", "IF", source="DO", port=8, on=False, then=[out("repick", 8)]),
            row("picked", "IF", source="DO", port=9, on=False, then=[out("ok", 6)]),
            row("independent", "IF", source="DO", port=0, on=True, then=[out("kept", 7)]),
        ])
        sample = dict(inputs=0, outputs=0, io_ready=True)
        ids = [r["id"] for r, _ in preview_rows(compile_program(data), sample)]
        self.assertEqual(ids[-6:], ["released", "repick", "picked", "ok", "independent", "kept"])
        self.assertEqual(sample["outputs"], 0)

    def test_preview_io_assumptions_do_not_change_feedback(self):
        sample = dict(inputs=0, outputs=16, io_ready=True)
        data = dict(steps=[out("vent", 5), row("in", "WAITDI", port=2, on=True),
                           row("test", "IF", source="DO", port=4, on=False, then=[out("yes", 6)])])
        trace = list(preview_rows(compile_program(data), sample))
        self.assertIn("假设", trace[1][1])
        self.assertEqual(trace[-1][0]["id"], "yes")
        self.assertEqual((sample["inputs"], sample["outputs"]), (0, 16))


class SimulatorTest(unittest.TestCase):
    base = support.ControllerTest
    client = base.client
    setUp, action, state, wait_for = base.setUp, base.action, base.state, base.wait_for
    result, paused_at, enable = base.result, base.paused_at, base.enable

    def test_call_repeat_wait_and_breakpoint(self):
        start = self.enable()
        path = Path(__file__).with_name("模拟示例-循环与子程序.json")
        data = json.loads(path.read_text(encoding="utf-8"))
        plan = preview(data, start)
        self.assertEqual(plan["waitMs"], 1000)
        self.assertEqual((plan["inputWaits"], plan["unboundedWaits"]), (1, 1))
        self.assertIn("WAITDI（假设 DI2 = ON，无超时）", plan["trace"])
        self.assertEqual([segment["index"] for segment in plan["paths"]], [10, 11, 12, 13]*2)
        self.action("run", **data)
        waiting = self.wait_for("WaitDI", lambda s: s["program"].get("id") == "trigger")
        self.assertEqual(waiting["program"]["line"], 4)
        for a, b in zip(start["pose"], waiting["sample"]["pose"]):
            self.assertAlmostEqual(a, b, delta=0.05)
        self.action("sim_di", port=2, on=True)
        before = self.paused_at("light")
        self.assertEqual(before["program"]["line"], 6)
        self.assertIn("尚未执行", before["program"]["reason"])
        self.assertEqual(support.outputs(before), 0)
        self.action("step")
        after = self.wait_for("post-step", lambda s: s["program"].get("paused")
                              and s["program"].get("reason") == "本行已完成")
        self.assertEqual(support.outputs(after), 64)
        self.action("resume")
        self.assertEqual(support.outputs(self.result("done")), 0)

    def test_waitdi_timeout_and_restart_at_selected_row(self):
        data = dict(steps=[row("input", "WAITDI", port=3, on=True, timeout=100),
                           out("a", 6), out("b", 7)])
        self.action("run", **data)
        error = self.result("error")
        self.assertEqual(support.outputs(error), 0)
        self.assertIn("DI3", error["events"][-1]["text"])
        self.action("run", onlyId="a", **data)
        self.assertEqual(support.outputs(self.result("done")), 64)
        self.action("run", startId="a", **data)
        self.assertEqual(support.outputs(self.result("done")), 192)

    def test_hold_renew_expire_and_stale_stop(self):
        start = self.enable()
        args = dict(kind="JOINT", axis=0, sign=1, speed=3, token="first")
        self.action("hold", **args)
        for _ in range(8):
            time.sleep(.09)
            self.action("keep", token="first")
        self.assertEqual(self.state()["program"]["type"], "HOLD")
        stopped = self.result("stopped")
        q = stopped["sample"]["q"][0]
        self.assertGreater(q, start["q"][0]+1)
        self.action("keep", token="first")
        time.sleep(.16)
        self.assertEqual(q, self.state()["sample"]["q"][0])
        old = self.state()["command_epoch"]
        with self.panel.lock:
            self.action("stop")
            self.assertTrue(self.state()["stopping"])
            with self.assertRaisesRegex(ValueError, "等待停止确认"):
                self.action("run", steps=[out("a", 6)])
        self.wait_for("stop feedback", lambda s: not s["stopping"])
        with self.assertRaisesRegex(ValueError, "控制状态已改变"):
            self.action("hold", command_epoch=old, **args)

    def test_ack_needs_following_idle_feedback(self):
        with self.panel.lock:
            self.action("stop")
            ticket = self.panel.stopping["ticket"]
            self.panel.handle_feedback(dict(phase="idle"))
            self.assertTrue(self.state()["stopping"])
            # A separate, synthetic ticket avoids consuming the simulator's actual ACK.
            self.panel.pending[ticket+1000] = time.monotonic()
            self.panel.stopping["ticket"] = ticket+1000
            self.panel.native_message(dict(type="ack", id=ticket+1000, ok=True))
            self.panel.handle_feedback(dict(phase="moving"))
            self.assertTrue(self.state()["stopping"])
            self.panel.handle_feedback(dict(phase="idle"))
            self.assertFalse(self.state()["stopping"])


if __name__ == "__main__":
    unittest.main()
