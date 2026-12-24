"""No network, system commands, privileges or real device required."""
from contextlib import ExitStack
import json
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import ethercat_link as link

IDLE = "Master0\n  Phase: Idle\n  Active: no\n  Slaves: 8\n  Ethernet devices:\n      Link: UP\n"
SLAVES = "\n".join(f"{n}  0:{n}  PREOP  +  Device {n}" for n in range(8))
CONFIG = ('MASTER0_DEVICE="02:00:00:11:22:33"\nDEVICE_MODULES="igb"\n'
          'REBIND_NICS="0000:03:00.0"  # dedicated\n')
SCRIPT = "ETHERCAT_CONFIG=/etc/sysconfig/ethercat\nfor dev in $REBIND_NICS; do\n"
SERVICE = ("LoadState=loaded\nActiveState=inactive\nSubState=dead\nJob=\n"
           "ExecStart={ path=/etc/init.d/ethercat ; argv[]=... }\n")
QUEUED = SERVICE.replace("Job=", "Job=841")
ACTIVATING = SERVICE.replace("inactive", "activating").replace("dead", "start")
ACTIVE = SERVICE.replace("inactive", "active").replace("dead", "exited")
SHOW = (link.SYSTEMCTL, "--no-pager", "show", link.SERVICE, "--all", "-p", "Job",
        "-p", "ActiveState", "-p", "SubState", "-p", "ExecStart", "-p", "LoadState")


class LinkTest(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.cancel = threading.Event()
        self.notes, self.commands = [], []
        self.present = False
        self.states = [IDLE]
        self.rows = [SLAVES]
        self.ip_info = {"ifname": "enp3s0", "addr_info": [{"family": "inet6", "scope": "link"}]}
        self.service = SERVICE
        self.start_result = ACTIVE
        self.now = 0
        self.on_wait = lambda: None
        self.fcntl = MagicMock()
        stack.enter_context(patch.dict(sys.modules, fcntl=self.fcntl))
        self.nic = MagicMock(name="nic")
        self.nic.name = "enp3s0"
        self.nic.is_dir.return_value = True
        self.pci = MagicMock(name="pci")
        self.pci.name = "0000:03:00.0"
        (self.pci / "driver").resolve.return_value = Path("igb")
        (self.nic / "device").resolve.return_value = self.pci
        (self.nic / "address").read_text.return_value = "02:00:00:11:22:33\n"
        self.config = MagicMock()
        self.config.read_text.return_value = CONFIG
        init = MagicMock()
        init.read_text.return_value = SCRIPT
        device = MagicMock()
        device.exists.side_effect = device.is_char_device.side_effect = lambda: self.present
        master = MagicMock()
        master.exists.return_value = False
        stack.enter_context(patch.multiple(link, sys=SimpleNamespace(platform="linux"), NIC=self.nic,
                                          DEVICE=device, MASTER=master, CONFIG=self.config, INIT=init))
        stack.enter_context(patch.object(link, "run", side_effect=self.command))
        self.wait = stack.enter_context(patch.object(self.cancel, "wait", side_effect=self.advance))
        stack.enter_context(patch.object(link, "time", SimpleNamespace(monotonic=lambda: self.now)))

    def advance(self, seconds):
        self.now += seconds
        self.assertLess(self.now, 100, "unexpected endless wait")
        self.on_wait()
        return self.cancel.is_set()

    def command(self, *args, privileged=False):
        self.commands.append((args, privileged))
        if args == SHOW:
            self.assertFalse(privileged)
            if isinstance(self.service, Exception):
                raise self.service
            return self.service
        if args == ("/usr/sbin/ip", "-j", "addr", "show", "dev", "enp3s0"):
            return json.dumps([self.ip_info])
        if args == (link.SYSTEMCTL, "--no-block", "start", link.SERVICE):
            self.assertTrue(privileged)
            self.service = self.start_result
            self.present = self.service == ACTIVE
            return ""
        self.assertTrue(privileged)
        if args == (link.ETHERCAT, "master", "-m", "0"):
            return self.states.pop(0)
        if args == (link.ETHERCAT, "slaves", "-m", "0"):
            return self.rows.pop(0)
        self.fail(args)

    def prepare(self, check=False):
        link.prepare_link(self.notes.append, self.cancel, check_only=check)

    def starts(self):
        return sum("start" in args for args, _ in self.commands)

    def test_boot_start_once_and_wait_for_scan(self):
        self.states = [IDLE.replace("UP", "DOWN"), IDLE.replace("Slaves: 8", "Slaves: 3"), IDLE, IDLE]
        self.rows = [SLAVES.splitlines()[0], SLAVES]
        self.prepare()
        self.assertEqual(self.starts(), 1)
        self.assertIn("Link UP", self.notes[-1])
        self.assertTrue(any("3/8" in note for note in self.notes))

    def test_existing_master_without_netdev_ignores_inactive_service(self):
        self.present = True
        self.nic.is_dir.return_value = False
        self.prepare()
        self.assertEqual([args for args, _ in self.commands],
                         [SHOW, (link.ETHERCAT, "master", "-m", "0"),
                          (link.ETHERCAT, "slaves", "-m", "0"), SHOW])
        self.config.open.assert_not_called()

    def test_read_only_does_not_start_master(self):
        with self.assertRaisesRegex(RuntimeError, "未启动"):
            self.prepare(check=True)
        self.assertEqual(self.starts(), 0)

    def test_wrong_network_never_starts_service(self):
        for wrong in [CONFIG.replace("03:00", "06:00"), CONFIG.replace("22:33", "22:34"),
                      CONFIG.replace("igb", "generic"), CONFIG.replace("03:00.0", "03:00.0 0000:06:00.0")]:
            with self.subTest(config=wrong), self.assertRaisesRegex(RuntimeError, "不符"):
                self.config.read_text.return_value = wrong
                self.prepare()
        self.config.read_text.return_value = CONFIG
        self.ip_info["addr_info"] = [{"family": "inet", "scope": "global"}]
        with self.assertRaisesRegex(RuntimeError, "普通网络"):
            self.prepare()
        self.assertEqual(self.starts(), 0)

    def test_queued_cold_start_gets_full_scan_window_after_completion(self):
        self.start_result = QUEUED
        self.states = [IDLE.replace("UP", "DOWN")] * 30 + [IDLE]

        def progress():
            if self.now >= 62:
                self.service = ACTIVE
            elif self.now >= 55:
                self.present = True
                self.service = ACTIVATING
            if self.now <= 62:
                self.assertFalse(any(args[0] == link.ETHERCAT for args, _ in self.commands))

        self.on_wait = progress
        self.prepare()
        self.assertEqual(self.starts(), 1)
        self.assertGreater(self.now, 73)
        self.assertIn("Link UP", self.notes[-1])
        self.assertTrue(any("60 秒" in note and "勿手动" in note for note in self.notes))

    def test_device_and_pending_job_never_allow_early_takeover(self):
        self.present = True
        self.service = QUEUED
        self.on_wait = lambda: setattr(self, "service", ACTIVE)
        self.prepare()
        self.assertEqual(self.commands[:2], [(SHOW, False), (SHOW, False)])
        self.assertIn("Link UP", self.notes[-1])
        self.assertEqual(self.starts(), 0)

    def test_cancel_and_reconnect_reuses_job(self):
        self.start_result = QUEUED
        self.on_wait = self.cancel.set
        self.prepare()
        self.assertTrue(self.cancel.is_set())
        self.assertEqual(self.service, QUEUED)
        self.assertFalse(any(args[0] == link.ETHERCAT for args, _ in self.commands))
        self.cancel.clear()

        def finish():
            self.service = ACTIVE
            self.present = True

        self.on_wait = finish
        self.prepare()
        self.assertEqual(self.starts(), 1)
        self.assertIn("Link UP", self.notes[-1])

    def test_check_only_reports_pending_without_wait_or_device_access(self):
        self.present = True
        for self.service in [QUEUED, ACTIVATING, ACTIVE.replace("Job=", "Job=842")]:
            with self.assertRaisesRegex(RuntimeError, "勿手动"):
                self.prepare(check=True)
        self.wait.assert_not_called()
        self.assertEqual(self.commands, [(SHOW, False)] * 3)

    def test_manual_start_after_historical_failure(self):
        self.present = True
        self.service = SERVICE.replace("inactive", "failed")
        self.prepare(check=True)
        self.assertIn("Link UP", self.notes[-1])
        self.assertEqual(self.starts(), 0)

    def test_pending_job_failure_or_stop_blocks_even_with_device(self):
        self.present = True
        for outcome, why in [("failed", "失败"), ("inactive", "已停止"), ("deactivating", "正在停止")]:
            self.service = QUEUED
            self.on_wait = lambda: setattr(self, "service", SERVICE.replace("inactive", outcome))
            with self.subTest(outcome=outcome), self.assertRaisesRegex(RuntimeError, why):
                self.prepare()
        self.assertTrue(all(args == SHOW for args, _ in self.commands))

    def test_unconfirmed_service_never_allows_device_access(self):
        self.present = True
        for self.service in [SERVICE.replace("Job=\n", ""), SERVICE.replace("loaded", "not-found"),
                             RuntimeError("systemctl timeout")]:
            with self.assertRaisesRegex(RuntimeError, "无法确认"):
                self.prepare()
        self.assertEqual(self.commands, [(SHOW, False)] * 3)

    def test_job_queued_during_scan_invalidates_discovery(self):
        self.present = True
        self.states = [IDLE, IDLE]
        self.rows = [SLAVES, SLAVES]
        original = self.command

        def queue_during_scan(*args, **kwargs):
            result = original(*args, **kwargs)
            if args[1] == "slaves" and self.rows:
                self.service = QUEUED
            return result

        self.on_wait = lambda: setattr(self, "service", ACTIVE)
        with patch.object(link, "run", side_effect=queue_during_scan):
            self.prepare()
        self.assertEqual(self.rows, [])
        self.assertEqual(self.starts(), 0)

    def test_busy_cold_start_lock_prevents_submission(self):
        self.fcntl.flock.side_effect = BlockingIOError()
        with self.assertRaisesRegex(RuntimeError, "另一面板"):
            self.prepare()
        self.assertEqual(self.starts(), 0)

    def test_another_panel_submitted_during_port_checks(self):
        self.fcntl.flock.side_effect = lambda *_: setattr(self, "service", QUEUED)

        def finish():
            self.service = ACTIVE
            self.present = True

        self.on_wait = finish
        self.prepare()
        self.assertEqual(self.starts(), 0)
        self.assertIn("Link UP", self.notes[-1])

    def test_failed_submission_result_never_retries(self):
        self.start_result = SERVICE.replace("inactive", "failed")
        with self.assertRaisesRegex(RuntimeError, "启动失败"):
            self.prepare()
        self.assertEqual(self.starts(), 1)

    def test_active_without_device_gets_only_scan_timeout(self):
        self.service = ACTIVE
        with self.assertRaisesRegex(RuntimeError, "未找到 /dev/EtherCAT0"):
            self.prepare()
        self.assertGreaterEqual(self.now, 15)
        self.assertLess(self.now, 16)
        self.assertEqual(self.starts(), 0)

    def test_lost_status_while_queued_never_submits_again(self):
        self.start_result = QUEUED
        self.on_wait = lambda: setattr(self, "service", RuntimeError("systemctl timeout"))
        with self.assertRaisesRegex(RuntimeError, "无法确认.*勿手动"):
            self.prepare()
        self.assertEqual(self.starts(), 1)

    def test_device_path_is_not_a_character_device(self):
        link.DEVICE.exists.side_effect = None
        link.DEVICE.exists.return_value = True
        with self.assertRaisesRegex(RuntimeError, "不是字符设备"):
            self.prepare()
        self.assertEqual(self.commands, [(SHOW, False)])

    def test_busy_and_unknown_master_are_not_reconfigured(self):
        self.present = True
        self.states = [IDLE.replace("Idle", "Operation"), IDLE.replace("no", "yes"), "invalid"]
        for _ in range(3):
            with self.assertRaises(RuntimeError):
                self.prepare()
        self.assertEqual(self.starts(), 0)

    def test_link_or_missing_slaves_reported(self):
        self.present = True
        self.states = [IDLE.replace("UP", "DOWN"), IDLE.replace("Slaves: 8", "Slaves: 7"), IDLE]
        self.rows = [SLAVES.replace("7  0:7", "8  0:8")]
        for why in ("网线", "7/8", "扫描"):
            with self.assertRaisesRegex(RuntimeError, why):
                self.prepare(check=True)
        self.assertEqual(self.starts(), 0)

    def test_cancel_just_before_start(self):
        link.prepare_link(lambda _: self.cancel.set(), self.cancel)
        self.assertEqual(self.starts(), 0)
        self.assertFalse(self.present)


if __name__ == "__main__":
    unittest.main()
