"""No network, system commands, privileges or real device required."""
from contextlib import ExitStack
import json
from pathlib import Path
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
SERVICE = "ActiveState=inactive\nExecStart={ path=/etc/init.d/ethercat ; argv[]=... }\n"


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
        stack.enter_context(patch.object(self.cancel, "wait", return_value=False))
        self.times = stack.enter_context(patch.object(link, "time"))
        self.times.monotonic.side_effect = range(100)

    def command(self, *args, privileged=False):
        self.commands.append((args, privileged))
        if args == (link.SYSTEMCTL, "show", link.SERVICE, "-p", "ActiveState", "-p", "ExecStart"):
            return self.service
        if args == ("/usr/sbin/ip", "-j", "addr", "show", "dev", "enp3s0"):
            return json.dumps([self.ip_info])
        if args == (link.SYSTEMCTL, "--no-block", "start", link.SERVICE):
            self.assertTrue(privileged)
            self.present = True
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
        self.assertEqual([args[1] for args, _ in self.commands], ["master", "slaves"])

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

    def test_partial_start_is_not_restarted(self):
        self.service = SERVICE.replace("inactive", "activating")
        with self.assertRaisesRegex(RuntimeError, "不会重启"):
            self.prepare()
        self.assertEqual(self.starts(), 0)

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
