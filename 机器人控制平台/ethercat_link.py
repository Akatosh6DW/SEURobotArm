"""Prepare the lab's native IgH link. This module never starts the motion engine."""
import argparse
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import threading
import time

DEVICE = Path("/dev/EtherCAT0")
MASTER = Path("/sys/module/ec_master")
CONFIG = Path("/etc/sysconfig/ethercat")
INIT = Path("/etc/init.d/ethercat")
NIC = Path("/sys/class/net/enp3s0")
SYSTEMCTL = "/usr/bin/systemctl"
ETHERCAT = "/usr/bin/ethercat"
SERVICE = "ethercat.service"
EXPECTED = 8
SCAN_SECONDS = 15  # Communication discovery only. Never delay or advance a drive stage.


def run(*args, privileged=False):
    command = list(args)
    if privileged and os.geteuid() != 0:
        command = ["/usr/bin/sudo", "-n", "--"] + command
    try:
        result = subprocess.run(command, stdin=subprocess.DEVNULL, capture_output=True,
                                encoding="utf-8", errors="replace", timeout=3,
                                env=dict(os.environ, LC_ALL="C"))
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(f"{Path(args[0]).name} 查询或启动超时，请检查工控机。") from exc
    if result.returncode:
        detail = result.stderr.strip()[:200]
        if "sudo" in detail.lower() or "permission denied" in detail.lower():
            raise RuntimeError("需要工控机授权。请在启动面板的终端执行 sudo -v 后重新启动服务。")
        raise RuntimeError(f"{Path(args[0]).name} 失败。{detail or '请检查主站安装和权限。'}")
    return result.stdout


def settings(path):
    # The system file is shell syntax. Read only literal assignments, never source it.
    result = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        name, sep, value = line.partition("=")
        if sep and name.strip() in ("MASTER0_DEVICE", "REBIND_NICS", "DEVICE_MODULES"):
            result[name.strip()] = " ".join(shlex.split(value, comments=True))
    return result


def check_start_target():
    """Allow cold start only on the lab layout with selective PCI rebinding."""
    service = run(SYSTEMCTL, "show", SERVICE, "-p", "ActiveState", "-p", "ExecStart")
    if not re.search(r"^ActiveState=(inactive|failed)$", service, re.M):
        raise RuntimeError("主站服务正在运行或切换，但设备节点缺失。请检查系统日志，不会重启主站。")
    if "path=/etc/init.d/ethercat " not in service or not CONFIG.is_file() or not INIT.is_file():
        raise RuntimeError("未识别到实验室 EtherCAT 启动配置，请先由管理员核对专用网口。")
    script = INIT.read_text(encoding="utf-8")
    if "for dev in $REBIND_NICS" not in script or "ETHERCAT_CONFIG=/etc/sysconfig/ethercat" not in script:
        raise RuntimeError("无法确认主站仅接管指定 PCI 网口，已跳过自动启动。")
    cfg = settings(CONFIG)
    if not NIC.is_dir():
        raise RuntimeError("未找到 enp3s0 或 /dev/EtherCAT0，请检查机器人专用网卡和驱动。")
    pci = (NIC / "device").resolve(strict=True)
    mac = (NIC / "address").read_text().strip().lower()
    if (cfg.get("DEVICE_MODULES") != "igb" or cfg.get("REBIND_NICS") != pci.name
            or cfg.get("MASTER0_DEVICE", "").lower() != mac
            or (pci / "driver").resolve(strict=True).name != "igb"):
        raise RuntimeError("enp3s0 的 PCI、MAC 或驱动与 /etc/sysconfig/ethercat 不符，未更改网口。")
    devices = json.loads(run("/usr/sbin/ip", "-j", "addr", "show", "dev", NIC.name))
    if (len(devices) != 1 or devices[0].get("ifname") != NIC.name or devices[0].get("master")
            or any(a.get("family") == "inet" or a.get("scope") != "link"
                   for a in devices[0].get("addr_info", []))):
        raise RuntimeError("enp3s0 正在用于普通网络或存在 IP 地址，请先核对布线和 SSH 链路。")


def master_state(text):
    def field(key):
        match = re.search(r"^[ \t]*" + key + r":[ \t]*(\S+)", text, re.M)
        return match[1].lower() if match else ""
    phase, active, link, count = map(field, ("Phase", "Active", "Link", "Slaves"))
    if active == "yes" or phase.startswith("op"):
        raise RuntimeError("EtherCAT 主站正被占用，请先退出原控制程序。不会接管或重启。")
    if not phase or not count.isdigit() or active not in ("yes", "no"):
        raise RuntimeError("无法识别 ethercat master 的输出，请核对 IgH 版本。")
    if phase != "idle" or link != "up":
        return False, "主站尚未就绪或 Link 未接通，请检查 enp3s0 网线和机器人电源。"
    if int(count) != EXPECTED:
        return False, f"Link UP，主站发现 {count}/{EXPECTED} 个从站，请检查供电与从站接线。"
    return True, "Link UP，8 个从站已响应。"


def prepare_link(notify, cancel, *, check_only=False):
    """Run off the HTTP thread. Never cycle a live master or change network profiles."""
    if not sys.platform.startswith("linux"):
        raise RuntimeError("EtherCAT 通信检查仅支持 Linux 工控机。")
    if cancel.is_set():
        return
    if DEVICE.is_char_device():
        notify("已找到 /dev/EtherCAT0，沿用当前主站，正在读取链路状态。")
    elif MASTER.exists():
        notify("主站模块已加载，等待 /dev/EtherCAT0。不会重复启动。")
    else:
        check_start_target()
        if check_only:
            raise RuntimeError("主站未启动。enp3s0 配置匹配，实机页面确认连接时可自动启动。")
        notify("已核对 enp3s0 的 PCI 和 MAC，正在启动 EtherCAT 主站。")
        if cancel.is_set():
            return
        if not MASTER.exists() and not DEVICE.exists():
            run(SYSTEMCTL, "--no-block", "start", SERVICE, privileged=True)

    deadline = time.monotonic() + (0 if check_only else SCAN_SECONDS)
    last = None
    while not cancel.is_set():
        status = "未找到 /dev/EtherCAT0，请检查 systemctl status ethercat 及主站驱动。"
        if DEVICE.is_char_device():
            ready, status = master_state(run(ETHERCAT, "master", "-m", "0", privileged=True))
            if ready and not cancel.is_set():
                # Master count can precede completion of the slave identity scan.
                listing = run(ETHERCAT, "slaves", "-m", "0", privileged=True)
                positions = [m[1] for row in listing.splitlines()
                             if (m := re.match(r"\s*(\d+)\s+\d+:\d+\s+\S+\s+[+-]\s+\S+", row))]
                if positions == [str(i) for i in range(EXPECTED)]:
                    notify("EtherCAT 主站空闲，Link UP，位置 0–7 共 8 个从站已识别。")
                    return
                status = f"已识别 {len(positions)}/{EXPECTED} 个从站，等待主站完成扫描。"
        if check_only or time.monotonic() >= deadline:
            raise RuntimeError(status)
        if last != status:
            notify("等待通信。" + status)
            last = status
        cancel.wait(0.4)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="只读检查机器人专用网口与 EtherCAT 主站")
    parser.add_argument("--check", required=True, action="store_true")
    parser.parse_args()
    try:
        prepare_link(print, threading.Event(), check_only=True)
    except (RuntimeError, OSError, ValueError) as exc:
        raise SystemExit(str(exc))
