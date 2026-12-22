"""Optional ESTURN front end for SEURobotArm v1.0. No independent controller."""
import hashlib
import json
import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/citrus.svg": ("citrus.svg", "image/svg+xml"),
    "/gyh.png": ("gyh.png", "image/png"),
}
for suffix, names, kind in [
    ("js", "panel projects editor manual drawing robot_view points preview studio gyh-lines gyh workspace", "javascript"),
    ("css", "studio gyh workspace drive", "css"),
]:
    for stem in names.split():
        name = stem + "." + suffix
        ASSETS["/" + name] = (name, "text/" + kind + "; charset=utf-8")


def check():
    if sys.version_info < (3, 8):
        raise SystemExit("需要 Python 3.8 或更新版本。")
    files = json.loads((HERE / "upstream.json").read_text(encoding="utf-8"))
    missing, different = [], []
    for name, expected in files.items():
        path = ROOT / name
        if not path.is_file():
            missing.append(name)
        elif hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest() != expected:
            different.append(name)
    for name, _ in ASSETS.values():
        if not (HERE / name).is_file():
            missing.append("esturn/" + name)
    if not (ROOT / "dh-reference.jpg").is_file():
        missing.append("dh-reference.jpg")
    if missing or different:
        if missing:
            print("未找到文件", ", ".join(missing), file=sys.stderr)
        if different:
            print("与 v1.0 基线不同", ", ".join(different), file=sys.stderr)
        raise SystemExit("未启动。请把完整 esturn 目录放到原版 v1.0 (92f3808) 的 panel_server.py 旁。"
                         "若有现场修改，请保留原工程并先核对差异。")
    print("ESTURN UI · 已匹配 SEURobotArm v1.0 (92f3808) 接口与源文件。未检查总线或硬件。")
    binary = ROOT / ("panel_sim.exe" if os.name == "nt" else "panel_engine")
    if not binary.is_file() or not os.access(binary, os.X_OK):
        raise SystemExit("未找到可执行的原版内核 " + binary.name + "。请使用完整安装包或按上游说明编译。")


def handler(base):
    class EsturnHandler(base):
        def do_GET(self):
            if self.path not in ASSETS:
                return super().do_GET()
            if not self.allowed():
                return self.respond(403, {"error": "仅允许本机访问。"})
            name, mime = ASSETS[self.path]
            data = (HERE / name).read_bytes()
            if self.path == "/":
                data = data.replace(b"__PANEL_KEY__", self.server.key.encode())
            self.respond(200, data, mime)
    return EsturnHandler


def main():
    check()
    if sys.argv[1:] == ["--check"]:
        return
    sys.path.insert(0, str(ROOT))
    import panel_server
    # Keep the original argument checks, bind address, POST methods and teardown.
    panel_server.Handler = handler(panel_server.Handler)
    panel_server.main()


if __name__ == "__main__":
    main()
