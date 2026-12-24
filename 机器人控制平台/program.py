"""Compile immutable execution snapshots and walk their branches lazily."""
import math

WORKPIECE_PORTS = (8, 9)
INTERLOCKED_PORTS = WORKPIECE_PORTS + (4, 5)

MOTIONS = {"MOVEJ", "PTP", "MOVEL", "MOVEC", "MOVES", "MOVEPATH",
           "MOVELREL", "MOVEJREL", "JOG", "JOINT"}


def number(n):
    return type(n) in (int, float) and math.isfinite(n)


def vector(v):
    if not isinstance(v, list) or len(v) != 6 or not all(number(x) for x in v):
        raise ValueError("需要六个有限数值。")
    return v


def check_io(item):
    if type(item.get("port")) is not int or not 0 <= item["port"] <= 15 or type(item.get("on")) is not bool:
        raise ValueError("I/O 需要通道 0–15 和开关值。")


def lookup(items, kind):
    if not isinstance(items, list):
        raise ValueError(kind + "列表无效。")
    result = {}
    for item in items:
        if not isinstance(item, dict) or not isinstance(item.get("id"), str) or not item["id"] or item["id"] in result:
            raise ValueError(kind + "编号缺失或重复。")
        result[item["id"]] = item
    return result


def point_text(values):
    return " ".join(format(x, ".17g") for point in values for x in point)


def needs_servo(steps):
    return any(r["motion"] for r in steps)


class LineError(ValueError):
    pass


def compile_program(data):
    points = lookup(data.get("points", []), "点位")
    routes = lookup(data.get("routes", []), "路线")
    routines = lookup(data.get("routines", []), "子程序")
    scale = data.get("override", 1)
    if not number(scale) or scale <= 0:
        raise ValueError("倍率必须为正数。")
    positions, resolved, compiled = {}, {}, {}

    def index(rows, parents=()):
        if not isinstance(rows, list) or len(parents) > 24:
            raise ValueError("流程结构无效或嵌套超过 24 层。")
        for i, item in enumerate(rows):
            if not isinstance(item, dict):
                raise ValueError("指令格式不正确。")
            uid = item.get("id")
            if not isinstance(uid, str) or not 0 < len(uid) <= 80 or uid in positions or len(positions) >= 2000:
                raise ValueError("指令编号缺失、重复或程序超过 2000 条。")
            path = ((rows, i),) + parents
            positions[uid] = len(positions) + 1, path
            if item.get("type") == "IF":
                for arm in ("then", "else"):
                    index(item.get(arm, []), path)
            if item.get("type") == "REPEAT":
                index(item.get("body", []), path)

    entry = data.get("steps")
    index(entry)
    for routine in routines.values():
        index(routine.get("steps"))
    if "startId" in data or "onlyId" in data:
        key = data.get("onlyId", data.get("startId"))
        if key not in positions or ("startId" in data and "onlyId" in data):
            raise ValueError("请选择一条有效的起始指令。")
        _, path = positions[key]
        # Starting inside an arm enters it directly, then rejoins its parent.
        entry = [path[0][0][path[0][1]]]
        if "startId" in data:
            for rows, i in path:
                entry.extend(rows[i+1:])
    if not entry:
        raise ValueError("请先添加程序指令。")

    def point(ref, key="pose"):
        if ref not in points:
            raise ValueError("请先选择有效的示教点。")
        if key == "q" and not points[ref].get("q"):
            raise ValueError("关节运动需要含 J1–J6 的示教点。")
        return vector(points[ref].get(key))

    def route(ref):
        if ref not in routes:
            raise ValueError("请先选择有效的路线。")
        if ref not in resolved:
            item = routes[ref]
            values = item.get("poses")
            if values is None:
                values = [point(k) for k in item.get("refs", [])]
            if not isinstance(values, list) or not 1 <= len(values) <= 20000:
                raise ValueError("每条路线应含 1 至 20000 个点。")
            resolved[ref] = [vector(v) for v in values]
        return resolved[ref]

    def block(items, stack=(), depth=0):
        if depth > 48:
            raise ValueError("调用和嵌套过深，请拆分程序。")
        result = []
        for item in items:
            k, uid = item.get("type"), item["id"]
            line = positions[uid][0]
            row = {"id": uid, "type": k, "line": line, "motion": False,
                   "breakpoint": item.get("breakpoint") is True}
            try:
                if k in MOTIONS:
                    speed = item.get("speed")
                    if not number(speed) or speed <= 0 or not number(speed * scale):
                        raise ValueError("速度必须为有限正数。")
                    row.update(speed=speed*scale, motion=True)
                    if k in ("JOG", "JOINT", "MOVELREL", "MOVEJREL"):
                        values = [vector(item.get("delta"))]
                        if k in ("JOG", "JOINT") and sum(x != 0 for x in values[0]) != 1:
                            raise ValueError("请选择一个点动轴并输入非零步距。")
                    elif k in ("MOVEJ", "PTP"):
                        values = [point(item.get("target"), "q")]
                    elif k == "MOVEL":
                        values = [point(item.get("target"))]
                    elif k == "MOVEC":
                        values = [point(item.get("via")), point(item.get("target"))]
                    else:
                        values = route(item.get("route"))
                        if k == "MOVES" and len(values) < 2:
                            raise ValueError("样条需要至少两个目标点。")
                    row["values"] = values
                elif k == "WAIT":
                    ms = item.get("ms")
                    if not number(ms) or ms < 0:
                        raise ValueError("等待时长应为非负毫秒数。")
                    row["ms"] = ms
                elif k in ("DO", "IF", "WAITDI"):
                    check_io(item)
                    row.update(port=item["port"], on=item["on"])
                    if k == "WAITDI":
                        limit = item.get("timeout", 0)
                        if not number(limit) or limit < 0:
                            raise ValueError("等待输入的超时必须为非负毫秒数。")
                        row.update(source="DI", timeout=limit)
                    elif k == "IF":
                        if item.get("source") not in ("DI", "DO"):
                            raise ValueError("条件来源须为 DI 或 DO。")
                        row["source"] = item["source"]
                        for arm in ("then", "else"):
                            row[arm] = block(item.get(arm, []), stack, depth+1)
                        row["motion"] = needs_servo(row["then"]) or needs_servo(row["else"])
                elif k == "REPEAT":
                    count = item.get("count")
                    if type(count) is not int or not 1 <= count <= 10000:
                        raise ValueError("循环次数应为 1–10000 的整数。")
                    if not item.get("body"):
                        raise ValueError("请先在循环内添加指令。")
                    row.update(count=count, body=block(item["body"], stack, depth+1))
                    row["motion"] = needs_servo(row["body"])
                elif k == "CALL":
                    ref = item.get("routine")
                    if ref not in routines:
                        raise ValueError("请选择子程序。")
                    if ref in stack:
                        raise ValueError("检测到递归调用，请检查子程序引用。")
                    if not routines[ref]["steps"]:
                        raise ValueError("所选子程序没有指令。")
                    if ref not in compiled:
                        compiled[ref] = block(routines[ref]["steps"], stack+(ref,), depth+1)
                    row.update(body=compiled[ref], name=routines[ref].get("name", ref),
                               motion=needs_servo(compiled[ref]))
                else:
                    raise ValueError("未知指令。")
            except LineError:
                raise
            except (ValueError, TypeError, KeyError, OverflowError) as exc:
                raise LineError(f"第 {line} 行 {k} · {exc}") from exc
            result.append(row)
        return result

    return block(entry)


def condition(row, sample):
    key = "inputs" if row["source"] == "DI" else "outputs"
    if not sample.get("io_ready") or sample.get(key) is None:
        raise ValueError("I/O 未就绪，无法读取信号。")
    return bool(sample[key] & (1 << row["port"])) == row["on"]


class Cursor:
    """One frame per nested block. Never materialize expanded loops."""
    def __init__(self, rows):
        self.frames = [[rows, 0, 1]]

    def take(self):
        if not self.frames:
            return None
        rows, i, left = self.frames[-1]
        if i+1 < len(rows):
            self.frames[-1][1] += 1
        elif left > 1:
            self.frames[-1] = [rows, 0, left-1]
        else:
            self.frames.pop()
        return rows[i]

    def enter(self, row, sample):
        kind = row["type"]
        if kind == "IF":
            arm = "then" if condition(row, sample) else "else"
            if row[arm]:
                self.frames.append([row[arm], 0, 1])
            return "IF → " + arm.upper()
        if kind in ("REPEAT", "CALL"):
            self.frames.append([row["body"], 0, row.get("count", 1)])
            return "CALL " + str(row["name"]) if kind == "CALL" else f"REPEAT × {row['count']}"
        return kind


def preview_rows(steps, sample):
    sample = dict(sample)
    cursor = Cursor(steps)
    for _ in range(10000):
        row = cursor.take()
        if row is None:
            return
        label = cursor.enter(row, sample)
        if row["type"] == "WAIT":
            label = f"WAIT {row['ms']} ms"
        elif row["type"] in ("DO", "WAITDI"):
            port = row["port"]
            mask = 1 << port
            if row["type"] == "DO":
                key = "outputs"
                if row["on"] and port in INTERLOCKED_PORTS:
                    sample[key] = (sample.get(key) or 0) & ~(1 << (port ^ 1))
            else:
                key = "inputs"
                limit = f"超时 {row['timeout']} ms" if row["timeout"] else "无超时"
                target = "ON" if row["on"] else "OFF"
                label = f"WAITDI（假设 DI{port} = {target}，{limit}）"
            sample[key] = ((sample.get(key) or 0) & ~mask) | (mask if row["on"] else 0)
        yield row, label
    if cursor.frames:
        raise ValueError("展开后超过 10000 步，请选择单段预览。")


class Program:
    """An execution snapshot advances only after the preceding action completes."""
    def __init__(self, steps, single):
        self.cursor = Cursor(steps)
        self.row = None
        self.ack = self.motion = self.offset = self.count = 0
        self.due = None
        self.pause_requested = single
        self.paused = self.before = False
        self.reason = ""

    def status(self):
        row = self.row or {}
        return {"active": True, "paused": self.paused, "pausing": self.pause_requested,
                "id": row.get("id"), "line": row.get("line"), "count": self.count,
                "type": row.get("type", ""), "uploaded": self.offset, "reason": self.reason}

    def resume(self, single):
        if not self.paused:
            raise ValueError("请等待程序暂停。")
        self.paused = False
        self.pause_requested = single
        self.reason = ""
        if not self.before:
            self.row = None

    def upload(self, send):
        values = self.row["values"]
        if self.offset < len(values):
            part = values[self.offset:self.offset+16]
            self.ack = send(f"stage {self.offset} {len(part)} " + point_text(part))
            self.offset += len(part)
        else:
            self.motion = self.ack = send(f"move {self.row['type']} {self.row['speed']:.17g} {len(values)}")

    def acknowledge(self, ticket, send):
        if self.ack != ticket:
            return
        self.ack = 0
        if self.row["type"] in MOTIONS and not self.motion:
            self.upload(send)

    def waiting(self, sample, now):
        r = self.row
        if self.motion and sample["completed"] != self.motion:
            return True
        if r["type"] == "WAITDI":
            if condition(r, sample):
                return False
            if self.due is not None and now >= self.due:
                raise ValueError(self.reason + "超时。")
            return True
        if self.due is not None and now < self.due:
            return True
        if r["type"] == "DO":
            if not sample["io_ready"]:
                raise ValueError("数字输出模块离线。")
            if bool(sample["outputs"] & (1 << r["port"])) != r["on"]:
                if now >= self.output_timeout:
                    raise ValueError("未收到对应的 DO 发送状态。")
                return True
        return False

    def advance(self, sample, now, send, note):
        if self.ack or self.paused:
            return True
        if self.row and not self.before:
            if self.waiting(sample, now):
                return True
            self.motion = self.offset = 0
            self.due = None
            self.reason = ""
            if not self.cursor.frames:
                return False
            if self.pause_requested:
                self.paused = True
                self.pause_requested = False
                self.reason = "本行已完成"
                return True
        if not self.before:
            self.row = self.cursor.take()
            if self.row is None:
                return False
            if self.row["breakpoint"] and not self.pause_requested:
                self.before = self.paused = True
                self.reason = "断点 · 本行尚未执行"
                return True
        self.before = False
        self.count += 1
        r = self.row
        k = r["type"]
        if k in MOTIONS:
            if not sample["enabled"] or sample["phase"] != "idle":
                raise ValueError("运动前请先使能伺服并等待空闲。")
            self.upload(send)
        elif k == "DO":
            if not sample["io_ready"]:
                raise ValueError("输出模块未就绪。")
            self.ack = send(f"out {r['port']} {int(r['on'])}")
            self.output_timeout = now + 2
            note(f"DO{r['port']} → " + ("ON" if r["on"] else "OFF"))
        elif k == "WAIT":
            self.due = now + r["ms"] / 1000
        elif k == "WAITDI":
            self.due = now + r["timeout"]/1000 if r["timeout"] else None
            self.reason = f"等待 DI{r['port']} = " + ("ON" if r["on"] else "OFF")
        else:
            label = self.cursor.enter(r, sample)
            note(f"第 {r['line']} 行 " + label)
        return True

