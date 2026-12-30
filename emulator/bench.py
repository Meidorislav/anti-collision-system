"""One clocked STM32 session and a separate, synthetic hoist. SI units."""

import csv
import io
import math
import select
import struct
import subprocess
import time
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parent
HZ = 32
DT = 1 / HZ
BOOT, RESET, BIND, SKIP, SILENCE, BROKEN, BAD_POSE, STOPPED, FEEDBACK, SELFTEST, OLD_POSE = (
    1 << n for n in range(11)
)
FAULTS = ("encoder", "pair", "silence", "pose", "old_pose", "feedback", "brake", "selftest")
STATUS = [
    "OK",
    "BAD_CONFIG",
    "BAD_TIME",
    "STALE",
    "SENSOR_FAULT",
    "LOST_REFERENCE",
    "AMBIGUOUS_WRAP",
    "RATE_EXCEEDED",
    "OVERFLOW",
    "OUT_OF_RANGE",
    "NEED_SAMPLE",
    "INCONSISTENT_STOP",
    "BAD_GEOMETRY",
    "NO_BRAKING",
    "NO_WORKSPACE",
    "RESET_DENIED",
    "STOP_REQUIRED",
    "SELF_TEST_FAILED",
    "CYCLE_OVERRUN",
]
FIELDS = [
    "seq",
    "tick",
    "status",
    "decision",
    "hazards",
    "blocked",
    "bound",
    "first",
    "fault",
    "action",
    "interlock",
    "raw",
    "phase",
    "area",
    "direction",
    "height",
    "velocity",
    "down",
    "up",
    "below",
    "above",
    "gap",
    "part",
    "error",
    "age",
    "firstTick",
    "faultTick",
    "counts",
]
ZONES = (2, 15, 19, 25, 36)
GRAY = (0, 1, 3, 2)


class LinkError(RuntimeError):
    pass


class Board:
    """One outstanding binary frame at a time. No host files exposed to the guest."""

    def __init__(self, qemu):
        self.seq = 0
        self.proc = subprocess.Popen(
            [
                qemu,
                "-M",
                "olimex-stm32-h405",
                "-nographic",
                "-monitor",
                "none",
                "-serial",
                "stdio",
                "-icount",
                "shift=0,sleep=off",
                "-kernel",
                str(ROOT / "build/board.elf"),
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            bufsize=0,
        )
        try:
            if self.read(4) != b"ACS1":
                raise LinkError("Нет приветствия STM32")
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        self.proc.stdin.close()
        self.proc.stdout.close()

    def read(self, n):
        data = bytearray()
        deadline = time.monotonic() + 2
        while len(data) < n:
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([self.proc.stdout], [], [], left)[0]:
                raise LinkError("STM32 не отвечает по USART1")
            chunk = self.proc.stdout.read(n - len(data))
            if not chunk:
                raise LinkError("QEMU завершился")
            data.extend(chunk)
        return data

    def exchange(self, flags, counts, extension, angles, zones, edges):
        self.seq += 1
        # Absolute winding is available only at independent calibration.
        anchor = counts if flags & (BOOT | BIND) else 0
        body = (
            struct.pack(
                "<4s12i",
                b"ACS1",
                self.seq,
                flags,
                anchor,
                round(extension * 1000),
                *(round(a * 1e6) for a in angles),
                *(round(h * 1000) for h in zones),
                len(edges),
            )
            + edges
        )
        packet = body + struct.pack("<I", sum(body))
        if self.proc.stdin.write(packet) != len(packet):
            raise LinkError("Обрыв передачи")
        data = self.read(8 + 4 * len(FIELDS))
        magic, *words, check = struct.unpack("<4s29i", data)
        if magic != b"ACS1" or words[0] != self.seq or check != sum(data[:-4]):
            raise LinkError("Некорректный ответ STM32")
        result = dict(zip(FIELDS, words, strict=True))
        for key in ("status", "fault", "action"):
            if not 0 <= result[key] < len(STATUS):
                raise LinkError("Неизвестный статус платы")
            result[key] = STATUS[result[key]]
        for k in ("height", "velocity", "down", "up", "below", "above", "gap", "error", "age"):
            result[k] = result[k] / 1000 if result["status"] == "OK" else None
        return result


def winding(height):
    """Inverse of a five-layer 10:1 reeving, 32 drum turns per layer."""
    for layer in range(5):
        step = math.pi * (0.8 + 0.04 * layer) / 10
        if height <= 32 * step:
            return round((layer * 32 + height / step) * 1024)
        height -= 32 * step
    raise ValueError("Высота вне диапазона барабана")


def transitions(start, end):
    direction = 1 if end > start else -1
    ab = [GRAY[count % 4] for count in range(start + direction, end + direction, direction)]
    return bytes(bits | ((bits ^ 3) << 2) for bits in ab)


def approach(current, target, step):
    return min(target, current + step) if target > current else max(target, current - step)


def number(value, lower, upper):
    if type(value) not in (int, float) or not lower <= value <= upper:
        raise ValueError(f"Допустимый диапазон от {lower} до {upper}")
    return float(value)


class Bench:
    def __init__(self, qemu="qemu-system-arm", height=11, zones=ZONES):
        self.qemu = qemu
        self.board = None
        self.log = deque(maxlen=200)
        self.trace = deque(maxlen=20000)
        self.history = deque(maxlen=320)
        self.session = 0
        self.restart(height, zones)

    def close(self):
        if self.board:
            self.board.close()

    def restart(self, height, zones):
        # Validate in a separate guest so an invalid edit cannot destroy the running setup.
        height = number(height, 0, 42)
        if not isinstance(zones, (tuple, list)) or len(zones) != 5:
            raise ValueError("Требуются пять точек")
        zones = tuple(round(number(h, 0, 40), 3) for h in zones)
        counts = winding(height)
        candidate = Board(self.qemu)
        try:
            boot = candidate.exchange(BOOT | STOPPED | FEEDBACK, counts, 0, (0, 0), zones, b"")
            if boot["action"] != "OK":
                raise ValueError("Плата отклонила конфигурацию · " + boot["action"])
            first = candidate.exchange(STOPPED | FEEDBACK, counts, 0, (0, 0), zones, b"")
            if first["status"] != "OK" or not first["blocked"]:
                raise LinkError("Не пройдена начальная проверка")
        except BaseException:
            candidate.close()
            raise
        self.close()
        self.board = candidate
        self.session += 1
        self.zones, self.h, self.counts = zones, height, counts
        self.angles = [0.0, 0.0]
        self.goals = [0.0, 0.0]
        self.x = self.x_goal = self.v = self.command = 0.0
        self.faults = set()
        self.feedback = True
        self.ack = False
        self.delay = 0
        self.paused = False
        self.link_error = None
        self.factor = 1
        self.lines = transitions(counts - 1, counts)
        self.history.clear()
        self.state = first
        self.record("Пуск STM32 · блокировка включена")

    def record(self, message):
        a = self.state
        row = dict(
            session=self.session,
            time=a["tick"] / HZ,
            **a,
            acknowledged=int(self.ack),
            actual=round(self.h, 6),
            speed=round(self.v, 6),
            request=self.command,
            feedback=int(self.feedback),
            angle1=round(math.degrees(self.angles[0]), 3),
            angle2=round(math.degrees(self.angles[1]), 3),
            extension=round(self.x, 3),
            injected=" ".join(sorted(self.faults)),
            zones=" ".join(map(str, self.zones)),
            event=message,
        )
        self.trace.append(row)
        point = [a["tick"], row["speed"], a["velocity"], a["blocked"]]
        if self.history and self.history[-1][0] == a["tick"]:
            self.history[-1] = point
        else:
            self.history.append(point)
        if message:
            self.log.appendleft([self.session, a["tick"], message, a["blocked"]])

    @staticmethod
    def csv(rows):
        out = io.StringIO()
        writer = csv.DictWriter(out, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
        return out.getvalue()

    def stop(self):
        self.command = 0
        self.goals = self.angles.copy()
        self.x_goal = self.x

    def _move(self):
        blocked = bool(self.state["blocked"])
        self.feedback = blocked and "feedback" not in self.faults
        if not self.feedback:
            self.delay = 0
        else:
            self.delay += 1
        # One output interval and three brake intervals, then deceleration.
        if self.feedback:
            if self.delay <= 4 or "brake" in self.faults:
                target = self.v
            else:
                target = 0
        elif blocked:
            target = self.v
        else:
            target = self.command
        braking = target == 0
        rate = (2.5 if self.v > 0 else 2.0) if braking else 1.6
        new = approach(self.v, target, rate * DT)
        span = min(DT, abs(self.v / rate)) if braking else DT
        self.h += span * (self.v + new) / 2
        self.v = new
        if self.h < 0 or self.h > 42:
            self.h = min(42, max(0, self.h))
            self.v = 0
        if not blocked:
            self.angles = [approach(a, b, 0.55 * DT) for a, b in zip(self.angles, self.goals)]
            self.x = approach(self.x, self.x_goal, 0.4 * DT)

    def step(self, action=0, message=""):
        if self.link_error:
            raise LinkError(self.link_error)
        before = self.state
        start = self.counts
        for _ in range(2 if action & SKIP else 1):
            self._move()
        self.counts = winding(self.h)
        edges = transitions(start, self.counts)
        if "pair" in self.faults:
            edges = bytes([0]) + edges[1:]
        if edges:
            self.lines = (self.lines + edges)[-16:]
        elif not self.lines[-1]:
            self.lines = transitions(self.counts - 1, self.counts)
        f = action
        for name, flag in (
            ("encoder", BROKEN),
            ("silence", SILENCE),
            ("pose", BAD_POSE),
            ("old_pose", OLD_POSE),
            ("selftest", SELFTEST),
        ):
            if name in self.faults:
                f |= flag
        if self.feedback:
            f |= FEEDBACK
        if self.v == 0:
            f |= STOPPED
        try:
            a = self.board.exchange(f, self.counts, self.x, self.angles, self.zones, edges)
        except (OSError, LinkError) as exc:
            self.stop()
            self.paused = True
            self.link_error = str(exc)
            self.state = dict(
                before,
                blocked=1,
                status="LINK_DOWN",
                decision=0,
                hazards=0,
                height=None,
                velocity=None,
                down=None,
                up=None,
                gap=None,
                below=None,
                above=None,
                age=None,
                error=None,
            )
            self.record("Потеря связи с QEMU · требуется перезапуск")
            raise LinkError(self.link_error) from exc
        self.state = a
        if not a["blocked"] or any(
            a[key] != before[key] for key in ("first", "fault", "interlock")
        ):
            self.ack = False
        if a["blocked"]:
            self.stop()  # never replay a pre-trip motion command after reset
        events = [message] if message else []
        if action & (RESET | BIND):
            events.append(("Сброс" if action & RESET else "Привязка") + " · " + a["action"])
        if a["status"] != before["status"]:
            events.append(a["status"])
        if a["hazards"] != before["hazards"]:
            events.append(
                " + ".join(
                    label
                    for mask, label in (
                        (1, "Нижняя граница"),
                        (2, "Верхняя граница"),
                        (4, "Запретная зона"),
                        (8, "Балкон"),
                    )
                    if a["hazards"] & mask
                )
                or "Текущая угроза исчезла"
            )
        if a["interlock"] != before["interlock"]:
            events.append(
                {
                    0: "Диагностика пройдена",
                    1: "Нет подтверждения выхода",
                    2: "Останов не подтверждён",
                    3: "Нет подтверждений выхода и останова",
                }[a["interlock"]]
            )
        if a["blocked"] != before["blocked"]:
            events.append("Запрет включён" if a["blocked"] else "Запрет снят")
        if self.trace[-1]["feedback"] != int(self.feedback):
            events.append("Выход активен" if self.feedback else "Выход снят")
        if self.v == 0 and self.trace[-1]["speed"]:
            events.append("Останов подтверждён")
        self.record(" · ".join(events))
        return a

    def control(self, op, value=None):
        if op == "scene":
            if not isinstance(value, dict):
                raise ValueError("Укажите высоту и точки")
            self.restart(number(value.get("height"), 0.1, 40), value.get("zones"))
            return
        if op == "restart":
            self.restart(self.h, self.zones)
            return
        if self.link_error:
            raise LinkError(self.link_error)
        if op in ("reset", "bind", "skip", "step"):
            if op == "step" and not self.paused:
                raise ValueError("Сначала включите паузу")
            result = self.step(
                {"reset": RESET, "bind": BIND, "skip": SKIP, "step": 0}[op],
                "Пропуск цикла" if op == "skip" else "",
            )
            if result["action"] != "OK":
                raise ValueError("Команда отклонена · " + result["action"])
            return
        if op in ("drive", "pose") and self.state["blocked"]:
            raise ValueError("Движение заблокировано")
        if op == "drive":
            self.command = number(value, -2, 2)
            event = f"Задание лебёдки {self.command:+.2f} м/с"
        elif op == "pose":
            if not isinstance(value, list) or len(value) != 3:
                raise ValueError("Укажите оба угла и выдвижение")
            angles = [math.radians(number(v, -45, 75)) for v in value[:2]]
            self.x_goal = number(value[2], 0, 1.4)
            self.goals = angles
            event = "Задание положения штропов"
        elif op == "ack":
            a = self.state
            if not (a["first"] or a["fault"] != "OK" or a["interlock"]):
                raise ValueError("Нет аварийного сообщения")
            self.ack = True
            event = "Сообщение прочитано"
        elif op == "stop":
            self.stop()
            event = "Команда останова"
        elif op == "pause" and type(value) is bool:
            self.paused = value
            event = "Пауза" if value else "Продолжение"
        elif op == "speed" and number(value, 0.5, 4) in (0.5, 1, 2, 4):
            self.factor = value
            event = f"Темп ×{value}"
        elif op == "fault" and isinstance(value, dict):
            name, enabled = value.get("name"), value.get("on")
            if name not in FAULTS or type(enabled) is not bool:
                raise ValueError("Некорректный отказ")
            (self.faults.add if enabled else self.faults.discard)(name)
            event = ("Введён отказ · " if enabled else "Устранён отказ · ") + name
        elif op == "heal":
            self.faults.clear()
            event = "Отказы устранены"
        else:
            raise ValueError("Некорректная команда")
        self.record(event)

    def snapshot(self):
        return {
            "a": self.state,
            "ack": self.ack,
            "session": self.session,
            "zones": self.zones,
            "h": self.h,
            "v": self.v,
            "cmd": self.command,
            "angles": list(map(math.degrees, self.angles)),
            "targets": [*map(math.degrees, self.goals), self.x_goal],
            "x": self.x,
            "feedback": self.feedback,
            "faults": sorted(self.faults),
            "log": list(self.log)[:20],
            "history": list(self.history)[-160:],
            "lines": list(self.lines),
            "paused": self.paused,
            "factor": self.factor,
            "linkError": self.link_error,
            "pid": self.board.proc.pid,
            "turns": self.counts / 1024,
            "layer": 1 + self.counts // 32768,
        }
