"""Integration tests against a fresh Cortex-M4 process for each experiment."""

import csv
import http.client
import io
import json
import os
import threading
import unittest

from bench import GRAY, ZONES, Bench, LinkError
from panel import Panel


class BoardTests(unittest.TestCase):
    def setUp(self):
        self.b = Bench(os.getenv("QEMU", "qemu-system-arm"))
        self.addCleanup(self.b.close)

    def advance(self, ticks):
        for _ in range(ticks):
            self.b.step()
        return self.b.state

    def test_locked_boot_and_manual_reset(self):
        b = self.b
        self.assertTrue(b.state["blocked"])
        with self.assertRaises(ValueError):
            b.control("drive", 2)
        b.control("reset")
        b.step()
        self.assertFalse(b.state["blocked"] or b.feedback)
        b.control("pause", True)
        t = b.state["tick"]
        b.control("step")
        self.assertEqual(b.state["tick"], t + 1)
        b.control("skip")
        self.assertEqual(b.state["tick"], t + 3)
        self.assertEqual(b.state["fault"], "CYCLE_OVERRUN")
        self.assertTrue(b.state["blocked"])
        b.control("ack")
        self.assertTrue(b.ack and b.state["blocked"])
        b.control("reset")
        self.assertFalse(b.ack or b.state["blocked"])

    def test_braking_and_latch(self):
        b = self.b
        for h, speed, hazard, limit in [
            (11, 2, 2, 15),
            (6, -2, 1, 2),
            (29, -2, 1, 25),
            (32, 2, 2, 36),
        ]:
            with self.subTest(h=h):
                b.restart(h, ZONES)
                b.control("reset")
                b.control("drive", speed)
                for _ in range(150):
                    if b.step()["blocked"]:
                        break
                self.assertEqual(b.state["first"], hazard)
                trip = b.h
                self.assertGreater(b.v * speed, 0)
                a = self.advance(50)
                self.assertEqual(a["interlock"], 0)
                self.assertEqual(a["fault"], "OK")
                self.assertTrue(a["blocked"] and b.feedback)
                self.assertGreater((b.h - trip) * speed, 0)
                self.assertGreater((limit - b.h) * speed, 0)
                self.assertEqual(b.v, 0)
                b.control("reset")
                self.assertFalse(b.state["blocked"])
                self.assertEqual(b.command, 0)

    def test_lift_clear_of_railing(self):
        b = self.b
        for start in (25.65, 25.81003125, 29):
            with self.subTest(start=start):
                b.restart(start, ZONES)
                b.control("reset")
                b.control("drive", 2)
                for _ in range(220):
                    a = b.step()
                    self.assertEqual(a["status"], "OK")
                    self.assertGreater(a["gap"], 0.30)
                    if a["blocked"]:
                        break
                self.assertEqual(a["first"], 2)
                self.assertGreater(b.h, 34)
                self.advance(45)
                self.assertEqual(b.v, 0)
                self.assertLess(b.h, 36)

    def test_pose_hazards_during_vertical_motion(self):
        b = self.b
        for h, speed, target in [
            (29, -2, [30, 30, 0.1]),
            (25.65, 2, [35, 15, 0.8]),
            (25.65, 0, [0, 0, 1.4]),
            (25.65, 0, [0, 35, 0]),
        ]:
            with self.subTest(h=h, speed=speed, target=target):
                b.restart(h, ZONES)
                b.control("reset")
                b.control("drive", speed)
                b.control("pose", target)
                for _ in range(100):
                    a = b.step()
                    if a["blocked"]:
                        break
                self.assertEqual(a["first"], 8)
                self.assertLessEqual(a["gap"], 0.30)
                # Check the interlock contract against the independent plant.
                pose = (b.x, *b.angles)
                b.control("fault", {"name": "brake", "on": True})
                self.advance(5)
                self.assertEqual((b.x, *b.angles), pose)
                b.control("heal")
                self.assertTrue(self.advance(45)["blocked"])
                self.assertEqual(b.v, 0)

    def test_encoder_both_directions_all_layers(self):
        b = self.b
        # Independently computed heights at 32, 64, 96 and 128 revolutions.
        for h in (8.04248, 16.48708, 25.33380, 34.58265):
            for d in (-1, 1):
                with self.subTest(h=h, d=d):
                    b.restart(h - d * 0.08, (1, 18, 20, 25, 38) if h < 20 else (1, 15, 19, 24, 38))
                    b.control("reset")
                    b.control("drive", d * 0.5)
                    start = b.counts
                    for _ in range(14):
                        a = b.step()
                        self.assertEqual(a["raw"], b.counts % 65536)
                        self.assertEqual(a["counts"], b.counts)
                        self.assertEqual(a["phase"], GRAY[b.counts % 4])
                        self.assertAlmostEqual(a["height"], b.h, delta=0.0007)
                    self.assertEqual(b.counts // 32768 - start // 32768, d)

    def test_pose_sweep(self):
        b = self.b
        b.restart(25.65, ZONES)
        b.control("reset")
        b.control("pose", [35, 15, 0.8])
        a = self.advance(40)
        self.assertTrue(a["first"] & 8)
        self.assertLessEqual(a["gap"], 0.30)
        self.assertGreater(b.x, 0)
        with self.assertRaises(ValueError):
            b.control("reset")

    def test_encoder_faults_require_new_reference(self):
        b = self.b
        for kind in ("pair", "encoder", "silence"):
            with self.subTest(kind=kind):
                b.restart(11, ZONES)
                b.control("reset")
                b.control("drive", 1)
                self.advance(10)
                b.control("fault", {"name": kind, "on": True})
                a = self.advance(26)
                self.assertFalse(a["bound"])
                self.assertTrue(a["blocked"])
                self.assertIsNone(a["height"])
                with self.assertRaises(ValueError):
                    b.control("bind")
                b.control("heal")
                with self.assertRaises(ValueError):
                    b.control("reset")
                b.control("bind")
                self.assertTrue(b.state["blocked"])
                b.control("reset")
                self.assertAlmostEqual(b.state["height"], b.h, delta=0.0007)

    def test_pose_faults_and_selftest(self):
        b = self.b
        for kind, fault in [("pose", "SENSOR_FAULT"), ("old_pose", "STALE")]:
            b.control("reset")
            b.control("fault", {"name": kind, "on": True})
            self.assertEqual(self.advance(4)["fault"], fault)
            b.control("heal")
            self.assertTrue(b.step()["blocked"])
            b.control("fault", {"name": "selftest", "on": True})
            with self.assertRaisesRegex(ValueError, "SELF_TEST_FAILED"):
                b.control("reset")
            b.control("heal")

    def test_feedback_and_stop_timeouts(self):
        b = self.b
        for kind, mask in [("feedback", 3), ("brake", 2)]:
            b.restart(6, ZONES)
            b.control("reset")
            b.control("drive", 0.5)
            self.advance(15)
            b.control("fault", {"name": kind, "on": True})
            b.control("skip")
            self.assertEqual(self.advance(41)["interlock"], mask)
            self.assertGreater(b.v, 0)
            b.control("heal")
            self.assertTrue(self.advance(20)["blocked"])
            b.control("reset")
            self.assertEqual(b.state["interlock"], 0)

    def test_configuration_rejection_and_exclusion(self):
        b = self.b
        pid = b.board.proc.pid
        for zones in ([1, 2, 3], [1, 15, 19, 12, 30], [1, 2, 17, 25, 36]):
            with self.assertRaises(ValueError):
                b.restart(11, zones)
            self.assertEqual(pid, b.board.proc.pid)
        b.control("scene", {"height": 19, "zones": list(ZONES)})
        self.assertTrue(b.state["hazards"] & 4)
        with self.assertRaises(ValueError):
            b.control("reset")
        rows = list(csv.DictReader(io.StringIO(b.csv(b.trace))))
        self.assertEqual(rows[-1]["session"], "2")
        self.assertEqual(rows[-1]["action"], "RESET_DENIED")

    def test_link_loss(self):
        b = self.b
        b.control("reset")
        b.control("drive", 2)
        b.board.proc.kill()
        b.board.proc.wait()
        with self.assertRaises(LinkError):
            b.step()
        self.assertTrue(b.paused and b.state["blocked"])
        self.assertEqual(b.command, 0)
        b.control("restart")
        self.assertIsNone(b.link_error)
        self.assertTrue(b.step()["blocked"])

    def test_lost_cycle_at_maximum_edge_rate(self):
        b = self.b
        b.restart(4, ZONES)
        b.control("reset")
        b.control("drive", 2)
        self.advance(42)
        before = b.counts
        b.control("skip")
        self.assertGreater(b.counts - before, 500)
        self.assertEqual(b.state["counts"], b.counts)
        self.assertEqual(b.state["fault"], "CYCLE_OVERRUN")
        self.assertTrue(b.state["blocked"])

    def test_local_panel(self):
        with Panel(0, self.b) as panel:
            server = threading.Thread(target=panel.serve_forever, args=(0.01,))
            server.start()
            http_client = http.client.HTTPConnection("127.0.0.1", panel.server_port, timeout=3)
            try:
                http_client.request("GET", "/api/state")
                self.assertEqual(json.load(http_client.getresponse())["a"]["blocked"], 1)
                headers = {"Content-Type": "application/json"}
                command = json.dumps({"op": "reset"})
                http_client.request(
                    "POST", "/api/control", command, {**headers, "Origin": "http://example.org"}
                )
                self.assertEqual(http_client.getresponse().status, 403)
                self.assertTrue(self.b.state["blocked"])
                http_client.request("POST", "/api/control", command, headers)
                self.assertEqual(json.load(http_client.getresponse())["a"]["blocked"], 0)
                http_client.request("GET", "/events.csv")
                self.assertIn("Сброс", http_client.getresponse().read().decode("utf-8-sig"))
            finally:
                http_client.close()
                panel.shutdown()
                server.join()
