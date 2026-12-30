"""Loopback-only UI for one shared, synchronously clocked virtual board."""

import argparse
import json
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from socketserver import TCPServer

from bench import DT, ROOT, Bench, LinkError

FILES = {
    "/": ("index.html", "text/html"),
    "/app.js": ("app.js", "text/javascript"),
    "/style.css": ("style.css", "text/css"),
}


class Panel(ThreadingHTTPServer):
    def __init__(self, port, bench):
        super().__init__(("127.0.0.1", port), Handler)
        self.hosts = {f"{host}:{self.server_port}" for host in ("127.0.0.1", "localhost")}
        self.bench = bench
        self.lock = threading.Lock()
        self.seen = 0
        self.done = threading.Event()

    def server_bind(self):
        # Loopback only. No reverse DNS lookup on startup.
        TCPServer.server_bind(self)
        self.server_name, self.server_port = self.server_address[:2]

    def clock(self):
        drain = 0
        while not self.done.is_set():
            start = time.monotonic()
            with self.lock:
                b = self.bench
                if self.seen and start - self.seen > 3:
                    self.seen = 0
                    drain = 42
                    b.stop()
                    b.record("Панель отключена · команда снята")
                if not b.paused and (self.seen or b.v or drain > 0):
                    try:
                        b.step()
                        drain = max(0, drain - 1)
                    except LinkError:
                        pass  # latched by Bench.step until explicit restart
                period = DT / b.factor
            self.done.wait(max(0, start + period - time.monotonic()))


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def send(self, code, payload, kind="application/json"):
        if kind == "application/json":
            payload = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", kind + "; charset=utf-8")
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Security-Policy", "default-src 'self'; frame-ancestors 'none'")
        self.end_headers()
        try:
            self.wfile.write(payload)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def allowed(self):
        host = self.headers.get("Host")
        return (
            host in self.server.hosts
            and self.headers.get("Origin", "http://" + host) == "http://" + host
        )

    def do_GET(self):
        if not self.allowed():
            return self.send_error(403)
        if self.path == "/favicon.ico":
            return self.send(204, b"", "image/x-icon")
        if self.path in FILES:
            name, kind = FILES[self.path]
            return self.send(200, (ROOT / "web" / name).read_bytes(), kind)
        if self.path == "/events.csv":
            with self.server.lock:
                rows = list(self.server.bench.trace)
            data = Bench.csv(rows).encode("utf-8-sig")
            return self.send(200, data, "text/csv")
        if self.path != "/api/state":
            return self.send_error(404)
        with self.server.lock:
            self.server.seen = time.monotonic()
            result = self.server.bench.snapshot()
        self.send(200, result)

    def do_POST(self):
        if not self.allowed() or self.headers.get_content_type() != "application/json":
            return self.send_error(403)
        if self.path != "/api/control":
            return self.send_error(404)
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 4096:
                return self.send_error(413)
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                return self.send(400, {"error": "Нужна команда"})
            with self.server.lock:
                self.server.seen = time.monotonic()
                self.server.bench.control(data.get("op"), data.get("value"))
                result = self.server.bench.snapshot()
        except (ValueError, RecursionError, OverflowError) as exc:
            return self.send(400, {"error": str(exc)})
        except (OSError, LinkError) as exc:
            return self.send(503, {"error": str(exc)})
        self.send(200, result)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--qemu", default="qemu-system-arm")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    bench = Bench(args.qemu)
    try:
        with Panel(args.port, bench) as panel:
            clock = threading.Thread(target=panel.clock, daemon=True)
            clock.start()
            print(f"АСПС · http://127.0.0.1:{panel.server_port} · Ctrl+C для выхода", flush=True)
            try:
                panel.serve_forever()
            except KeyboardInterrupt:
                pass
            finally:
                panel.done.set()
                clock.join()
    finally:
        bench.close()


if __name__ == "__main__":
    main()
