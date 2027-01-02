"""Local interactive experiment server with tick-boundary parameter changes."""

import json
import math
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path


class Live:
    def __init__(self):
        self.lock = threading.Lock()
        self.token = secrets.token_urlsafe(24)
        self.pending = {}
        self.pulses = {}
        self.data = None
        self.frames = []
        self.server = None

    def __enter__(self):
        return self

    def __exit__(self, *args):
        if self.server:
            self.server.shutdown()
            self.server.server_close()

    def start(self, data):
        self.data = {
            **data,
            "trials": [
                {k: v for k, v in trial.items() if k != "frames"}
                for trial in data["trials"]
            ],
        }
        self.frames = [[] for _ in data["trials"]]
        live = self

        class Handler(BaseHTTPRequestHandler):
            def reply(self, body, kind="application/json"):
                self.send_response(200)
                self.send_header("Content-Type", kind)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.path == "/" + live.token:
                    page = Path(__file__).with_name("studio.html").read_text()
                    self.reply(
                        page.replace(
                            "/*EXPERIMENT*/",
                            json.dumps(live.data).replace("<", "\\u003c"),
                        ).encode(),
                        "text/html; charset=utf-8",
                    )
                elif self.path.startswith("/" + live.token + "/frames/"):
                    try:
                        offsets = [int(s) for s in self.path.split("/")[-1].split(",")]
                        if len(offsets) != len(live.frames) or min(offsets) < 0:
                            raise ValueError
                        with live.lock:
                            frames = [
                                series[start:]
                                for series, start in zip(
                                    live.frames, offsets, strict=True
                                )
                            ]
                        self.reply(json.dumps(frames, allow_nan=False).encode())
                    except ValueError:
                        self.send_error(400)
                else:
                    self.send_error(404)

            def do_POST(self):
                if (
                    self.path != "/" + live.token
                    or self.headers.get("Content-Type") != "application/json"
                ):
                    self.send_error(403)
                    return
                try:
                    size = int(self.headers.get("Content-Length", 0))
                    if not 0 < size <= 512:
                        raise ValueError
                    live.update(json.loads(self.rfile.read(size)))
                    self.reply(b"{}")
                except (ValueError, TypeError, KeyError, OverflowError):
                    self.send_error(400)

            def log_message(self, *args):
                pass

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        print(
            f"Live studio http://127.0.0.1:{self.server.server_port}/{self.token}",
            flush=True,
        )
        self.start_time = time.monotonic()

    def update(self, request):
        index = request["index"]
        if type(index) is not int or not 0 <= index < len(self.frames):
            raise ValueError("Invalid trial")
        changes = {}
        for field, low, high in (("kp", 0.1, 10), ("kd", 0.01, 1), ("push", -0.1, 0.1)):
            if field in request:
                value = request[field]
                if (
                    type(value) not in (int, float)
                    or not math.isfinite(value)
                    or not low <= value <= high
                ):
                    raise ValueError("Invalid control")
                changes[field] = value
        if not changes:
            raise ValueError("Empty control")
        with self.lock:
            self.pending.setdefault(index, {}).update(changes)

    def control(self, index, walker, tick):
        with self.lock:
            changes = self.pending.pop(index, {})
        for field in ("kp", "kd"):
            if field in changes:
                setattr(walker, field, changes[field])
        if "push" in changes:
            self.pulses[index] = (tick + 50, changes["push"] * walker.weight)
        end, force = self.pulses.get(index, (0, 0))
        return force if tick < end else 0.0

    def publish(self, data):
        with self.lock:
            for series, trial in zip(self.frames, data["trials"], strict=True):
                series.extend(trial["frames"][len(series) :])
        remaining = (
            self.start_time
            + max(series[-1]["time"] for series in self.frames)
            - time.monotonic()
        )
        if remaining > 0:
            time.sleep(remaining)
