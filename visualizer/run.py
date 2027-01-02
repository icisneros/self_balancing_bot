"""Serve the calibration console and bridge a single OpenSDA serial session."""
import argparse
from collections import deque
import csv
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
from itertools import takewhile
import json
import mimetypes
from pathlib import Path
import secrets
from threading import Lock, Thread
import time
from urllib.parse import parse_qs, urlsplit

from protocol import (ACK_CAPABLE, ACK_RESULTS, COUNTS_PER_TURN, DRIVE_FAULT, FRESH, JOG,
                      MAX_DUTY, POSE, SHIELD, UPRIGHT, Decoder, command, demo_sample, signed32)

HERE = Path(__file__).resolve().parent
FRESH_SECONDS = .25
REQUIRED_JOG_FLAGS = POSE | FRESH | JOG | SHIELD | UPRIGHT


def ports():
    try:
        from serial.tools.list_ports import comports
    except ImportError:
        return []
    return [{"device": p.device, "name": p.description}
            for p in sorted(comports()) if p.vid is not None or "usb" in p.device.lower()]


class Bench:
    def __init__(self, allow_jog=False):
        self.lock = Lock()
        self.allow_jog = allow_jog
        self.source = "demo"
        self.revision = 0
        self.start = time.monotonic()
        self.previous_demo = 0
        self.demo_position = [0., 0.]
        self.demo_drive = [0, 0]
        self.last_jog = float("-inf")
        self.serial = None
        self.port = None
        self.error = None
        self.decoder = Decoder()
        self.history = deque(maxlen=3000)
        self.trace = deque(maxlen=1000)
        self.trace_seq = 0
        self.trace_session = secrets.token_hex(8)
        self.pending = {}
        self.request_id = 0
        self.speed_window = deque(maxlen=32)
        self.latest = None
        self.received = 0
        self.travel = [0, 0]
        self.closed = False
        self.thread = Thread(target=self.read, daemon=True)
        self.thread.start()

    def reset_stream(self):
        self.revision += 1
        self.latest = None
        self.received = 0
        self.history.clear()
        self.trace.clear()
        self.pending.clear()
        self.speed_window.clear()
        self.travel = [0, 0]
        self.last_jog = float("-inf")

    def switch(self, port):
        with self.lock:
            self.disconnect()
            self.reset_stream()
            self.error = None
            self.port = port
            if port is None:
                self.source = "demo"
                self.start = time.monotonic()
                self.previous_demo = 0
                self.demo_position = [0., 0.]
                self.demo_drive = [0, 0]
                return
            self.source = "usb"
            try:
                import serial
                self.serial = serial.Serial(port, 115200, timeout=.08, write_timeout=.1,
                                            exclusive=True)
                self.decoder = Decoder()
            except ImportError as exc:
                self.error = "Install visualizer/requirements.txt for USB connectivity."
                raise ValueError(self.error) from exc
            except (OSError, ValueError) as exc:
                self.error = f"Could not open {port}. {exc}"
                raise ValueError(self.error) from exc

    def disconnect(self):
        if self.serial is not None:
            link, self.serial = self.serial, None
            try:
                if self.allow_jog:
                    link.write(command(0, 0, 0))
            except OSError:
                pass
            finally:
                link.close()

    def append_trace(self, kind, now, **fields):
        self.trace_seq += 1
        self.trace.append(dict(seq=self.trace_seq, kind=kind, t=round(now * 1000), **fields))

    def acknowledge(self, packet, now):
        request = self.pending.pop(packet["ack"], None)
        if request is not None:
            sent, motors, duty = request
            label, reason = ACK_RESULTS.get(packet["result"], ("Unknown reply", ""))
            self.append_trace("event", max(sent, now), label=label, detail=reason, request=packet["ack"],
                              motors=motors, duty=duty, device_ms=packet["ms"])

    def expire_requests(self, now):
        for request, (sent, motors, duty) in list(self.pending.items()):
            if now - sent >= .75:
                del self.pending[request]
                self.append_trace("event", now, label="No reply", detail="No acknowledgement received.",
                                  request=request, motors=motors, duty=duty)

    def publish(self, sample, now, trace_time=None):
        if self.latest is not None and sample["ms"] < self.latest["ms"]:
            self.reset_stream()
        when = now if trace_time is None else trace_time
        if self.latest is not None:
            self.travel = [total + signed32(curr - prev) for total, curr, prev in
                           zip(self.travel, sample["counts"], self.latest["counts"])]
            if any(self.latest["applied"]) and not any(sample["applied"]):
                self.append_trace("event", when, label="Output cleared",
                                  detail="Both reported duties returned to zero.", motors=0, duty=0)
        else:
            self.travel = list(sample["counts"])
        sample["turn_counts"] = [sign*count for sign, count in zip(sample["signs"], self.travel)]
        stamp = sample["ms"]
        self.speed_window.append((stamp, sample["turn_counts"]))
        while len(self.speed_window) > 2 and stamp - self.speed_window[1][0] >= 200:
            self.speed_window.popleft()
        old_stamp, old_counts = self.speed_window[0]
        interval = stamp - old_stamp
        sample["rpm"] = [60000 * (count - old) / (interval * COUNTS_PER_TURN) if interval else 0
                         for count, old in zip(sample["turn_counts"], old_counts)]
        self.latest = sample
        self.received = now
        self.history.append(sample)
        self.append_trace("sample", when, sample=sample)

    def read(self):
        while True:
            with self.lock:
                if self.closed:
                    return
                link = self.serial
                if self.source == "demo":
                    now = time.monotonic()
                    t = now - self.start
                    dt = t - self.previous_demo
                    self.previous_demo = t
                    applied = self.demo_drive if now - self.last_jog < .35 else [0, 0]
                    ambient = [12, 17] if self.last_jog == float("-inf") else [0, 0]
                    for i in range(2):
                        self.demo_position[i] += (applied[i]*1.5 + ambient[i])*dt*COUNTS_PER_TURN/60
                    self.publish(demo_sample(t, applied, self.demo_position), now)
            if link is None:
                time.sleep(.02)
                continue
            try:
                data = link.read(link.in_waiting or 1)
            except (OSError, TypeError) as exc:
                with self.lock:
                    if link is self.serial:
                        self.disconnect()
                        self.error = f"USB serial connection lost. {exc}"
                continue
            with self.lock:
                if link is self.serial:
                    packets = list(self.decoder.feed(data))
                    now = time.monotonic()
                    for packet in packets:
                        # Preserve device spacing within one serial read. Clock resets
                        # and delayed packets are bounded to this receive window.
                        delay = max(0, min(.25, (packets[-1]["ms"] - packet["ms"]) / 1000))
                        if "ack" in packet:
                            self.acknowledge(packet, now - delay)
                        else:
                            self.publish(packet, now, now - delay)

    def state(self, after=None):
        with self.lock:
            now = time.monotonic()
            age = now - self.received
            state = {"source": self.source, "port": self.port, "revision": self.revision,
                    "connected": self.serial is not None, "error": self.error,
                    "age_ms": round(age*1000) if self.latest is not None else None,
                    "host_jog": self.allow_jog or self.source == "demo",
                    "bad_frames": self.decoder.bad_frames if self.source == "usb" else 0,
                    "sample": self.latest}
            if after is not None:
                self.expire_requests(now)
                recent = takewhile(lambda item: item["seq"] > after, reversed(self.trace))
                state["trace"] = {"session": self.trace_session, "cursor": self.trace_seq,
                                  "now": round(now * 1000), "records": list(reversed(list(recent)))}
            return state

    def motor(self, motors, duty):
        if type(motors) is not int or type(duty) is not int or not (
                (motors == duty == 0) or (1 <= motors <= 3 and 1 <= abs(duty) <= MAX_DUTY)):
            raise ValueError("Select a motor and 1–30% PWM duty.")
        with self.lock:
            now = time.monotonic()
            self.request_id = self.request_id % 65535 + 1
            fields = dict(request=self.request_id, motors=motors, duty=duty)
            self.append_trace("event", now, label="Jog requested" if motors else "Stop requested",
                              detail="", **fields)
            try:
                if motors and now - self.last_jog < .65:
                    raise ValueError("Wait for the current jog and cooldown to finish.")
                if self.source == "demo":
                    self.demo_drive = [duty if motors & (1 << side) else 0 for side in range(2)]
                    self.append_trace("event", now, label="Accepted" if motors else "Stopped",
                                      detail="Demo response.", **fields)
                else:
                    self.send_motor(now, motors, duty, fields)
            except ValueError as exc:
                self.append_trace("event", time.monotonic(), label="Bridge rejected",
                                  detail=str(exc), **fields)
                raise
            self.last_jog = now

    def send_motor(self, now, motors, duty, fields):
        if self.serial is None or not self.allow_jog:
            raise ValueError("USB jog output is disabled.")
        sample = self.latest
        if motors and (sample is None or now - self.received >= FRESH_SECONDS
                       or sample["flags"] & REQUIRED_JOG_FLAGS != REQUIRED_JOG_FLAGS
                       or sample["flags"] & DRIVE_FAULT or sample["imu_errors"]):
            raise ValueError("The controller is stale, tilted, faulted or still calibrating.")
        supported = sample is not None and sample["flags"] & ACK_CAPABLE
        request = fields["request"]
        try:
            self.serial.write(command(sample["ms"] if sample else 0, motors, duty,
                                      request if supported else None))
        except OSError as exc:
            self.disconnect()
            self.error = "USB command write failed."
            raise ValueError(self.error) from exc
        if supported:
            self.pending[request] = (now, motors, duty)
        else:
            self.append_trace("event", now, label="Sent",
                              detail="This firmware does not report command acknowledgements.", **fields)

    def capture(self):
        with self.lock:
            samples = list(self.history)
            source = self.source
        output = io.StringIO()
        writer = csv.writer(output)
        writer.writerow(("source", "ms", "qx", "qy", "qz", "qw", "ax_raw", "ay_raw", "az_raw",
                         "gx_raw", "gy_raw", "gz_raw", "m1_count", "m2_count", "left_rpm",
                         "right_rpm", "m1_invalid", "m2_invalid", "max_poll_us", "imu_errors",
                         "flags", "m1_duty", "m2_duty"))
        for s in samples:
            writer.writerow((source, s["ms"], *s["q"], *s["accel"], *s["gyro"], *s["counts"],
                             *s["rpm"], *s["invalid"], s["poll_us"], s["imu_errors"],
                             s["flags"], *s["applied"]))
        return output.getvalue().encode()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass  # The interface polls state while it is open.

    def send_bytes(self, data, content_type, status=200, name=None):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        if name:
            self.send_header("Content-Disposition", f'attachment; filename="{name}"')
        self.end_headers()
        self.wfile.write(data)

    def json(self, value, status=200):
        self.send_bytes(json.dumps(value).encode(), "application/json", status)

    def local_host(self):
        port = self.server.server_port
        return self.headers.get("Host") in (f"127.0.0.1:{port}", f"localhost:{port}")

    def do_GET(self):
        if not self.local_host():
            self.send_error(HTTPStatus.FORBIDDEN)
            return
        bench = self.server.bench
        url = urlsplit(self.path)
        if url.path == "/api/state":
            query = parse_qs(url.query)
            try:
                after = int(query["after"][0]) if "after" in query else None
            except ValueError:
                self.send_error(HTTPStatus.BAD_REQUEST)
                return
            self.json(bench.state(after))
            return
        if self.path == "/api/ports":
            self.json({"ports": ports(), "token": self.server.token})
            return
        if self.path == "/api/capture":
            self.send_bytes(bench.capture(), "text/csv", name="bench-capture.csv")
            return
        three = HERE / "node_modules/three"
        files = {
            "/": HERE / "web/index.html", "/app.js": HERE / "web/app.js",
            "/scene.js": HERE / "web/scene.js", "/style.css": HERE / "web/style.css",
            "/timeline.js": HERE / "web/timeline.js", "/verify.js": HERE / "web/verify.js",
            "/assembly.glb": HERE / ".build/assembly.glb",
            "/three/build/three.module.js": three / "build/three.module.js",
            "/three/build/three.core.js": three / "build/three.core.js",
            "/three/examples/jsm/controls/OrbitControls.js": three / "examples/jsm/controls/OrbitControls.js",
            "/three/examples/jsm/loaders/GLTFLoader.js": three / "examples/jsm/loaders/GLTFLoader.js",
            "/three/examples/jsm/utils/BufferGeometryUtils.js": three / "examples/jsm/utils/BufferGeometryUtils.js",
        }
        path = files.get(self.path)
        if path is None or not path.is_file():
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        content_type = {".js": "text/javascript", ".glb": "model/gltf-binary"}.get(path.suffix)
        self.send_bytes(path.read_bytes(), content_type or mimetypes.guess_type(path)[0])

    def do_POST(self):
        origin = self.headers.get("Origin")
        if (not self.local_host() or origin != f"http://{self.headers.get('Host')}"
                or self.headers.get("X-Bench-Token") != self.server.token):
            self.send_error(HTTPStatus.FORBIDDEN)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 512 or self.headers.get("Content-Type") != "application/json":
                raise ValueError("Invalid request body.")
            data = json.loads(self.rfile.read(length))
            if not isinstance(data, dict):
                raise ValueError("Expected a JSON object.")
            bench = self.server.bench
            if self.path == "/api/source":
                port = data.get("port")
                if port is not None and port not in {entry["device"] for entry in ports()}:
                    raise ValueError("Select an available serial port.")
                bench.switch(port)
            elif self.path == "/api/motor":
                bench.motor(data.get("motors"), data.get("duty"))
            else:
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            self.json({"ok": True})
        except (ValueError, OSError) as exc:
            self.json({"error": str(exc)}, HTTPStatus.BAD_REQUEST)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8766, help="Local HTTP port")
    parser.add_argument("--serial", help="Open this serial port at launch")
    parser.add_argument("--allow-jog", action="store_true", help="Allow USB jog commands on the bench")
    args = parser.parse_args()
    if not (HERE / ".build/assembly.glb").is_file():
        parser.error("Generate the mesh with sh visualizer/export_cad.sh first.")
    if not (HERE / "node_modules/three/build/three.module.js").is_file():
        parser.error("Install the 3D library with npm ci --prefix visualizer first.")
    bench = Bench(args.allow_jog)
    if args.serial:
        try:
            bench.switch(args.serial)
        except ValueError as exc:
            print(exc, flush=True)
    try:
        with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
            server.bench = bench
            server.token = secrets.token_urlsafe(24)
            print(f"Bench visualizer at http://127.0.0.1:{server.server_port}", flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        with bench.lock:
            bench.closed = True
            bench.disconnect()
        bench.thread.join(timeout=1)


if __name__ == "__main__":
    main()
