"""Assessment telemetry and control over an SSH port forward."""

import json
import secrets
import threading
import time
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


TELEMETRY_PORT = 18765
TELEMETRY_PATH = "/telemetry"
TEMPERATURE_CHECK_PATH = "/temperature-check"
TEMPERATURE_CHECK_HEADER = "X-Assessment-Temperature-Check"
CONTROL_PATH = "/control"
CONTROL_ACTION_HEADER = "X-Assessment-Action"
CONTROL_TOKEN_HEADER = "X-Assessment-Control-Token"
STOP_ACTIONS = ("quit", "stop")
CONTROL_ACTIONS = frozenset((*STOP_ACTIONS, "start", "forward", "backward", "left", "right",
                             "turn-left", "turn-right"))


class ControlRequests:
    """Hand requests to the controller loop without using the motor from HTTP threads."""

    def __init__(self):
        self.lock = threading.Lock()
        self.token = secrets.token_hex(8)
        self.pending = None

    def current_token(self):
        with self.lock:
            return self.token

    def interrupt(self, action):
        with self.lock:
            self._set_stop(action)

    def _set_stop(self, action):
        # A delayed movement request must not be accepted after a stop.
        self.token = secrets.token_hex(8)
        if self.pending is None or self.pending[0] != "quit":
            self.pending = (action, time.monotonic())

    def submit(self, action, token):
        with self.lock:
            if action not in CONTROL_ACTIONS or (action != "stop" and token != self.token):
                return False
            if action in STOP_ACTIONS:
                self._set_stop(action)
            elif self.pending is None:
                self.pending = (action, time.monotonic())
            else:
                return False
            return True

    def take(self, *, allow_motion):
        with self.lock:
            if self.pending is None:
                return None
            action, submitted_at = self.pending
            if action not in STOP_ACTIONS and not allow_motion:
                return None
            self.pending = None
            if action in STOP_ACTIONS or time.monotonic() - submitted_at <= 0.5:
                return action
            return None


class TelemetryServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, port, request_temperature_check=None, controls=None):
        self.payload = b"{}"
        self.request_temperature_check = request_temperature_check
        self.controls = controls
        super().__init__(("127.0.0.1", port), TelemetryHandler)

    def publish(self, snapshot):
        data = {**snapshot, "updated_at": time.monotonic()}
        if self.controls is not None:
            data["control_token"] = self.controls.current_token()
        self.payload = json.dumps(data, ensure_ascii=False, allow_nan=False).encode("utf-8")


class TelemetryHandler(BaseHTTPRequestHandler):
    def setup(self):
        self.request.settimeout(1)
        super().setup()

    def log_message(self, format, *args):
        pass

    def do_GET(self):
        if self.path != TELEMETRY_PATH:
            self.send_error(404)
            return
        self.send_json(200, self.server.payload)

    def do_POST(self):
        if self.path == CONTROL_PATH:
            return self.submit_control()
        if self.path != TEMPERATURE_CHECK_PATH:
            self.send_error(404)
            return
        if self.headers.get(TEMPERATURE_CHECK_HEADER) != "once":
            self.send_error(403)
            return
        if self.server.request_temperature_check is None:
            self.send_error(409, "Temperature sampling is disabled")
            return
        result = self.server.request_temperature_check()
        self.send_json(202, json.dumps(result, allow_nan=False).encode("utf-8"))

    def submit_control(self):
        action = self.headers.get(CONTROL_ACTION_HEADER)
        if action not in CONTROL_ACTIONS:
            self.send_error(400)
            return
        if self.server.controls is None:
            self.send_json(409, b"{}")
            return
        accepted = self.server.controls.submit(action, self.headers.get(CONTROL_TOKEN_HEADER))
        self.send_json(202 if accepted else 409, b"{}")

    def send_json(self, status, payload):
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)


@contextmanager
def open_telemetry(port, request_temperature_check=None, controls=None):
    with TelemetryServer(port, request_temperature_check, controls) as server:
        worker = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True)
        worker.start()
        try:
            yield server
        finally:
            server.shutdown()
            worker.join()
