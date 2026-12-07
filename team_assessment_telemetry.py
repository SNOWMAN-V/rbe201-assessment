"""Assessment telemetry and manual temperature checks over an SSH port forward."""

import json
import threading
import time
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


TELEMETRY_PORT = 18765
TELEMETRY_PATH = "/telemetry"
TEMPERATURE_CHECK_PATH = "/temperature-check"
TEMPERATURE_CHECK_HEADER = "X-Assessment-Temperature-Check"


class TelemetryServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, port, request_temperature_check=None):
        self.payload = b"{}"
        self.request_temperature_check = request_temperature_check
        super().__init__(("127.0.0.1", port), TelemetryHandler)

    def publish(self, snapshot):
        data = {**snapshot, "updated_at": time.monotonic()}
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

    def send_json(self, status, payload):
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)


@contextmanager
def open_telemetry(port, request_temperature_check=None):
    with TelemetryServer(port, request_temperature_check) as server:
        worker = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True)
        worker.start()
        try:
            yield server
        finally:
            server.shutdown()
            worker.join()
