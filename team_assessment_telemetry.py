"""Read-only Assessment telemetry, available through an SSH port forward."""

import json
import threading
import time
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


TELEMETRY_PORT = 18765
TELEMETRY_PATH = "/telemetry"


class TelemetryServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, port):
        self.payload = b"{}"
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
        payload = self.server.payload
        self.send_response(200)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)


@contextmanager
def open_telemetry(port):
    with TelemetryServer(port) as server:
        worker = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True)
        worker.start()
        try:
            yield server
        finally:
            server.shutdown()
            worker.join()
