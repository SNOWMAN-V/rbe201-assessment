#!/usr/bin/env python3
"""Share the DHT11 service between live readings and Assessment stations."""

import math
import uuid
from datetime import datetime, timezone
from pathlib import Path

from line_follower import DHTPointCollector, DHT_REQUEST_TIMEOUT_SECONDS


SAMPLE_INTERVAL_SECONDS = 3.0


def new_run_id():
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    return f"{stamp}_{uuid.uuid4().hex[:8]}"


class AssessmentTemperature(DHTPointCollector):
    def __init__(self):
        super().__init__()
        self.recording = False
        self.next_read = 0.0
        self.preview_id = 0
        self.preview_pending = None
        self.station_id = 0
        self.latest = None
        self.reading_status = "Waiting for reading"

    def prepare_log(self):
        if self.recording:
            super().prepare_log()

    def begin_run(self):
        with self.state_lock:
            if self.pending:
                raise RuntimeError("A station reading is still in progress.")
            self.run_id = new_run_id()
            self.log_path = str(Path(self.log_path).with_name(f"temperature_points_{self.run_id}.csv"))
            self.records = {}
            self.log_prepared = False
            self.recording = True
            self.prepare_log()

    def ready(self, now):
        with self.state_lock:
            return self.preview_pending is None and not self.pending and now >= self.next_read

    def request_station(self, now):
        if not self.recording or not self.ready(now):
            raise RuntimeError("The DHT11 is busy or no assessment run is active.")
        self.next_read = now + SAMPLE_INTERVAL_SECONDS
        self.reading_status = "Measuring station"
        # Do not reuse an ID on this service connection, even across runs.
        self.station_id += 1
        self.request(self.station_id)
        return self.station_id

    def tick(self, now, preview=True):
        self.check_health()
        if self.process is None or self.process.poll() is not None or self.output_closed:
            raise RuntimeError("DHT11 service disconnected.")
        with self.state_lock:
            if self.preview_pending and now >= self.preview_pending[1]:
                self.preview_pending = None
                self.reading_status = "Reading timed out"
        if preview and self.ready(now):
            self.preview_id += 1
            request_id = f"live-{self.preview_id}"
            with self.state_lock:
                self.preview_pending = (request_id, now + DHT_REQUEST_TIMEOUT_SECONDS)
                self.reading_status = "Reading sensor"
            self.next_read = now + SAMPLE_INTERVAL_SECONDS
            try:
                with self.write_lock:
                    self.process.stdin.write(f"READ {request_id}\n")
                    self.process.stdin.flush()
            except (OSError, ValueError) as exc:
                raise RuntimeError("Could not request a live DHT11 reading.") from exc

    def station_result(self, number):
        with self.state_lock:
            result = self.records.get(str(number))
            return result.copy() if result else None

    def snapshot(self):
        with self.state_lock:
            saved = sum(record["Status"] == "success" for record in self.records.values())
            return {"reading": self.latest, "status": self.reading_status, "saved": saved}

    def _handle_result(self, line):
        parts = line.split("\t", 4)
        if len(parts) < 2 or parts[0] != "DHT":
            super()._handle_result(line)
            return

        request_id = parts[1]
        if request_id.startswith("live-"):
            with self.state_lock:
                if not self.preview_pending or self.preview_pending[0] != request_id:
                    return
                self.preview_pending = None
                if len(parts) == 5 and parts[2] == "OK":
                    try:
                        humidity, temperature = map(float, parts[3:5])
                        if not (math.isfinite(temperature) and math.isfinite(humidity)):
                            raise ValueError("Non-finite reading")
                    except ValueError:
                        self.reading_status = "Invalid reading"
                        return
                    self.latest = self._reading(temperature, humidity, self.timestamp(), None)
                    self.reading_status = "Live reading"
                else:
                    self.reading_status = "Sensor read failed"
            return

        super()._handle_result(line)
        with self.state_lock:
            result = self.records.get(request_id)
            if result and result["Status"] == "success":
                self.latest = self._reading(
                    float(result["Temperature_°C"]), float(result["Humidity_%RH"]),
                    result["Result time"], int(request_id),
                )
                self.reading_status = "Station saved"

    @staticmethod
    def _reading(temperature, humidity, timestamp, station):
        return {"temperature_c": temperature, "humidity_pct": humidity,
                "measured_at": timestamp, "station": station}
