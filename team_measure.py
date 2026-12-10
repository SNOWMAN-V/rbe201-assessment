#!/usr/bin/env python3
"""Share the DHT11 service between live readings and Assessment stations."""

import math
import uuid
from datetime import datetime, timezone
from pathlib import Path

from line_follower import DHTPointCollector, DHT_REQUEST_TIMEOUT_SECONDS


SAMPLE_INTERVAL_SECONDS = 3.0
MANUAL_CHECK_PENDING = ("Queued manual check", "Reading sensor")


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
        self.station_by_request = {}
        self.latest = None
        self.reading_status = "Waiting for reading"
        self.manual_check = {"id": 0, "status": "Ready", "reading": None}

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
            self.station_by_request.clear()
            self.log_prepared = False
            self.recording = True
            self.prepare_log()

    def _commit_locked(self, records):
        # Keep unique request IDs for the sensor and one row per marker for MATLAB.
        stations = {}
        first_requests = {}
        for request_id, attempt in records.items():
            station = str(self.station_by_request[request_id])
            row = dict(attempt)
            row["Detection point"] = station
            first_request = first_requests.setdefault(station, request_id)
            if first_request != request_id:
                earlier = records[first_request]
                row["Trigger time"] = earlier["Trigger time"]
                reason = earlier["Explanation"] or earlier["Status"]
                row["Explanation"] = f"First attempt failed ({reason}). {row['Explanation']}".strip()
            stations[station] = row
        super()._commit_locked(stations)
        self.records = records

    def ready(self, now):
        with self.state_lock:
            return self.preview_pending is None and not self.pending and now >= self.next_read

    def _service_running(self):
        return (self.process is not None and self.process.poll() is None
                and not self.output_closed and not self.stopping)

    def request_manual_check(self):
        with self.state_lock:
            available = self._service_running() and self.fatal_error is None
            if not available or self.manual_check["status"] not in MANUAL_CHECK_PENDING:
                self.manual_check = {"id": self.manual_check["id"] + 1,
                                     "status": "Queued manual check" if available else "Sensor read failed",
                                     "reading": None}
            return self.manual_check.copy()

    def _finish_preview_locked(self, status, reading=None):
        request_id, _ = self.preview_pending
        self.preview_pending = None
        self.reading_status = status
        if reading is not None:
            self.latest = reading
        if request_id.startswith("manual-"):
            self.manual_check = {**self.manual_check, "status": status, "reading": reading}

    def request_station(self, now, station=None):
        with self.state_lock:
            if not self.recording or not self.ready(now):
                raise RuntimeError("The DHT11 is busy or no assessment run is active.")
            self.next_read = now + SAMPLE_INTERVAL_SECONDS
            self.reading_status = "Measuring station"
            # Replies can arrive late, so each attempt gets a fresh request ID.
            self.station_id += 1
            request_id = str(self.station_id)
            self.station_by_request[request_id] = self.station_id if station is None else station
        if not self.request(request_id):
            with self.state_lock:
                self.reading_status = "Sensor read failed"
        return self.station_id

    def tick(self, now, preview=True):
        self.check_health()
        with self.state_lock:
            if not self._service_running():
                self.preview_pending = None
                self.reading_status = "Sensor read failed"
                if self.manual_check["status"] in MANUAL_CHECK_PENDING:
                    self.manual_check = {**self.manual_check, "status": "Sensor read failed"}
                return
            if self.preview_pending and now >= self.preview_pending[1]:
                self._finish_preview_locked("Reading timed out")
            if not preview or not self.ready(now):
                return
            if self.manual_check["status"] == "Queued manual check":
                request_id = f"manual-{self.manual_check['id']}"
                self.manual_check = {**self.manual_check, "status": "Reading sensor"}
            else:
                self.preview_id += 1
                request_id = f"live-{self.preview_id}"
            self.preview_pending = (request_id, now + DHT_REQUEST_TIMEOUT_SECONDS)
            self.reading_status = "Reading sensor"
            self.next_read = now + SAMPLE_INTERVAL_SECONDS
        try:
            with self.write_lock:
                self.process.stdin.write(f"READ {request_id}\n")
                self.process.stdin.flush()
        except (OSError, ValueError):
            with self.state_lock:
                if self.preview_pending and self.preview_pending[0] == request_id:
                    self._finish_preview_locked("Sensor read failed")

    def station_result(self, number):
        with self.state_lock:
            result = self.records.get(str(number))
            return result.copy() if result else None

    def finish_station(self, station, number, trigger_time, explanation, *, reading_status="Sensor read failed"):
        with self.state_lock:
            request_id = str(number)
            attempt = self.records.get(request_id)
            if attempt is not None and attempt["Status"] == "success":
                return True
            if attempt is None:
                self.station_id += 1
                request_id = str(self.station_id)
                self.station_by_request[request_id] = station
                attempt = dict.fromkeys(self.LOG_FIELDS, "")
                attempt.update({"RunID": self.run_id, "Trigger time": trigger_time})
            row = dict(attempt)
            detail = row["Explanation"]
            row.update({
                "Result time": self.timestamp(),
                "Status": "skipped",
                "Explanation": f"{explanation} {detail}".strip(),
            })
            records = dict(self.records)
            records[request_id] = row
            self._commit_locked(records)
            self.pending.pop(request_id, None)
            self.reading_status = reading_status
            return False

    def snapshot(self):
        with self.state_lock:
            saved = sum(record["Status"] == "success" for record in self.records.values())
            check = self.manual_check
            if self.fatal_error and check["status"] in MANUAL_CHECK_PENDING:
                check = {**check, "status": "Sensor read failed"}
            stations = {}
            for request_id, record in self.records.items():
                status = record["Status"]
                if status not in ("success", "skipped"):
                    continue
                station = self.station_by_request[request_id]
                result = {"station": station, "status": status}
                if status == "success":
                    result.update(self._reading(float(record["Temperature_°C"]), float(record["Humidity_%RH"]),
                                                record["Result time"], station))
                stations[station] = result
            return {"reading": self.latest, "status": self.reading_status, "saved": saved,
                    "manual_check": check, "station_results": list(stations.values())}

    def _handle_result(self, line):
        parts = line.split("\t", 4)
        if len(parts) < 2 or parts[0] != "DHT":
            super()._handle_result(line)
            return

        request_id = parts[1]
        if request_id.startswith(("live-", "manual-")):
            with self.state_lock:
                if not self.preview_pending or self.preview_pending[0] != request_id:
                    return
                if len(parts) == 5 and parts[2] == "OK":
                    try:
                        humidity, temperature = map(float, parts[3:5])
                        if not (math.isfinite(temperature) and math.isfinite(humidity)):
                            raise ValueError("Non-finite reading")
                    except ValueError:
                        self._finish_preview_locked("Invalid reading")
                        return
                    reading = self._reading(temperature, humidity, self.timestamp(), None)
                    self._finish_preview_locked("Live reading", reading)
                else:
                    self._finish_preview_locked("Sensor read failed")
            return

        with self.state_lock:
            active = request_id in self.pending
            super()._handle_result(line)
            if not active:
                return
            result = self.records.get(request_id)
            if result and result["Status"] == "success":
                self.latest = self._reading(
                    float(result["Temperature_°C"]), float(result["Humidity_%RH"]),
                    result["Result time"], self.station_by_request[request_id],
                )
                self.reading_status = "Station saved"
            else:
                self.reading_status = "Sensor read failed"

    @staticmethod
    def _reading(temperature, humidity, timestamp, station):
        return {"temperature_c": temperature, "humidity_pct": humidity,
                "measured_at": timestamp, "station": station}
