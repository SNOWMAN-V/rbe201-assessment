#!/usr/bin/env python3
"""Monitor and control the robot's Assessment run from the computer."""

import argparse
import http.client
import json
import queue
import threading
import time
import tkinter as tk
from datetime import datetime

from team_assessment_telemetry import (
    CONTROL_ACTION_HEADER, CONTROL_PATH, CONTROL_TOKEN_HEADER, STOP_ACTIONS,
    TELEMETRY_PATH, TELEMETRY_PORT, TEMPERATURE_CHECK_HEADER, TEMPERATURE_CHECK_PATH,
)
from team_course_map import CourseMap


BACKGROUND = "#111923"
CARD = "#1c2a37"
FOREGROUND = "#f4f7fb"
SECONDARY = "#acbfd1"
LIVE = "#69d4a1"
WARNING = "#f2ba65"
DANGER = "#fb807c"
HOTKEY_TAG = "AssessmentHotkeys"

STATE_LABELS = {
    "Idle": "Standby", "Manual": "Manual jog", "Following": "Line following",
    "Sampling": "Sampling at station",
}
DHT_LABELS = {
    "Waiting for reading": "Waiting for reading", "Measuring station": "Sampling station",
    "Reading sensor": "Reading sensor", "Station saved": "Saved", "Live reading": "Updated",
    "Reading timed out": "Reading timed out", "Sensor read failed": "Read failed",
    "Invalid reading": "Invalid reading", "Sampling skipped": "Sampling disabled",
    "Station skipped": "Station skipped",
    "Queued manual check": "Check queued",
}
CONTROL_BUTTONS = (
    ("start", "Start route", "Return"), ("stop", "Stop", "space"),
    ("quit", "Exit controller", "q"), ("forward", "Forward", "w"),
    ("backward", "Reverse", "s"), ("left", "Slide left", "a"),
    ("right", "Slide right", "d"), ("turn-left", "Turn left", "z"),
    ("turn-right", "Turn right", "c"),
)
CONTROL_HOTKEYS = {key.lower(): action for action, _, key in CONTROL_BUTTONS}
ACTION_LABELS = {action: label for action, label, _ in CONTROL_BUTTONS}


class AssessmentMonitor:
    def __init__(self, root, port):
        self.root = root
        self.port = port
        self.updates = queue.Queue(maxsize=1)
        self.closing = threading.Event()
        self.check_requested = threading.Event()
        self.check_responses = queue.SimpleQueue()
        self.check_submitting = False
        self.check_error = ""
        self.latest_update = None
        self.control_responses = queue.SimpleQueue()
        self.control_sequence = 0
        self.control_in_flight = None
        self.control_feedback = ""
        self.control_seen = False
        root.title("Assessment · Telemetry and control")
        root.configure(background=BACKGROUND)
        root.resizable(False, False)
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.bind_class(HOTKEY_TAG, "<KeyPress>", self.control_hotkey)
        root.bindtags((HOTKEY_TAG, *root.bindtags()))

        content = tk.Frame(root, background=BACKGROUND, padx=18, pady=15)
        content.pack(side="left", fill="y")
        top = tk.Frame(content, background=BACKGROUND)
        top.pack(fill="x")
        self.label(top, "Assessment", 19, bold=True).pack(side="left")
        self.connection = self.label(top, "Waiting for connection", 10, WARNING)
        self.connection.pack(side="right", padx=(20, 0))

        self.state = self.label(content, "Waiting for robot telemetry", 11, SECONDARY,
                                width=48, wraplength=405, anchor="w", justify="left")
        self.state.pack(fill="x", pady=(7, 10))
        probes = tk.Frame(content, background=BACKGROUND)
        probes.pack(fill="x")
        self.probes = []
        for index in range(4):
            probes.columnconfigure(index, weight=1, uniform="probe")
            cell = tk.Frame(probes, background=CARD, padx=9, pady=7)
            cell.grid(row=0, column=index, sticky="nsew", padx=(0, 5) if index < 3 else 0)
            name = self.label(cell, f"X{index + 1}", 10, SECONDARY, background=CARD)
            name.pack()
            value = self.label(cell, "—", 16, bold=True, background=CARD, font_name="Consolas")
            value.pack()
            self.probes.append((name, value))

        self.line = self.label(content, "Line readings —", 10, SECONDARY, anchor="w")
        self.line.pack(fill="x", pady=(6, 10))
        measures = tk.Frame(content, background=BACKGROUND)
        measures.pack(fill="x")
        self.temperature = self.measurement(measures, "Temperature", 0)
        self.humidity = self.measurement(measures, "Relative humidity", 1)
        self.measured = self.label(content, "Waiting for temperature and humidity", 10, SECONDARY, anchor="w")
        self.measured.pack(fill="x", pady=(8, 0))
        self.station = self.label(content, "Stations —", 10, SECONDARY, anchor="w")
        self.station.pack(fill="x", pady=(3, 0))
        check_row = tk.Frame(content, background=BACKGROUND)
        check_row.pack(fill="x", pady=(9, 0))
        self.check_button = tk.Button(check_row, text="Check sensor", command=self.request_check,
                                      font=("Segoe UI", 10, "bold"), foreground=BACKGROUND,
                                      background=LIVE, activebackground=LIVE, relief="flat",
                                      padx=10, pady=4, state="disabled")
        self.check_button.bindtags((HOTKEY_TAG, *self.check_button.bindtags()))
        self.check_button.pack(side="left")
        self.check_status = self.label(check_row, "Waiting for sensor", 9, SECONDARY, width=25, anchor="w")
        self.check_status.pack(side="left", padx=(8, 0))

        controls = tk.Frame(content, background=BACKGROUND)
        controls.pack(fill="x", pady=(14, 0))
        self.control_buttons = {}
        for column in range(3):
            controls.columnconfigure(column, weight=1, uniform="controls")
        for index, (action, label, key) in enumerate(CONTROL_BUTTONS):
            color = DANGER if action == "stop" else LIVE if action == "start" else CARD
            foreground = BACKGROUND if action in ("start", "stop") else FOREGROUND
            key_label = {"Return": "Enter", "space": "Space"}.get(key, key.upper())
            button = tk.Button(controls, text=f"{label} ({key_label})",
                               command=lambda name=action: self.request_control(name),
                               font=("Segoe UI", 9), background=color, activebackground=color,
                               foreground=foreground, activeforeground=foreground, relief="flat",
                               padx=7, pady=4, state="disabled")
            button.bindtags((HOTKEY_TAG, *button.bindtags()))
            button.grid(row=index // 3, column=index % 3, sticky="ew", padx=2, pady=2)
            self.control_buttons[action] = button
        self.control_status = self.label(content, "Waiting for robot controls", 9, SECONDARY,
                                         anchor="w", justify="left", wraplength=405)
        self.control_status.pack(fill="x", pady=(5, 0))
        self.course_map = CourseMap(root)
        self.course_map.pack(side="left", fill="both", expand=True, padx=(0, 18), pady=15)
        self.bind_map_stop(self.course_map)

        threading.Thread(target=self.poll, daemon=True).start()
        root.after(100, self.refresh)

    @staticmethod
    def label(parent, text, size, color=FOREGROUND, bold=False, background=BACKGROUND,
              font_name="Segoe UI", **options):
        return tk.Label(parent, text=text, font=(font_name, size, "bold" if bold else "normal"),
                        foreground=color, background=background, **options)

    def measurement(self, parent, name, column):
        parent.columnconfigure(column, weight=1, uniform="measure")
        card = tk.Frame(parent, background=CARD, padx=11, pady=9)
        card.grid(row=0, column=column, sticky="nsew", padx=(0, 5) if column == 0 else 0)
        self.label(card, name, 10, SECONDARY, background=CARD).pack(anchor="w")
        value = self.label(card, "—", 19, bold=True, background=CARD)
        value.pack(anchor="w")
        return value

    def poll(self):
        last_update = None
        last_change = 0.0
        while not self.closing.is_set():
            if self.check_requested.is_set():
                self.check_requested.clear()
                self.submit_check()
            connection = http.client.HTTPConnection("127.0.0.1", self.port, timeout=0.8)
            try:
                connection.request("GET", TELEMETRY_PATH)
                response = connection.getresponse()
                if response.status != 200:
                    raise OSError(f"HTTP {response.status}")
                update = json.loads(response.read())
                if not isinstance(update, dict) or "state" not in update:
                    update = None
                else:
                    now = time.monotonic()
                    if update.get("updated_at") != last_update:
                        last_update = update.get("updated_at")
                        last_change = now
                    update["stale"] = now - last_change > 1.5
            except (OSError, ValueError, http.client.HTTPException):
                update = None
            finally:
                connection.close()
            try:
                self.updates.get_nowait()
            except queue.Empty:
                pass
            self.updates.put_nowait(update)
            self.closing.wait(0.2 if update else 1.0)

    def request_check(self):
        self.check_submitting = True
        self.check_error = ""
        self.render_check()
        self.check_requested.set()

    def control_hotkey(self, event):
        action = CONTROL_HOTKEYS.get(event.keysym.lower())
        if action is not None:
            self.request_control(action)
            return "break"

    def bind_map_stop(self, widget):
        widget.bind("<space>", self.control_hotkey)
        for child in widget.winfo_children():
            self.bind_map_stop(child)

    def request_control(self, action):
        update = self.latest_update or {}
        token = update.get("control_token")
        if action == "stop":
            if not self.control_seen:
                return
        elif not token or update.get("stale") or (action == "start" and update.get("state") != "Idle"):
            return
        if self.control_in_flight and (action == self.control_in_flight or action not in STOP_ACTIONS):
            return
        self.control_sequence += 1
        self.control_in_flight = action
        self.control_feedback = f"Sending {ACTION_LABELS[action].lower()}..."
        self.render_controls()
        threading.Thread(target=self.submit_control,
                         args=(action, token or "", self.control_sequence), daemon=True).start()

    def submit_control(self, action, token, sequence):
        connection = http.client.HTTPConnection("127.0.0.1", self.port, timeout=0.8)
        try:
            connection.request("POST", CONTROL_PATH, headers={
                CONTROL_ACTION_HEADER: action, CONTROL_TOKEN_HEADER: token,
            })
            response = connection.getresponse()
            if response.status == 202:
                message = f"{ACTION_LABELS[action]} command sent"
            elif response.status == 409:
                message = "Controller is busy or its status changed. Try again."
            else:
                message = "Robot controller did not accept the command."
        except (OSError, http.client.HTTPException):
            message = "Could not send the command. Check the connection."
        finally:
            connection.close()
        self.control_responses.put((sequence, message))

    def render_controls(self):
        update = self.latest_update or {}
        ready = bool(update.get("control_token")) and not update.get("stale")
        self.control_seen |= ready
        for action, button in self.control_buttons.items():
            if action == "stop":
                enabled = self.control_seen and self.control_in_flight != "stop"
            elif action == "quit":
                enabled = ready and self.control_in_flight != "quit"
            else:
                enabled = ready and not self.control_in_flight
                if action == "start":
                    enabled = enabled and update.get("state") == "Idle"
            button.configure(state="normal" if enabled else "disabled")
        if ready:
            text = self.control_feedback or "Ready for commands"
        elif update and not update.get("stale"):
            text = "Start the updated controller to enable these buttons."
        else:
            text = self.control_feedback or "Waiting for robot controls"
        self.control_status.configure(text=text)

    def submit_check(self):
        connection = http.client.HTTPConnection("127.0.0.1", self.port, timeout=0.8)
        try:
            connection.request("POST", TEMPERATURE_CHECK_PATH, headers={TEMPERATURE_CHECK_HEADER: "once"})
            response = connection.getresponse()
            if response.status != 202:
                raise OSError(f"HTTP {response.status}")
            check = json.loads(response.read(4096))
            if not isinstance(check, dict) or not isinstance(check.get("id"), int):
                raise ValueError("Invalid temperature check response")
            self.check_responses.put((check, ""))
        except (OSError, ValueError, http.client.HTTPException):
            self.check_responses.put((None, "Sensor check request failed"))
        finally:
            connection.close()

    def refresh(self):
        try:
            update = self.updates.get_nowait()
        except queue.Empty:
            pass
        else:
            self.latest_update = update
            self.render(update)
            self.course_map.update_run(update)
        try:
            reply, self.check_error = self.check_responses.get_nowait()
        except queue.Empty:
            pass
        else:
            self.check_submitting = False
            if reply and self.latest_update:
                sensor = self.latest_update.get("temperature", {})
                check = sensor.get("manual_check")
                if check is not None and reply["id"] > check["id"]:
                    sensor["manual_check"] = reply
        while not self.control_responses.empty():
            sequence, message = self.control_responses.get_nowait()
            if sequence == self.control_sequence:
                self.control_in_flight = None
                self.control_feedback = message
        self.render_check()
        self.render_controls()
        self.root.after(100, self.refresh)

    def render_check(self):
        update = self.latest_update
        sensor = update.get("temperature", {}) if update and not update.get("stale") else {}
        check = sensor.get("manual_check")
        if check is None:
            self.check_button.configure(state="disabled")
            text = "Sampling disabled" if sensor.get("status") == "Sampling skipped" else "Waiting for sensor"
            self.check_status.configure(text=text, foreground=SECONDARY)
            return
        status = check.get("status")
        busy = self.check_submitting or status in ("Queued manual check", "Reading sensor")
        self.check_button.configure(state="disabled" if busy else "normal")
        reading = check.get("reading")
        if self.check_submitting:
            text, color = "Requesting sensor check", SECONDARY
        elif self.check_error:
            text, color = self.check_error, WARNING
        elif reading:
            text, color = f"{reading['temperature_c']:.1f} °C · {reading['humidity_pct']:.1f} %RH", LIVE
        else:
            text = "" if status == "Ready" else DHT_LABELS.get(status, "")
            color = SECONDARY if busy or status == "Ready" else WARNING
        self.check_status.configure(text=text, foreground=color)

    def render(self, update):
        current = update and not update.get("stale")
        connection = "Connected" if current else ("Data delayed" if update else "Waiting for connection")
        self.connection.configure(text=connection, foreground=LIVE if current else WARNING)
        state = update.get("state", "") if update else ""
        message = update.get("message", "") if update else ""
        self.state.configure(text=STATE_LABELS.get(state, state) + (f"  ·  {message}" if message else "")
                             if update else "Waiting for robot telemetry. Check the SSH tunnel.")
        pattern = update.get("pattern", "") if update else ""
        names = update.get("sensors", []) if update else []
        black = str(update.get("black_level", 0)) if update else "0"
        for index, (name, value) in enumerate(self.probes):
            bit = pattern[index] if index < len(pattern) else "—"
            name.configure(text=names[index] if index < len(names) else f"X{index + 1}")
            value.configure(text=bit, foreground=LIVE if bit == black else FOREGROUND)
        self.line.configure(text=f"Line readings {pattern}   ·   {black} = black tape"
                            if pattern else "Line readings —")
        sensor = update.get("temperature", {}) if update else {}
        reading = sensor.get("reading")
        status = sensor.get("status", "Waiting for reading")
        status = DHT_LABELS.get(status, "Sensor service error")
        if reading:
            self.temperature.configure(text=f"{reading['temperature_c']:.1f} °C")
            self.humidity.configure(text=f"{reading['humidity_pct']:.1f} %RH")
            when = datetime.fromisoformat(reading["measured_at"]).strftime("%H:%M:%S")
            point = reading.get("station")
            kind = f"Station {point}" if point is not None else "Live reading"
            self.measured.configure(text=f"{kind}  ·  {when}  ·  {status}")
        else:
            self.temperature.configure(text="—")
            self.humidity.configure(text="—")
            self.measured.configure(text=f"DHT11  {status}")
        station = update.get("stations", 0) if update else 0
        if sensor.get("status") == "Sampling skipped":
            self.station.configure(text=f"Markers passed: {station}")
        else:
            self.station.configure(text=f"Stations sampled: {sensor.get('saved', 0)} / {station}"
                                   if update else "Stations —")

    def close(self):
        self.closing.set()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=TELEMETRY_PORT)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    root = tk.Tk()
    AssessmentMonitor(root, args.port)
    root.mainloop()


if __name__ == "__main__":
    main()
