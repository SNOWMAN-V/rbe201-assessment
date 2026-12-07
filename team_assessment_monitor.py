#!/usr/bin/env python3
"""Display the robot's live Assessment data in a small desktop window."""

import argparse
import http.client
import json
import queue
import threading
import time
import tkinter as tk
from datetime import datetime

from team_assessment_telemetry import (
    TELEMETRY_PATH, TELEMETRY_PORT, TEMPERATURE_CHECK_HEADER, TEMPERATURE_CHECK_PATH,
)


BACKGROUND = "#111923"
CARD = "#1c2a37"
FOREGROUND = "#f4f7fb"
SECONDARY = "#acbfd1"
LIVE = "#69d4a1"
WARNING = "#f2ba65"

STATE_LABELS = {
    "Idle": "待机", "Manual": "手动点动", "Following": "自主循迹", "Sampling": "停稳采样",
    "Leaving marker": "驶出横标", "Aligning": "检查车头", "Adjusting heading": "原地回正",
    "Settling heading": "回正后停稳", "Preparing reverse": "停车准备后退", "Backing up": "短距离后退",
    "Preparing turn": "停稳准备找线", "Turning left": "左转找线", "Turning right": "右转找线",
    "Checking turn": "停稳确认黑线",
}
DHT_LABELS = {
    "Waiting for reading": "等待读数", "Measuring station": "正在采样", "Reading sensor": "读取中",
    "Station saved": "已保存", "Live reading": "已更新", "Reading timed out": "读取超时",
    "Sensor read failed": "读取失败", "Invalid reading": "读数无效", "Sampling skipped": "本轮跳过采样",
    "Queued manual check": "等待读取",
}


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
        root.title("Assessment · 实时遥测")
        root.configure(background=BACKGROUND)
        root.resizable(False, False)
        root.protocol("WM_DELETE_WINDOW", self.close)

        content = tk.Frame(root, background=BACKGROUND, padx=18, pady=15)
        content.pack(fill="both", expand=True)
        top = tk.Frame(content, background=BACKGROUND)
        top.pack(fill="x")
        self.label(top, "Assessment", 19, bold=True).pack(side="left")
        self.connection = self.label(top, "等待连接", 10, WARNING)
        self.connection.pack(side="right", padx=(20, 0))

        self.state = self.label(content, "等待 RDK 数据", 11, SECONDARY, width=37, anchor="w")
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

        self.line = self.label(content, "循迹读数 —", 10, SECONDARY, anchor="w")
        self.line.pack(fill="x", pady=(6, 10))
        measures = tk.Frame(content, background=BACKGROUND)
        measures.pack(fill="x")
        self.temperature = self.measurement(measures, "温度", 0)
        self.humidity = self.measurement(measures, "相对湿度", 1)
        self.measured = self.label(content, "DHT11 等待读数", 10, SECONDARY, anchor="w")
        self.measured.pack(fill="x", pady=(8, 0))
        self.station = self.label(content, "采样点 0", 10, SECONDARY, anchor="w")
        self.station.pack(fill="x", pady=(3, 0))
        check_row = tk.Frame(content, background=BACKGROUND)
        check_row.pack(fill="x", pady=(9, 0))
        self.check_button = tk.Button(check_row, text="测一次温湿度", command=self.request_check,
                                      font=("Microsoft YaHei UI", 10, "bold"), foreground=BACKGROUND,
                                      background=LIVE, activebackground=LIVE, relief="flat",
                                      padx=10, pady=4, state="disabled")
        self.check_button.pack(side="left")
        self.check_status = self.label(check_row, "等待测温服务", 9, SECONDARY, width=23, anchor="w")
        self.check_status.pack(side="left", padx=(8, 0))

        threading.Thread(target=self.poll, daemon=True).start()
        root.after(100, self.refresh)

    @staticmethod
    def label(parent, text, size, color=FOREGROUND, bold=False, background=BACKGROUND,
              font_name="Microsoft YaHei UI", **options):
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
                update = json.loads(response.read(8192))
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
            self.check_responses.put((None, "测温请求失败"))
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
        self.render_check()
        self.root.after(100, self.refresh)

    def render_check(self):
        update = self.latest_update
        sensor = update.get("temperature", {}) if update and not update.get("stale") else {}
        check = sensor.get("manual_check")
        if check is None:
            self.check_button.configure(state="disabled")
            text = "本轮跳过采样" if sensor.get("status") == "Sampling skipped" else "等待测温服务"
            self.check_status.configure(text=text, foreground=SECONDARY)
            return
        status = check.get("status")
        busy = self.check_submitting or status in ("Queued manual check", "Reading sensor")
        self.check_button.configure(state="disabled" if busy else "normal")
        reading = check.get("reading")
        if self.check_submitting:
            text, color = "发送测温请求", SECONDARY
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
        connection = "已连接" if current else ("数据停滞" if update else "等待连接")
        self.connection.configure(text=connection, foreground=LIVE if current else WARNING)
        state = update.get("state", "") if update else ""
        message = update.get("message", "") if update else ""
        self.state.configure(text=(STATE_LABELS.get(state, state) + (f"  ·  {message}" if message else ""))[:42]
                             if update else "等待 RDK Assessment · 检查 SSH 转发")
        pattern = update.get("pattern", "") if update else ""
        names = update.get("sensors", []) if update else []
        black = str(update.get("black_level", 0)) if update else "0"
        for index, (name, value) in enumerate(self.probes):
            bit = pattern[index] if index < len(pattern) else "—"
            name.configure(text=names[index] if index < len(names) else f"X{index + 1}")
            value.configure(text=bit, foreground=LIVE if bit == black else FOREGROUND)
        self.line.configure(text=f"循迹 {pattern}   ·   {black} = 黑" if pattern else "循迹读数 —")
        sensor = update.get("temperature", {}) if update else {}
        reading = sensor.get("reading")
        status = sensor.get("status", "等待读数")
        status = DHT_LABELS.get(status, status)
        if reading:
            self.temperature.configure(text=f"{reading['temperature_c']:.1f} °C")
            self.humidity.configure(text=f"{reading['humidity_pct']:.1f} %RH")
            when = datetime.fromisoformat(reading["measured_at"]).strftime("%H:%M:%S")
            point = reading.get("station")
            kind = f"采样点 {point}" if point is not None else "实时读数"
            self.measured.configure(text=f"{kind}  ·  {when}  ·  {status}"[:49])
        else:
            self.temperature.configure(text="—")
            self.humidity.configure(text="—")
            self.measured.configure(text=f"DHT11  {status}"[:49])
        station = update.get("stations", 0) if update else 0
        if sensor.get("status") == "Sampling skipped":
            self.station.configure(text=f"已通过横标 {station} 个")
        else:
            self.station.configure(text=f"本次成功采样 {sensor.get('saved', 0)} / {station}" if update else "采样点 —")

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
