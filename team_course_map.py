"""The laboratory route schematic and its live station readings."""

import math
import tkinter as tk


LANES = 8
ROUTE_HEIGHT = 6.0
LANE_GAP = 1.2
DIAGONAL_END = math.sqrt(4.2 ** 2 - LANE_GAP ** 2)
MARKER_ROWS = (1.2, 2.4, 3.6, 4.8)
ROUTE_WIDTH = LANES * LANE_GAP
MAP_BG = "#172332"
TAPE = "#7ca9ec"
TEXT = "#f4f7fb"
MUTED = "#acbfd1"
SAVED = "#69d4a1"
SKIPPED = "#f2ba65"


def course_geometry():
    """Return the tape polyline and marker positions in forward visit order."""
    path = []
    markers = []
    for lane in range(LANES):
        top_to_bottom = lane % 2 == 0
        x = lane * LANE_GAP
        ends = (0, ROUTE_HEIGHT) if top_to_bottom else (ROUTE_HEIGHT, 0)
        path.extend((x, y) for y in ends)
        rows = MARKER_ROWS if top_to_bottom else reversed(MARKER_ROWS)
        markers.extend((x, y) for y in rows)
    path.extend(((ROUTE_WIDTH, DIAGONAL_END), (ROUTE_WIDTH, ROUTE_HEIGHT)))
    x = (LANES - 1) * LANE_GAP
    markers.extend((x + LANE_GAP * min(y / DIAGONAL_END, 1), y) for y in MARKER_ROWS)
    return tuple(path), tuple(markers)


ROUTE, MARKERS = course_geometry()


class CourseMap(tk.Frame):
    def __init__(self, parent):
        background = parent.cget("background")
        super().__init__(parent, background=background)
        self.run_id = None
        self.detected = 0
        self.next_marker = 1
        self.assignments = {}
        self.readings = {}
        self.sampling = None
        self.selected_marker = None

        header = tk.Frame(self, background=background)
        header.pack(fill="x", pady=(0, 7))
        tk.Label(header, text="Course map", font=("Segoe UI", 14, "bold"),
                 background=background, foreground=TEXT).pack(side="left")
        self.direction = tk.StringVar(value="Angled end")
        direction = tk.OptionMenu(header, self.direction, "Angled end", "Left end",
                                  command=lambda _: self.select_direction())
        direction.configure(font=("Segoe UI", 9), background=MAP_BG, foreground=TEXT,
                            activebackground=MAP_BG, activeforeground=TEXT, relief="flat",
                            highlightthickness=0)
        direction.pack(side="right")
        tk.Label(header, text="Start at", font=("Segoe UI", 9), background=background,
                 foreground=MUTED).pack(side="right", padx=(0, 5))

        self.canvas = tk.Canvas(self, width=578, height=344, background=MAP_BG, highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda _: self.draw())
        self.details = tk.Label(self, text="", anchor="w", font=("Segoe UI", 9),
                                background=background, foreground=MUTED)
        self.details.pack(fill="x", pady=(5, 0))

        correction = tk.Frame(self, background=background)
        correction.pack(fill="x", pady=(4, 0))
        tk.Label(correction, text="Latest event belongs to marker", font=("Segoe UI", 9),
                 background=background, foreground=MUTED).pack(side="left")
        self.marker_number = tk.StringVar(value="1")
        self.marker_input = tk.Spinbox(correction, from_=1, to=len(MARKERS), width=4,
                                       textvariable=self.marker_number, state="disabled")
        self.marker_input.bind("<Return>", lambda _: self.assign_latest())
        self.marker_input.pack(side="left", padx=7)
        self.assign_button = tk.Button(correction, text="Set marker", command=self.assign_latest,
                                       font=("Segoe UI", 9), background=MAP_BG, foreground=TEXT,
                                       activebackground=MAP_BG, activeforeground=TEXT, relief="flat",
                                       padx=6, state="disabled")
        self.assign_button.pack(side="left")
        self.draw()

    def select_direction(self):
        self.selected_marker = None
        self.draw()

    def assign_latest(self):
        try:
            number = int(self.marker_number.get())
        except ValueError:
            number = 0
        if not self.detected or not 1 <= number <= len(MARKERS):
            self.details.configure(text=f"Choose a marker from 1 to {len(MARKERS)}.")
            return
        self.assignments[self.detected] = number
        self.next_marker = number + 1
        self.selected_marker = number
        self.draw()

    def update_run(self, snapshot):
        if not snapshot or snapshot.get("stale"):
            return
        run_id = snapshot.get("run_id")
        changed = run_id != self.run_id
        if changed:
            self.run_id = run_id
            self.detected = 0
            self.next_marker = 1
            self.assignments.clear()
            self.selected_marker = None
            self.marker_number.set("1")
        detected = snapshot.get("stations", 0) if run_id else 0
        if detected > self.detected:
            for event in range(self.detected + 1, detected + 1):
                self.assignments[event] = self.next_marker
                self.next_marker += 1
            self.detected = detected
            self.marker_number.set(str(self.assignments[detected]))
            self.selected_marker = None
            changed = True
        results = {entry["station"]: entry for entry in snapshot.get("temperature", {}).get("station_results", [])}
        sampling = detected if snapshot.get("state") == "Sampling" else None
        if changed or results != self.readings or sampling != self.sampling:
            self.readings = results
            self.sampling = sampling
            state = "normal" if self.detected else "disabled"
            self.marker_input.configure(state=state)
            self.assign_button.configure(state=state)
            self.draw()

    def select_marker(self, number):
        self.selected_marker = number
        self.draw()

    def draw(self):
        canvas = self.canvas
        canvas.delete("all")
        width = max(canvas.winfo_width(), int(canvas["width"]))
        height = max(canvas.winfo_height(), int(canvas["height"]))
        left, top, right, bottom = 31, 30, width - 59, height - 31

        def project(x, y):
            return left + x / ROUTE_WIDTH * (right - left), top + y / ROUTE_HEIGHT * (bottom - top)

        for level in MARKER_ROWS:
            _, y = project(0, level)
            canvas.create_line(left, y, right, y, fill="#26374b", dash=(3, 5))
        canvas.create_line(*(part for point in ROUTE for part in project(*point)),
                           fill=TAPE, width=2, capstyle="round", joinstyle="round")
        reverse = self.direction.get() == "Angled end"
        route_ends = (ROUTE[-1], ROUTE[0]) if reverse else (ROUTE[0], ROUTE[-1])
        for label, end in zip(("Start", "Finish"), route_ends):
            x, y = project(*end)
            canvas.create_text(x, y - 13 if end[1] == 0 else y + 13,
                               text=label, font=("Segoe UI", 9, "bold"), fill=TEXT)

        assigned = {marker: event for event, marker in self.assignments.items()}
        points = reversed(MARKERS) if reverse else MARKERS
        for number, point in enumerate(points, 1):
            x, y = project(*point)
            event = assigned.get(number)
            reading = self.readings.get(event)
            success = reading and reading.get("status") == "success"
            color = MUTED
            if reading:
                color = SAVED if success else SKIPPED
            elif event is not None and event == self.sampling:
                color = SKIPPED
            size = 5 if number == self.selected_marker else 3
            tag = f"marker-{number}"
            canvas.create_oval(x - size, y - size, x + size, y + size, fill=color, outline="",
                               tags=(tag,))
            label = f"{number:02}"
            if success:
                label += f"  {reading['temperature_c']:.1f}°\n      {reading['humidity_pct']:.0f}%"
            label_y = y - 19 if point[0] == (LANES - 1) * LANE_GAP else y
            canvas.create_text(x + 6, label_y, text=label, anchor="w", justify="left",
                               fill=color, font=("Segoe UI", 8), tags=(tag,))
            canvas.tag_bind(tag, "<Button-1>", lambda _, marker=number: self.select_marker(marker))

        saved = sum(item.get("status") == "success" for item in self.readings.values())
        number = self.selected_marker or self.assignments.get(self.detected)
        reading = self.readings.get(assigned.get(number))
        if reading and reading.get("status") == "success":
            message = f"Marker {number:02}   {reading['temperature_c']:.1f} °C   {reading['humidity_pct']:.1f} %RH"
        elif reading:
            message = f"Marker {number:02}   No valid measurement"
        elif number and number <= len(MARKERS):
            message = f"Marker {number:02}   Waiting for measurement"
        elif number:
            message = "Detection is outside the map. Set the latest marker to align it."
        else:
            message = "Readings appear at the numbered markers during a run."
        self.details.configure(text=f"{saved} saved  ·  {message}")
