#!/usr/bin/env python3
"""Run the team's single Assessment control programme on the RDK X5."""

import argparse
import csv
import signal
import sys
import time
from collections import deque
from contextlib import contextmanager
from pathlib import Path
from typing import NamedTuple

import line_follower as course
from team_assessment_telemetry import TELEMETRY_PORT, open_telemetry
from team_drive import wheel_channels
from team_field_terminal import SCREEN_INTERVAL, FieldTerminal
from team_measure import AssessmentTemperature, new_run_id


SENSOR_NAMES = tuple(course.TRACKING_PINS)
SENSOR_WEIGHTS = (-3.0, -1.0, 1.0, 3.0)
JOG_DIRECTIONS = {
    "forward": wheel_channels(1, 1),
    "backward": wheel_channels(-1, -1),
    "left": (1, -1, -1, 1),
    "right": (-1, 1, 1, -1),
    "turn-left": wheel_channels(-1, 1),
    "turn-right": wheel_channels(1, -1),
}
DEFAULT_PWM = 600
MAX_TEST_PWM = 600
TURN_PWM_FRACTION = 0.90
DEFAULT_JOG_SECONDS = 0.50
MAX_JOG_SECONDS = 3.0
DEFAULT_RUN_SECONDS = 30.0
MAX_RUN_SECONDS = 120.0
SETTLE_SECONDS = 0.20
UNCERTAIN_FRAME_LIMIT = 3
MARKER_CROSS_SECONDS = 0.50
REVERSE_SECONDS = 0.10
HEADING_TURN_SECONDS = 0.10
TURN_PULSE_SECONDS = 0.14
TURN_SETTLE_SECONDS = 0.08
TURN_SEARCH_SECONDS = 14.0
TURN_SCAN_OFFSETS = (1, -1, 20, -20)
QUICK_LINE_LOSS_SECONDS = 0.60
NEAR_CENTER_ERROR = 1.0
STOP_PWM = (0, 0, 0, 0)
TRACKING_FIELDS = (
    "Elapsed_s", "Pattern", "UsedPattern", "UncertainFrames", "Error", "Action",
    "M1_PWM", "M2_PWM", "M3_PWM", "M4_PWM",
)


class AssessmentMotorBoard(course.MotorBoard):
    @staticmethod
    def limit_pwm(value):
        return max(-MAX_TEST_PWM, min(MAX_TEST_PWM, round(value)))


def stop_motors(motor):
    # Clear the speed target, then leave the driver with zero output.
    try:
        target_cleared = motor.brake(force=True)
    finally:
        output_cleared = motor.set_pwm(*STOP_PWM, force=True)
    if target_cleared and output_cleared:
        return
    motor.emergency_stop()
    if not motor.set_pwm(*STOP_PWM, force=True):
        raise RuntimeError("Motor stop commands failed. Disconnect the motor power.")


@contextmanager
def assessment_hardware():
    motor = AssessmentMotorBoard()
    gpio_ready = False

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    stop_signals = [getattr(signal, name) for name in ("SIGINT", "SIGTERM", "SIGHUP", "SIGQUIT", "SIGTSTP")
                    if hasattr(signal, name)]
    handlers = {sig: signal.signal(sig, interrupt) for sig in stop_signals}
    try:
        course.GPIO.setmode(course.GPIO.BOARD)
        gpio_ready = True
        for pin in course.TRACKING_PINS.values():
            course.GPIO.setup(pin, course.GPIO.IN)
        if not motor.connect():
            raise RuntimeError("Could not connect to the motor board.")
        stop_motors(motor)
        yield motor
    finally:
        for sig in stop_signals:
            signal.signal(sig, signal.SIG_IGN)
        try:
            if motor.ser is not None and motor.ser.is_open:
                stop_motors(motor)
        finally:
            try:
                motor.close()
            finally:
                try:
                    if gpio_ready:
                        course.GPIO.cleanup()
                finally:
                    for sig, handler in handlers.items():
                        signal.signal(sig, handler)


def read_pattern(sensor_order):
    readings = [int(course.GPIO.input(course.TRACKING_PINS[name])) for name in sensor_order]
    if any(value not in (0, 1) for value in readings):
        raise RuntimeError(f"Invalid line sensor state: {readings}")
    return "".join(map(str, readings))


def weighted_error(pattern, black):
    active = [weight for bit, weight in zip(pattern, SENSOR_WEIGHTS) if bit == black]
    if not 0 < len(active) < len(pattern):
        return None
    return sum(active) / len(active)


def straight_command(pwm, error):
    if error == 0:
        return "forward", wheel_channels(pwm, pwm)
    side = "left" if error < 0 else "right"
    near_center = abs(error) <= NEAR_CENTER_ERROR
    reduction = max(1, round(pwm * (0.10 if near_center else 0.25)))
    channels = tuple(-pwm + reduction if sign > 0 else -pwm for sign in JOG_DIRECTIONS[side])
    return f"{'small' if near_center else 'edge'}_{side}", channels


class TrackingFrame(NamedTuple):
    pattern: str
    used_pattern: str
    uncertain_frames: int
    error: float | str
    action: str
    channels: tuple[int, int, int, int]
    stopped: bool = False

    def row(self, elapsed):
        return (round(elapsed, 4), *self[:5], *self.channels)


class StraightTracker:
    def __init__(self, black_level, pwm):
        self.black = str(black_level)
        self.pwm = pwm
        self.last_pattern = ""
        self.last_error = 0.0
        self.uncertain = []

    def stop_frame(self, pattern, reason):
        return TrackingFrame(pattern, "", len(self.uncertain), "", reason, STOP_PWM, True)

    def sample(self, pattern):
        error = weighted_error(pattern, self.black)
        if error is not None:
            self.last_pattern = pattern
            self.last_error = error
            self.uncertain.clear()
        else:
            self.uncertain.append(pattern)
            if not self.last_pattern or len(self.uncertain) >= UNCERTAIN_FRAME_LIMIT:
                if len(set(self.uncertain)) > 1:
                    return self.stop_frame(pattern, "unstable_readings")
                if self.black not in pattern:
                    reason = "lost_line" if self.last_pattern else "no_line_at_start"
                    return self.stop_frame(pattern, reason)
                if not self.last_pattern:
                    return self.stop_frame(pattern, "all_black_at_start")
                self.uncertain.clear()
                return TrackingFrame(pattern, self.last_pattern, UNCERTAIN_FRAME_LIMIT, "", "new_marker",
                                     STOP_PWM)
        action, channels = straight_command(self.pwm, self.last_error)
        if self.uncertain:
            action = f"hold_{action}"
        return TrackingFrame(pattern, self.last_pattern, len(self.uncertain), self.last_error, action, channels)


class Assessment:
    def __init__(self, motor, terminal, telemetry, temperature, sensor_order, black_level, pwm, duration,
                 turn_pwm=None):
        self.motor = motor
        self.terminal = terminal
        self.telemetry = telemetry
        self.temperature = temperature
        self.temperature_fault = ""
        self.sensor_order = sensor_order
        self.black_level = black_level
        self.black = str(black_level)
        self.full_black = self.black * len(sensor_order)
        self.full_white = str(1 - black_level) * len(sensor_order)
        self.pwm = pwm
        self.turn_pwm = max(1, round(pwm * TURN_PWM_FRACTION)) if turn_pwm is None else turn_pwm
        self.duration = duration
        self.pattern = read_pattern(sensor_order)
        self.state = "Idle"
        self.message = "Ready"
        self.manual_action = None
        self.deadline = 0.0
        self.began = 0.0
        self.tracker = None
        self.run_id = None
        self.trace_path = None
        self.trace = []
        self.stations = 0
        self.sample_after = 0.0
        self.sample_number = None
        self.marker_latched = False
        self.marker_clear_since = None
        self.marker_exit_until = 0.0
        self.marker_white_frames = 0
        self.phase_until = 0.0
        self.heading_error = 0.0
        self.turn_targets = deque()
        self.turn_position = 0
        self.turn_deadline = 0.0
        self.turn_outward = False
        self.turn_saw_white = False
        self.last_reacquired_at = None
        self.look_beyond_incoming_line = False
        self.commands = STOP_PWM

    def notice(self, message):
        self.message = message
        self.terminal.notice(message)

    def apply(self, channels):
        if not self.motor.set_pwm(*channels):
            raise RuntimeError("The PWM command could not be sent.")
        self.commands = channels

    def yaw(self, side):
        self.apply(tuple(sign * self.turn_pwm for sign in JOG_DIRECTIONS[f"turn-{side}"]))

    def brake(self):
        stop_motors(self.motor)
        self.commands = STOP_PWM

    def write_trace(self):
        if self.trace_path is None:
            return
        with self.trace_path.open("x", encoding="utf-8-sig", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(TRACKING_FIELDS)
            writer.writerows(self.trace)
        self.trace_path = None
        self.trace.clear()

    def traced(self, now, action):
        if self.trace_path is not None:
            error = weighted_error(self.pattern, self.black)
            frame = TrackingFrame(self.pattern, "", 0, "" if error is None else error, action, self.commands)
            self.trace.append(frame.row(now - self.began))

    def finish(self, reason, now):
        self.brake()
        self.traced(now, f"stop_{reason}")
        self.state = "Idle"
        self.manual_action = None
        self.tracker = None
        self.write_trace()
        self.notice(f"Stopped ({reason})")

    def start(self, now, seconds):
        if self.state != "Idle":
            return
        if self.temperature_fault:
            self.notice("DHT11 must be online to start auto")
            return
        station_pending = self.temperature is not None and self.temperature.pending
        if station_pending or len(set(self.pattern)) != 2:
            self.notice("Wait for sampling or position on ordinary tape")
            return
        if self.temperature is None:
            self.run_id = new_run_id()
        else:
            self.temperature.begin_run()
            self.run_id = self.temperature.run_id
        self.trace_path = Path(__file__).resolve().with_name(f"tracking_assessment_{self.run_id}.csv")
        self.tracker = StraightTracker(self.black_level, self.pwm)
        self.stations = 0
        self.marker_latched = False
        self.marker_clear_since = None
        self.marker_exit_until = 0.0
        self.last_reacquired_at = None
        self.began = now
        self.deadline = now + seconds
        self.begin_alignment(now)
        self.notice("Autonomous run started (line only)" if self.temperature is None else "Autonomous run started")

    def handle(self, words, now):
        if not words:
            return True
        if words == ["quit"]:
            self.finish("quit", now)
            return False
        if words == ["stop"]:
            self.finish("operator", now)
            return True
        if words == ["status"]:
            self.notice(f"{self.state} · probes {self.pattern} · stations {self.stations}")
            return True

        action = words[0]
        if len(words) > 2 or (action != "start" and action not in JOG_DIRECTIONS):
            self.notice("Use start, stop, forward, backward, left, right, turn-left, turn-right, status or quit")
            return True
        default = self.duration if action == "start" else DEFAULT_JOG_SECONDS
        maximum = MAX_RUN_SECONDS if action == "start" else MAX_JOG_SECONDS
        try:
            seconds = default if len(words) == 1 else float(words[1])
            if not 0.05 <= seconds <= maximum:
                raise ValueError
        except ValueError:
            self.notice(f"Duration must be between 0.05 and {maximum:g} seconds")
            return True

        if action == "start":
            self.start(now, seconds)
            return True
        if self.temperature is not None and self.temperature.pending:
            self.notice("Station sampling is finishing")
            return True
        if self.state == "Manual" and self.manual_action == action:
            return True
        if self.state != "Idle":
            self.finish("manual_takeover", now)
        self.state = "Manual"
        self.manual_action = action
        self.deadline = now + seconds
        self.notice(f"Jog {action.replace('-', ' ')}")
        return True

    def follow(self, now):
        frame = self.tracker.sample(self.pattern)
        if frame.stopped:
            self.trace.append(frame.row(now - self.began))
            if frame.action == "lost_line":
                self.begin_turn_search(now)
            else:
                self.finish(frame.action, now)
            return

        if len(set(self.pattern)) == 2:
            if self.marker_clear_since is None:
                self.marker_clear_since = now
            if now - self.marker_clear_since >= course.MARKER_CLEAR_SECONDS:
                self.marker_latched = False
        else:
            self.marker_clear_since = None

        if frame.action == "new_marker":
            if self.marker_latched:
                self.begin_marker_exit(now)
                return
            self.marker_latched = True
            self.marker_exit_until = 0.0
            self.stations += 1
            if self.temperature is None:
                self.traced(now, "marker_seen")
                self.begin_marker_exit(now)
                self.leave_marker(now)
                self.notice(f"Marker {self.stations}: crossing")
                return
            self.brake()
            self.state = "Sampling"
            self.sample_after = now + SETTLE_SECONDS
            self.sample_number = None
            self.traced(now, "marker_brake")
            self.notice(f"Station {self.stations}: settling")
            return
        self.trace.append(frame.row(now - self.began))
        self.apply(frame.channels)

    def sample_station(self, now):
        self.traced(now, "sampling")
        if self.sample_number is None:
            if now >= self.sample_after and self.temperature.ready(now):
                self.sample_number = self.temperature.request_station(now)
                self.notice(f"Station {self.sample_number}: measuring")
            return
        result = self.temperature.station_result(self.sample_number)
        if result is None or result["Status"] == "pending":
            return
        if result["Status"] != "success":
            self.finish(result["Status"], now)
            return
        self.begin_alignment(now)
        self.notice(f"Station {self.sample_number} saved")

    def begin_marker_exit(self, now):
        if not self.marker_exit_until:
            self.marker_exit_until = now + MARKER_CROSS_SECONDS
        self.marker_white_frames = 0
        self.state = "Leaving marker"

    def leave_marker(self, now):
        if len(set(self.pattern)) == 2:
            if self.temperature is None:
                self.resume_following()
                self.follow(now)
            else:
                self.begin_alignment(now)
            return
        if now >= self.marker_exit_until:
            self.finish("marker_timeout", now)
            return
        if self.pattern == self.full_white:
            self.marker_white_frames += 1
            if self.marker_white_frames >= UNCERTAIN_FRAME_LIMIT:
                self.begin_turn_search(now)
            return
        self.marker_white_frames = 0
        self.apply(wheel_channels(self.pwm, self.pwm))
        self.traced(now, "cross_marker")

    def begin_alignment(self, now):
        if self.commands != STOP_PWM:
            self.brake()
        self.state = "Aligning"
        self.phase_until = now + TURN_SETTLE_SECONDS

    def resume_following(self):
        self.tracker = StraightTracker(self.black_level, self.pwm)
        self.tracker.sample(self.pattern)
        self.state = "Following"

    def align(self, now):
        error = weighted_error(self.pattern, self.black)
        if self.state == "Adjusting heading":
            improved = error is not None and (
                error * self.heading_error <= 0 or abs(error) < abs(self.heading_error)
            )
            if improved or now >= self.phase_until:
                self.brake()
                self.state = "Settling heading"
                self.phase_until = now + TURN_SETTLE_SECONDS
            self.traced(now, "adjust_heading")
            return
        if now < self.phase_until:
            return
        if error is None:
            if self.marker_latched and self.pattern == self.full_black:
                self.begin_marker_exit(now)
            elif self.pattern == self.full_white:
                self.begin_turn_search(now)
            else:
                self.finish("no_line_to_align", now)
            return
        if error == 0 or self.state == "Settling heading":
            self.resume_following()
            return
        self.heading_error = error
        self.state = "Adjusting heading"
        self.phase_until = now + HEADING_TURN_SECONDS
        self.yaw("left" if error < 0 else "right")
        self.traced(now, "adjust_heading")

    def begin_turn_search(self, now):
        self.brake()
        self.turn_deadline = now + TURN_SEARCH_SECONDS
        first_side = -1 if self.tracker.last_error <= 0 else 1
        # Offsets count pulses from the heading just after reversing.
        # Probe each side nearby before sweeping farther on either side.
        self.turn_targets = deque(first_side * offset for offset in TURN_SCAN_OFFSETS)
        self.turn_position = 0
        self.look_beyond_incoming_line = (
            self.last_reacquired_at is not None and now - self.last_reacquired_at < QUICK_LINE_LOSS_SECONDS
        )
        self.state = "Preparing reverse"
        self.phase_until = now + TURN_SETTLE_SECONDS
        self.notice("Line lost: backing up before turn search")

    def next_turn_pulse(self, now):
        if self.turn_targets and self.turn_position == self.turn_targets[0]:
            self.turn_targets.popleft()
        if not self.turn_targets:
            self.turn_targets.append(-self.turn_position)
        if self.turn_position == 0:
            # On an immediate retry, look beyond the tape that led back into the same loss.
            self.turn_saw_white = self.pattern == self.full_white
        direction = 1 if self.turn_targets[0] > self.turn_position else -1
        position = self.turn_position + direction
        self.turn_outward = abs(position) > abs(self.turn_position)
        self.turn_position = position
        side = "right" if direction > 0 else "left"
        self.state = f"Turning {side}"
        self.phase_until = now + TURN_PULSE_SECONDS
        self.yaw(side)
        self.traced(now, f"turn_{side}")

    def search_turn(self, now):
        if now >= self.turn_deadline:
            self.finish("turn_timeout", now)
            return
        if self.state in ("Turning left", "Turning right", "Checking turn") and self.pattern == self.full_white:
            self.turn_saw_white = True
        error = weighted_error(self.pattern, self.black)
        can_accept = not self.look_beyond_incoming_line or self.turn_saw_white
        found = self.turn_outward and can_accept and error is not None and abs(error) <= NEAR_CENTER_ERROR

        if self.state.startswith("Turning ") and found:
            # Brake as soon as a usable pattern appears, then read it stationary.
            self.brake()
            self.state = "Checking turn"
            self.phase_until = now + TURN_SETTLE_SECONDS
            self.traced(now, "verify_line_after_turn")
            return
        if now < self.phase_until:
            self.traced(now, self.state.lower().replace(" ", "_"))
            return
        if self.state == "Preparing reverse":
            self.state = "Backing up"
            self.phase_until = now + REVERSE_SECONDS
            self.apply(wheel_channels(-self.pwm, -self.pwm))
            self.traced(now, "backing_up")
        elif self.state == "Backing up":
            self.brake()
            self.state = "Preparing turn"
            self.phase_until = now + TURN_SETTLE_SECONDS
        elif self.state.startswith("Turning "):
            self.brake()
            self.state = "Checking turn"
            self.phase_until = now + TURN_SETTLE_SECONDS
        elif self.state == "Checking turn" and found:
            self.last_reacquired_at = now
            self.resume_following()
            self.notice("Tape reacquired")
        else:
            self.next_turn_pulse(now)

    def tick(self, now):
        self.pattern = read_pattern(self.sensor_order)
        if self.temperature is not None and not self.temperature_fault:
            try:
                self.temperature.tick(now, preview=self.state != "Sampling")
            except (OSError, RuntimeError) as exc:
                self.temperature_fault = str(exc)
                if self.tracker is not None:
                    self.finish("temperature_fault", now)
                self.notice(self.temperature_fault)

        if self.state == "Idle":
            return
        if now >= self.deadline:
            self.finish("time_limit" if self.tracker is not None else "jog_complete", now)
        elif self.state == "Manual":
            if self.manual_action in ("turn-left", "turn-right"):
                self.yaw(self.manual_action.split("-")[1])
            else:
                self.apply(tuple(sign * self.pwm for sign in JOG_DIRECTIONS[self.manual_action]))
        elif self.state == "Sampling":
            self.sample_station(now)
        elif self.state == "Leaving marker":
            self.leave_marker(now)
        elif self.state in ("Aligning", "Adjusting heading", "Settling heading"):
            self.align(now)
        elif self.state != "Following":
            self.search_turn(now)
        else:
            self.follow(now)

    def publish(self, now):
        temperature = (self.temperature.snapshot() if self.temperature is not None
                       else {"reading": None, "status": "Sampling skipped", "saved": 0})
        if self.temperature_fault:
            temperature["status"] = self.temperature_fault
        self.telemetry.publish({
            "state": self.state, "message": self.message, "pattern": self.pattern,
            "sensors": self.sensor_order, "black_level": self.black_level,
            "pwm": self.commands,
            "stations": self.stations, "temperature": temperature,
            "run_id": self.run_id,
        })
        if self.terminal.keyboard:
            remaining = max(0, self.deadline - now) if self.state != "Idle" else None
            self.terminal.draw(self.state, self.pattern, self.pwm, self.duration, remaining, self.stations,
                               self.turn_pwm)

    def loop(self):
        if not self.terminal.keyboard:
            self.notice("Assessment ready. Use start, stop, forward, backward, left, right, turn-left, turn-right, status or quit.")
        next_tick = next_display = time.monotonic()
        while True:
            commands = self.terminal.read(max(0, next_tick - time.monotonic()))
            now = time.monotonic()
            if commands is None:
                self.finish("input_closed", now)
                return
            for words in commands:
                if not self.handle(words, time.monotonic()):
                    return
            now = time.monotonic()
            if now >= next_tick:
                self.tick(now)
                next_tick = now + 1 / course.CONTROL_HZ
            if now >= next_display:
                self.publish(now)
                next_display = now + SCREEN_INTERVAL


def run_assessment(sensor_order, black_level, pwm, duration, port, turn_pwm=None, *, skip_sampling=False):
    temperature = None if skip_sampling else AssessmentTemperature()
    controller = None
    try:
        with open_telemetry(port) as telemetry, FieldTerminal() as terminal:
            try:
                with assessment_hardware() as motor:
                    controller = Assessment(motor, terminal, telemetry, temperature, sensor_order, black_level, pwm,
                                            duration, turn_pwm)
                    if temperature is not None:
                        try:
                            temperature.start()
                        except (OSError, RuntimeError) as exc:
                            controller.temperature_fault = str(exc)
                            controller.notice(f"DHT11: {exc}")
                    controller.loop()
            finally:
                try:
                    if controller is not None:
                        controller.write_trace()
                finally:
                    if temperature is not None:
                        temperature.stop()
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError) as exc:
        print(f"Assessment error: {exc}", file=sys.stderr, flush=True)
        return 1
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", nargs="?", choices=("assessment",), type=str.lower, default="assessment")
    parser.add_argument("--sensor-order", nargs=4, choices=SENSOR_NAMES, default=SENSOR_NAMES)
    parser.add_argument("--black-level", type=int, choices=(0, 1), default=course.BLACK_LEVEL)
    parser.add_argument("--pwm", type=int, default=DEFAULT_PWM,
                        help=f"PWM for forward, reverse and strafing (default: {DEFAULT_PWM}).")
    parser.add_argument("--turn-pwm", type=int,
                        help=f"PWM for in-place turns, including Z/C "
                             f"(default: {100 * TURN_PWM_FRACTION:g}%% of --pwm).")
    parser.add_argument("--duration", type=float, default=DEFAULT_RUN_SECONDS, help="Autonomous run time limit in seconds.")
    parser.add_argument("--skip-sampling", action="store_true",
                        help="Test line following by crossing sample markers without stopping for DHT11 readings.")
    parser.add_argument("--telemetry-port", type=int, default=TELEMETRY_PORT)
    args = parser.parse_args()
    if len(set(args.sensor_order)) != len(SENSOR_NAMES):
        parser.error("--sensor-order must list each sensor once, from left to right")
    if not 1 <= args.pwm <= MAX_TEST_PWM:
        parser.error(f"--pwm must be between 1 and {MAX_TEST_PWM}")
    if args.turn_pwm is not None and not 1 <= args.turn_pwm <= MAX_TEST_PWM:
        parser.error(f"--turn-pwm must be between 1 and {MAX_TEST_PWM}")
    if not 0.05 <= args.duration <= MAX_RUN_SECONDS:
        parser.error(f"--duration must be between 0.05 and {MAX_RUN_SECONDS:g} seconds")
    if not 1 <= args.telemetry_port <= 65535:
        parser.error("--telemetry-port must be between 1 and 65535")
    return run_assessment(args.sensor_order, args.black_level, args.pwm, args.duration, args.telemetry_port,
                          args.turn_pwm, skip_sampling=args.skip_sampling)


if __name__ == "__main__":
    raise SystemExit(main())
