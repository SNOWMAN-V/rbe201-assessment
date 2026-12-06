"""Keyboard input and a dashboard for the Assessment controller."""

import os
import re
import select
import sys
import time


KEY_ACTIONS = {
    b"\r": "start", b"\n": "start", b" ": "stop",
    b"w": "forward", b"a": "left", b"s": "backward", b"d": "right", b"q": "quit",
    b"z": "turn-left", b"c": "turn-right",
}
CSI = re.compile(rb"\x1b\[[0-?]*[ -/]*[@-~]")
PASTE_START = b"\x1b[200~"
PASTE_END = b"\x1b[201~"
OPEN_SCREEN = b"\x1b[?1049h\x1b[?25l\x1b[?2004h"
CLOSE_SCREEN = b"\x1b[?2004l\x1b[0m\x1b[?25h\x1b[?1049l"
SCREEN_INTERVAL = 0.1
START_REPEAT_GAP = 0.25


class KeyboardCommands:
    def __init__(self):
        self.pending = b""
        self.pasting = False
        self.last_start_key = float("-inf")

    def feed(self, chunk):
        data = self.pending + chunk
        self.pending = b""
        actions = []
        while data:
            if self.pasting:
                end = data.find(PASTE_END)
                if end < 0:
                    self.pending = data[-(len(PASTE_END) - 1):]
                    break
                self.pasting = False
                data = data[end + len(PASTE_END):]
                continue

            if data.startswith(b"\x1b"):
                if data.startswith(b"\x1b["):
                    sequence = CSI.match(data)
                    if sequence is None:
                        self.pending = data if len(data) < 64 else b""
                        break
                    self.pasting = sequence.group() == PASTE_START
                    data = data[sequence.end():]
                    continue
                size = 3 if data.startswith(b"\x1bO") else 2
                if len(data) < size:
                    self.pending = data
                    break
                data = data[size:]
                continue

            action = KEY_ACTIONS.get(data[:1].lower())
            data = data[1:]
            if action == "start":
                now = time.monotonic()
                repeated = now - self.last_start_key < START_REPEAT_GAP
                self.last_start_key = now
                if repeated:
                    continue
            if action is not None:
                actions.append(action)

        # Stop or quit wins over any movement keys received in the same read.
        for action in ("quit", "stop"):
            if action in actions:
                return [[action]]
        return [[actions[-1]]] if actions else []


class FieldTerminal:
    def __init__(self):
        self.input_fd = sys.stdin.fileno()
        self.keyboard = sys.stdin.isatty() and sys.stdout.isatty()
        self.output_fd = None
        self.original_input = None
        self.input_buffer = b""
        self.output_buffer = b""
        self.keys = KeyboardCommands()
        self.message = "Ready"

    def __enter__(self):
        if self.keyboard:
            import termios

            self.output_fd = os.open(os.ttyname(sys.stdout.fileno()), os.O_WRONLY | os.O_NONBLOCK | os.O_NOCTTY)
            try:
                self.original_input = termios.tcgetattr(self.input_fd)
                settings = termios.tcgetattr(self.input_fd)
                settings[0] &= ~termios.IXON
                settings[3] &= ~(termios.ICANON | termios.ECHO)
                settings[6][termios.VMIN] = 1
                settings[6][termios.VTIME] = 0
                termios.tcsetattr(self.input_fd, termios.TCSAFLUSH, settings)
                self.output_buffer = OPEN_SCREEN
                self.flush_screen()
            except BaseException:
                self.__exit__(None, None, None)
                raise
        return self

    def __exit__(self, exc_type, exc, traceback):
        if self.output_fd is None:
            return
        import termios

        try:
            self.output_buffer = CLOSE_SCREEN
            self.flush_screen()
        except OSError:
            pass
        finally:
            try:
                if self.original_input is not None:
                    termios.tcsetattr(self.input_fd, termios.TCSAFLUSH, self.original_input)
            finally:
                os.close(self.output_fd)
                self.output_fd = None

    def read(self, timeout):
        ready, _, _ = select.select([self.input_fd], [], [], timeout)
        if not ready:
            return []
        chunk = os.read(self.input_fd, 4096)
        if not chunk:
            return None
        if self.keyboard:
            return self.keys.feed(chunk)

        lines = (self.input_buffer + chunk).split(b"\n")
        self.input_buffer = lines.pop()
        if len(self.input_buffer) >= 4096:
            raise RuntimeError("Terminal input exceeded the command length limit.")
        return [line.decode(errors="replace").lower().split() for line in lines]

    def notice(self, message):
        self.message = message
        if not self.keyboard:
            print(message, flush=True)

    def flush_screen(self):
        if self.output_buffer:
            try:
                written = os.write(self.output_fd, self.output_buffer)
            except BlockingIOError:
                return
            self.output_buffer = self.output_buffer[written:]

    def draw(self, state, sensors, pwm, auto_limit, remaining, markers, turn_pwm):
        # Keep terminal backpressure out of the motor-control loop.
        self.flush_screen()
        if self.output_buffer:
            return
        size = os.get_terminal_size(self.output_fd)
        probes = "    ".join(sensors or "----")
        seconds = f"{remaining:.1f} s left" if remaining is not None else f"{auto_limit:g} s run limit"
        lines = [
            "  RBE201  /  Assessment",
            "",
            f"  {state:<12}   PWM {pwm}, turn {turn_pwm}   |   {seconds}",
            "",
            "  X1   X2   X3   X4",
            f"   {probes}",
            f"  Stations {markers}   |   {self.message}",
            "",
        ]
        keys = [
            "  [Enter] Start auto    [Space] Stop    [Q] Exit",
            "  [W] Forward  [A] Left  [S] Backward  [D] Right",
            "  [Z] Turn left    [C] Turn right",
        ]
        if size.lines and size.lines < len(lines) + len(keys):
            lines = [line for line in lines if line][:max(0, size.lines - len(keys))]
        lines = (lines + keys)[:size.lines or None]
        width = (size.columns or 80) - 1
        body = "\r\n".join(line[:width] for line in lines)
        self.output_buffer = ("\x1b[H\x1b[2J" + body).encode("ascii", errors="replace")
        self.flush_screen()
