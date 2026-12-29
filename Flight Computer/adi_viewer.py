"""Live glass-cockpit display (PFD) for all three flight computers.

Demo, no hardware needed:   python adi_viewer.py bench
                            python adi_viewer.py rc
                            python adi_viewer.py rocket
Real Arduino over USB:      python adi_viewer.py COM3
                            (needs: python -m pip install pyserial)

Close the Arduino Serial Monitor first: only one program can use the port.
"""
import importlib.util
import sys
import tempfile
import time
import tkinter as tk
from math import cos, isfinite, radians, sin
from pathlib import Path

DEMOS = {"bench": "1_BENCH_Flight_Computer",
         "rc": "2_RC_Flight_Computer",
         "rocket": "3_ROCKET_Flight_Computer"}

WARNINGS = {1: "MOTION SENSOR", 2: "PRESSURE SENSOR", 4: "NO COMPASS", 8: "NO SD CARD"}

WIDTH, HEIGHT = 860, 590
CX, CY = 390, 280           # centre of the horizon
HALF = 200                  # half the size of the horizon window
PIXELS_PER_DEGREE = 6       # pitch ladder
ALT_PIXELS_PER_M = 4        # altitude tape
VS_PIXELS_PER_MS = 15       # vertical speed scale
HDG_PIXELS_PER_DEG = 4      # heading tape
SKY, GROUND, PANEL, TAPE = "#1f77c9", "#7a4a1e", "#15181c", "#3a4048"
FONT = "Consolas"


def parse_line(line):
    """Turn 'ADI,time,roll,pitch,heading,altitude,climb,flags' into numbers.

    Returns None if the line was damaged on the way.
    """
    parts = line.strip().split(",")
    if len(parts) != 8 or parts[0] != "ADI":
        return None
    try:
        _, roll, pitch, heading, altitude, climb = map(float, parts[1:7])
        flags = int(parts[7])
    except ValueError:
        return None
    if not (abs(roll) <= 180 and abs(pitch) <= 90 and 0 <= heading <= 360
            and isfinite(altitude) and isfinite(climb) and 0 <= flags <= 15):
        return None
    return roll, pitch, heading, altitude, climb, flags


class DemoSource:
    """Runs a Python flight computer at real speed."""
    stopped_message = "DEMO FINISHED"

    def __init__(self, name):
        path = Path(__file__).parent / DEMOS[name] / f"{DEMOS[name]}.py"
        spec = importlib.util.spec_from_file_location("flight_computer", path)
        self.computer = importlib.util.module_from_spec(spec)
        sys.modules["flight_computer"] = self.computer
        spec.loader.exec_module(self.computer)

        self.text = ""
        self.computer.board.write = self.collect
        self.computer.board.sd_folder = Path(tempfile.mkdtemp())
        self.computer.setup()
        self.offset = time.monotonic() - self.computer.board.time

    def collect(self, text):
        self.text += text

    def read(self):
        board = self.computer.board
        now = min(time.monotonic() - self.offset, self.computer.FLIGHT_SECONDS)
        while board.time < now:
            self.computer.loop()
        text, self.text = self.text, ""
        return text


class UsbSource:
    """Reads the Arduino through the USB port."""
    stopped_message = "NO NEW DATA"

    def __init__(self, port):
        import serial
        self.port = serial.Serial(port, 115200, timeout=0)

    def read(self):
        return self.port.read(4096).decode("ascii", errors="replace")


class Viewer:
    def __init__(self, source):
        self.source = source
        self.buffer = ""
        self.message = "Waiting for data"
        self.data = None
        self.last_data = 0.0
        self.root = tk.Tk()
        self.root.title("Flight computer")
        self.root.resizable(False, False)
        self.canvas = tk.Canvas(self.root, width=WIDTH, height=HEIGHT,
                                bg=PANEL, highlightthickness=0)
        self.canvas.pack()

    def run(self):
        self.update()
        self.root.mainloop()

    def update(self):
        try:
            self.buffer += self.source.read()
        except OSError:  # the USB cable was unplugged
            self.message = "USB DISCONNECTED"
        *lines, self.buffer = self.buffer.split("\n")
        for line in lines:
            self.handle(line)
        self.draw()
        self.root.after(30, self.update)

    def handle(self, line):
        data = parse_line(line)
        if data:
            self.data = data
            self.last_data = time.monotonic()
            self.message = self.source.stopped_message
        elif line.startswith("VERSION,"):
            self.root.title(f"Flight computer - VERSION {line[8:].strip()}")
        elif line.startswith(("Calibrating", "ERROR,")):
            self.message = line.strip()

    # ---- drawing: a glass-cockpit primary flight display (PFD) ----

    def draw(self):
        self.canvas.delete("all")
        if self.data:
            roll, pitch, heading, altitude, climb, flags = self.data
            self.draw_horizon(roll, pitch)
            self.draw_frame()
            self.draw_bank_scale(roll)
            self.draw_aircraft()
            self.draw_altitude_tape(altitude)
            self.draw_climb_scale(climb)
            self.draw_heading_tape(heading)
            self.draw_left_panel(roll, pitch, flags)
        if time.monotonic() - self.last_data > 1:
            self.canvas.create_rectangle(CX - 200, CY + 60, CX + 200, CY + 110,
                                         fill="#a01818", outline="white")
            self.text(CX, CY + 85, self.message, 14)

    @staticmethod
    def number(value, sign=""):
        """One decimal, no '-0.0'; whole numbers once the value gets large."""
        value = round(value, 1) + 0.0
        return f"{value:{sign}.0f}" if abs(value) >= 1000 else f"{value:{sign}.1f}"

    def text(self, x, y, text, size, color="white", anchor="center"):
        self.canvas.create_text(x, y, text=text, fill=color, anchor=anchor,
                                font=(FONT, size, "bold"))

    def draw_horizon(self, roll, pitch):
        c, s = cos(radians(roll)), sin(radians(roll))

        def place(right, degrees_up):
            """A point on the outside world, tilted by roll, moved by pitch."""
            up = (degrees_up - pitch) * PIXELS_PER_DEGREE
            return CX + right * c - up * s, CY - right * s - up * c

        self.canvas.create_rectangle(0, 0, WIDTH, HEIGHT, fill=SKY, outline="")
        far = 2000
        self.canvas.create_polygon(*place(-far, 0), *place(far, 0),
                                   *place(far, -500), *place(-far, -500),
                                   fill=GROUND)
        self.canvas.create_line(*place(-far, 0), *place(far, 0),
                                fill="white", width=2)
        # Pitch ladder: long lines every 10 deg, short every 5, tiny every 2.5.
        for step in range(-36, 37):
            angle = step * 2.5
            if angle == 0 or abs(angle - pitch) > 22:
                continue
            half = 70 if angle % 10 == 0 else 35 if angle % 5 == 0 else 15
            self.canvas.create_line(*place(-half, angle), *place(half, angle),
                                    fill="white", width=2)
            if angle % 10 == 0:
                self.text(*place(-half - 18, angle), str(abs(int(angle))), 10)
                self.text(*place(half + 18, angle), str(abs(int(angle))), 10)

    def draw_frame(self):
        """Hide everything outside the horizon window."""
        left, right, top, bottom = CX - HALF, CX + HALF, CY - HALF, CY + HALF
        for box in ((0, 0, WIDTH, top), (0, bottom, WIDTH, HEIGHT),
                    (0, 0, left, HEIGHT), (right, 0, WIDTH, HEIGHT)):
            self.canvas.create_rectangle(*box, fill=PANEL, outline="")

    def draw_bank_scale(self, roll):
        radius = 175
        for angle in (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60):
            s, c = sin(radians(angle)), cos(radians(angle))
            length = 16 if angle % 30 == 0 else 9
            self.canvas.create_line(CX + radius * s, CY - radius * c,
                                    CX + (radius + length) * s,
                                    CY - (radius + length) * c,
                                    fill="white", width=2)
        # The yellow pointer always points at the sky.
        points = []
        for angle, distance in ((-roll, radius - 2), (-roll - 4, radius - 18),
                                (-roll + 4, radius - 18)):
            points += [CX + distance * sin(radians(angle)),
                       CY - distance * cos(radians(angle))]
        self.canvas.create_polygon(*points, fill="#ffd400")

    def draw_aircraft(self):
        for side in (-1, 1):
            self.canvas.create_polygon(CX + side * 120, CY - 4, CX + side * 50, CY - 4,
                                       CX + side * 50, CY + 14, CX + side * 42, CY + 14,
                                       CX + side * 42, CY + 4, CX + side * 120, CY + 4,
                                       fill="black", outline="#ffd400", width=2)
        self.canvas.create_rectangle(CX - 5, CY - 5, CX + 5, CY + 5,
                                     fill="black", outline="#ffd400", width=2)

    def draw_tape(self, x1, x2, centre, value, scale, minor, major, label):
        """Scale marks for a moving tape; `centre` is where `value` sits."""
        y_top, y_bottom = CY - HALF, CY + HALF
        self.canvas.create_rectangle(x1, y_top, x2, y_bottom, fill=TAPE, outline="#666")
        first = int((value - HALF / scale) // minor) * minor
        mark = first
        while mark <= value + HALF / scale:
            y = centre - (mark - value) * scale
            if y_top + 8 < y < y_bottom - 8:
                big = mark % major == 0
                self.canvas.create_line(x1, y, x1 + (14 if big else 7), y,
                                        fill="white", width=2)
                if big:
                    self.text(x1 + 20, y, label(mark), 11, "white", "w")
            mark += minor

    def draw_altitude_tape(self, altitude):
        x1, x2 = CX + HALF + 12, CX + HALF + 100
        self.draw_tape(x1, x2, CY, altitude, ALT_PIXELS_PER_M, 5, 10,
                       lambda m: f"{m:.0f}")
        self.text((x1 + x2) / 2, CY - HALF - 14, "ALT m", 11, "#9aa4ae")
        # The box shows the exact value, pointing at the tape.
        self.canvas.create_polygon(x1 - 6, CY, x1 + 4, CY - 16, x2, CY - 16,
                                   x2, CY + 16, x1 + 4, CY + 16,
                                   fill="black", outline="white", width=2)
        self.text(x2 - 6, CY, self.number(altitude), 15 if abs(altitude) < 1000 else 12,
                  "white", "e")

    def draw_climb_scale(self, climb):
        x1, x2 = CX + HALF + 110, CX + HALF + 165
        top, bottom = CY - 160, CY + 160
        self.canvas.create_rectangle(x1, top, x2, bottom, fill=TAPE, outline="#666")
        self.text((x1 + x2) / 2, CY - HALF - 14, "V/S", 11, "#9aa4ae")
        for speed in range(-10, 11, 5):
            y = CY - speed * VS_PIXELS_PER_MS
            self.canvas.create_line(x1, y, x1 + 10, y, fill="white", width=2)
            self.text(x1 + 14, y, f"{abs(speed)}", 10, "white", "w")
        shown = max(-10.0, min(10.0, climb))
        self.canvas.create_line(x2, CY, x1 + 2, CY - shown * VS_PIXELS_PER_MS,
                                fill="#3df03d", width=3)
        self.text((x1 + x2) / 2, bottom + 16, self.number(climb, "+"), 12, "#3df03d")
        self.text((x1 + x2) / 2, bottom + 34, "m/s", 9, "#9aa4ae")

    def draw_heading_tape(self, heading):
        top, bottom = CY + HALF + 34, CY + HALF + 80
        left, right = CX - HALF, CX + HALF
        self.canvas.create_rectangle(left, top, right, bottom, fill=TAPE, outline="#666")
        names = {0: "N", 90: "E", 180: "S", 270: "W"}
        first = int(heading - 50) // 5 * 5
        for mark in range(first, first + 105, 5):
            x = CX + (mark - heading) * HDG_PIXELS_PER_DEG
            if not left + 10 < x < right - 10:
                continue
            big = mark % 10 == 0
            self.canvas.create_line(x, top, x, top + (12 if big else 6),
                                    fill="white", width=2)
            if mark % 30 == 0:
                self.text(x, top + 26, names.get(mark % 360, str(mark % 360 // 10)), 11)
        self.canvas.create_rectangle(CX - 30, top - 26, CX + 30, top - 2,
                                     fill="black", outline="white", width=2)
        self.text(CX, top - 14, f"{round(heading) % 360:03d}", 13)
        self.canvas.create_polygon(CX - 6, top, CX + 6, top, CX, top + 8, fill="white")

    def draw_left_panel(self, roll, pitch, flags):
        x = 18
        self.canvas.create_rectangle(x, CY - HALF, CX - HALF - 14, CY - 60,
                                     fill=TAPE, outline="#666")
        self.text(x + 10, CY - HALF + 18, "NO AIRSPEED", 10, "#9aa4ae", "w")
        self.text(x + 10, CY - HALF + 36, "SENSOR", 10, "#9aa4ae", "w")
        rows = (("ROLL", self.number(roll, "+") + "°"), ("PITCH", self.number(pitch, "+") + "°"))
        for i, (name, value) in enumerate(rows):
            self.text(x, CY - 20 + i * 60, name, 10, "#9aa4ae", "w")
            self.text(x, CY + 2 + i * 60, value, 16, "white", "w")
        active = [text for bit, text in WARNINGS.items() if flags & bit]
        for i, text in enumerate(active):
            self.text(x, CY + 130 + i * 22, text, 10, "#ff9d2e", "w")


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    choice = sys.argv[1]
    if choice.lower() in DEMOS:
        source = DemoSource(choice.lower())
    else:
        try:
            source = UsbSource(choice)
        except ImportError:
            sys.exit("USB mode needs pyserial: python -m pip install pyserial")
        except OSError as error:
            sys.exit(f"Could not open {choice}: {error}")
    Viewer(source).run()


if __name__ == "__main__":
    main()
