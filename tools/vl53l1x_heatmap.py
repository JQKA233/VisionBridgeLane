import queue
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        "Missing dependency: pyserial\n"
        "Install it with: pip install pyserial"
    ) from exc


GRID_ROWS = 2
GRID_COLS = 2
GRID_COUNT = GRID_ROWS * GRID_COLS
CELL_SIZE = 150
CELL_GAP = 14
CANVAS_PADDING = 20
DEFAULT_BAUDRATE = "115200"
DEFAULT_MAX_DISTANCE_MM = 400
SAFE_COLOR = "#1f9d55"
BACKGROUND_COLOR = "#101820"
SAFE_LABEL = "Safe"


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def rgb_to_hex(rgb: tuple[int, int, int]) -> str:
    return "#%02x%02x%02x" % rgb


def distance_to_color(distance_mm: int, max_distance_mm: int) -> str:
    if distance_mm < 0 or distance_mm >= max_distance_mm:
        return SAFE_COLOR

    ratio = clamp(distance_mm / max_distance_mm, 0.0, 1.0)
    red = int(255 - 170 * ratio)
    green = int(48 + 150 * ratio)
    blue = int(48 + 32 * ratio)

    return rgb_to_hex((red, green, blue))


def parse_frame(line: str) -> tuple[list[int], float] | None:
    line = line.strip()
    if not line.startswith("Z,"):
        return None

    parts = line.split(",")
    if len(parts) < GRID_COUNT + 3 or parts[-2] != "HZ":
        return None

    try:
        zones = [int(value) for value in parts[1:1 + GRID_COUNT]]
        hz = float(parts[-1])
    except ValueError:
        return None

    return zones, hz


class SerialReader(threading.Thread):
    def __init__(self, port: str, baudrate: int, output_queue: queue.Queue):
        super().__init__(daemon=True)
        self.port = port
        self.baudrate = baudrate
        self.output_queue = output_queue
        self._stop_event = threading.Event()
        self._serial = None

    def stop(self) -> None:
        self._stop_event.set()
        if self._serial and self._serial.is_open:
            try:
                self._serial.close()
            except serial.SerialException:
                pass

    def run(self) -> None:
        try:
            self._serial = serial.Serial(self.port, self.baudrate, timeout=0.2)
        except serial.SerialException as exc:
            self.output_queue.put(("error", f"Open serial failed: {exc}"))
            return

        self.output_queue.put(("status", f"Connected {self.port} @ {self.baudrate}"))

        while not self._stop_event.is_set():
            try:
                raw = self._serial.readline()
            except serial.SerialException as exc:
                self.output_queue.put(("error", f"Serial read failed: {exc}"))
                break

            if not raw:
                continue

            line = raw.decode("utf-8", errors="ignore").strip()
            frame = parse_frame(line)
            if frame is not None:
                self.output_queue.put(("frame", frame))

        self.output_queue.put(("status", "Serial disconnected"))


class HeatmapApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("VL53L1X 2x2 Obstacle View")
        self.root.configure(bg=BACKGROUND_COLOR)

        self.queue: queue.Queue = queue.Queue()
        self.reader: SerialReader | None = None
        self.current_zones = [-1] * GRID_COUNT
        self.current_hz = 0.0
        self.last_update_time = 0.0

        self.port_var = tk.StringVar()
        self.baud_var = tk.StringVar(value=DEFAULT_BAUDRATE)
        self.max_distance_var = tk.StringVar(value=str(DEFAULT_MAX_DISTANCE_MM))
        self.status_var = tk.StringVar(value="Disconnected")
        self.frame_var = tk.StringVar(value="Frame Hz: --")
        self.updated_var = tk.StringVar(value="Last Update: --")

        self.rectangles: list[int] = []
        self.text_labels: list[int] = []

        self._build_ui()
        self.refresh_ports()
        self.update_canvas()
        self.root.after(60, self.poll_queue)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    def _build_ui(self) -> None:
        container = ttk.Frame(self.root, padding=16)
        container.pack(fill="both", expand=True)

        controls = ttk.Frame(container)
        controls.pack(fill="x")

        ttk.Label(controls, text="Port").grid(row=0, column=0, sticky="w")
        self.port_combo = ttk.Combobox(controls, textvariable=self.port_var, width=18, state="readonly")
        self.port_combo.grid(row=1, column=0, padx=(0, 12), sticky="we")

        ttk.Label(controls, text="Baud").grid(row=0, column=1, sticky="w")
        ttk.Entry(controls, textvariable=self.baud_var, width=12).grid(row=1, column=1, padx=(0, 12), sticky="we")

        ttk.Label(controls, text="Max Distance (mm)").grid(row=0, column=2, sticky="w")
        ttk.Entry(controls, textvariable=self.max_distance_var, width=14).grid(row=1, column=2, padx=(0, 12), sticky="we")

        ttk.Button(controls, text="Refresh", command=self.refresh_ports).grid(row=1, column=3, padx=(0, 8))
        self.connect_button = ttk.Button(controls, text="Connect", command=self.toggle_connection)
        self.connect_button.grid(row=1, column=4)

        info = ttk.Frame(container, padding=(0, 12, 0, 12))
        info.pack(fill="x")
        ttk.Label(info, textvariable=self.status_var).pack(anchor="w")
        ttk.Label(info, textvariable=self.frame_var).pack(anchor="w")
        ttk.Label(info, textvariable=self.updated_var).pack(anchor="w")

        width = CANVAS_PADDING * 2 + GRID_COLS * CELL_SIZE + (GRID_COLS - 1) * CELL_GAP
        height = CANVAS_PADDING * 2 + GRID_ROWS * CELL_SIZE + (GRID_ROWS - 1) * CELL_GAP
        self.canvas = tk.Canvas(
            container,
            width=width,
            height=height,
            bg=BACKGROUND_COLOR,
            highlightthickness=0,
        )
        self.canvas.pack()

        for row in range(GRID_ROWS):
            for col in range(GRID_COLS):
                x0 = CANVAS_PADDING + col * (CELL_SIZE + CELL_GAP)
                y0 = CANVAS_PADDING + row * (CELL_SIZE + CELL_GAP)
                x1 = x0 + CELL_SIZE
                y1 = y0 + CELL_SIZE
                rect = self.canvas.create_rectangle(
                    x0, y0, x1, y1,
                    fill=SAFE_COLOR,
                    outline="#dfe6e9",
                    width=2,
                )
                label = self.canvas.create_text(
                    (x0 + x1) / 2,
                    (y0 + y1) / 2,
                    text=SAFE_LABEL,
                    fill="white",
                    font=("Segoe UI", 18, "bold"),
                )
                self.rectangles.append(rect)
                self.text_labels.append(label)

                zone_id = row * GRID_COLS + col + 1
                self.canvas.create_text(
                    x0 + 10,
                    y0 + 12,
                    text=f"{zone_id}",
                    fill="#ecf0f1",
                    font=("Segoe UI", 10),
                    anchor="w",
                )

    def refresh_ports(self) -> None:
        ports = [port.device for port in list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def toggle_connection(self) -> None:
        if self.reader is not None:
            self.disconnect()
        else:
            self.connect()

    def connect(self) -> None:
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("Warning", "Select a serial port first.")
            return

        try:
            baudrate = int(self.baud_var.get().strip())
        except ValueError:
            messagebox.showwarning("Warning", "Baudrate must be an integer.")
            return

        self.reader = SerialReader(port, baudrate, self.queue)
        self.reader.start()
        self.connect_button.config(text="Disconnect")
        self.status_var.set(f"Connecting {port} ...")

    def disconnect(self) -> None:
        if self.reader is not None:
            self.reader.stop()
            self.reader = None
        self.connect_button.config(text="Connect")
        self.status_var.set("Disconnected")

    def poll_queue(self) -> None:
        while True:
            try:
                msg_type, payload = self.queue.get_nowait()
            except queue.Empty:
                break

            if msg_type == "frame":
                zones, hz = payload
                self.current_zones = zones
                self.current_hz = hz
                self.last_update_time = time.time()
                self.update_canvas()
            elif msg_type == "status":
                self.status_var.set(payload)
            elif msg_type == "error":
                self.status_var.set(payload)
                messagebox.showerror("Serial Error", payload)
                self.disconnect()

        self.root.after(60, self.poll_queue)

    def update_canvas(self) -> None:
        try:
            max_distance_mm = max(1, int(self.max_distance_var.get().strip()))
        except ValueError:
            max_distance_mm = DEFAULT_MAX_DISTANCE_MM

        for index, distance in enumerate(self.current_zones):
            color = distance_to_color(distance, max_distance_mm)
            self.canvas.itemconfig(self.rectangles[index], fill=color)
            label = SAFE_LABEL if distance < 0 or distance >= max_distance_mm else f"{distance}\nmm"
            self.canvas.itemconfig(self.text_labels[index], text=label)

        self.frame_var.set(f"Frame Hz: {self.current_hz:.2f}")
        if self.last_update_time > 0:
            age = time.time() - self.last_update_time
            self.updated_var.set(f"Last Update: {age:.1f}s ago")
        else:
            self.updated_var.set("Last Update: --")

    def on_close(self) -> None:
        self.disconnect()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    style = ttk.Style()
    if "vista" in style.theme_names():
        style.theme_use("vista")
    HeatmapApp(root)
    root.resizable(False, False)
    root.mainloop()


if __name__ == "__main__":
    main()
