"""
Giao diện ghi dữ liệu IMU (ESP32 + ICM20602) đoạn P1 -> P2, vẽ đồ thị và tính góc yaw (quay quanh Z).

ESP32 (READ_ICM20602.ino) gửi mỗi dòng:
    seq,t_us,roll,pitch,gX,gY,gZ,angZ,satZ
    - t_us : thời gian ESP32 (micros)
    - angZ : tích phân gZ ở 500 Hz trên ESP32, chưa trừ bias (độ)
    - satZ : số mẫu gZ bị bão hòa (cộng dồn)
qua UDP (cổng 4210) và Serial/COM (115200 baud).

WiFi: ESP32 tự phát WiFi "tuan". Laptop nối vào WiFi đó, chương trình gửi HELLO đến
192.168.4.1 mỗi giây để ESP32 biết địa chỉ laptop và gửi dữ liệu về.

Yaw = K * [(angZ - angZ0) - bias * t], với bias = độ dốc của angZ trong đoạn đứng yên đầu tiên.

Chạy:  python imu_udp_logger.py      (COM cần: pip install pyserial)
"""
import csv
import queue
import re
import socket
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import matplotlib
import numpy as np

matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

UDP_PORT = 4210
ESP_IP = "192.168.4.1"  # IP mặc định của ESP32 khi tự phát WiFi
HELLO_INTERVAL_S = 1.0
FIELD_NAMES = ["seq", "t_us", "roll", "pitch", "gX", "gY", "gZ", "angZ", "satZ"]
# Lưới 3x2: cột trái là góc, cột phải là vận tốc góc
PLOT_LAYOUT = [("roll", "deg"), ("gX", "deg/s"),
               ("pitch", "deg"), ("gY", "deg/s"),
               ("yaw", "deg"), ("gZ", "deg/s")]
REST_MOTION_LIMIT = 1.0  # deg/s: vượt mức này trong đoạn "đứng yên" -> cảnh báo
NUM_RE = re.compile(r"-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?")


def parse_line(text):
    """Lấy các số trong dòng, bỏ tiền tố kiểu 'đã gửi: '. Trả về list float hoặc None."""
    if ":" in text:
        text = text.rsplit(":", 1)[1]
    parts = [p.strip() for p in text.strip().split(",")]
    if len(parts) < 2 or not all(NUM_RE.fullmatch(p) for p in parts):
        return None
    return [float(p) for p in parts]


def compute(rows, names, rest_s, k):
    """Trả về (t, series, info). rows: mỗi dòng [t_host, *values]."""
    a = np.asarray(rows, dtype=float)
    info = {}
    if names != FIELD_NAMES:
        t = a[:, 0] - a[0, 0]
        return t, {n: a[:, i + 1] for i, n in enumerate(names)}, info

    col = {n: a[:, i + 1] for i, n in enumerate(names)}
    d = np.diff(col["t_us"])
    d[d < 0] += 2 ** 32  # micros() tràn sau ~71 phút
    t = np.concatenate(([0.0], np.cumsum(d))) * 1e-6

    ang = col["angZ"]
    rest = t <= rest_s
    rest_ok = rest.sum() >= 5 and t[rest][-1] >= 0.8 * rest_s
    bias = np.polyfit(t[rest], ang[rest], 1)[0] if rest_ok else 0.0
    yaw = k * ((ang - ang[0]) - bias * t)

    series = {n: col[n] for n in ("roll", "pitch", "gX", "gY", "gZ")}
    series["yaw"] = yaw
    info.update(
        bias=bias,
        rest_ok=rest_ok,
        rest_peak=float(np.abs(col["gZ"][rest] - bias).max()) if rest_ok else 0.0,
        lost=max(0, int(np.sum(np.diff(col["seq"]) - 1))),
        sat=int(col["satZ"][-1] - col["satZ"][0]),
        dyaw=float(yaw[-1]),
    )
    return t, series, info


def info_text(info, rest_s):
    if "bias" not in info:
        return ""
    s = f"Δyaw = {info['dyaw']:+.2f}°   |   bias gZ = {info['bias']:+.4f}°/s"
    if not info["rest_ok"]:
        s += f"   |   ⚠ chưa đủ {rest_s:g}s đứng yên để trừ bias"
    elif info["rest_peak"] > REST_MOTION_LIMIT:
        s += f"   |   ⚠ robot chưa đứng yên trong {rest_s:g}s đầu"
    if info["lost"]:
        s += f"   |   mất {info['lost']} gói (yaw không bị ảnh hưởng)"
    if info["sat"]:
        s += f"   |   ⚠ gZ bão hòa {info['sat']} mẫu – yaw KHÔNG tin cậy"
    return s


class Reader(threading.Thread):
    """Đọc dữ liệu ở luồng riêng, đẩy (t, values) vào queue."""

    def __init__(self, mode, out_q, com=None, baud=115200, udp_port=UDP_PORT):
        super().__init__(daemon=True)
        self.mode, self.q = mode, out_q
        self.com, self.baud, self.udp_port = com, baud, udp_port
        self.stop_evt = threading.Event()
        self.error = None
        self.bad = 0

    def run(self):
        try:
            if self.mode == "COM":
                self._run_serial()
            else:
                self._run_udp()
        except Exception as e:
            self.error = str(e)

    def _push(self, text):
        values = parse_line(text)
        if values is None:
            self.bad += 1
            return
        self.q.put((time.perf_counter(), values))

    def _run_serial(self):
        ser = serial.Serial()
        ser.port, ser.baudrate, ser.timeout = self.com, self.baud, 0.3
        ser.dtr = False  # tránh reset ESP32 khi mở cổng
        ser.rts = False
        ser.open()
        try:
            ser.reset_input_buffer()
            while not self.stop_evt.is_set():
                line = ser.readline()
                if line:
                    self._push(line.decode("utf-8", errors="ignore"))
        finally:
            ser.close()

    def _run_udp(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("0.0.0.0", self.udp_port))
        sock.settimeout(0.3)
        next_hello = 0.0
        try:
            while not self.stop_evt.is_set():
                now = time.monotonic()
                if now >= next_hello:
                    next_hello = now + HELLO_INTERVAL_S
                    try:
                        sock.sendto(b"HELLO", (ESP_IP, UDP_PORT))
                    except OSError:
                        pass  # chưa nối WiFi của ESP32 -> lần sau thử lại
                try:
                    data, _ = sock.recvfrom(1024)
                except (socket.timeout, ConnectionResetError):
                    continue  # Windows báo ConnectionReset khi ESP32 chưa sẵn sàng nhận HELLO
                self._push(data.decode("utf-8", errors="ignore"))
        finally:
            sock.close()


class App:
    def __init__(self, root):
        self.root = root
        root.title("Ghi dữ liệu IMU – mỏ hàn P1 → P2")
        root.geometry("1200x860")

        self.q = queue.Queue()
        self.reader = None
        self.rows = []
        self.names = list(FIELD_NAMES)
        self.first = True

        self._build_controls()
        self._build_plot()
        self.refresh_ports()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.after(100, self.poll)

    # ---------- giao diện ----------
    def _build_controls(self):
        bar = ttk.Frame(self.root, padding=(8, 8, 8, 2))
        bar.pack(side=tk.TOP, fill=tk.X)

        self.mode = tk.StringVar(value="UDP")
        ttk.Label(bar, text="Nguồn:").pack(side=tk.LEFT)
        ttk.Radiobutton(bar, text="COM", variable=self.mode, value="COM", command=self._mode_changed).pack(side=tk.LEFT)
        ttk.Radiobutton(bar, text="UDP", variable=self.mode, value="UDP", command=self._mode_changed).pack(side=tk.LEFT, padx=(0, 12))

        self.com_frame = ttk.Frame(bar)
        ttk.Label(self.com_frame, text="Cổng COM:").pack(side=tk.LEFT)
        self.com_var = tk.StringVar()
        self.com_box = ttk.Combobox(self.com_frame, textvariable=self.com_var, width=34, state="readonly")
        self.com_box.pack(side=tk.LEFT, padx=4)
        ttk.Button(self.com_frame, text="⟳", width=3, command=self.refresh_ports).pack(side=tk.LEFT)
        ttk.Label(self.com_frame, text="Baud:").pack(side=tk.LEFT, padx=(8, 0))
        self.baud_var = tk.StringVar(value="115200")
        ttk.Combobox(self.com_frame, textvariable=self.baud_var, width=8,
                     values=["9600", "57600", "115200", "230400", "460800", "921600"]).pack(side=tk.LEFT, padx=4)

        self.udp_frame = ttk.Frame(bar)
        self.udp_frame.pack(side=tk.LEFT)
        ttk.Label(self.udp_frame, text="Cổng UDP:").pack(side=tk.LEFT)
        self.udp_var = tk.StringVar(value=str(UDP_PORT))
        ttk.Entry(self.udp_frame, textvariable=self.udp_var, width=7).pack(side=tk.LEFT, padx=4)

        self.btn_open = ttk.Button(bar, text="Mở CSV...", command=self.open_csv)
        self.btn_open.pack(side=tk.RIGHT)
        self.btn_stop = ttk.Button(bar, text="■ Kết thúc", command=self.stop, state=tk.DISABLED)
        self.btn_stop.pack(side=tk.RIGHT, padx=4)
        self.btn_start = ttk.Button(bar, text="▶ Bắt đầu", command=self.start)
        self.btn_start.pack(side=tk.RIGHT, padx=4)

        yaw_bar = ttk.Frame(self.root, padding=(8, 2, 8, 2))
        yaw_bar.pack(side=tk.TOP, fill=tk.X)
        ttk.Label(yaw_bar, text="Yaw:  đứng yên đầu (s)").pack(side=tk.LEFT)
        self.rest_var = tk.StringVar(value="1.0")
        ttk.Entry(yaw_bar, textvariable=self.rest_var, width=6).pack(side=tk.LEFT, padx=4)
        ttk.Label(yaw_bar, text="Hệ số hiệu chỉnh K_z").pack(side=tk.LEFT, padx=(12, 0))
        self.k_var = tk.StringVar(value="1.000")
        ttk.Entry(yaw_bar, textvariable=self.k_var, width=8).pack(side=tk.LEFT, padx=4)
        ttk.Button(yaw_bar, text="Tính lại", command=self.recompute).pack(side=tk.LEFT, padx=4)
        self.yaw_info = tk.StringVar()
        ttk.Label(yaw_bar, textvariable=self.yaw_info, foreground="#0b5394").pack(side=tk.LEFT, padx=12)

        self.status = tk.StringVar(value="Sẵn sàng. Bấm Bắt đầu khi robot đang ĐỨNG YÊN ở P1.")
        ttk.Label(self.root, textvariable=self.status, padding=(8, 0, 8, 4), foreground="#444").pack(side=tk.TOP, fill=tk.X)

    def _build_plot(self):
        self.fig = Figure(figsize=(11, 7), dpi=100)
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.root)
        NavigationToolbar2Tk(self.canvas, self.root).pack(side=tk.BOTTOM, fill=tk.X)
        self.canvas.get_tk_widget().pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        self._setup_axes()

    def _plot_layout(self):
        if self.names == FIELD_NAMES:
            return PLOT_LAYOUT, 3, 2
        return [(n, "") for n in self.names], len(self.names), 1

    def _setup_axes(self):
        self.fig.clear()
        layout, nr, nc = self._plot_layout()
        self.axes, self.lines = {}, {}
        first_ax = None
        for i, (name, unit) in enumerate(layout):
            ax = self.fig.add_subplot(nr, nc, i + 1, sharex=first_ax)
            first_ax = first_ax or ax
            (line,) = ax.plot([], [], lw=1, color="#c0392b" if name == "yaw" else None)
            ax.set_ylabel(f"{name} ({unit})" if unit else name)
            ax.grid(True, alpha=0.4)
            if i >= len(layout) - nc:
                ax.set_xlabel("Thời gian (s)")
            self.axes[name], self.lines[name] = ax, line
        self.fig.tight_layout()
        self.canvas.draw_idle()

    def _mode_changed(self):
        if self.mode.get() == "COM":
            self.udp_frame.pack_forget()
            self.com_frame.pack(side=tk.LEFT)
        else:
            self.com_frame.pack_forget()
            self.udp_frame.pack(side=tk.LEFT)

    def refresh_ports(self):
        if serial is None:
            self.com_box["values"] = []
            self.status.set("Chưa cài pyserial → chạy: pip install pyserial (hoặc dùng chế độ UDP).")
            return
        ports = [f"{p.device} – {p.description}" for p in serial.tools.list_ports.comports()]
        # Ưu tiên cổng CP210x của ESP32
        ports.sort(key=lambda s: ("CP210" not in s and "Silicon" not in s, s))
        self.com_box["values"] = ports
        if ports and self.com_var.get() not in ports:
            self.com_var.set(ports[0])
        if not ports:
            self.com_var.set("")

    def _set_running(self, running):
        self.btn_start.config(state=tk.DISABLED if running else tk.NORMAL)
        self.btn_stop.config(state=tk.NORMAL if running else tk.DISABLED)
        self.btn_open.config(state=tk.DISABLED if running else tk.NORMAL)

    def _params(self):
        try:
            rest_s = max(0.1, float(self.rest_var.get()))
        except ValueError:
            rest_s = 1.0
        try:
            k = float(self.k_var.get())
        except ValueError:
            k = 1.0
        return rest_s, k

    # ---------- ghi dữ liệu ----------
    def start(self):
        mode = self.mode.get()
        kw = {}
        if mode == "COM":
            if serial is None:
                messagebox.showerror("Thiếu thư viện", "Chạy lệnh: pip install pyserial")
                return
            if not self.com_var.get():
                messagebox.showerror("Lỗi", "Chưa chọn cổng COM.")
                return
            kw["com"] = self.com_var.get().split(" – ")[0]
            kw["baud"] = int(self.baud_var.get())
        else:
            kw["udp_port"] = int(self.udp_var.get())

        self.q = queue.Queue()
        self.rows = []
        self.first = True
        self.names = list(FIELD_NAMES)
        self._setup_axes()
        self.yaw_info.set("")

        self.reader = Reader(mode, self.q, **kw)
        self.reader.start()
        self._set_running(True)
        src = kw.get("com") or f"UDP:{kw['udp_port']}"
        rest_s, _ = self._params()
        hint = "" if mode == "COM" else " (laptop phải đang nối WiFi \"tuan\")"
        self.status.set(f"Đang ghi từ {src}{hint} ... giữ robot đứng yên {rest_s:g}s đầu, rồi chạy P1 → P2 và bấm Kết thúc.")

    def stop(self):
        if not self.reader:
            return
        self.reader.stop_evt.set()
        self.reader.join(timeout=1.5)
        self._drain()
        bad = self.reader.bad
        self.reader = None
        self._set_running(False)
        self._redraw()

        if len(self.rows) < 2:
            self.status.set("Không nhận được dữ liệu. Kiểm tra cổng COM / laptop đã nối WiFi \"tuan\" chưa / tường lửa.")
            return

        t, _, _ = compute(self.rows, self.names, *self._params())
        dur = t[-1]
        rate = (len(self.rows) - 1) / dur if dur > 0 else 0
        fname = filedialog.asksaveasfilename(
            defaultextension=".csv", filetypes=[("CSV", "*.csv")],
            initialfile=time.strftime("imu_P1P2_%Y%m%d_%H%M%S.csv"))
        msg = f"{len(self.rows)} mẫu, {dur:.2f} s (~{rate:.1f} Hz), bỏ {bad} dòng không phải dữ liệu."
        if fname:
            self.save_csv(fname)
            png = fname.rsplit(".", 1)[0] + ".png"
            self.fig.savefig(png, dpi=150)
            msg += f"  Đã lưu {fname} và {png}"
        else:
            msg += "  (Chưa lưu file.)"
        self.status.set(msg)

    def _drain(self):
        while True:
            try:
                t, values = self.q.get_nowait()
            except queue.Empty:
                break
            if self.first:
                self.first = False
                if len(values) != len(FIELD_NAMES):
                    self.names = [f"v{i + 1}" for i in range(len(values))]
                    self._setup_axes()
            if len(values) == len(self.names):
                self.rows.append([t] + values)

    def _redraw(self):
        if len(self.rows) < 2:
            return
        rest_s, k = self._params()
        t, series, info = compute(self.rows, self.names, rest_s, k)
        for name, line in self.lines.items():
            y = series[name]
            line.set_data(t, y)
            ax = self.axes[name]
            ax.relim()
            ax.autoscale_view()
            ax.set_title(f"{name}: min {y.min():.2f}, max {y.max():.2f}", fontsize=9, loc="left")
        self.yaw_info.set(info_text(info, rest_s))
        self.canvas.draw_idle()

    def recompute(self):
        self._redraw()

    def poll(self):
        if self.reader:
            self._drain()
            if self.reader.error:
                err = self.reader.error
                self.reader = None
                self._set_running(False)
                messagebox.showerror("Lỗi kết nối", err)
                self.status.set("Lỗi: " + err)
            else:
                self._redraw()
                if self.rows:
                    n = len(self.rows)
                    self.status.set(f"Đang ghi... {n} mẫu. Bấm Kết thúc khi robot đã dừng hẳn ở P2.")
        self.root.after(150, self.poll)

    # ---------- file ----------
    def save_csv(self, fname):
        rest_s, k = self._params()
        t, series, _ = compute(self.rows, self.names, rest_s, k)
        full = self.names == FIELD_NAMES
        with open(fname, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_s"] + self.names + (["yaw"] if full else []))
            for i, r in enumerate(self.rows):
                extra = [f"{series['yaw'][i]:.4f}"] if full else []
                w.writerow([f"{t[i]:.6f}"] + [f"{v:.10g}" for v in r[1:]] + extra)

    def open_csv(self):
        fname = filedialog.askopenfilename(filetypes=[("CSV", "*.csv")])
        if not fname:
            return
        with open(fname, newline="", encoding="utf-8") as f:
            reader = csv.reader(f)
            header = next(reader)
            data = [[float(v) for v in row] for row in reader if row]
        n = len(FIELD_NAMES)
        if header[1:1 + n] == FIELD_NAMES:
            self.names = list(FIELD_NAMES)
            self.rows = [r[:1 + n] for r in data]  # yaw được tính lại theo thông số hiện tại
        else:
            self.names = header[1:]
            self.rows = data
        self._setup_axes()
        self._redraw()
        self.status.set(f"Đã mở {fname} – {len(self.rows)} mẫu. Đổi thông số yaw rồi bấm Tính lại nếu cần.")

    def on_close(self):
        if self.reader:
            self.reader.stop_evt.set()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
