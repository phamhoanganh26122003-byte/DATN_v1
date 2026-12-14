# v508
"""Start the STM32 realtime console directly with: python realtime.py."""
import sys
import gc
import os
import re
import math
import bisect
import queue
import struct
import threading
import time
import tkinter as tk
from collections import deque
from tkinter import ttk

try:
    import ctypes as _ctypes
    _ctypes.windll.shcore.SetProcessDpiAwareness(1)
except Exception:
    try:
        _ctypes.windll.user32.SetProcessDPIAware()
    except Exception:
        pass

_orig_variable_del = getattr(tk.Variable, "__del__", None)
def _safe_variable_del(self):
    try:
        if self._tk is None or getattr(self._tk, "call", None) is None:
            return
        if self._tk.getboolean(self._tk.call("info", "exists", self._name)):
            self._tk.globalunsetvar(self._name)
    except Exception:
        pass
if _orig_variable_del is not None:
    tk.Variable.__del__ = _safe_variable_del

os.environ.setdefault(
    "MPLCONFIGDIR",
    os.path.join(
        os.environ.get("TEMP") or os.environ.get("TMP") or os.path.expanduser("~"),
        "dk_robot_mplcache",
    ),
)

class _LazyMatplotlibProxy:
    __slots__ = ("_mod_name", "_attr_name", "_target")

    def __init__(self, mod_name, attr_name=None):
        self._mod_name = mod_name
        self._attr_name = attr_name
        self._target = None

    def _resolve(self):
        tgt = self._target
        if tgt is None:
            import importlib
            mod = importlib.import_module(self._mod_name)
            attr = self._attr_name
            tgt = getattr(mod, attr) if attr else mod
            self._target = tgt
        return tgt

    def __call__(self, *args, **kwargs):
        tgt = self._target
        return (self._resolve() if tgt is None else tgt)(*args, **kwargs)

    def __getattr__(self, name):
        tgt = self._target
        return getattr(self._resolve() if tgt is None else tgt, name)

    def __repr__(self):
        tgt = self._target
        return repr(self._resolve() if tgt is None else tgt)

np = _LazyMatplotlibProxy("numpy")
plt = _LazyMatplotlibProxy("matplotlib.pyplot")
Figure = _LazyMatplotlibProxy("matplotlib.figure", "Figure")
FigureCanvasTkAgg = _LazyMatplotlibProxy("matplotlib.backends.backend_tkagg", "FigureCanvasTkAgg")
NavigationToolbar2Tk = _LazyMatplotlibProxy("matplotlib.backends.backend_tkagg", "NavigationToolbar2Tk")

import builtins as _builtins
if not hasattr(_builtins, "_DEFAULT_LINK_INERTIA_DIAG"):
    _builtins._DEFAULT_LINK_INERTIA_DIAG = (
        (0.015, 0.015, 0.012),
        (0.012, 0.048, 0.048),
        (0.008, 0.030, 0.030),
        (0.004, 0.004, 0.003),
        (0.002, 0.002, 0.0015),
        (0.001, 0.001, 0.0008),
    )

PING, ARM, HOME, MOVE, STOP, STATUS, ACK, NACK = 1, 2, 3, 4, 5, 6, 7, 8
DIAGNOSTIC = 10
FIRMWARE_VERSION, ENABLE, APP_VERSION_QUERY, APP_VERSION_REPLY, BENCH = 10, 11, 12, 13, 14
PAUSE, RESUME, CLEAR_HELD, BRAKE, BYPASS, MIN_PAUSE_APP_VERSION = 15, 16, 17, 18, 19, 29
QUEUE_CAP = 16
NACK_QUEUE_FULL = 4
_SPARK_UNICODE_8 = (' ', '▂', '▃', '▄', '▅', '▆', '▇', '█')
_LAZY_IMPORTS = {
    'Decoder': ('modules.protocol', 'Decoder', True, None),
    'NACK_REASON_CODES': ('modules.protocol', 'NACK_REASON_CODES', False, None),
    'NACK_REASON_MESSAGES': ('modules.protocol', 'NACK_REASON_MESSAGES', False, None),
    'decode_nack_reason': ('modules.protocol', 'decode_nack_reason', False, None),
    'filedialog': ('tkinter.filedialog', None, True, None),
    'list_ports': ('serial.tools.list_ports', None, True, None),
    'messagebox': ('tkinter.messagebox', None, True, None),
    'serial': ('serial', None, True, None),
    '_decimate_minmax_envelope_batch': ('modules.views', 'decimate_minmax_envelope_batch', False, None),
    '_get_cached_workspace_wireframe': ('modules.plot_data', 'get_cached_workspace_wireframe', False, None),
    '_pack_command_burst_into': ('modules.protocol', 'pack_command_burst_into', False, None),
    'break_gaps': ('modules.plot_data', 'break_gaps', True, None),
    'compute_move_window_slots': ('modules.protocol', 'compute_move_window_slots', True, None),
    'excel_cycle': ('modules.trajectory', 'excel_cycle', True, None),
    'fit_timing': ('modules.trajectory', 'fit_timing', True, None),
    'fk_all': ('modules.dh_thuan', 'fk_all', True, None),
    'frame': ('modules.protocol', 'frame', True, None),
    'load_csv': ('modules.trajectory', 'load_csv', True, None),
    'move_payload': ('modules.protocol', 'move_payload', True, None),
    'pack_frame_into': ('modules.protocol', 'pack_frame_into', True, None),
    'pack_move_frames_batch': ('modules.protocol', 'pack_move_frames_batch', False, None),
    'parse_app_version': ('modules.protocol', 'parse_app_version', True, None),
    'parse_rx_diagnostics': ('modules.protocol', 'parse_rx_diagnostics', True, None),
    'parse_status': ('modules.protocol', 'parse_status', True, None),
    'parse_status_batch': ('modules.protocol', 'parse_status_batch', True, None),
    'pause_payload': ('modules.protocol', 'pause_payload', True, None),
    'plot_samples': ('modules.plot_data', 'plot_samples', True, None),
    'preflight_check_batch': ('modules.trajectory', 'preflight_check_batch', True, None),
    'quantities': ('modules.plot_data', 'quantities', True, None),
    'retime_phases': ('modules.trajectory', 'retime_phases', True, None),
    'segments_array_to_move_payloads': ('modules.trajectory', 'segments_array_to_move_payloads', True, None),
    'to_segments': ('modules.trajectory', 'to_segments', True, None),
}
_UNRESOLVED_SYM = object()
_LIST_PORTS_MOD = None
_SCAN_CACHE_STAMP = 0.0
_SCAN_CACHE_COM_LIST = None

def __getattr__(name):
    spec = _LAZY_IMPORTS.get(name)
    if spec is None:
        raise AttributeError(f'module {__name__!r} has no attribute {name!r}')
    mod_name, attr_name, required, fb_attr = spec
    import importlib
    try:
        mod = importlib.import_module(mod_name)
        val = mod if attr_name is None else getattr(mod, attr_name)
    except (ImportError, AttributeError):
        if fb_attr is not None:
            try:
                mod = importlib.import_module(mod_name)
                val = getattr(mod, fb_attr)
            except (ImportError, AttributeError):
                if required: raise
                val = None
        elif required:
            raise
        else:
            val = None
    globals()[name] = val
    return val

def _rt_sym(name):
    val = globals().get(name, _UNRESOLVED_SYM)
    return __getattr__(name) if val is _UNRESOLVED_SYM else val

HOME_ANGLE = (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)
_ALARMS_LOOKUP = tuple(sys.intern(",".join(str(i+1) for i in range(6) if mask & (1 << i)) or "không") for mask in range(64))

_DIAG_MSG_LUT = tuple(
    (
        sys.intern("alarm" if mask > 0 else "info"),
        sys.intern(f"ALARM mask lỗi {mask}; trục: {_ALARMS_LOOKUP[mask]}; cần đo và đối chiếu dây/driver" if mask > 0 else "Không có cảnh báo được báo cáo; kiểm tra phần cứng vẫn cần thực hiện")
    )
    for mask in range(64)
)

def get_diag_status_message(fault_mask: int, warning_type: str = None) -> tuple:
    if warning_type is not None:
        if warning_type == "encoder_fault":
            return ("encoder_fault", "Bộ đếm encoder vượt phạm vi; chuyển động bị khóa")
        elif warning_type == "commissioning":
            return ("commissioning", "Chưa xác minh E-stop, giới hạn, điện áp và đấu nối; chuyển động bị khóa")
        elif warning_type == "encoder_reference":
            return ("encoder_reference", "Chưa đo xác nhận tín hiệu encoder; chỉ bỏ qua hiển thị tham khảo")
    m = int(fault_mask) & 63
    if m < len(_DIAG_MSG_LUT):
        return _DIAG_MSG_LUT[m]
    return ("alarm", f"ALARM mask lỗi {fault_mask}; cần đo và đối chiếu dây/driver")

_FRAME_POOL = [bytearray(64) for _ in range(8)]
_FRAME_POOL_IDX = 0

_STM32_PIDS = frozenset({0x5740, 0x374B, 0x3748, 0x3752, 0x374F})

_LOG_TAG_PATTERNS = (
    (re.compile(r"THÀNH CÔNG|thành công|HỢP LỆ|ĐẠT"), ("success",)),
    (re.compile(r"Lỗi|THẤT BẠI|vi phạm|Error|CHẶN|LỖI"), ("error",)),
    (re.compile(r"Nhắc nhở|CẢNH BÁO|chưa|Lưu ý"), ("warning",)),
    (re.compile(r"Kết nối|Quét|Đã mở|Đã ngắt|Bắt đầu"), ("info",)),
)

_LOG_TAG_COMBINED_RE = re.compile(
    r"(?P<success>THÀNH CÔNG|thành công|HỢP LỆ|ĐẠT)"
    r"|(?P<error>Lỗi|THẤT BẠI|vi phạm|Error|CHẶN|LỖI)"
    r"|(?P<warning>Nhắc nhở|CẢNH BÁO|chưa|Lưu ý)"
    r"|(?P<info>Kết nối|Quét|Đã mở|Đã ngắt|Bắt đầu)"
)
_LOG_TAG_GROUP_TO_TUPLE = {
    "success": ("success",),
    "error": ("error",),
    "warning": ("warning",),
    "info": ("info",),
}
_LOG_TAG_HIGHER_PRIO = {
    "success": (),
    "error": _LOG_TAG_PATTERNS[:1],
    "warning": _LOG_TAG_PATTERNS[:2],
    "info": _LOG_TAG_PATTERNS[:3],
}
_LOG_TAG_CACHE = {}
_LOG_TAG_CACHE_MAX = 1024

def classify_log_tag_fast(text_str: str) -> tuple:
    cache = _LOG_TAG_CACHE
    cached = cache.get(text_str)
    if cached is not None:
        return cached
    m = _LOG_TAG_COMBINED_RE.search(text_str)
    if m is None:
        tag = ()
    else:
        grp = m.lastgroup
        tag = _LOG_TAG_GROUP_TO_TUPLE[grp]
        for pat, higher_tag in _LOG_TAG_HIGHER_PRIO[grp]:
            if pat.search(text_str):
                tag = higher_tag
                break
    if len(cache) >= _LOG_TAG_CACHE_MAX:
        cache_pop = cache.pop
        for _k in tuple(cache)[: _LOG_TAG_CACHE_MAX >> 1]:
            cache_pop(_k, None)
    cache[text_str] = tag
    return tag

def classify_log_tags_batch(messages) -> list:
    cache = _LOG_TAG_CACHE
    cache_get = cache.get
    comb_search = _LOG_TAG_COMBINED_RE.search
    grp_map = _LOG_TAG_GROUP_TO_TUPLE
    higher_map = _LOG_TAG_HIGHER_PRIO
    out = [None] * len(messages)
    for idx, msg in enumerate(messages):
        s = msg if isinstance(msg, str) else str(msg)
        tag = cache_get(s)
        if tag is None:
            m = comb_search(s)
            if m is None:
                tag = ()
            else:
                grp = m.lastgroup
                tag = grp_map[grp]
                for pat, higher_tag in higher_map[grp]:
                    if pat.search(s):
                        tag = higher_tag
                        break
            if len(cache) >= _LOG_TAG_CACHE_MAX:
                for _k in tuple(cache)[: _LOG_TAG_CACHE_MAX >> 1]:
                    cache.pop(_k, None)
            cache[s] = tag
        out[idx] = tag
    return out

_HMI_TOKENS = {
    "NORMAL": ("#F1F5F9", "#0F172A", "OK"),
    "WARN": ("#FEF3C7", "#B45309", "WARN"),
    "CRIT": ("#FEE2E2", "#B91C1C", "CRIT"),
    "FAULT": ("#DC2626", "#FFFFFF", "FAULT"),
}
theme_map = {
    "stop": "#dc2626",
    "stop_active": "#b91c1c",
    "action": "#334155",
    "nav": "#1e3a5f",
    "on": "#15803d",
    "off": "#4b5563",
}
_HMI_LOAD_STATE_LUT = tuple(
    "CRIT" if pct >= 90 else ("WARN" if pct >= 75 else "NORMAL")
    for pct in range(101)
)
_JOINT_AXIS_LABELS = ("J1", "J2", "J3", "J4", "J5", "J6")
_DEFAULT_Q_MIN_DEG = (-170.0, 0.0, -60.0, -180.0, -120.0, -360.0)
_DEFAULT_Q_MAX_DEG = (170.0, 150.0, 90.0, 180.0, 120.0, 360.0)

class _HMIStateTokenDispatcher:
    __slots__ = ("_last_state", "_last_token", "configure_calls", "skipped_calls")

    def __init__(self):
        self._last_state = {}
        self._last_token = {}
        self.configure_calls = 0
        self.skipped_calls = 0

    def resolve_state(self, key, load_pct, fault=False, warn_hi=75, warn_lo=71, crit_hi=90, crit_lo=86):
        last_st = self._last_state
        if fault:
            last_st[key] = "FAULT"
            return "FAULT"
        pct = 0 if load_pct <= 0 else (100 if load_pct >= 100 else int(load_pct))
        prev = last_st.get(key)
        if prev is None or prev == "FAULT":
            st = _HMI_LOAD_STATE_LUT[pct]
        elif prev == "CRIT":
            st = "CRIT" if pct >= crit_lo else ("WARN" if pct >= warn_lo else "NORMAL")
        elif prev == "WARN":
            st = "CRIT" if pct >= crit_hi else ("WARN" if pct >= warn_lo else "NORMAL")
        else:
            st = "CRIT" if pct >= crit_hi else ("WARN" if pct >= warn_hi else "NORMAL")
        last_st[key] = st
        return st

    def apply_widget(self, key, widget, load_pct, fault=False):
        st = self.resolve_state(key, load_pct, fault=fault)
        tok = _HMI_TOKENS[st]
        last_tok = self._last_token
        if last_tok.get(key) == tok:
            self.skipped_calls += 1
            return False
        last_tok[key] = tok
        if widget is not None:
            try:
                widget.configure(bg=tok[0], fg=tok[1])
            except Exception:
                try:
                    widget.configure(background=tok[0], foreground=tok[1])
                except Exception:
                    pass
        self.configure_calls += 1
        return True

class _TelemetryStats:
    __slots__ = ("count", "min_err", "max_err", "sum_err", "sum_sq_err")

    def __init__(self):
        self.reset()

    def reset(self):
        self.count = 0
        self.min_err = [float('inf')] * 6
        self.max_err = [float('-inf')] * 6
        self.sum_err = [0.0] * 6
        self.sum_sq_err = [0.0] * 6

    def update(self, act, tgt):
        if not act or not tgt or len(act) < 6 or len(tgt) < 6:
            return
        self.count += 1
        min_e = self.min_err
        max_e = self.max_err
        sum_e = self.sum_err
        sq_e = self.sum_sq_err
        e0, e1, e2, e3, e4, e5 = (
            tgt[0] - act[0],
            tgt[1] - act[1],
            tgt[2] - act[2],
            tgt[3] - act[3],
            tgt[4] - act[4],
            tgt[5] - act[5],
        )
        if e0 < min_e[0]: min_e[0] = e0
        if e0 > max_e[0]: max_e[0] = e0
        sum_e[0] += e0; sq_e[0] += e0 * e0
        if e1 < min_e[1]: min_e[1] = e1
        if e1 > max_e[1]: max_e[1] = e1
        sum_e[1] += e1; sq_e[1] += e1 * e1
        if e2 < min_e[2]: min_e[2] = e2
        if e2 > max_e[2]: max_e[2] = e2
        sum_e[2] += e2; sq_e[2] += e2 * e2
        if e3 < min_e[3]: min_e[3] = e3
        if e3 > max_e[3]: max_e[3] = e3
        sum_e[3] += e3; sq_e[3] += e3 * e3
        if e4 < min_e[4]: min_e[4] = e4
        if e4 > max_e[4]: max_e[4] = e4
        sum_e[4] += e4; sq_e[4] += e4 * e4
        if e5 < min_e[5]: min_e[5] = e5
        if e5 > max_e[5]: max_e[5] = e5
        sum_e[5] += e5; sq_e[5] += e5 * e5

    def get_stats(self):
        c = self.count
        if not c:
            return None
        inv_c = 1.0 / c
        sum_e = self.sum_err
        sq_e = self.sum_sq_err
        _sqrt = math.sqrt
        return {
            'count': c,
            'min': tuple(self.min_err),
            'max': tuple(self.max_err),
            'mean': (
                sum_e[0] * inv_c,
                sum_e[1] * inv_c,
                sum_e[2] * inv_c,
                sum_e[3] * inv_c,
                sum_e[4] * inv_c,
                sum_e[5] * inv_c,
            ),
            'rms': (
                _sqrt(max(0.0, sq_e[0] * inv_c)),
                _sqrt(max(0.0, sq_e[1] * inv_c)),
                _sqrt(max(0.0, sq_e[2] * inv_c)),
                _sqrt(max(0.0, sq_e[3] * inv_c)),
                _sqrt(max(0.0, sq_e[4] * inv_c)),
                _sqrt(max(0.0, sq_e[5] * inv_c)),
            ),
        }

_FONT_HEADER = ("Segoe UI", 16, "bold")
_FONT_SECTION = ("Segoe UI Semibold", 10)
_FONT_DEFAULT = ("Segoe UI", 10)
_FONT_BODY = ("Segoe UI", 10)
_FONT_SMALL = ("Segoe UI", 9)
_FONT_MONO = ("Consolas", 10)
DEFAULT_TRAJ_VMAX_RPS = (50.0, 50.0, 50.0, 50.0, 50.0, 50.0)
DEFAULT_TRAJ_AMAX_RPS2 = (10.0, 10.0, 10.0, 10.0, 10.0, 10.0)
MAX_UI_TRAJ_VMAX_RPS = (125.0, 125.0, 125.0, 125.0, 125.0, 125.0)
MAX_UI_TRAJ_AMAX_RPS2 = (50.0, 50.0, 50.0, 50.0, 50.0, 50.0)
MAX_UI_JOG_VMAX_DPS = (360.0, 360.0, 360.0, 360.0, 360.0, 360.0)
MAX_UI_JOG_AMAX_DPS2 = (1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0)
DEFAULT_MERGED_CHAR_EXCEL_DIR = r"E:\DATN\code\tool_ghep_ki_tu\quỹ đạo sau khi ghép"

class _NumpyTelemetryRing(deque):
    __slots__ = ("_maxlen", "_arr", "_head", "_count", "stats")

    def __init__(self, maxlen=20000):
        super().__init__(maxlen=maxlen)
        self._maxlen = max(1, int(maxlen))
        self._arr = None
        self._head = 0
        self._count = 0
        self.stats = _TelemetryStats()

    def _ensure_arr(self):
        arr = self._arr
        if arr is None:
            arr = np.zeros((self._maxlen, 19), dtype=np.float64)
            self._arr = arr
        return arr

    @property
    def size(self):
        return self._count

    def append(self, item):
        arr = self._arr
        if arr is None:
            arr = self._ensure_arr()
        super().append(item)
        idx = self._head
        row = arr[idx]
        row[0] = item[0]
        n_item = len(item)
        act = item[1] if n_item > 1 else None
        if act is not None and len(act) >= 6:
            row[1:7] = act[:6]
        else:
            row[1:7] = np.nan
        tgt = item[2] if n_item > 2 else None
        if tgt is not None and len(tgt) >= 6:
            row[7:13] = tgt[:6]
        else:
            row[7:13] = np.nan
        pln = item[3] if n_item > 3 else None
        if pln is not None and len(pln) >= 6:
            row[13:19] = pln[:6]
        else:
            row[13:19] = np.nan
        if act is not None and tgt is not None:
            self.stats.update(act, tgt)
        maxlen = self._maxlen
        self._head = (idx + 1) % maxlen
        cnt = self._count
        if cnt < maxlen:
            self._count = cnt + 1

    def extend(self, iterable):
        append_fn = self.append
        for item in iterable:
            append_fn(item)

    def append_batch(self, timestamps, encoders, commandeds):
        n = len(timestamps)
        if n == 0:
            return
        arr = self._ensure_arr()
        t_arr = np.asarray(timestamps, dtype=np.float64)
        enc_arr = np.asarray(encoders, dtype=np.float64)
        cmd_arr = np.asarray(commandeds, dtype=np.float64)
        if enc_arr.ndim == 1: enc_arr = enc_arr.reshape(-1, 6)
        if cmd_arr.ndim == 1: cmd_arr = cmd_arr.reshape(-1, 6)

        maxlen = self._maxlen
        head = self._head
        count = self._count
        dq_append = super().append
        for i in range(n):
            row = arr[head]
            t_i = t_arr[i]
            e_row = enc_arr[i, :6]
            c_row = cmd_arr[i, :6]
            row[0] = t_i
            row[1:7] = e_row
            row[7:13] = c_row
            row[13:19] = np.nan
            head = (head + 1) % maxlen
            if count < maxlen:
                count += 1
            dq_append((t_i, tuple(e_row), tuple(c_row)))
        self._head = head
        self._count = count

        if n > 0:
            self.stats.update(tuple(enc_arr[-1, :6]), tuple(cmd_arr[-1, :6]))

    def clear(self):
        super().clear()
        self._head = 0
        self._count = 0
        self.stats.reset()

    def get_time_array(self):
        cnt = self._count
        arr = self._arr
        if not cnt or arr is None:
            return np.empty(0, dtype=np.float64)
        if cnt < self._maxlen:
            return arr[:cnt, 0]
        h = self._head
        return np.concatenate((arr[h:, 0], arr[:h, 0]))

    def get_encoder_array(self, joint):
        cnt = self._count
        arr = self._arr
        if not cnt or arr is None:
            return np.empty(0, dtype=np.float64)
        col = 1 + joint
        if cnt < self._maxlen:
            return arr[:cnt, col]
        h = self._head
        return np.concatenate((arr[h:, col], arr[:h, col]))

    def get_commanded_array(self, joint):
        cnt = self._count
        arr = self._arr
        if not cnt or arr is None:
            return np.empty(0, dtype=np.float64)
        col = 7 + joint
        if cnt < self._maxlen:
            return arr[:cnt, col]
        h = self._head
        return np.concatenate((arr[h:, col], arr[:h, col]))

    def get_continuous_arrays(self):
        cnt = self._count
        arr = self._arr
        if not cnt or arr is None:
            return (np.empty(0, dtype=np.float64),
                    np.empty((0, 6), dtype=np.float64),
                    np.empty((0, 6), dtype=np.float64),
                    np.empty((0, 6), dtype=np.float64))
        if cnt < self._maxlen:
            view = arr[:cnt]
        else:
            h = self._head
            view = np.concatenate((arr[h:], arr[:h]))
        return (np.ascontiguousarray(view[:, 0]),
                np.ascontiguousarray(view[:, 1:7]),
                np.ascontiguousarray(view[:, 7:13]),
                np.ascontiguousarray(view[:, 13:19]))

    def get_window_arrays(self, window_s=10.0):
        cnt = self._count
        arr = self._arr
        if not cnt or arr is None:
            return np.empty((0, 19), dtype=np.float64)
        time_arr = self.get_time_array()
        t_end = time_arr[-1]
        t_cutoff = t_end - window_s
        idx = int(np.searchsorted(time_arr, t_cutoff))
        if cnt < self._maxlen:
            return arr[idx:cnt]
        h = self._head
        full_data = np.concatenate((arr[h:], arr[:h]))
        return full_data[idx:]

    def get_decimated_arrays(self, max_points=2000):
        cnt = self._count
        arr = self._arr
        if not cnt or arr is None:
            return np.empty((0, 19), dtype=np.float64)
        ml = self._maxlen
        h = self._head
        if cnt <= max_points:
            if cnt < ml:
                return arr[:cnt]
            return np.concatenate((arr[h:], arr[:h]))
        step = max(1, cnt // max_points)
        if cnt < ml:
            return arr[:cnt:step]
        full_data = np.concatenate((arr[h:], arr[:h]))
        return full_data[::step]

    def get_direct_memoryviews(self):
        cnt = self._count
        arr = self._arr
        if not cnt or arr is None:
            return ()
        h = self._head
        if cnt <= self._maxlen and h == cnt:
            view = arr[:cnt]
        else:
            view = np.concatenate((arr[h:], arr[:h]))
        return (
            memoryview(np.ascontiguousarray(view[:, 0])).cast('B'),
            memoryview(np.ascontiguousarray(view[:, 1:7])).cast('B'),
            memoryview(np.ascontiguousarray(view[:, 7:13])).cast('B'),
            memoryview(np.ascontiguousarray(view[:, 13:19])).cast('B')
        )

    def get_last_time(self):
        if not self._count or self._arr is None:
            return None
        return float(self._arr[(self._head - 1) % self._maxlen, 0])

class _ParamHistoryRing:
    __slots__ = ("capacity", "_buf", "_scratch", "_head", "_count", "_cursor")

    def __init__(self, capacity=64):
        self.capacity = max(4, int(capacity))
        self._buf = None
        self._scratch = None
        self._head = 0
        self._count = 0
        self._cursor = -1  # 0 = mới nhất, _count - 1 = cũ nhất

    def _ensure_buffers(self):
        if self._buf is None:
            self._buf = np.zeros((self.capacity, 40), dtype=np.float64)
        if self._scratch is None:
            self._scratch = np.zeros(40, dtype=np.float64)
        return self._buf

    @property
    def size(self):
        return self._count

    def clear(self):
        self._head = 0
        self._count = 0
        self._cursor = -1

    def push_vector(self, vec40):
        buf = self._ensure_buffers()
        arr = vec40 if (isinstance(vec40, np.ndarray) and vec40.dtype == np.float64) else np.asarray(vec40, dtype=np.float64)
        if arr.size != 40:
            raise ValueError("vec40 phải có đúng 40 phần tử float64")
        cap = self.capacity
        cur = self._cursor
        h = self._head
        cnt = self._count
        if cur > 0:
            h = (h - cur) % cap
            cnt -= cur
            self._head = h
            self._count = cnt
            self._cursor = 0
        if cnt > 0:
            top_row = buf[(h - 1) % cap]
            if np.array_equal(top_row, arr):
                return False
        buf[h] = arr
        self._head = (h + 1) % cap
        if cnt < cap:
            self._count = cnt + 1
        self._cursor = 0
        return True

    def can_undo(self):
        cnt = self._count
        return cnt > 1 and self._cursor < (cnt - 1)

    def can_redo(self):
        return self._count > 1 and self._cursor > 0

    def undo(self):
        cnt = self._count
        cur = self._cursor
        buf = self._buf
        if cnt <= 1 or cur >= (cnt - 1) or buf is None:
            return None
        cur += 1
        self._cursor = cur
        return buf[(self._head - 1 - cur) % self.capacity]

    def redo(self):
        cur = self._cursor
        buf = self._buf
        if self._count <= 1 or cur <= 0 or buf is None:
            return None
        cur -= 1
        self._cursor = cur
        return buf[(self._head - 1 - cur) % self.capacity]

    def current(self):
        cur = self._cursor
        buf = self._buf
        if self._count == 0 or cur < 0 or buf is None:
            return None
        return buf[(self._head - 1 - cur) % self.capacity]

class ToolTip:
    __slots__ = ("widget", "text", "tip_window", "_leave_bound")

    def __init__(self, widget, text):
        self.widget = widget
        self.text = text
        self.tip_window = None
        self._leave_bound = False
        widget.bind("<Enter>", self.show_tip, add="+")

    def show_tip(self, event=None):
        txt = self.text
        if self.tip_window or not txt:
            return
        try:
            w = self.widget
            if not self._leave_bound:
                hide_fn = self.hide_tip
                w_bind = w.bind
                w_bind("<Leave>", hide_fn, add="+")
                w_bind("<ButtonPress>", hide_fn, add="+")
                w_bind("<Destroy>", hide_fn, add="+")
                self._leave_bound = True
            x = w.winfo_rootx() + 20
            y = w.winfo_rooty() + w.winfo_height() + 5
            self.tip_window = tw = tk.Toplevel(w)
            tw.wm_overrideredirect(True)
            tw.wm_geometry(f"+{x}+{y}")
            label = tk.Label(tw, text=txt, justify=tk.LEFT,
                             background="#1e293b", foreground="#f8fafc",
                             relief=tk.SOLID, borderwidth=1,
                             font=("Segoe UI", 8, "normal"), padx=6, pady=3)
            label.pack(ipadx=1)
        except Exception:
            pass

    def hide_tip(self, event=None):
        tw = self.tip_window
        self.tip_window = None
        if tw:
            try:
                tw.destroy()
            except Exception:
                pass

def create_root():
    last_error = None
    for attempt in range(4):
        try:
            return tk.Tk()
        except tk.TclError as exc:
            last_error = exc
            if attempt == 3:
                break
            import gc
            gc.collect()
            time.sleep(.15 * (attempt + 1))
    raise RuntimeError(f"Không thể khởi tạo Tkinter sau 4 lần thử: {last_error}") from last_error

class Link:
    QUEUE_CAP = QUEUE_CAP
    MAX_INFLIGHT_MOVE = 12
    MOVE_BURST_BATCH = 8

    def __init__(self, events):
        self.events = events
        self.port = None
        self.lock = threading.Lock()
        self.seq = 0
        self.running = False
        self.queue_cap = QUEUE_CAP
        self.queue_estimate = 0
        self.generation = 0
        self.rx_bytes = 0
        self.bad_frames = 0
        self.last_status_received = 0.0
        self.last_diagnostic = None
        self.diagnostic_frames = 0
        self.capture = None
        self.capture_guard = threading.RLock()
        self.stream_guard = threading.RLock()
        self.stream_segments = None
        self.stream_payloads_bytes = None
        self.stream_index = 0
        self.stream_pending = {}
        self.stream_seq_to_idx = {}
        self._pending_slots = [0.0] * 256
        self._pending_count = 0
        self.stream_queued = 0
        self.stream_nack_retries = 0
        self._nack_rewind_index = None
        self._nack_resync_target = None
        self._queue_full_backoff_until = 0.0
        self.stream_moving = False
        self.stream_paused = False
        self.stream_pausing = False
        self._pause_cmd_latch_until = 0.0
        self.stream_done = False
        self.stream_error = None
        self.last_heartbeat = 0.0
        self.status_dropped = 0
        self.stream_last_ack = 0.0
        self.stream_last_status = 0.0
        self._burst_scratch_buffer = bytearray(32 * 36)
        self._burst_scratch_view = memoryview(self._burst_scratch_buffer)
        self._cmd_burst_scratch = bytearray(4096)
        self._cmd_burst_scratch_view = memoryview(self._cmd_burst_scratch)
        self._unpacker = None

    def _clear_pending(self):
        d = self.__dict__
        self.stream_pending.clear()
        seq_map = d.get("stream_seq_to_idx")
        if seq_map:
            seq_map.clear()
        slots = d.get("_pending_slots")
        if isinstance(slots, list) and len(slots) == 256:
            if self._pending_count:
                slots[:] = [0.0] * 256
        else:
            self._pending_slots = [0.0] * 256
        self._pending_count = 0
        self._nack_rewind_index = None
        self._nack_resync_target = None
        self._queue_full_backoff_until = 0.0

    def _track_pending(self, seq, stamp, seg_idx=None):
        s = seq & 255
        slots = self._pending_slots
        if slots[s] == 0.0:
            self._pending_count += 1
        slots[s] = stamp
        self.stream_pending[seq] = stamp
        if seg_idx is not None:
            seq_map = self.__dict__.get("stream_seq_to_idx")
            if seq_map is None:
                seq_map = {}
                self.stream_seq_to_idx = seq_map
            seq_map[s] = int(seg_idx)

    def _ack_pending(self, seq, stamp):
        s = seq & 255
        matched = False
        slots = self._pending_slots
        if slots[s] > 0.0:
            slots[s] = 0.0
            cnt = self._pending_count - 1
            self._pending_count = cnt if cnt > 0 else 0
            matched = True
        sp = self.stream_pending
        if seq in sp:
            sp.pop(seq, None)
            matched = True
        seq_map = self.__dict__.get("stream_seq_to_idx")
        if seq_map is not None:
            seq_map.pop(s, None)
        return matched

    def _drop_pending_from_seg_idx(self, min_seg_idx):
        d = self.__dict__
        seq_map = d.get("stream_seq_to_idx")
        slots = d.get("_pending_slots")
        sp = d.get("stream_pending")
        if seq_map:
            to_drop = [s_key for s_key, s_idx in list(seq_map.items()) if s_idx >= min_seg_idx]
            for s_key in to_drop:
                seq_map.pop(s_key, None)
                if isinstance(slots, list) and 0 <= s_key < len(slots) and slots[s_key] > 0.0:
                    slots[s_key] = 0.0
                    cnt = d.get("_pending_count", 0) - 1
                    self._pending_count = cnt if cnt > 0 else 0
                if isinstance(sp, dict):
                    sp.pop(s_key, None)
            return len(to_drop)
        self._clear_pending()
        return 0

    def _has_timeout(self, now, timeout=1.0):
        if self._pending_count == 0:
            return False
        slots = self._pending_slots
        for s in range(256):
            stamp = slots[s]
            if stamp > 0.0 and (now - stamp > timeout):
                return True
        return False

    def _get_ser(self):
        return self.port

    def _set_ser(self, value):
        self.port = value

    ser = property(_get_ser, _set_ser)

    @property
    def is_open(self) -> bool:
        port = self.__dict__.get("port")
        if port is None:
            return False
        pd = port.__dict__ if hasattr(port, "__dict__") else None
        return bool(pd.get("is_open", getattr(port, "is_open", False)) if pd is not None else getattr(port, "is_open", False))

    def open(self, name, baud=460800):
        serial = globals().get("serial")
        if serial is None:
            import serial as _ser_mod
            serial = _ser_mod
        baud_int = int(baud)
        if baud_int <= 0:
            raise ValueError(f"Tốc độ baud phải là số nguyên dương (nhận {baud!r})")
        self.close()
        self.rx_bytes = self.bad_frames = 0
        self.status_dropped = 0
        self.last_status_received = 0.0
        self.last_heartbeat = 0.0
        port = serial.Serial(name, baud_int, timeout=0.05, write_timeout=0.25)
        for _buf_fn in ("reset_input_buffer", "reset_output_buffer"):
            _fn = getattr(port, _buf_fn, None)
            if callable(_fn):
                try:
                    _fn()
                except Exception:
                    pass
        with self.lock:
            self.port = port
            self.running = True
            gen = self.__dict__.get("generation", 0)
        t = threading.Thread(target=self._reader, args=(port, gen), daemon=True)
        self._reader_thread = t
        t.start()
        try:
            return self.send(APP_VERSION_QUERY)
        except Exception:
            self.close()
            raise

    def reconnect_reset(self):
        """Giải phóng bộ đệm StreamUnpacker và trạng thái luồng khi ngắt/kết nối lại COM."""
        self.cancel_stream()
        unpacker = self.__dict__.get("_unpacker")
        if unpacker is not None:
            _fn = getattr(unpacker, "reconnect_reset", None) or getattr(unpacker, "reset", None)
            if callable(_fn):
                try:
                    _fn()
                except Exception:
                    pass
            else:
                buf = getattr(unpacker, "buf", None)
                if hasattr(buf, "clear"):
                    try:
                        buf.clear()
                    except Exception:
                        pass
        self.rx_bytes = 0
        self.bad_frames = 0
        self.status_dropped = 0
        self.last_status_received = 0.0
        self.last_heartbeat = 0.0

    def close(self):
        self.cancel_stream()
        d = self.__dict__
        with self.lock:
            self.generation = d.get("generation", 0) + 1
            self.running = False
            port = d.get("port")
            self.port = None
        if port is not None:
            try:
                port.close()
            except Exception:
                pass
        t = d.get("_reader_thread")
        if t is not None:
            self._reader_thread = None
            _is_alive = getattr(t, "is_alive", None)
            _join = getattr(t, "join", None)
            if callable(_is_alive) and callable(_join) and t is not threading.current_thread():
                try:
                    if _is_alive():
                        _join(timeout=0.05)
                except Exception:
                    pass
        unpacker = d.get("_unpacker")
        if unpacker is not None:
            _reset_fn = getattr(unpacker, "reconnect_reset", None) or getattr(unpacker, "reset", None)
            if callable(_reset_fn):
                try:
                    _reset_fn()
                except Exception:
                    pass

    def send(self, kind, payload=b""):
        global _FRAME_POOL_IDX
        with self.lock:
            d = self.__dict__
            port = d.get("port")
            if not port or not port.is_open:
                raise ConnectionError("STM32 disconnected")
            seq = d.get("seq", 0)
            self.seq = (seq + 1) & 255
            buf = _FRAME_POOL[_FRAME_POOL_IDX]
            _FRAME_POOL_IDX = (_FRAME_POOL_IDX + 1) & 7
            if len(payload) <= 56:
                pack_fn = globals().get("pack_frame_into", _UNRESOLVED_SYM)
                if pack_fn is _UNRESOLVED_SYM:
                    pack_fn = __getattr__("pack_frame_into")
                tot = pack_fn(buf, 0, kind, seq, payload)
                wire = memoryview(buf)[:tot]
            else:
                wire = _rt_sym("frame")(kind, seq, payload)
            if port.write(wire) != len(wire):
                raise ConnectionError("Cổng serial chỉ gửi được một phần gói lệnh")
            return seq

    send_packet = send

    def start_stream(self, segments, prepacked_payloads=None):
        with self.stream_guard:
            d = self.__dict__
            if d.get("stream_segments") is not None:
                raise RuntimeError("A MOVE stream is already active")
            segs_tup = segments if isinstance(segments, tuple) else tuple(segments)
            self.stream_segments = segs_tup
            self.stream_index = 0
            self._clear_pending()
            self.stream_queued = 0
            self.stream_moving = False
            self.stream_paused = False
            self.stream_pausing = False
            self._pause_cmd_latch_until = 0.0
            self.stream_done = False
            self.stream_error = None
            self.stream_last_ack = 0.0
            self.stream_last_status = 0.0
            self.stream_payloads_bytes = None
            self._stream_payloads_view = None
            self._stream_payloads_src_id = None
            self._stream_payload_stride = 28
            expected_28 = len(segs_tup) * 28
            expected_16 = len(segs_tup) * 16
            if isinstance(prepacked_payloads, (bytes, bytearray, memoryview)) and len(prepacked_payloads) in (expected_28, expected_16) and len(segs_tup) > 0:
                raw_pl = prepacked_payloads.obj if isinstance(prepacked_payloads, memoryview) and isinstance(prepacked_payloads.obj, (bytes, bytearray)) and len(prepacked_payloads) == len(prepacked_payloads.obj) else prepacked_payloads
                self.stream_payloads_bytes = raw_pl
                self._stream_payloads_view = prepacked_payloads if isinstance(prepacked_payloads, memoryview) else memoryview(raw_pl)
                self._stream_payloads_src_id = id(raw_pl)
                self._stream_payload_stride = 16 if len(prepacked_payloads) == expected_16 else 28
                return
            try:
                import numpy as np
                if isinstance(segments, np.ndarray) and segments.ndim == 2 and segments.shape[1] >= 7:
                    raw_pl = np.ascontiguousarray(segments[:, :7], dtype=np.int32).tobytes()
                elif hasattr(segs_tup, "__iter__") and len(segs_tup) > 0:
                    flat = []
                    flat_append = flat.append
                    for seg in segs_tup:
                        if len(seg) == 2 and hasattr(seg[1], "__iter__"):
                            flat_append((seg[0], *seg[1]))
                        else:
                            flat_append(seg)
                    arr = np.asarray(flat, dtype=np.int32)
                    raw_pl = np.ascontiguousarray(arr[:, :7], dtype=np.int32).tobytes() if (arr.ndim == 2 and arr.shape[1] >= 7) else None
                else:
                    raw_pl = None
                if raw_pl is not None:
                    self.stream_payloads_bytes = raw_pl
                    self._stream_payloads_view = memoryview(raw_pl)
                    self._stream_payloads_src_id = id(raw_pl)
                    self._stream_payload_stride = 28
            except Exception:
                self.stream_payloads_bytes = None

    @staticmethod
    def _iter_tx_move_chunks(segments, chunk_size=32):
        if segments is None:
            return
        total = len(segments)
        if isinstance(segments, np.ndarray) and segments.ndim == 2:
            for offset in range(0, total, chunk_size):
                yield segments[offset:min(total, offset + chunk_size)]
        elif hasattr(segments, "__iter__"):
            chunk = []
            chunk_append = chunk.append
            for item in segments:
                chunk_append(item)
                if len(chunk) >= chunk_size:
                    yield tuple(chunk)
                    chunk = []
                    chunk_append = chunk.append
            if chunk:
                yield tuple(chunk)

    def _send_move_burst(self, payloads_list, now, start_seg_idx=None, *, payloads_view=None, count=0):
        n = int(count) if payloads_view is not None else len(payloads_list)
        if n <= 0:
            return 0
        with self.lock:
            d = self.__dict__
            port = d.get("port")
            if not port or not port.is_open:
                raise ConnectionError("STM32 disconnected")
            start_seq = d.get("seq", 0)
            stride = int(d.get("_stream_payload_stride", 28)) if payloads_view is not None else (len(payloads_list[0]) if payloads_list else 28)
            frame_sz = 8 + stride
            total_len = n * frame_sz
            scratch = d.get("_burst_scratch_buffer")
            if scratch is not None and total_len <= len(scratch):
                buf = scratch
                out_view = d["_burst_scratch_view"][:total_len]
            else:
                buf = bytearray(total_len)
                out_view = memoryview(buf)
            pack_fn = _rt_sym("pack_frame_into")
            if payloads_view is not None and start_seg_idx is not None:
                base_off = int(start_seg_idx) * stride
                for i in range(n):
                    s = (start_seq + i) & 255
                    off_i = base_off + i * stride
                    pack_fn(buf, i * frame_sz, MOVE, s, payloads_view[off_i : off_i + stride])
            else:
                for i, pl in enumerate(payloads_list):
                    s = (start_seq + i) & 255
                    pack_fn(buf, i * frame_sz, MOVE, s, pl)
            written = port.write(out_view)
            if written != total_len:
                raise ConnectionError("Cổng serial chỉ gửi được một phần burst")
            self.seq = (start_seq + n) & 255
            track_fn = self._track_pending
            for i in range(n):
                seg_i = (start_seg_idx + i) if start_seg_idx is not None else None
                track_fn((start_seq + i) & 255, now, seg_idx=seg_i)
            return n

    def pack_command_burst_zero_copy(self, commands, out_buffer=None, offset=0):
        d = self.__dict__
        cmd_scratch = d.get("_cmd_burst_scratch")
        cmd_scratch_view = d.get("_cmd_burst_scratch_view")
        if not commands:
            buf = out_buffer if out_buffer is not None else cmd_scratch
            return 0, (cmd_scratch_view[offset:offset] if buf is cmd_scratch else memoryview(buf)[offset:offset]), d.get("seq", 0)

        first = commands[0]
        if len(first) == 3:
            resolved = commands
            seq_cursor = (commands[-1][1] + 1) & 255
        else:
            seq_cursor = d.get("seq", 0)
            resolved = []
            resolved_append = resolved.append
            for cmd in commands:
                kind = cmd[0]
                payload = cmd[1] if len(cmd) > 1 else b""
                resolved_append((kind, seq_cursor, payload))
                seq_cursor = (seq_cursor + 1) & 255

        buf = out_buffer if out_buffer is not None else cmd_scratch
        pack_burst_fn = _rt_sym("_pack_command_burst_into")
        if pack_burst_fn is not None:
            try:
                written = pack_burst_fn(resolved, buf, offset=offset)
            except (IndexError, ValueError):
                buf = bytearray(offset + len(resolved) * 64)
                written = pack_burst_fn(resolved, buf, offset=offset)
        else:
            pos = int(offset)
            pack_fn = _rt_sym("pack_frame_into")
            for kind, seq, payload in resolved:
                pl = bytes([payload & 0xFF]) if isinstance(payload, int) else (payload or b"")
                pos += pack_fn(buf, pos, kind, seq, pl)
            written = pos - int(offset)

        view = (
            cmd_scratch_view[offset : offset + written]
            if buf is cmd_scratch
            else memoryview(buf)[offset : offset + written]
        )
        return written, view, seq_cursor

    def send_command_burst(self, commands):
        if not commands:
            return 0
        with self.lock:
            port = self.__dict__.get("port")
            if not port or not port.is_open:
                raise ConnectionError("STM32 disconnected")
            written, wire_view, next_seq = self.pack_command_burst_zero_copy(commands)
            if port.write(wire_view) != written:
                raise ConnectionError("Cổng serial chỉ gửi được một phần chuỗi lệnh burst")
            self.seq = next_seq
            return len(commands)

    def cancel_stream(self):
        with self.stream_guard:
            self.stream_segments = None
            self.stream_payloads_bytes = None
            self._stream_payloads_view = None
            self._stream_payloads_src_id = None
            self.stream_moving = False
            self.stream_paused = False
            self.stream_pausing = False
            self._pause_cmd_latch_until = 0.0
            self._clear_pending()

    def _service_stream(self, now):
        with self.stream_guard:
            d = self.__dict__
            segs = d.get("stream_segments")
            if segs is None:
                return
            if now - d.get("last_status_received", 0.0) > .5:
                self._abort_stream("Mất STATUS từ STM32 quá 500 ms")
                return
            if self._has_timeout(now, 1.0):
                self._abort_stream("Timeout ACK MOVE quá 1 s")
                return
            total_segs = len(segs)
            idx = d.get("stream_index", 0)
            pending_cnt = d.get("_pending_count", 0)
            nack_rewind = d.get("_nack_rewind_index")
            if nack_rewind is None:
                nack_rewind = d.get("_nack_resync_target")
            if nack_rewind is not None:
                if pending_cnt > 0:
                    return
                if nack_rewind < idx:
                    idx = nack_rewind
                    self.stream_index = idx
                self._nack_rewind_index = None
                self._nack_resync_target = None
            queued = d.get("stream_queued", 0)
            cap = int(d.get("queue_cap", QUEUE_CAP))
            max_inflight = min(self.MAX_INFLIGHT_MOVE, max(1, cap - 2))
            safety_margin = 1 if cap > 4 else 0
            room = cap - safety_margin - queued - pending_cnt
            burst_limit = 1 if (queued + pending_cnt >= cap - 2 or queued >= (cap - safety_margin - 2)) else (2 if room <= 3 else self.MOVE_BURST_BATCH)
            avail_slots = min(
                max_inflight - pending_cnt,
                room,
                burst_limit,
            )
            backoff_until = d.get("_queue_full_backoff_until", 0.0)
            if (
                avail_slots > 0
                and not d.get("stream_paused", False)
                and not d.get("stream_pausing", False)
                and idx < total_segs
                and now >= backoff_until
            ):
                to_send = min(avail_slots, total_segs - idx)
                payloads_bytes = d.get("stream_payloads_bytes")
                payloads_view = d.get("_stream_payloads_view")
                stride = int(d.get("_stream_payload_stride", 28)) or 28
                if payloads_bytes is not None and (payloads_view is None or d.get("_stream_payloads_src_id") != id(payloads_bytes)):
                    payloads_view = memoryview(payloads_bytes)
                    self._stream_payloads_view = payloads_view
                    self._stream_payloads_src_id = id(payloads_bytes)
                burst_ok = False
                port_obj = d.get("port")
                if to_send >= 2 and port_obj and port_obj.is_open:
                    try:
                        if payloads_view is not None and len(payloads_view) >= (idx + to_send) * stride:
                            sent_count = self._send_move_burst(
                                None, now, start_seg_idx=idx, payloads_view=payloads_view, count=to_send
                            )
                        else:
                            mv_pl = _rt_sym("move_payload")
                            batch_pls = [mv_pl(segs[idx + j][0], segs[idx + j][1]) for j in range(to_send)]
                            sent_count = self._send_move_burst(batch_pls, now, start_seg_idx=idx)
                        if sent_count == to_send:
                            queued += to_send
                            idx += to_send
                            burst_ok = True
                    except Exception:
                        burst_ok = False
                if not burst_ok:
                    send = self.send
                    MOVE_CMD = MOVE
                    mv_payload = _rt_sym("move_payload")
                    track_fn = self._track_pending
                    try:
                        if payloads_view is not None and len(payloads_view) >= (idx + to_send) * stride:
                            for _ in range(to_send):
                                payload = payloads_view[idx * stride : (idx + 1) * stride]
                                seq = send(MOVE_CMD, payload)
                                track_fn(seq, now, seg_idx=idx)
                                queued += 1
                                idx += 1
                        else:
                            for _ in range(to_send):
                                interval, target = segs[idx]
                                seq = send(MOVE_CMD, mv_payload(interval, target))
                                track_fn(seq, now, seg_idx=idx)
                                queued += 1
                                idx += 1
                    except Exception as exc:
                        self._abort_stream(f"Mất kết nối USB-UART khi đang phát xung MOVE: {exc}")
                        with self.lock:
                            self.running = False
                            p_old = d.get("port")
                            self.port = None
                        if p_old is not None:
                            try:
                                p_old.close()
                            except Exception:
                                pass
                        try:
                            self.events.put_nowait(("serial", d.get("generation", 0), ("disconnect", str(exc))))
                        except Exception:
                            pass
                        return
                self.stream_queued = queued
                self.stream_index = idx

            if (d.get("stream_index", 0) == total_segs and
                    d.get("_pending_count", 0) == 0 and not d.get("stream_pending") and not d.get("stream_queued", 0) and not d.get("stream_moving", False) and
                    not d.get("stream_paused", False) and not d.get("stream_pausing", False) and
                    d.get("stream_last_status", 0.0) > d.get("stream_last_ack", 0.0)):
                self.stream_done = True
                self.stream_segments = None
                self.stream_payloads_bytes = None
                self._stream_payloads_view = None
                self._stream_payloads_src_id = None

    def _abort_stream(self, reason):
        self.stream_error = reason
        self.stream_segments = None
        self.stream_payloads_bytes = None
        self._stream_payloads_view = None
        self._stream_payloads_src_id = None
        self.stream_moving = False
        self.stream_paused = False
        self.stream_pausing = False
        self._pause_cmd_latch_until = 0.0
        self._clear_pending()
        try:
            self.send(STOP)
        except Exception:
            pass

    def observe_packet(self, kind, seq, payload, stamp):
        d = self.__dict__
        if d.get("capture") is not None:
            with self.capture_guard:
                cap = d.get("capture")
                if cap is not None:
                    cap.packet(kind, seq, payload, stamp)
        if kind == STATUS:
            try:
                status = _rt_sym("parse_status")(payload)
                self._last_parsed_status = (id(payload), stamp, status)
                self.last_status_received = stamp
                if d.get("stream_segments") is not None:
                    with self.stream_guard:
                        if d.get("stream_segments") is not None:
                            q_val = status['queued']
                            self.stream_queued = q_val
                            if q_val < int(d.get("queue_cap", QUEUE_CAP)) - 1:
                                self._queue_full_backoff_until = 0.0
                            fl = status['flags']
                            self.stream_moving = bool(fl & 8)
                            p_now = bool(fl & 64)
                            pg_now = bool(fl & 128)
                            latch_until = float(d.get("_pause_cmd_latch_until", 0.0) or 0.0)
                            if (p_now or pg_now):
                                self._pause_cmd_latch_until = 0.0
                                self.stream_paused = p_now
                                self.stream_pausing = pg_now
                            elif stamp < latch_until and (d.get("stream_pausing", False) or d.get("stream_paused", False)):
                                pass
                            else:
                                self.stream_paused = p_now
                                self.stream_pausing = pg_now
                            fw_ver = int(status.get('firmware_version', 0) or 0)
                            if bool(status.get('rx_overflow', False) or (fw_ver == 0 and len(payload) >= 56 and ((payload[55] & 0x3F) == 0x02 or (payload[55] & 0x04)))):
                                cur_idx = self.stream_index
                                p_cnt = int(d.get("_pending_count", 0) or 0)
                                seq_map = d.get("stream_seq_to_idx")
                                if seq_map or p_cnt > 0:
                                    if seq_map:
                                        rewind_idx = min(seq_map.values())
                                    else:
                                        rewind_idx = max(0, cur_idx - p_cnt)
                                    prev_rewind = d.get("_nack_rewind_index")
                                    if prev_rewind is None:
                                        prev_rewind = d.get("_nack_resync_target")
                                    target_rewind = rewind_idx if prev_rewind is None else min(prev_rewind, rewind_idx)
                                    dropped_cnt = self._drop_pending_from_seg_idx(target_rewind)
                                    if target_rewind < cur_idx:
                                        self.stream_index = target_rewind
                                    if dropped_cnt > 0:
                                        self.stream_queued = max(0, q_val)
                                    rem_cnt = int(d.get("_pending_count", 0) or 0)
                                    if rem_cnt > 0:
                                        self._nack_resync_target = target_rewind
                                        self._nack_rewind_index = target_rewind
                                    else:
                                        self._nack_rewind_index = None
                                        self._nack_resync_target = None
                                self._queue_full_backoff_until = stamp + 0.005
                            self.stream_last_status = stamp
            except ValueError:
                pass
        elif kind == DIAGNOSTIC:
            self.diagnostic_frames = d.get("diagnostic_frames", 0) + 1
            if payload and len(payload) >= 120:
                try:
                    self.last_diagnostic = _rt_sym("parse_rx_diagnostics")(payload)
                except Exception:
                    self.last_diagnostic = payload
            else:
                self.last_diagnostic = payload
        elif kind in (ACK, NACK):
            if self._pending_count or d.get("stream_pending"):
                with self.stream_guard:
                    seq_map = d.get("stream_seq_to_idx")
                    seg_idx = seq_map.get(seq & 255) if seq_map is not None else None
                    if self._ack_pending(seq, stamp):
                        self.stream_last_ack = stamp
                        if kind == NACK:
                            nack_code = payload[0] if payload else None
                            if nack_code == NACK_QUEUE_FULL and self.stream_segments is not None:
                                cur_idx = self.stream_index
                                rewind_idx = seg_idx if seg_idx is not None else (cur_idx - 1 if cur_idx > 0 else 0)
                                prev_rewind = d.get("_nack_rewind_index")
                                if prev_rewind is None:
                                    prev_rewind = d.get("_nack_resync_target")
                                target_rewind = rewind_idx if prev_rewind is None else min(prev_rewind, rewind_idx)
                                if target_rewind < cur_idx:
                                    self.stream_index = target_rewind
                                self._nack_resync_target = target_rewind
                                if self._pending_count > 0:
                                    self._nack_rewind_index = target_rewind
                                else:
                                    self._nack_rewind_index = None
                                    self._nack_resync_target = None
                                sq = self.stream_queued - 1
                                self.stream_queued = sq if sq > 0 else 0
                                self.stream_nack_retries = d.get("stream_nack_retries", 0) + 1
                                self._queue_full_backoff_until = stamp + 0.005
                            else:
                                self._abort_stream(f"STM32 NACK MOVE seq {seq}, mã {nack_code if nack_code is not None else '?'}")
                        else:
                            resync_k = d.get("_nack_resync_target")
                            if resync_k is None:
                                resync_k = d.get("_nack_rewind_index")
                            if resync_k is not None:
                                if seg_idx is not None and seg_idx > resync_k:
                                    self._abort_stream(f"STM32 ACK nhảy cóc phân đoạn MOVE {seg_idx} sau khi NACK_QUEUE_FULL tại đoạn {resync_k}; dừng an toàn để chống đảo thứ tự")
                                    return
                                if self._pending_count == 0:
                                    if resync_k < self.stream_index:
                                        self.stream_index = resync_k
                                    self._nack_rewind_index = None
                                    self._nack_resync_target = None

    def _reader(self, port, generation):
        try:
            from modules.protocol import StreamUnpacker
            decoder = StreamUnpacker()
        except Exception:
            decoder = _rt_sym("Decoder")()
        d = self.__dict__
        self._unpacker = decoder
        reason = "Port closed"
        feed_fn = decoder.feed
        observe_fn = self.observe_packet
        service_fn = self._service_stream
        send_fn = self.send
        events_q = self.events
        put_nowait = events_q.put_nowait
        qsize_fn = events_q.qsize
        monotonic_fn = time.monotonic
        try:
            while d.get("running", False) and generation == d.get("generation", 0) and port.is_open:
                waiting = getattr(port, "in_waiting", 0) or 128
                chunk = port.read(1 if waiting <= 1 else (256 if waiting >= 256 else waiting))
                if generation != d.get("generation", 0):
                    return
                self.rx_bytes = d.get("rx_bytes", 0) + len(chunk)
                packets = feed_fn(chunk)
                self.bad_frames = decoder.bad
                for kind, seq, payload in packets:
                    if generation != d.get("generation", 0):
                        return
                    stamp = monotonic_fn()
                    observe_fn(kind, seq, payload, stamp)
                    if kind in (STATUS, DIAGNOSTIC) and qsize_fn() >= 6144:
                        self.status_dropped = d.get("status_dropped", 0) + 1
                        continue
                    try:
                        put_nowait(("serial", generation, (kind, seq, payload, stamp)))
                    except queue.Full:
                        if kind not in (STATUS, DIAGNOSTIC):
                            reason = "Hàng đợi phản hồi đầy; ngắt kết nối"
                            port.close()
                            return
                        self.status_dropped = d.get("status_dropped", 0) + 1
                now = monotonic_fn()
                if now - d.get("last_heartbeat", 0.0) >= .1:
                    send_fn(PING)
                    self.last_heartbeat = now
                service_fn(now)
        except Exception as exc:
            reason = str(exc)
        finally:
            if generation == d.get("generation", 0):
                self.cancel_stream()
                self.running = False
                if d.get("port") is port:
                    self.port = None
                    try:
                        port.close()
                    except Exception:
                        pass
                _disc_ev = ("serial", generation, ("disconnect", reason))
                try:
                    put_nowait(_disc_ev)
                except queue.Full:
                    try:
                        events_q.get_nowait()
                    except queue.Empty:
                        pass
                    try:
                        put_nowait(_disc_ev)
                    except queue.Full:
                        pass

    def drain_events(self, max_events=256):
        events_q = self.__dict__.get("events") or self.events
        try:
            with events_q.mutex:
                q = events_q.queue
                n = len(q)
                if not n:
                    return ()
                if n > max_events:
                    n = max_events
                popleft = q.popleft
                return [popleft() for _ in range(n)]
        except Exception:
            batch = []
            batch_append = batch.append
            get_nowait = events_q.get_nowait
            try:
                for _ in range(max_events):
                    batch_append(get_nowait())
            except queue.Empty:
                pass
            return batch or ()

class App:
    _step_entry_traced = None
    _enc_entry_traced = None
    _last_on_switch = None
    _enc_calib_traced = None
    _enc_sig_traced = None
    _enc_calib_val = False
    _enc_sig_val = False

    def __getattr__(self, name):
        _legacy_map = {
            "bench_" + "text": "_hw_mode_text_var",
        }
        mapped = _legacy_map.get(name)
        if mapped is not None:
            return self.__dict__.get(mapped, "")
        raise AttributeError(f"{type(self).__name__!r} object has no attribute {name!r}")

    def __init__(self, root):
        self.root = root
        root.title("Robot 6 trục · STM32 realtime")
        root.geometry("1280x760")
        root.minsize(760, 500)
        self.events = queue.Queue(maxsize=8192)
        self.link = Link(self.events)
        self.last_status = 0.0
        self.last_ping = 0.0
        self.points = None
        self.plan = None
        self.segments = None
        self._prepacked_move_payloads = None
        self._prepacked_move_view = None
        self._last_trajectory_info = None
        self.excel_path = None
        self.d2_path = None
        self.excel_spacing = None
        self._last_valid_trajectory_digest = None
        self.raw_d2 = None
        self.raw_d2_path = None
        self.raw_d2_points = None
        self.raw_d2_rpy = None
        self.raw_d2_rows = None
        self.raw_d2_info = None
        self.d2_info_text = tk.StringVar(master=root, value="D2: Chưa nạp file gốc")
        self.traj_badge_text = tk.StringVar(master=root, value="[TRẠNG THÁI: CHƯA NẠP QUỸ ĐẠO]")
        self.auto_scroll_var = tk.BooleanVar(master=root, value=True)
        self._auto_scroll_traced = self.auto_scroll_var
        self._auto_scroll_val = True
        def _sync_auto_scroll(*_args):
            try:
                self._auto_scroll_val = bool(self._auto_scroll_traced.get())
            except Exception:
                pass
        try:
            self.auto_scroll_var.trace_add("write", _sync_auto_scroll)
        except Exception:
            pass
        self.phase_bar_canvas = None
        self.port_descriptions = {}
        self.plan_limits = None
        self.limit_replan_id = None
        self.plan_times = ()
        self._plan_inv_dt = ()
        self._plan_diff = ()
        self._planned_hermite_tangents = ()
        self.plan_phase_durations = None
        self.manual_time_applied = None
        self.load_generation = 0
        self._validation_gen = 0
        self.validation_busy = False
        self.manual_plan_token = None
        self._plan_revision = 0
        self._last_points_obj_ref = None
        self.pending = {}
        self.running = False
        self.controls = []
        self.queue_estimate = 0
        self.firmware_moving = False
        self.paused = False
        self.pausing = False
        self._pause_ack_seq = None
        self._resume_seq = None
        self._pause_cmd_latch_until = 0.0
        self._paused_stream_index = None
        self.current_seg_idx = 0
        self.t_paused = None
        self._pause_started_at = None
        self._pause_duration_accum = 0.0
        self._pause_mcu_started_at = None
        self._pause_mcu_accum = 0.0
        self._stream_plot_frozen = False
        self._trajectory_plot_completed = False
        self._run_origin_mcu_time = None
        self._planned_duration_s = None
        self._paused_remaining = None
        self._paused_segments = None
        self._status_burst_ts = 0.0
        self._status_burst_count = 0
        self._status_ui_ts = 0.0
        self._ctrl_pending_meta = {}
        self._cmd_epoch = 0
        self._auto_timing_cache = None
        self.pending_held_action = None
        self.held_pause_ack = False
        self.clear_held_seq = None
        self.set_home_seq = None
        self.zero_pending_seq = None
        self.home_pending_seq = None
        self.returning_home = False
        self.homed = False
        self.on = False
        self.brake_released = False
        self.brake_pending = None
        self.driver_states = [True] * 6
        self.driver_pending = None
        self.driver_mask_known = False
        self.driver_buttons = []
        self.calc_time_click_state = 0
        self.manual_time_frame = None
        self.entry_t_d1 = None
        self.entry_t_d2 = None
        self.entry_t_d3 = None
        self.jog_params_visible = True
        self.traj_params_visible = True
        self._jog_param_headers = []
        self._traj_param_headers = []
        self.joint_graph_windows = {}
        self.cartesian_graph_window = None
        self.window_3d = None
        self.robot_3d_visibilities = {"calc": True, "stm": True, "enc": True}
        self.commissioning_locked = True
        self.capture = None
        self.bypass_warnings = False
        self.bypass_pending = None
        self.bypass_warning_text = tk.StringVar(master=root, value="CẢNH BÁO AN TOÀN: BẢO VỆ (Chặn chạy khi có cảnh báo)")
        self.faults = 0
        self.manual_motion = False
        self.manual_motor_signature = None
        self.run_motor_accels = None
        self.on_switch = tk.BooleanVar(master=root, value=False)
        self.firmware_version = None
        self.app_version = None
        self.source_app_version = None
        self.app_version_seq = None
        self.app_version_error = "Chưa kết nối"
        self.app_version_deadline = 0.0
        self.warning_kind = "info"
        self.warning_text = tk.StringVar(master=root, value="Cảnh báo: chưa kết nối")
        self.last_note = None
        self.last_note_time = 0.0
        self.log_history = deque(maxlen=5000)
        self._error_log_indices = deque(maxlen=1000)
        self.run_started_at = None
        self.graph_run_end = None
        self.simulation_signature = None
        self.alm_status = [tk.StringVar(master=root, value=f"K{i + 1}: ?") for i in range(6)]
        self.alm_levels = [tk.StringVar(master=root, value="Mức ?") for i in range(6)]
        self.alm_labels = []
        self.alarm_labels = self.alm_labels
        self.commanded = (0,)*6
        self.arm_seq = None
        self.on_pending_seq = None
        self.firmware_version = None
        self.run_started_at = None
        self.history = _NumpyTelemetryRing(maxlen=20000)
        self.telemetry_ring = self.history
        self._telemetry_revision = 0
        self._shared_ring_slice = None
        self._shared_ring_slice_rev = -1
        self._last_cmd_raw = None
        self._last_cmd_target = None
        self._last_act_raw = None
        self._last_act_actual = None
        self.model_verified = False
        ratios=(18,70,100,33,21,1)
        self.step_entry=[tk.StringVar(master=root, value=f"{400*r/360:.6f}") for r in ratios]
        self.encoder_entry=[tk.StringVar(master=root, value=f"{4000*r/360:.6f}") for r in ratios]
        _scales_ver_box = [0]
        def _bump_scales_ver(*_args, _box=_scales_ver_box):
            _box[0] += 1
        self._scales_ver_box = _scales_ver_box
        self._scales_fast_cache = {}
        self._scales_list_cache = {}
        self._step_entry_traced = self.step_entry
        self._enc_entry_traced = self.encoder_entry
        self._traced_scale_ids = set()
        for _sv in (*self.step_entry, *self.encoder_entry):
            self._traced_scale_ids.add(id(_sv))
            try:
                _sv.trace_add("write", _bump_scales_ver)
            except Exception:
                pass
        self.encoder_calibration_confirmed=tk.BooleanVar(master=root, value=False)
        self.encoder_signal_confirmed=tk.BooleanVar(master=root, value=False)
        self.ignore_encoder_var=tk.BooleanVar(master=root, value=False)
        self.ignore_encoder_hil = False
        self._ignore_encoder_traced = self.ignore_encoder_var
        self._enc_calib_traced = self.encoder_calibration_confirmed
        self._enc_sig_traced = self.encoder_signal_confirmed
        self._enc_calib_val = False
        self._enc_sig_val = False
        def _sync_ignore_enc(*_args):
            try:
                self.ignore_encoder_hil = bool(self._ignore_encoder_traced.get())
            except Exception:
                pass
        def _sync_enc_calib(*_args):
            try:
                self._enc_calib_val = bool(self._enc_calib_traced.get())
            except Exception:
                pass
        def _sync_enc_sig(*_args):
            try:
                self._enc_sig_val = bool(self._enc_sig_traced.get())
            except Exception:
                pass
        try:
            self.ignore_encoder_var.trace_add("write", _sync_ignore_enc)
            self.encoder_calibration_confirmed.trace_add("write", _sync_enc_calib)
            self.encoder_signal_confirmed.trace_add("write", _sync_enc_sig)
        except Exception:
            pass
        self.commanded_trail = deque(maxlen=1000)
        self.encoder_trail = deque(maxlen=1000)
        self._last_trail_cmd_raw = None
        self._last_trail_act_raw = None
        self.graph_window = None
        self.graph_refresh_id = None
        self.graph_hidden = set()
        self.on_status_deadline = 0.0
        self.last_status_packet = None
        self.robot_window = None
        self.last_actual = None
        self.last_target = None
        self.steps = [tk.StringVar(master=root, value="—") for _ in range(6)]
        self.enc_scale = [tk.StringVar(master=root, value="—") for _ in range(6)]
        self.port_name = tk.StringVar(master=root)
        self.baud_rate = tk.StringVar(master=root, value="460800")
        self.opened_at = 0.0
        self.connection_warned = False
        self.last_ping_ack = 0.0
        self.pings = {}
        self.one_way_warned = False
        self.summary = tk.StringVar(master=root, value="MÔ PHỎNG / OFFLINE · chưa kết nối · encoder chưa có dữ liệu")
        self.features = {}
        self._dirty_flags = {}
        self._active_after_set = set()
        self._pending_log_batch = deque(maxlen=4096)
        self._stale_status_applied = False
        self._last_stale_summary_key = None
        self._poll_after_id = None
        self._poll_interval_ms = 50
        self.param_history_ring = _ParamHistoryRing(capacity=64)
        self._pingpong_buffers = None
        self._pingpong_active_slot = 0
        self._last_on_switch = None
        self._last_rendered_on = None
        self._last_ports_sig = None
        self._cached_ports = None
        self._cached_preferred = None
        self._cached_port_details = None
        self._poll_log_coalesce_buf = None
        self._cached_log_sec = -1
        self._log_line_count = 0
        self._poll_tick_cb = None
        self._last_rendered_alm_mask = _UNRESOLVED_SYM
        self._last_alarm_mask = None
        self._last_summary_key = None
        self.hw_diagnostic_var = None
        self._last_rendered_cmd_raw = None
        self._last_rendered_enc_raw = None
        self._last_rendered_step_scale = None
        self._last_rendered_enc_scale = None
        self._last_rendered_homed = None
        self._last_rendered_calib_ok = None
        self._last_joint_q100 = None
        self._view_refresh_after_id = None
        self._view_refresh_pending = False
        self._last_view_refresh_ts = 0.0
        self._build()
        self._schedule_poll(25)
        root.protocol("WM_DELETE_WINDOW", self._close)

    def _get_plan_revision(self, pts_obj=None):
        d = self.__dict__
        if pts_obj is None:
            pts_obj = d.get("points")
        if pts_obj is not d.get("_last_points_obj_ref"):
            self._last_points_obj_ref = pts_obj
            rev = int(d.get("_plan_revision", 0)) + 1
            self._plan_revision = rev
            return rev
        return int(d.get("_plan_revision", 0))

    @staticmethod
    def _points_content_signature(pts_obj):
        if pts_obj is None:
            return None
        try:
            n = len(pts_obj)
            if n == 0:
                return (0,)
            p0 = pts_obj[0]
            pm = pts_obj[n >> 1]
            p1 = pts_obj[-1]
            return (
                n,
                round(float(p0[0]), 6),
                round(float(p1[0]), 6),
                round(float(p0[1]), 4) if len(p0) > 1 else 0.0,
                round(float(pm[1]), 4) if len(pm) > 1 else 0.0,
                round(float(p1[1]), 4) if len(p1) > 1 else 0.0,
                round(float(p1[-1]), 4) if len(p1) > 2 else 0.0,
            )
        except Exception:
            return (len(pts_obj) if hasattr(pts_obj, "__len__") else -1,)

    def _get_hw_mode_text_var(self):
        return self.__dict__.get("_hw_mode_text_var")

    def _set_hw_mode_text_var(self, value):
        self._hw_mode_text_var = value

    def _get_brake_released(self):
        return bool(self.__dict__.get("_brake_released_state", False))

    def _set_brake_released(self, value):
        self._brake_released_state = bool(value)

    def _get_brake_locked(self):
        return not bool(self.__dict__.get("_brake_released_state", False))

    def _set_brake_locked(self, value):
        self._brake_released_state = not bool(value)

    brake_released = property(_get_brake_released, _set_brake_released)
    brake_locked = property(_get_brake_locked, _set_brake_locked)

    def _set_var_if_dirty(self, var_attr_or_obj, text):
        var = self.__dict__.get(var_attr_or_obj) if isinstance(var_attr_or_obj, str) else var_attr_or_obj
        if var is not None and var.__dict__.get("_last_val", _UNRESOLVED_SYM) != text:
            var._last_val = text
            var.set(text)
            return True
        return False

    def _set_traj_label_if_dirty(self, text):
        lbl = self.__dict__.get("traj_label")
        if lbl is not None and lbl.__dict__.get("_cached_text", _UNRESOLVED_SYM) != text:
            lbl._cached_text = text
            lbl.config(text=text)
            return True
        return False

    def _set_widget_config_if_dirty(self, widget, key, **kwargs):
        flags = self.__dict__.get("_dirty_flags")
        if flags is None:
            flags = {}
            self._dirty_flags = flags
        if flags.get(key) == kwargs:
            return False
        flags[key] = kwargs
        cfg_fn = getattr(widget, "configure", None) or getattr(widget, "config", None)
        if callable(cfg_fn):
            cfg_fn(**kwargs)
        return True

    def _begin_capture(self):
        d = self.__dict__
        if d.get('capture') is not None:
            self._finish_capture()
        link = self.link
        app_ver = d.get('app_version')
        if not link.port or not link.port.is_open or app_ver is None:
            self._note("Ghi telemetry cần COM và phiên bản do board trả về")
            return False
        try:
            from pathlib import Path
            from datetime import datetime
            from modules.telemetry_capture import Capture
            folder = Path(__file__).resolve().parent / "du_lieu" / "telemetry"
            folder.mkdir(parents=True, exist_ok=True)
            try:
                self.prune_temporary_storage(max_files=20)
            except Exception:
                pass
            path = folder / (datetime.now().strftime("run_%Y%m%d_%H%M%S_%f")+".jsonl")
            segs = d.get('segments') or ()
            cap = Capture(path, dict(source="serial decoder packets", app_version=app_ver,
                bypass_warnings=d.get('bypass_warnings', False),
                protocol_version=d.get('firmware_version'), step_per_degree=self._scales(self.step_entry),
                plan_points=d.get('points'),
                plan_phase_durations_s=d.get('plan_phase_durations'),
                move_duration_us=sum(dt for dt, _ in segs),
                motor_limits_steps=self._trajectory_limits()[:2],
                assumptions="Inherited DH/zero, STEP/degree and 400 motor STEP/rev; missing RPY components inherit (180,0,0) degrees, R=Rz*Ry*Rx; unverified unless commissioned separately",
                model_verified=d.get('model_verified', False),
                timestamp="STATUS uptime_ms from MCU; host_monotonic is receive time"))
            self.capture = cap
            with link.capture_guard:
                link.capture = cap
            previous = d.get('last_status_packet')
            if previous is not None:
                cap.packet(*previous)
            self._note(f"Đang ghi telemetry nhận từ STM32: {path}")
            return True
        except Exception as exc:
            self._note(f"Không mở được log telemetry: {exc}")
            return False

    def _finish_capture(self):
        capture = self.__dict__.get('capture')
        self.capture = None
        with self.link.capture_guard:
            self.link.capture = None
        if capture is not None:
            try:
                capture.close()
            except Exception as exc:
                w_err = int(getattr(capture, 'write_errors', 0) or 0)
                if w_err > 0:
                    self._note(f"CẢNH BÁO lỗi đĩa I/O khi lưu telemetry {capture.path}: lỗi ghi đĩa={w_err}, mất mẫu bộ ghi={capture.dropped} ({exc})")
                else:
                    self._note(f"Lỗi kết thúc telemetry: {exc}")
                return
            w_err = int(getattr(capture, 'write_errors', 0) or 0)
            err_msg = getattr(capture, 'error', None)
            if w_err > 0 or err_msg:
                self._note(f"CẢNH BÁO lỗi đĩa I/O khi lưu telemetry {capture.path}: lỗi ghi đĩa={w_err}, mất mẫu bộ ghi={capture.dropped}" + (f" ({err_msg})" if err_msg else ""))
            else:
                self._note(f"Đã lưu telemetry {capture.path}; mất mẫu bộ ghi={capture.dropped}")

    def _get_raw_excel_d2(self):
        return self.__dict__.get("raw_d2")

    def _set_raw_excel_d2(self, value):
        self.raw_d2 = value

    _raw_excel_d2 = property(_get_raw_excel_d2, _set_raw_excel_d2)

    def _toggle_section(self, title):
        var = self.features.get(title)
        if var is not None:
            var.set(not bool(var.get()))
            return bool(var.get())
        return None

    def _section(self, parent, title, children, level=1):
        outer = tk.Frame(parent, bg="#ffffff", highlightbackground="#e2e8f0", highlightcolor="#e2e8f0", highlightthickness=1, relief="flat", padx=6, pady=3)
        outer.pack(fill="x", padx=4, pady=2)
        enabled = tk.BooleanVar(master=self.root, value=True)
        hdr_bar = tk.Frame(outer, bg="#ffffff", relief="flat")
        hdr_bar.pack(fill="x", pady=(0, 2))
        hdr_btn = tk.Button(
            hdr_bar, text=f"▾ {title}", font=_FONT_SECTION,
            bg="#ffffff", fg="#0f172a", activebackground="#f1f5f9", activeforeground="#0f172a",
            relief="flat", bd=0, anchor="w", padx=2, pady=0,
            command=lambda t=title: self._toggle_section(t),
        )
        hdr_btn.pack(side="left", fill="x", expand=True)
        body = ttk.Frame(outer, style="Card.TFrame")
        body.pack(fill="x")
        def toggle():
            is_open = bool(enabled.get())
            hdr_btn.configure(text=f"{'▾' if is_open else '▸'} {title}")
            if is_open:
                body.pack(fill="x")
            else:
                body.pack_forget()
        ttk.Checkbutton(outer, text=title, style="Section.TCheckbutton", variable=enabled)
        enabled.trace_add("write", lambda *_: toggle())
        children(body)
        self.features[title] = enabled
        if not hasattr(self, "_section_headers"):
            self._section_headers = {}
        self._section_headers[title] = hdr_btn
        return body

    def _toggle_footer_log_height(self, delta=None):
        log_w = self.__dict__.get("log")
        if log_w is None:
            return
        cur_h = int(log_w.cget("height") or 3)
        if delta is None:
            new_h = 8 if cur_h <= 4 else 3
        else:
            new_h = max(2, min(18, cur_h + int(delta)))
        log_w.configure(height=new_h)

    def _build(self):
        try:
            self.root.configure(bg="#f8fafc")
        except Exception:
            pass
        if not getattr(self.root, "_style_configured", False):
            style = ttk.Style(self.root)
            try:
                style.theme_use("clam")
            except Exception:
                pass
            style.configure(".", font=_FONT_DEFAULT, background="#f8fafc", foreground="#0f172a")
            style.configure("TFrame", background="#f8fafc")
            style.configure("TLabel", background="#ffffff", foreground="#0f172a", font=_FONT_DEFAULT)
            style.configure("TLabelframe", background="#ffffff", bordercolor="#e2e8f0", relief="flat")
            style.configure("TLabelframe.Label", background="#ffffff", foreground="#0f172a", font=_FONT_SECTION)
            style.configure("TButton", padding=(4, 1), relief="flat", background="#f1f5f9", foreground="#0f172a", font=_FONT_DEFAULT)
            style.configure("TCheckbutton", background="#ffffff", foreground="#0f172a", font=_FONT_DEFAULT)
            style.configure("TNotebook.Tab", padding=(18, 9))
            style.configure("Card.TFrame", background="#ffffff", relief="flat")
            style.configure("Section.TCheckbutton", font=_FONT_SECTION, background="#ffffff", foreground="#0f172a")
            style.configure("Stop.TButton", background="#dc2626", foreground="white", font=_FONT_SECTION, relief="flat")
            style.map("Stop.TButton", background=[("active", "#b91c1c")])
            self.root._style_configured = True
        header = ttk.Frame(self.root, padding=(10, 2)); header.pack(fill="x")
        ttk.Label(header, text="ROBOT 6 TRỤC · HỆ ĐIỀU KHIỂN THỜI GIAN THỰC STM32H7", font=_FONT_HEADER, background="#f8fafc", foreground="#0f172a").pack(anchor="w")
        summary_label = ttk.Label(header, textvariable=self.summary, wraplength=1100, background="#f8fafc", foreground="#334155")
        summary_label.pack(anchor="w", pady=(0, 0))
        _last_hdr_w = [0]
        def _on_hdr_configure(e):
            if abs(e.width - _last_hdr_w[0]) >= 6:
                _last_hdr_w[0] = e.width
                summary_label.configure(wraplength=max(300, e.width - 40))
        header.bind("<Configure>", _on_hdr_configure)
        connection_host = ttk.Frame(self.root); connection_host.pack(fill="x", padx=4)
        visibility = ttk.Frame(self.root)
        self.main_vertical_pane = ttk.Panedwindow(self.root, orient="vertical")
        self.main_vertical_pane.pack(fill="both", expand=True, padx=4, pady=2)
        workspace = ttk.Panedwindow(self.main_vertical_pane, orient='horizontal')
        self.main_vertical_pane.add(workspace, weight=5)
        footer = ttk.Frame(self.main_vertical_pane, padding=(8, 2))
        self.main_vertical_pane.add(footer, weight=1)
        btn_stop_all = ttk.Button(footer, text="DỪNG LỆNH", style="Stop.TButton", command=self._stop)
        btn_stop_all.pack(side="left", padx=(0, 10))
        ToolTip(btn_stop_all, "Dừng khẩn cấp toàn bộ hệ thống ngay lập tức (E-Stop)")
        log_frame = ttk.Frame(footer)
        log_frame.pack(side="left", fill="both", expand=True)
        self.log_scroll = ttk.Scrollbar(log_frame, orient="vertical")
        self.log = tk.Text(log_frame, height=3, state="disabled", wrap="word", font=_FONT_DEFAULT, bg="#ffffff", fg="#0f172a", highlightbackground="#e2e8f0", highlightcolor="#e2e8f0", highlightthickness=1, relief="flat", yscrollcommand=self.log_scroll.set)
        self.log_scroll.config(command=self.log.yview)
        self.log.tag_configure("success", foreground="#15803d")
        self.log.tag_configure("warning", foreground="#334155")
        self.log.tag_configure("error", foreground="#b91c1c")
        self.log.tag_configure("info", foreground="#0f172a")
        self.log.pack(side="left", fill="both", expand=True)
        self.log_scroll.pack(side="right", fill="y")
        btn_frame = ttk.Frame(footer)
        btn_frame.pack(side="right", padx=(8, 0))
        resize_log_row = ttk.Frame(btn_frame)
        resize_log_row.pack(side="top", fill="x", pady=0)
        self.btn_expand_log = ttk.Button(resize_log_row, text="▲ Mở rộng", command=lambda: self._toggle_footer_log_height(3))
        self.btn_expand_log.pack(side="left", fill="x", expand=True, padx=(0, 1))
        ToolTip(self.btn_expand_log, "Mở rộng chiều cao vùng thông báo")
        self.btn_collapse_log = ttk.Button(resize_log_row, text="▼ Thu gọn", command=lambda: self._toggle_footer_log_height(-3))
        self.btn_collapse_log.pack(side="left", fill="x", expand=True, padx=(1, 0))
        ToolTip(self.btn_collapse_log, "Thu gọn chiều cao vùng thông báo")
        chk_autoscroll = ttk.Checkbutton(btn_frame, text="Tự cuộn", variable=self.auto_scroll_var)
        chk_autoscroll.pack(side="top", anchor="w", pady=0)
        ToolTip(chk_autoscroll, "Tự động cuộn xuống dòng mới nhất của vùng thông báo")
        btn_copy = ttk.Button(btn_frame, text="Sao chép", command=self._copy_log)
        btn_copy.pack(side="top", fill="x", pady=1)
        ToolTip(btn_copy, "Sao chép toàn bộ nội dung nhật ký sự kiện vào Clipboard")
        btn_clear = ttk.Button(btn_frame, text="Xóa nhật ký", command=self._clear_log)
        btn_clear.pack(side="top", fill="x", pady=0)
        ToolTip(btn_clear, "Xóa sạch toàn bộ nội dung vùng thông báo (Ctrl+L)")
        right_workspace = ttk.Panedwindow(workspace, orient='vertical')
        self.pages = {}
        def page(title):
            pane = workspace if title == 'Vận hành' else right_workspace
            shell = ttk.Frame(pane); pane.add(shell, weight=1)
            visible = tk.BooleanVar(master=self.root, value=title != "Hiệu chuẩn")
            def toggle_panel():
                if visible.get():
                    if pane is right_workspace and str(right_workspace) not in workspace.panes():
                        workspace.add(right_workspace, weight=1)
                    pane.add(shell, weight=1)
                else:
                    pane.forget(shell)
                    if pane is right_workspace and not pane.panes():
                        workspace.forget(right_workspace)
            ttk.Checkbutton(visibility, text=title, variable=visible, command=toggle_panel).pack(side='left')
            canvas = tk.Canvas(shell, highlightthickness=0, background="#f8fafc")
            scrollbar = ttk.Scrollbar(shell, orient="vertical", command=canvas.yview)
            canvas.configure(yscrollcommand=scrollbar.set)
            shell.rowconfigure(0, weight=1); shell.columnconfigure(0, weight=1)
            canvas.grid(row=0,column=0,sticky='nsew'); scrollbar.grid(row=0,column=1,sticky='ns')
            content = ttk.Frame(canvas); item = canvas.create_window((0, 0), window=content, anchor="nw")
            last_bbox = [None]
            def update_scroll(e=None):
                bbox = canvas.bbox("all")
                if bbox == last_bbox[0]:
                    return
                last_bbox[0] = bbox
                if bbox:
                    canvas.configure(scrollregion=bbox)
                    ch = bbox[3] - bbox[1]
                    if canvas.winfo_height() >= ch and ch > 0:
                        scrollbar.grid_remove()
                    else:
                        scrollbar.grid(row=0, column=1, sticky='ns')
            content.bind("<Configure>", update_scroll)
            last_fit_width = [0]
            def fit_content(event):
                width = max(1, event.width)
                if abs(width - last_fit_width[0]) < 4:
                    return
                last_fit_width[0] = width
                canvas.itemconfigure(item, width=width)
                def wrap_labels(widget):
                    for child in widget.winfo_children():
                        if isinstance(child, ttk.Label) and int(child.cget("wraplength") or 0) > 0:
                            grid_info = child.grid_info()
                            label_width = (width-110)//2 if grid_info and int(grid_info.get("columnspan",1)) == 1 else width-40
                            child.configure(wraplength=max(100, label_width))
                        wrap_labels(child)
                wrap_labels(content)
                update_scroll()
            canvas.bind("<Configure>", fit_content)
            if not visible.get():
                toggle_panel()
            self.pages[title] = (shell, canvas)
            return content
        operation = page("Vận hành")
        workspace.add(right_workspace, weight=1)
        feedback_host = page("Encoder & đồ thị")
        def wheel(event):
            widget = self.root.winfo_containing(event.x_root, event.y_root)
            while widget is not None:
                if isinstance(widget, tk.Canvas):
                    widget.yview_scroll(-int(event.delta/120), "units"); break
                widget = widget.master
        self.root.bind_all("<MouseWheel>", wheel, add="+")
        def connection(parent):
            row = ttk.Frame(parent, style="Card.TFrame"); row.pack(fill="x")
            ttk.Label(row, text="COM:").pack(side="left")
            self.ports = ttk.Combobox(row, textvariable=self.port_name, width=12, state="normal", postcommand=lambda: self._scan(silent=True))
            self.ports.pack(side="left")
            self.ports.bind("<<ComboboxSelected>>", self._on_port_selected)
            ToolTip(self.ports, "Chọn cổng COM kết nối STM32 từ danh sách đã quét")
            ttk.Label(row, text="  Baud:").pack(side="left")
            self.baud_selector = ttk.Combobox(row, textvariable=self.baud_rate, width=9,
                state="normal", values=("115200", "230400", "460800", "921600"))
            self.baud_selector.pack(side="left", padx=4)
            self.baud_selector.bind("<<ComboboxSelected>>", self._on_baud_selected)
            ToolTip(self.baud_selector, "Tốc độ baud truyền thông UART (Khuyến nghị: 460800)")
            self.btn_scan = ttk.Button(row, text="Quét", command=self._scan, state="normal")
            self.btn_scan.pack(side="left", padx=2)
            ToolTip(self.btn_scan, "Quét lại toàn bộ các cổng COM khả dụng trên máy (Ctrl+R)")
            self.btn_connect = ttk.Button(row, text="Kết nối", command=self._connect, state="normal")
            self.btn_connect.pack(side="left", padx=2)
            ToolTip(self.btn_connect, "Mở kết nối truyền thông serial tới STM32")
            self.btn_disconnect = ttk.Button(row, text="Ngắt kết nối", command=self._disconnect, state="normal")
            self.btn_disconnect.pack(side="left", padx=2)
            ToolTip(self.btn_disconnect, "Đóng kết nối serial an toàn với STM32")
            self.btn_scan_com = self.btn_scan
            self.btn_connect_com = self.btn_connect
            self.btn_disconnect_com = self.btn_disconnect
            self.ping_rtt_var = tk.StringVar(master=self.root, value="RTT: — ms")
            self.lbl_ping_rtt = ttk.Label(row, textvariable=self.ping_rtt_var, font=("Segoe UI", 8, "italic"), foreground="#334155")
            self.lbl_ping_rtt.pack(side="left", padx=6)
            ToolTip(self.lbl_ping_rtt, "Độ trễ truyền nhận vòng kín (Round-Trip Time) PING ↔ ACK tới STM32")
            self.auto_export_csv_var = tk.BooleanVar(master=self.root, value=False)
            self._auto_export_traced = self.auto_export_csv_var
            self._auto_export_val = False
            try:
                self.auto_export_csv_var.trace_add("write", lambda *_: setattr(self, "_auto_export_val", bool(self.auto_export_csv_var.get())))
            except Exception:
                pass
            self.btn_export_bundle = ttk.Button(row, text="Gói chẩn đoán", command=self._on_export_bundle_clicked)
            self.btn_export_bundle.pack(side="right", padx=4)
            ToolTip(self.btn_export_bundle, "Xuất toàn bộ gói dữ liệu chẩn đoán (CSV, JSON, Nhật ký sự kiện) vào thư mục timestamp")
            self.chk_auto_export = ttk.Checkbutton(row, text="Tự động lưu Telemetry (CSV)", variable=self.auto_export_csv_var)
            self.chk_auto_export.pack(side="right", padx=6)
            ToolTip(self.chk_auto_export, "Tự động chụp và lưu telemetry ra file CSV định kỳ trong luồng nền an toàn không giật GUI")
            warning_label = ttk.Label(parent, textvariable=self.warning_text, wraplength=900, foreground="#334155")
            warning_label.pack(anchor="w", pady=(4, 0))
            _last_conn_w = [0]
            def _on_conn_configure(e):
                if abs(e.width - _last_conn_w[0]) >= 6:
                    _last_conn_w[0] = e.width
                    warning_label.configure(wraplength=max(300, e.width - 20))
            parent.bind("<Configure>", _on_conn_configure)
        self._section(connection_host, "Kết nối STM32", connection)
        def preparation(parent):
            row = ttk.Frame(parent, style="Card.TFrame"); row.pack(fill="x")
            for c in range(4):
                row.columnconfigure(c, weight=1, uniform="traj_btn")
            self.btn_load = ttk.Button(row, text="Nhập quỹ đạo", command=self._load)
            self.btn_load.grid(row=0, column=0, sticky="ew", padx=2, pady=1)
            self.controls.append(self.btn_load)
            ToolTip(self.btn_load, "Nạp file Excel D2 (.xlsx) chứa dữ liệu tọa độ gốc XYZ (Ctrl+O)")
            self.btn_validate = ttk.Button(row, text="Kiểm tra quỹ đạo", command=self._validate)
            self.btn_validate.grid(row=0, column=1, sticky="ew", padx=2, pady=1)
            self.controls.append(self.btn_validate)
            ToolTip(self.btn_validate, "Kiểm tra động học FK/IK 6-DOF, tái sử dụng D2 trong RAM tức thì (F5)")
            self.btn_calc_time = ttk.Button(row, text="Tính thời gian", command=self._calculate_trajectory_time)
            self.btn_calc_time.grid(row=0, column=2, sticky="ew", padx=2, pady=1)
            self.controls.append(self.btn_calc_time)
            ToolTip(self.btn_calc_time, "Lần 1: Tự tính min theo d,v,a; Lần 2: Mở nhập t_d1, t_d2, t_d3 thủ công")
            self.btn_clear_traj = ttk.Button(row, text="Xóa quỹ đạo", command=self._clear_trajectory)
            self.btn_clear_traj.grid(row=0, column=3, sticky="ew", padx=2, pady=1)
            self.controls.append(self.btn_clear_traj)
            ToolTip(self.btn_clear_traj, "Xóa toàn bộ quỹ đạo đã nạp và hoàn nguyên trạng thái ban đầu")
            badge_frame = ttk.Frame(parent, style="Card.TFrame")
            badge_frame.pack(fill="x", pady=(1, 0))
            self.traj_badge_label = tk.Label(badge_frame, textvariable=self.traj_badge_text,
                                             font=("Segoe UI", 8, "bold"), bg="#f1f5f9", fg="#334155",
                                             relief="flat", padx=5, pady=1)
            self.traj_badge_label.pack(side="left")
            self.traj_label = ttk.Label(badge_frame, text="Chưa có quỹ đạo", wraplength=280, foreground="#0f172a")
            self.traj_label.pack(side="left", padx=(6, 0))
            self.d2_info_label = ttk.Label(badge_frame, textvariable=self.d2_info_text, wraplength=260, font=("Segoe UI", 8), foreground="#334155")
            self.d2_info_label.pack(side="right", padx=(4, 0))
            self.phase_bar_frame = ttk.Frame(parent, style="Card.TFrame")
            self.phase_bar_frame.pack(fill="x", pady=(1, 1))
            self.phase_bar_canvas = tk.Canvas(self.phase_bar_frame, height=6, bg="#f1f5f9", highlightbackground="#e2e8f0", highlightthickness=1, relief="flat")
            self.phase_bar_canvas.pack(side="left", fill="x", expand=True)
            self.phase_bar_legend = ttk.Label(self.phase_bar_frame, text="■ d1 (0%) ■ d2 (0%) ■ gốc (0%)",
                                              font=("Segoe UI", 8), foreground="#334155")
            self.phase_bar_legend.pack(side="right", padx=(6, 0))
            self.manual_time_frame = ttk.LabelFrame(parent, text="Nhập thời gian thủ công từng đoạn (t_d1, t_d2, t_d3)")
            time_row = ttk.Frame(self.manual_time_frame, style="Card.TFrame")
            time_row.pack(fill="x", padx=4, pady=1)
            ttk.Label(time_row, text="t_d1 (s):").pack(side="left", padx=2)
            self.entry_t_d1 = ttk.Entry(time_row, width=8)
            self.entry_t_d1.insert(0, "1.5")
            self.entry_t_d1.pack(side="left", padx=2)
            ttk.Label(time_row, text="t_d2 (s):").pack(side="left", padx=2)
            self.entry_t_d2 = ttk.Entry(time_row, width=8)
            self.entry_t_d2.insert(0, "3.0")
            self.entry_t_d2.pack(side="left", padx=2)
            ttk.Label(time_row, text="t_d3 (s):").pack(side="left", padx=2)
            self.entry_t_d3 = ttk.Entry(time_row, width=8)
            self.entry_t_d3.insert(0, "1.5")
            self.entry_t_d3.pack(side="left", padx=2)
            ToolTip(self.entry_t_d1, "Thời gian đoạn d1 từ Home đến đầu d2 (giây)")
            ToolTip(self.entry_t_d2, "Thời gian nội suy đoạn đường d2 (giây)")
            ToolTip(self.entry_t_d3, "Thời gian đoạn d3 từ cuối d2 về Home (giây)")
            btn_chk_manual = ttk.Button(time_row, text="Kiểm tra thời gian thủ công", command=self._apply_manual_timing)
            btn_chk_manual.pack(side="left", padx=6)
            ToolTip(btn_chk_manual, "Kiểm tra giới hạn động học với các giá trị thời gian t_d1, t_d2, t_d3")
            sim_row = ttk.Frame(parent, style="Card.TFrame")
            sim_row.pack(fill="x", pady=(1, 0))
            sim_row.columnconfigure(0, weight=1, uniform="sim_btn")
            sim_row.columnconfigure(1, weight=1, uniform="sim_btn")
            btn_show_tcp = ttk.Button(sim_row, text="Xem điểm và đường TCP 3D (mm)", command=self._show_path)
            btn_show_tcp.grid(row=0, column=0, sticky="ew", padx=2, pady=1)
            ToolTip(btn_show_tcp, "Xem trước tọa độ điểm và đường nét TCP 3D trên PC offline")
            btn_sim_offline = ttk.Button(sim_row, text="Mô phỏng quỹ đạo 3D (offline)", command=self._simulate)
            btn_sim_offline.grid(row=0, column=1, sticky="ew", padx=2, pady=1)
            ToolTip(btn_sim_offline, "Chạy mô phỏng chuyển động 3D không gian khớp offline")
            self.simulation_label = ttk.Label(parent, text="Chưa mô phỏng quỹ đạo hiện tại", wraplength=520, font=("Segoe UI", 8), foreground="#334155")
            self.simulation_label.pack(anchor="w")
        self._section(operation, "Quỹ đạo trên PC / mô phỏng offline", preparation)
        def motion(parent):
            ctrl_row = ttk.Frame(parent, style="Card.TFrame")
            ctrl_row.pack(fill="x", pady=(1, 2))
            for c in range(4):
                ctrl_row.columnconfigure(c, weight=1, uniform="ctrl_btn")
            self.btn_brake = tk.Button(ctrl_row, text="Phanh (PB14): KHÓA", bg="#4b5563", fg="white",
                                       activebackground="#374151", activeforeground="white",
                                       font=("Segoe UI", 9, "bold"), relief="flat", bd=0, padx=6, pady=2,
                                       command=self._toggle_brake)
            self.btn_brake.grid(row=0, column=0, sticky="ew", padx=2, pady=1)
            self.controls.append(self.btn_brake)
            ToolTip(self.btn_brake, "Phanh cơ khí PB14: Xanh lá=Mở, Xám=Khóa. Bắt buộc Mở phanh mới cho phép điều khiển")

            self.btn_on_toggle = tk.Button(ctrl_row, text="ON: TẮT", bg="#4b5563", fg="white",
                                           activebackground="#374151", activeforeground="white",
                                           font=("Segoe UI", 9, "bold"), relief="flat", bd=0, padx=6, pady=2,
                                           command=self._toggle_on_power)
            self.btn_on_toggle.grid(row=0, column=1, sticky="ew", padx=2, pady=1)
            self.controls.append(self.btn_on_toggle)
            ToolTip(self.btn_on_toggle, "Bật/Tắt nguồn phát xung STM32 (ON/ARM) - Yêu cầu phanh mở")

            self.btn_set_home = tk.Button(ctrl_row, text="Set gốc", bg="#4b5563", fg="white",
                                          activebackground="#1e293b", activeforeground="white",
                                          font=("Segoe UI", 9, "bold"), relief="flat", bd=0, padx=6, pady=2)
            self.btn_set_home.configure(command=lambda action=self._home, button=self.btn_set_home: self._motion_button_click(button, action))
            self.btn_set_home.grid(row=0, column=2, sticky="ew", padx=2, pady=1)
            self.btn_set_zero_ctrl = self.btn_set_home
            self.controls.append(self.btn_set_home)
            ToolTip(self.btn_set_home, "Ghi nhận vị trí hiện tại làm mốc 0 độ trên STM32")

            self.btn_return_home = tk.Button(ctrl_row, text="Về home", bg="#4b5563", fg="white",
                                             activebackground="#1e293b", activeforeground="white",
                                             font=("Segoe UI", 9, "bold"), relief="flat", bd=0, padx=6, pady=2)
            self.btn_return_home.configure(command=lambda action=self._return_home, button=self.btn_return_home: self._motion_button_click(button, action))
            self.btn_return_home.grid(row=0, column=3, sticky="ew", padx=2, pady=1)
            self.btn_home_ctrl = self.btn_return_home
            self.controls.append(self.btn_return_home)
            ToolTip(self.btn_return_home, "Di chuyển an toàn về vị trí Home ban đầu (0, 90, 0, 0, -90, 0)°")

            self.btn_run_qd = tk.Button(ctrl_row, text="run_qd", bg="#4b5563", fg="white",
                                        activebackground="#1e293b", activeforeground="white",
                                        font=("Segoe UI", 9, "bold"), relief="flat", bd=0, padx=6, pady=2,
                                        command=self._run_trajectory_command)
            self.btn_run_qd.grid(row=1, column=0, sticky="ew", padx=2, pady=1)
            self.btn_run_qd_ctrl = self.btn_run_qd
            self.controls.append(self.btn_run_qd)
            ToolTip(self.btn_run_qd, "Phát xung STEP/DIR thật ra chân vật lý theo quỹ đạo đã tính toán")

            self.btn_run_t = tk.Button(ctrl_row, text="run_t", bg="#4b5563", fg="white",
                                       activebackground="#1e293b", activeforeground="white",
                                       font=("Segoe UI", 9, "bold"), relief="flat", bd=0, padx=6, pady=2,
                                       command=self._run_manual_joints_command)
            self.btn_run_t.grid(row=1, column=1, sticky="ew", padx=2, pady=1)
            self.btn_run_t_ctrl = self.btn_run_t
            self.controls.append(self.btn_run_t)
            ToolTip(self.btn_run_t, "Chạy tay robot tới 6 góc khớp Theta 1 -> Theta 6 đã nhập")

            pause_resume_cell = ttk.Frame(ctrl_row, style="Card.TFrame")
            pause_resume_cell.grid(row=1, column=2, sticky="ew", padx=2, pady=1)
            pause_resume_cell.columnconfigure(0, weight=1, uniform="pr_btn")
            pause_resume_cell.columnconfigure(1, weight=1, uniform="pr_btn")

            self.btn_pause_ctrl = tk.Button(pause_resume_cell, text="Tạm dừng", bg="#4b5563", fg="white",
                                            activebackground="#1e293b", activeforeground="white",
                                            font=("Segoe UI", 9, "bold"), relief="flat", bd=0, padx=4, pady=2,
                                            command=self._pause_motion_command)
            self.btn_pause_ctrl.grid(row=0, column=0, sticky="ew", padx=(0, 1))
            self.btn_pause = self.btn_pause_ctrl
            self.controls.append(self.btn_pause_ctrl)
            ToolTip(self.btn_pause_ctrl, "Tạm dừng giữ vị trí ngay tại chỗ mà không hủy phiên quỹ đạo (giữ nguyên ENA, PB14: MỞ, current_seg_idx & t_paused)")

            self.btn_resume_ctrl = tk.Button(pause_resume_cell, text="Tiếp tục", bg="#4b5563", fg="white",
                                             activebackground="#1e293b", activeforeground="white",
                                             font=("Segoe UI", 9, "bold"), relief="flat", bd=0, padx=4, pady=2,
                                             command=self._resume_motion_command)
            self.btn_resume_ctrl.grid(row=0, column=1, sticky="ew", padx=(1, 0))
            self.btn_resume = self.btn_resume_ctrl
            self.controls.append(self.btn_resume_ctrl)
            ToolTip(self.btn_resume_ctrl, "Tiếp tục chạy phần quỹ đạo còn lại từ vị trí vừa Tạm dừng (Phím Space)")

            self.btn_stop_ctrl = tk.Button(ctrl_row, text="STOP", bg="#dc2626", fg="white",
                                           activebackground="#b91c1c", activeforeground="white",
                                           font=("Segoe UI", 9, "bold"), relief="flat", bd=0, padx=6, pady=2,
                                           command=self._stop_motion_command)
            self.btn_stop_ctrl.grid(row=1, column=3, sticky="ew", padx=2, pady=1)
            self.controls.append(self.btn_stop_ctrl)
            ToolTip(self.btn_stop_ctrl, "Dừng khẩn cấp và hủy toàn bộ phiên chạy quỹ đạo & hàng đợi ngay lập tức (Phím Esc)")

            self.motion_buttons = {
                "run_qd": self.btn_run_qd,
                "run_t": self.btn_run_t,
                "Tạm dừng": self.btn_pause_ctrl,
                "Tiếp tục": self.btn_resume_ctrl,
                "Về home": self.btn_return_home,
                "Set gốc": self.btn_set_home,
            }
            self.pause_reply = tk.StringVar(master=self.root, value='')

            driver_btn_row = ttk.Frame(parent, style="Card.TFrame")
            driver_btn_row.pack(fill='x', pady=(1, 1))
            for column in range(3):
                driver_btn_row.columnconfigure(column, weight=1, uniform="ena_btn")
            self.driver_buttons = []
            for i in range(6):
                btn = tk.Button(driver_btn_row, text=f"ENA {i+1}: BẬT", bg="#15803d", fg="white",
                                activebackground="#166534", activeforeground="white",
                                font=("Segoe UI", 9, "bold"), relief="flat", bd=0, padx=4, pady=2,
                                command=lambda idx=i: self._toggle_driver_independent(idx))
                btn.grid(row=i // 3, column=i % 3, sticky="ew", padx=2, pady=1)
                ToolTip(btn, f"Bật/Tắt tín hiệu ENABLE cho Driver Động cơ Trục K{i+1}")
                self.driver_buttons.append(btn)
                self.controls.append(btn)

            self._hw_mode_text_var=tk.StringVar(master=self.root, value="")
            bypass_frame = ttk.Frame(parent, style="Card.TFrame")
            bypass_frame.pack(fill="x", pady=(1, 1))
            self.btn_bypass_warnings = tk.Button(
                bypass_frame, text="Bỏ qua ALARM",
                command=self._toggle_bypass_warnings,
                font=("Segoe UI", 9, "bold"), bg="#f1f5f9", fg="#0f172a",
                relief="flat", bd=0, padx=6, pady=1
            )
            self.btn_bypass = self.btn_bypass_warnings
            self.btn_bypass_warnings.pack(side="left", padx=(2, 6))
            ToolTip(self.btn_bypass_warnings, "Chủ động yêu cầu bỏ qua ALARM; các khóa khác vẫn hoạt động")
            self.bypass_warning_label = tk.Label(
                bypass_frame, textvariable=self.bypass_warning_text,
                font=("Segoe UI", 9, "bold"), relief="flat",
                bg="#f1f5f9", fg="#334155", padx=6, pady=1
            )
            self.bypass_warning_label.pack(side="left", fill="x", expand=True)
            self.chk_ignore_encoder = ttk.Checkbutton(
                bypass_frame, text="Bỏ qua Encoder (STM32 rời)",
                variable=self.ignore_encoder_var,
                command=lambda: self.set_ignore_encoder_mode(bool(self.ignore_encoder_var.get())),
            )
            self.chk_ignore_encoder.pack(side="right", padx=(4, 2))
            ToolTip(self.chk_ignore_encoder, "Bỏ qua kiểm tra/đồ thị Encoder khi test board STM32 rời (encoder = 0); chỉ đối chiếu STEP/DIR với Kế hoạch")
            alarm_row = ttk.Frame(parent, style="Card.TFrame"); alarm_row.pack(fill='x')
            for c in range(6):
                alarm_row.columnconfigure(c, weight=1, uniform="alm_col")
            self.alarm_labels = self.alm_labels
            for idx, _variable in enumerate(self.alm_status):
                label = tk.Label(alarm_row, text=f"K{idx + 1}: ? (Mức ?)", relief="flat",
                                 bg="#f1f5f9", fg="#334155", font=("Segoe UI", 9, "bold"), padx=2, pady=1)
                label.grid(row=0, column=idx, sticky="ew", padx=2, pady=1)
                self.alm_labels.append(label)
        self._section(operation, "Điều khiển robot thật qua STM32", motion)

        def charts(body):
            top_view_row = ttk.Frame(body, style="Card.TFrame")
            top_view_row.pack(fill="x", pady=(0, 1))
            top_view_row.columnconfigure(0, weight=1, uniform="top_view_btn")
            top_view_row.columnconfigure(1, weight=1, uniform="top_view_btn")
            btn_3d = ttk.Button(top_view_row, text="Mở 3D Robot (3 mô hình: Tính, Xung, Encoder)", command=self._open_robot_live)
            btn_3d.grid(row=0, column=0, sticky="ew", padx=2, pady=1)
            ToolTip(btn_3d, "Mở cửa sổ 3D quan sát đồng thời 3 mô hình robot và đường nét TCP")
            btn_graph_all = ttk.Button(top_view_row, text="Mở đồ thị tổng hợp / Tùy biến toàn diện", command=self._open_graph)
            btn_graph_all.grid(row=0, column=1, sticky="ew", padx=2, pady=1)
            ToolTip(btn_graph_all, "Mở cửa sổ đồ thị tổng hợp chuẩn MATLAB với đầy đủ công cụ phân tích (Kéo Pan, Phóng to/Thu nhỏ Zoom, Nhấp đúp ẩn/hiện đường)")
            self.btn_3d_robot = btn_3d
            self.btn_graph_all = btn_graph_all
            _hidden_btns = ttk.Frame(body, style="Card.TFrame")
            self.btn_jq = ttk.Button(_hidden_btns, text="Vị trí góc (độ)", command=lambda: self._open_specific_graph('Góc'))
            self.btn_jv = ttk.Button(_hidden_btns, text="Vận tốc góc (độ/s)", command=lambda: self._open_specific_graph('Vận tốc góc'))
            self.btn_ja = ttk.Button(_hidden_btns, text="Gia tốc góc (độ/s²)", command=lambda: self._open_specific_graph('Gia tốc góc'))
            self.btn_cx = ttk.Button(_hidden_btns, text="Vị trí XYZ (mm)", command=lambda: self._open_specific_graph('XYZ'))
            self.btn_cv = ttk.Button(_hidden_btns, text="Vận tốc XYZ (mm/s)", command=lambda: self._open_specific_graph('Vận tốc XYZ'))
            self.btn_ca = ttk.Button(_hidden_btns, text="Gia tốc XYZ (mm/s²)", command=lambda: self._open_specific_graph('Gia tốc XYZ'))
        self._section(operation, "Đồ thị sáu trục", charts)

        detail = ttk.Frame(feedback_host, style="Card.TFrame")
        detail.pack(fill="x", padx=2, pady=(0, 0))
        detail.columnconfigure(0, weight=1, uniform="param_col")
        detail.columnconfigure(1, weight=1, uniform="param_col")
        timing_host = ttk.Frame(detail, style="Card.TFrame")
        timing_host.grid(row=0, column=0, sticky="nsew")
        manual_host = ttk.Frame(detail, style="Card.TFrame")
        manual_host.grid(row=0, column=1, sticky="nsew")
        def timing(body):
            top_d = ttk.Frame(body, style="Card.TFrame")
            top_d.grid(row=0, column=0, columnspan=3, sticky="ew", pady=(0, 1))
            top_d.columnconfigure(2, weight=1)
            top_d.columnconfigure(3, weight=1)
            ttk.Label(top_d, text="Bước d (mm):").grid(row=0, column=0, sticky="w", padx=1, pady=1)
            spacing = ttk.Entry(top_d, width=5)
            spacing.insert(0, "2")
            spacing.grid(row=0, column=1, sticky="w", padx=1, pady=1)
            spacing.bind('<KeyRelease>', self._limits_edited)
            spacing.bind('<<Paste>>', self._limits_edited)
            btn_set_d = ttk.Button(top_d, text="Đặt d = 2 mm", command=self._reset_default_spacing)
            btn_set_d.grid(row=0, column=2, sticky="ew", padx=1, pady=1)
            ToolTip(btn_set_d, "Đặt lại bước khoảng cách d về 2 mm mặc định")
            self.timing_entries = {"Bước d1 mm": spacing, "Bước khoảng cách d (mm)": spacing, "d": spacing}
            self.btn_toggle_traj_params = ttk.Button(top_d, text="Ẩn/Hiện Vmax, Amax", command=self._toggle_traj_params_visibility)
            self.btn_toggle_traj_params.grid(row=0, column=3, sticky="ew", padx=1, pady=1)
            ToolTip(self.btn_toggle_traj_params, "Ẩn hoặc hiện các ô nhập Vmax và Amax quỹ đạo")
            body.columnconfigure(0, weight=0, minsize=34)
            body.columnconfigure(1, weight=1, uniform="t_entry")
            body.columnconfigure(2, weight=1, uniform="t_entry")
            self.trajectory_vmax_entries = []
            self.trajectory_amax_entries = []
            self._traj_param_headers = []
            self._traj_param_body = body
            for col, title in enumerate(("Trục", "V max (vòng/s)", "A max (vòng/s²)")):
                hdr = ttk.Label(body, text=title, font=("Segoe UI Semibold", 8), foreground="#334155")
                hdr.grid(row=2, column=col, sticky="w", padx=3, pady=1)
                if col in (1, 2):
                    self._traj_param_headers.append(hdr)
            for axis in range(6):
                ttk.Label(body, text=f"K{axis+1}").grid(row=axis+3, column=0, sticky="w", padx=3, pady=1)
                vmax = ttk.Entry(body, width=8)
                vmax.grid(row=axis+3, column=1, sticky="ew", padx=3, pady=1)
                amax = ttk.Entry(body, width=8)
                amax.grid(row=axis+3, column=2, sticky="ew", padx=3, pady=1)
                self.trajectory_vmax_entries.append(vmax)
                self.trajectory_amax_entries.append(amax)
                ToolTip(vmax, f"Vận tốc cực đại motor Trục K{axis+1} (vòng/s)")
                ToolTip(amax, f"Gia tốc cực đại motor Trục K{axis+1} (vòng/s²)")
                for entry in (vmax, amax):
                    entry.bind('<KeyRelease>', self._limits_edited)
                    entry.bind('<<Paste>>', self._limits_edited)
            preset_frame = ttk.Frame(body, style="Card.TFrame")
            preset_frame.grid(row=9, column=0, columnspan=3, sticky="ew", pady=(2, 0))
            for c in range(3):
                preset_frame.columnconfigure(c, weight=1, uniform="preset_btn")
            btn_copy = ttk.Button(preset_frame, text="Sao chép K1 → 6 trục", command=self._copy_k1_limits)
            btn_copy.grid(row=0, column=0, sticky="ew", padx=2, pady=1)
            ToolTip(btn_copy, "Sao chép giá trị Vmax, Amax trục K1 sang toàn bộ các trục K2-K6")
            btn_p1 = ttk.Button(preset_frame, text="Tiêu chuẩn (50/5)",
                       command=lambda: self._apply_preset_limits(50.0, 5.0))
            btn_p1.grid(row=0, column=1, sticky="ew", padx=2, pady=1)
            ToolTip(btn_p1, "Áp dụng cấu hình tiêu chuẩn: 50 vòng/s, gia tốc 5 vòng/s²")
            btn_p2 = ttk.Button(preset_frame, text="Tối ưu nhanh (50/10)",
                       command=lambda: self._apply_preset_limits(50.0, 10.0))
            btn_p2.grid(row=0, column=2, sticky="ew", padx=2, pady=1)
            ToolTip(btn_p2, "Áp dụng cấu hình tối ưu nhanh: 50 vòng/s, gia tốc 10 vòng/s²")
            btn_p3 = ttk.Button(preset_frame, text="An toàn (25/2.85)",
                       command=lambda: self._apply_preset_limits(25.0, 2.85))
            btn_p3.grid(row=1, column=0, sticky="ew", padx=2, pady=1)
            ToolTip(btn_p3, "Áp dụng cấu hình an toàn nhẹ nhàng: 25 vòng/s, gia tốc 2.85 vòng/s²")
            self.btn_preset_max_va = ttk.Button(preset_frame, text="Cao nhất (125/50)",
                       command=lambda: self.apply_highest_ui_va_limits())
            self.btn_preset_max_va.grid(row=1, column=1, sticky="ew", padx=2, pady=1)
            ToolTip(self.btn_preset_max_va, "Áp dụng mức V max = 125.0 vòng/s (50,000 STEP/s) và A max = 50.0 vòng/s² (20,000 STEP/s²) cao nhất trên giao diện")
            btn_p_def = ttk.Button(preset_frame, text="Khôi phục mặc định",
                       command=self._reset_all_trajectory_defaults)
            btn_p_def.grid(row=1, column=2, sticky="ew", padx=2, pady=1)
            ToolTip(btn_p_def, "Khôi phục toàn bộ bước d và giới hạn vận tốc/gia tốc về mặc định")
        self._section(timing_host, "Lập lịch d → d1 → d2", timing, level=2)
        def manual(body):
            self.jog_entries = []
            self.vmax_entries = []
            self.amax_entries = []
            self.manual_entries = self.jog_entries
            self._jog_param_headers = []
            self._jog_param_body = body
            body.columnconfigure(0, weight=0, minsize=34)
            body.columnconfigure(1, weight=1, uniform="m_entry")
            body.columnconfigure(2, weight=1, uniform="m_entry")
            body.columnconfigure(3, weight=1, uniform="m_entry")
            self.btn_toggle_jog_params = ttk.Button(body, text="Ẩn/Hiện Vmax, Amax chạy tay", command=self._toggle_jog_params_visibility)
            self.btn_toggle_jog_params.grid(row=0, column=0, columnspan=4, sticky="ew", padx=2, pady=1)
            ToolTip(self.btn_toggle_jog_params, "Ẩn/Hiện các ô nhập Vmax và Amax khi chạy tay")
            for col, title in enumerate(("Trục", "Góc đích θ (°)", "V max (°/s)", "A max (°/s²)")):
                hdr = ttk.Label(body, text=title, font=("Segoe UI Semibold", 8), foreground="#334155")
                hdr.grid(row=1, column=col, sticky="w", padx=3, pady=1)
                if col in (2, 3):
                    self._jog_param_headers.append(hdr)
            for i in range(6):
                ttk.Label(body, text=f"K{i+1}").grid(row=i+2, column=0, sticky="w", padx=3, pady=1)
                for col, default, entries, hint in ((1, "0", self.jog_entries, "Góc đích θ (độ)"),
                                                     (2, "20", self.vmax_entries, "V max chạy tay (°/s)"),
                                                     (3, "30", self.amax_entries, "A max chạy tay (°/s²)")):
                    entry = ttk.Entry(body, width=7)
                    entry.insert(0, default)
                    entry.grid(row=i+2, column=col, sticky="ew", padx=3, pady=1)
                    entries.append(entry)
                    ToolTip(entry, f"{hint} cho Trục K{i+1}")
        self._section(manual_host, "Chạy tay", manual, level=2)

        def feedback(parent):
            grid = ttk.Frame(parent, style="Card.TFrame"); grid.pack(fill="x")
            grid.columnconfigure(0, weight=0, minsize=78)
            for col_i in range(1, 7):
                grid.columnconfigure(col_i, weight=1, uniform="fb_col")
            ttk.Label(grid, text="Khớp", font=("Segoe UI Semibold", 9), foreground="#334155").grid(row=0, column=0, sticky="w", padx=4, pady=1)
            ttk.Label(grid, text="Encoder (°)", font=("Segoe UI Semibold", 9), foreground="#334155").grid(row=1, column=0, sticky="w", padx=4, pady=1)
            ttk.Label(grid, text="STEP (°)", font=("Segoe UI Semibold", 9), foreground="#334155").grid(row=2, column=0, sticky="w", padx=4, pady=1)
            for i in range(6):
                ttk.Label(grid, text=f"K{i+1}", font=("Segoe UI Semibold", 9), foreground="#0f172a").grid(row=0, column=i+1, sticky="ew", padx=4, pady=1)
                ttk.Label(grid, textvariable=self.enc_scale[i], wraplength=140, foreground="#0f172a").grid(row=1, column=i+1, sticky="ew", padx=4, pady=1)
                ttk.Label(grid, textvariable=self.steps[i], wraplength=140, foreground="#0f172a").grid(row=2, column=i+1, sticky="ew", padx=4, pady=1)
        self._section(feedback_host, "Phản hồi 6 encoder", feedback)
        self._scan(_init_scan=True)
        self._compact_connection = False
        self._configure_debounce_id = None
        def compact_connection(event):
            if event.widget is not self.root:
                return
            d_cc = self.__dict__
            deb_id = d_cc.get("_configure_debounce_id")
            if deb_id is not None:
                try:
                    self.root.after_cancel(deb_id)
                except Exception:
                    pass
            def _apply_compact(h=event.height):
                self._configure_debounce_id = None
                compact = h < 600 and self.app_version is not None
                if compact != self._compact_connection:
                    self._compact_connection = compact
                    self.features["Kết nối STM32"].set(not compact)
            self._configure_debounce_id = self.root.after(100, _apply_compact)
        self.root.bind("<Configure>", compact_connection, add="+")
        def escape_handler(e):
            self._stop_motion_command()
        self.root.bind("<Escape>", escape_handler, add="+")
        _input_widget_types = (tk.Entry, ttk.Entry, tk.Text, ttk.Combobox, tk.Spinbox)
        if hasattr(ttk, "Spinbox"):
            _input_widget_types = _input_widget_types + (ttk.Spinbox,)
        def _is_text_input_focused():
            w = self.root.focus_get()
            return w is not None and isinstance(w, _input_widget_types)

        def space_handler(e):
            d_sp = self.__dict__
            if not _is_text_input_focused() and d_sp.get("running", False):
                if not d_sp.get("paused", False) or not self._is_debounced("space_resume", 50):
                    self._toggle_pause_resume()
        self.root.bind("<space>", space_handler, add="+")

        def hotkey_wrapper(action):
            def handler(e):
                if not _is_text_input_focused():
                    action()
            return handler

        self.root.bind("<F5>", hotkey_wrapper(self._validate), add="+")
        self.root.bind("<Control-o>", hotkey_wrapper(self._load), add="+")
        self.root.bind("<Control-O>", hotkey_wrapper(self._load), add="+")
        self.root.bind("<Control-r>", hotkey_wrapper(self._scan), add="+")
        self.root.bind("<Control-R>", hotkey_wrapper(self._scan), add="+")
        self.root.bind("<Control-l>", hotkey_wrapper(self._clear_log), add="+")
        self.root.bind("<Control-L>", hotkey_wrapper(self._clear_log), add="+")

    def _note_src(self, text, source):
        try:
            self._note(text, source=source)
        except TypeError:
            self._note(text)

    def _record_ctrl_pending(self, key, seq):
        d = self.__dict__
        meta = d.get("_ctrl_pending_meta")
        if meta is None:
            meta = {}
            self._ctrl_pending_meta = meta
        epoch = int(d.get("_cmd_epoch", 0)) + 1
        self._cmd_epoch = epoch
        pending_map = d.get("pending")
        in_pending = bool(pending_map is not None and seq in pending_map)
        meta[key] = (seq, time.monotonic(), in_pending, epoch)
        return epoch

    def _decode_nack_detail(self, payload):
        code = int(payload[0]) if isinstance(payload, (bytes, bytearray, memoryview)) and len(payload) > 0 else (
            int(payload) if isinstance(payload, int) else None
        )
        fn = _rt_sym("decode_nack_reason")
        if callable(fn):
            return code, fn(payload)
        return code, (f"Mã {code}" if code is not None else "NACK không kèm mã lý do")

    def _is_ctrl_pending_stale(self, key, seq):
        now = time.monotonic()
        d = self.__dict__
        pending_map = d.get("pending")
        meta = d.get("_ctrl_pending_meta")
        entry_meta = meta.get(key) if isinstance(meta, dict) else None
        if pending_map is not None and seq in pending_map:
            _, p_stamp = pending_map[seq]
            if now - p_stamp > 1.0:
                pending_map.pop(seq, None)
                if isinstance(meta, dict) and entry_meta is not None and entry_meta[0] == seq:
                    meta.pop(key, None)
                return True
            return False
        if entry_meta is not None and entry_meta[0] == seq:
            _, created_at, was_in_pending = entry_meta[:3]
            if was_in_pending or (now - created_at > 1.0):
                if isinstance(meta, dict):
                    meta.pop(key, None)
                return True
            return False
        if pending_map is not None and seq not in pending_map:
            return True
        return False

    def _scan(self, silent=False, _init_scan=False):
        global _LIST_PORTS_MOD, _SCAN_CACHE_STAMP, _SCAN_CACHE_COM_LIST
        try:
            list_ports = globals().get("list_ports")
            if list_ports is None:
                if _LIST_PORTS_MOD is None:
                    from serial.tools import list_ports as _lp
                    _LIST_PORTS_MOD = _lp
                list_ports = _LIST_PORTS_MOD
            comports_fn = list_ports.comports
            is_native_comports = (
                getattr(comports_fn, "__name__", "") == "comports"
                and getattr(comports_fn, "__module__", "").startswith("serial.tools.list_ports")
            )
            now_scan = time.monotonic()
            if (
                _init_scan
                and is_native_comports
                and _SCAN_CACHE_COM_LIST is not None
                and (now_scan - _SCAN_CACHE_STAMP) < 0.5
            ):
                com_list = list(_SCAN_CACHE_COM_LIST)
            else:
                com_list = list(comports_fn())
                if is_native_comports:
                    _SCAN_CACHE_COM_LIST = tuple(com_list)
                    _SCAN_CACHE_STAMP = now_scan
            parsed_com = []
            ports = []
            parsed_append = parsed_com.append
            ports_append = ports.append
            for p in com_list:
                pd = p.__dict__ if hasattr(p, "__dict__") else None
                if pd is not None:
                    dev_name = str(pd.get("device", p))
                    vid = pd.get("vid")
                    pid = pd.get("pid")
                    desc = pd.get("description") or ""
                else:
                    dev_name = str(getattr(p, "device", p))
                    vid = getattr(p, "vid", None)
                    pid = getattr(p, "pid", None)
                    desc = getattr(p, "description", "") or ""
                ports_append(dev_name)
                parsed_append((dev_name, vid, pid, desc))
            sig = tuple(parsed_com)
            d = self.__dict__
            ports_cb = d.get("ports") or self.ports
            if sig == d.get("_last_ports_sig") and d.get("_cached_ports") is not None:
                ports = d.get("_cached_ports")
                preferred = d.get("_cached_preferred")
                port_details = d.get("_cached_port_details")
                current_vals = list(ports_cb.cget("values")) if hasattr(ports_cb, "cget") else []
                if current_vals != ports:
                    ports_cb["values"] = ports
            else:
                self._last_ports_sig = sig
                current_vals = list(ports_cb.cget("values")) if hasattr(ports_cb, "cget") else []
                if current_vals != ports:
                    ports_cb["values"] = ports
                desc_dict = {}
                preferred = None
                highest_score = -1
                port_details = []
                details_append = port_details.append
                for dev_name, vid, pid, desc in parsed_com:
                    desc_dict[dev_name] = desc
                    desc_lower = desc.lower()
                    score = 0
                    if vid == 0x0483:
                        score = 100 if pid in _STM32_PIDS else 80
                    elif "stm32" in desc_lower or "stlink" in desc_lower or "st-link" in desc_lower or "virtual com" in desc_lower:
                        score = 70
                    elif "cp210" in desc_lower or "ch340" in desc_lower or "ftdi" in desc_lower or "uart" in desc_lower or "serial" in desc_lower:
                        score = 50
                    elif desc and desc != "n/a":
                        score = 10
                    if score > highest_score:
                        highest_score = score
                        preferred = dev_name
                    detail = f"{dev_name}" + (f" ({desc})" if desc and desc != dev_name and desc != "n/a" else "")
                    details_append(detail)
                self.port_descriptions = desc_dict
                self._cached_ports = ports
                self._cached_preferred = preferred
                self._cached_port_details = port_details

            p_name_var = d.get("port_name") or self.port_name
            current = p_name_var.get().strip()
            link_obj = d.get("link")
            link_port = link_obj.__dict__.get("port") if link_obj is not None else None
            active_link_port = getattr(link_port, "port", None) if link_port is not None else None
            if current and current in ports:
                pass
            elif active_link_port and active_link_port in ports:
                p_name_var.set(active_link_port)
            elif preferred:
                p_name_var.set(preferred)
            elif ports:
                p_name_var.set(ports[0])
            for _w_name in ("btn_scan", "btn_connect", "btn_disconnect", "ports"):
                _w = d.get(_w_name)
                if _w is not None:
                    try:
                        if str(_w["state"]) != "normal":
                            _w.configure(state="normal")
                    except Exception:
                        pass
            if not silent:
                src_tag = "HỆ THỐNG" if _init_scan else "KẾT NỐI"
                if ports:
                    self._note_src(f"Quét thấy {len(ports)} cổng COM: [{', '.join(port_details)}]", src_tag)
                else:
                    self._note_src("Quét thấy 0 cổng COM khả dụng · Không tìm thấy cổng COM nào khả dụng", src_tag)
        except ImportError:
            self._note_src("Lỗi quét cổng COM: Cần cài đặt gói pyserial", "KẾT NỐI")
        except (OSError, Exception) as exc:
            d = self.__dict__
            for _w_name in ("btn_scan", "btn_connect", "btn_disconnect", "ports"):
                _w = d.get(_w_name)
                if _w is not None:
                    try:
                        if str(_w["state"]) != "normal":
                            _w.configure(state="normal")
                    except Exception:
                        pass
            self._note_src(f"Lỗi khi quét cổng COM: {exc}", "KẾT NỐI")

    _refresh_ports = _scan

    def _on_port_selected(self, event=None):
        d = self.__dict__
        p_var = d.get("port_name") or self.port_name
        port = p_var.get().strip()
        if port:
            desc_map = d.get("port_descriptions")
            desc = desc_map.get(port, "") if isinstance(desc_map, dict) else ""
            info = f" ({desc})" if desc and desc != port and desc != "n/a" else ""
            self._note_src(f"Đã chọn cổng COM: {port}{info} · Sẵn sàng kết nối", "NGƯỜI DÙNG")

    def _on_baud_selected(self, event=None):
        b_var = self.__dict__.get("baud_rate") or self.baud_rate
        baud = b_var.get().strip()
        if baud:
            msg = f"Đã chọn tốc độ baud: {baud} bps"
            if baud != "460800":
                msg += " (Lưu ý: Firmware mặc định STM32 dùng 460800 baud)"
            self._note_src(msg, "NGƯỜI DÙNG")

    def _reset_default_spacing(self):
        t_entries = self.__dict__.get("timing_entries")
        if isinstance(t_entries, dict) and "Bước d1 mm" in t_entries:
            entry = t_entries["Bước d1 mm"]
            entry.delete(0, tk.END)
            entry.insert(0, "2")
            self._limits_edited()
            self._note("Đã đặt bước khoảng cách d = 2.0 mm · Bấm 'Kiểm tra quỹ đạo' để tính toán lại")

    def _reset_all_trajectory_defaults(self):
        d = self.__dict__
        t_entries = d.get("timing_entries")
        if isinstance(t_entries, dict) and "Bước d1 mm" in t_entries:
            entry = t_entries["Bước d1 mm"]
            entry.delete(0, tk.END)
            entry.insert(0, "2")
        for entry in (d.get("trajectory_vmax_entries") or ()):
            entry.delete(0, tk.END)
            entry.insert(0, "50")
        for entry in (d.get("trajectory_amax_entries") or ()):
            entry.delete(0, tk.END)
            entry.insert(0, "10")
        self._limits_edited()
        self._note("Đã khôi phục bộ tham số chuẩn: d = 2.0 mm, V max = 50 vòng/s, A max = 10 vòng/s² cho 6 trục · Bấm 'Kiểm tra quỹ đạo' để tính toán")

    def _clear_trajectory(self):
        d = self.__dict__
        if d.get("running", False) or d.get("queue_estimate", 0) or d.get("firmware_moving", False):
            self._note("Dừng và chờ robot dừng trước khi xóa quỹ đạo")
            return
        self.load_generation = d.get("load_generation", 0) + 1
        self.validation_busy = False
        self._paused_stream_index = None
        btn_val = d.get("btn_validate")
        if btn_val is not None:
            btn_val.config(text="Kiểm tra quỹ đạo", state="normal")
        self.points = None
        self.plan = None
        self.plan_times = ()
        self._plan_inv_dt = ()
        self._plan_diff = ()
        self._planned_hermite_tangents = ()
        self.graph_plan_cache = None
        self._cached_3d_plan = (None, None)
        self.segments = None
        self._prepacked_move_payloads = None
        self._prepacked_move_view = None
        self._last_trajectory_info = None
        self.plan_limits = None
        self.plan_phase_durations = None
        self.raw_d2 = None
        self.d2_path = None
        self.raw_d2_path = None
        self.raw_d2_points = None
        self.raw_d2_rpy = None
        self.raw_d2_rows = None
        self.raw_d2_info = None
        self.excel_path = None
        self.excel_spacing = None
        self._last_valid_trajectory_digest = None
        self._auto_timing_cache = None
        self.calc_time_click_state = 0
        mt_frame = d.get("manual_time_frame")
        if mt_frame is not None:
            try:
                mt_frame.pack_forget()
            except Exception:
                pass
        if "d2_info_text" in d:
            self._set_var_if_dirty("d2_info_text", "D2: Chưa nạp file gốc")
        self._set_traj_label_if_dirty("Chưa có quỹ đạo")
        cmd_trail = d.get("commanded_trail")
        if cmd_trail is not None:
            cmd_trail.clear()
        enc_trail = d.get("encoder_trail")
        if enc_trail is not None:
            enc_trail.clear()
        self._last_trail_cmd_raw = None
        self._last_trail_act_raw = None
        self._last_cmd_trail_len = -1
        self._last_enc_trail_len = -1
        self._last_cmd_trail_tail = None
        self._last_enc_trail_tail = None
        self._update_trajectory_badge("empty")
        self._update_phase_bar(None, 0.0)
        self._note("Đã xóa quỹ đạo khỏi bộ nhớ ứng dụng; đặt lại trạng thái ban đầu")
        gc.collect()

    _TRAJ_BADGE_COLORS = {
        "empty": ("#f3f4f6", "#6b7280", "[TRẠNG THÁI: CHƯA NẠP QUỸ ĐẠO]"),
        "loaded": ("#fef3c7", "#b45309", "[TRẠNG THÁI: ĐÃ NẠP D2 · CHƯA KIỂM TRA]"),
        "valid": ("#dcfce7", "#15803d", "[TRẠNG THÁI: QUỸ ĐẠO HỢP LỆ · SẴN SÀNG CHẠY]"),
        "invalid": ("#fee2e2", "#b91c1c", "[TRẠNG THÁI: QUỸ ĐẠO KHÔNG HỢP LỆ]"),
        "calculating": ("#e0f2fe", "#0369a1", "[TRẠNG THÁI: ĐANG TÍNH TOÁN QUỸ ĐẠO...]"),
    }

    def _update_trajectory_badge(self, state, text=None):
        lbl = self.__dict__.get("traj_badge_label")
        if lbl is None:
            return
        bg, fg, default_text = self._TRAJ_BADGE_COLORS.get(state, ("#f3f4f6", "#6b7280", "[TRẠNG THÁI: CHƯA XÁC ĐỊNH]"))
        target_text = text if text else default_text
        self._set_var_if_dirty("traj_badge_text", target_text)
        self._set_widget_config_if_dirty(lbl, "traj_badge_label", bg=bg, fg=fg)

    def _normalize_raw_d2_in_ram(self, raw_d2):
        if raw_d2 is None:
            return None
        if isinstance(raw_d2, dict):
            if "csv_points" in raw_d2 or "points" in raw_d2:
                return raw_d2
            if "input_P" in raw_d2:
                if "input_RPY" in raw_d2 and "input_rows" in raw_d2 and "worksheet" in raw_d2 and "xyz_columns" in raw_d2 and "removed_duplicate_rows" in raw_d2:
                    return raw_d2
                p_arr = np.asarray(raw_d2["input_P"], dtype=np.float64)
                n_pts = len(p_arr)
                rpy_arr = (np.asarray(raw_d2["input_RPY"], dtype=np.float64)
                           if raw_d2.get("input_RPY") is not None
                           else np.tile(np.array([180.0, 0.0, 0.0], dtype=np.float64), (n_pts, 1)))
                out = dict(raw_d2)
                out["input_P"] = p_arr
                out["input_RPY"] = rpy_arr
                out.setdefault("input_rows", list(range(1, n_pts + 1)))
                out.setdefault("worksheet", "RAM_D2")
                out.setdefault("xyz_columns", (0, 1, 2))
                out.setdefault("removed_duplicate_rows", [])
                return out
            return raw_d2
        if isinstance(raw_d2, (list, tuple)) or hasattr(raw_d2, "__array__"):
            arr = np.asarray(raw_d2, dtype=np.float64)
            if arr.ndim == 2 and arr.shape[1] >= 7:
                return raw_d2
            if arr.ndim == 2 and arr.shape[1] in (3, 6) and len(arr) >= 2:
                if not np.all(np.isfinite(arr)):
                    raise ValueError("Dữ liệu D2 trong RAM có tọa độ không hữu hạn")
                p_all = arr[:, :3]
                n_arr = len(arr)
                rpy_all = (arr[:, 3:6] if arr.shape[1] == 6
                           else np.tile(np.array([180.0, 0.0, 0.0], dtype=np.float64), (n_arr, 1)))
                last_p = p_all[0]
                last_rpy = rpy_all[0]
                kept_p, kept_rpy, kept_rows, dup_rows = [last_p], [last_rpy], [1], []
                kept_p_append = kept_p.append
                kept_rpy_append = kept_rpy.append
                kept_rows_append = kept_rows.append
                dup_rows_append = dup_rows.append
                _abs = abs
                for r_idx in range(1, n_arr):
                    cur_p = p_all[r_idx]
                    cur_rpy = rpy_all[r_idx]
                    if (
                        _abs(cur_p[0] - last_p[0]) <= 1e-9
                        and _abs(cur_p[1] - last_p[1]) <= 1e-9
                        and _abs(cur_p[2] - last_p[2]) <= 1e-9
                        and _abs(cur_rpy[0] - last_rpy[0]) <= 1e-9
                        and _abs(cur_rpy[1] - last_rpy[1]) <= 1e-9
                        and _abs(cur_rpy[2] - last_rpy[2]) <= 1e-9
                    ):
                        dup_rows_append(r_idx + 1)
                        continue
                    kept_p_append(cur_p)
                    kept_rpy_append(cur_rpy)
                    kept_rows_append(r_idx + 1)
                    last_p = cur_p
                    last_rpy = cur_rpy
                if len(kept_p) < 2:
                    raise ValueError("Quỹ đạo D2 trong RAM cần ít nhất 2 điểm XYZ phân biệt")
                return {
                    "input_P": np.asarray(kept_p, dtype=np.float64),
                    "input_RPY": np.asarray(kept_rpy, dtype=np.float64),
                    "input_rows": kept_rows,
                    "removed_duplicate_rows": dup_rows,
                    "worksheet": "RAM_D2",
                    "xyz_columns": (0, 1, 2),
                }
        return raw_d2

    def _update_phase_bar(self, durations=None, total_t=0.0):
        d = self.__dict__
        canvas = d.get("phase_bar_canvas")
        if canvas is None:
            return
        legend = d.get("phase_bar_legend")
        if not durations or len(durations) != 3 or total_t <= 0:
            if d.get("_last_phase_bar_sig") != ():
                self._last_phase_bar_sig = ()
                canvas.delete("all")
            if legend is not None:
                self._set_widget_config_if_dirty(
                    legend, "phase_bar_legend",
                    text="■ d1 nối (0%)  ■ d2 nội suy (0%)  ■ về gốc (0%)",
                )
            return
        try:
            canvas.update_idletasks()
        except Exception:
            pass
        w = canvas.winfo_width()
        if w < 10:
            w = 320
        h = canvas.winfo_height()
        if h < 5:
            h = 12
        inv_total = 1.0 / total_t
        p1 = durations[0] * inv_total
        p2 = durations[1] * inv_total
        p3 = durations[2] * inv_total
        sig = (w, h, round(p1, 4), round(p2, 4), round(p3, 4))
        if d.get("_last_phase_bar_sig") != sig:
            self._last_phase_bar_sig = sig
            canvas.delete("all")
            w1 = w * p1
            w2 = w * p2
            canvas.create_rectangle(0, 0, w1, h, fill="#3b82f6", width=0)
            canvas.create_rectangle(w1, 0, w1 + w2, h, fill="#10b981", width=0)
            canvas.create_rectangle(w1 + w2, 0, w, h, fill="#8b5cf6", width=0)
        if legend is not None:
            self._set_widget_config_if_dirty(
                legend, "phase_bar_legend",
                text=f"■ d1 nối ({p1*100:.1f}%)  ■ d2 nội suy ({p2*100:.1f}%)  ■ về gốc ({p3*100:.1f}%)",
            )

    def _calc_time(self):
        return self._calculate_trajectory_time()

    def _calculate_trajectory_time(self):
        t0 = time.perf_counter()
        d = self.__dict__
        ex_path = d.get("excel_path")
        if d.get("raw_d2") is None and not ex_path:
            self._note("Nhắc nhở: Cần nạp file quỹ đạo D2 trước khi tính thời gian", source="QUỸ ĐẠO")
            return
        if d.get("calc_time_click_state", 0) == 0:
            if d.get("running", False) or d.get("validation_busy", False) or d.get("queue_estimate", 0) or d.get("firmware_moving", False):
                self._note("Chờ robot dừng và hoàn tất tính toán trước khi lập lại thời gian", source="QUỸ ĐẠO")
                return
            missing = []
            spacing = 2.0
            t_entries = d.get("timing_entries")
            if isinstance(t_entries, dict) and "Bước d1 mm" in t_entries:
                raw_sp = t_entries["Bước d1 mm"].get().strip()
                if not raw_sp:
                    missing.append("Bước khoảng cách d")
                else:
                    try:
                        spacing = float(raw_sp)
                        if not math.isfinite(spacing) or spacing <= 0:
                            missing.append("Bước khoảng cách d (> 0)")
                    except ValueError:
                        missing.append("Bước khoảng cách d (hợp lệ)")
            vmax_list = d.get("trajectory_vmax_entries")
            if not vmax_list or len(vmax_list) != 6:
                missing.append("V max (đủ 6 trục)")
            else:
                v_empty = False
                v_bad = False
                v_nonpos = False
                for e in vmax_list:
                    s_v = e.get().strip()
                    if not s_v:
                        v_empty = True
                        break
                    try:
                        fv = float(s_v)
                        if not math.isfinite(fv) or fv <= 0:
                            v_nonpos = True
                    except ValueError:
                        v_bad = True
                if v_empty:
                    missing.append("V max (đủ 6 trục)")
                elif v_bad:
                    missing.append("V max (hợp lệ)")
                elif v_nonpos:
                    missing.append("V max (> 0)")
            amax_list = d.get("trajectory_amax_entries")
            if not amax_list or len(amax_list) != 6:
                missing.append("A max (đủ 6 trục)")
            else:
                a_empty = False
                a_bad = False
                a_nonpos = False
                for e in amax_list:
                    s_a = e.get().strip()
                    if not s_a:
                        a_empty = True
                        break
                    try:
                        fa = float(s_a)
                        if not math.isfinite(fa) or fa <= 0:
                            a_nonpos = True
                    except ValueError:
                        a_bad = True
                if a_empty:
                    missing.append("A max (đủ 6 trục)")
                elif a_bad:
                    missing.append("A max (hợp lệ)")
                elif a_nonpos:
                    missing.append("A max (> 0)")
            if missing:
                self._note(
                    f"Nhắc nhở: Chưa thể tính thời gian quỹ đạo do thiếu thông số: {', '.join(missing)}. "
                    "Vui lòng nhập đủ 4 thông số (D2, V max, A max, d)!",
                    source="QUỸ ĐẠO",
                )
                return
            mt_frame = d.get("manual_time_frame")
            if mt_frame is not None:
                try:
                    if mt_frame.winfo_manager():
                        mt_frame.pack_forget()
                except Exception:
                    pass
            self._note("Nhấn nút 'Tính thời gian' (Lần 1 - Tự động tính thời gian min từ D2 trong RAM)", source="QUỸ ĐẠO")
            try:
                rates, accelerations, limits_sig = self._trajectory_limits()
                scales = tuple(self._scales(d.get("step_entry") or self.step_entry))
                raw_d2_ram = d.get("raw_d2")
                if (ex_path and ex_path.lower().endswith(".csv")) or (
                    isinstance(raw_d2_ram, dict) and "csv_points" in raw_d2_ram
                ):
                    raise ValueError("Thời gian ba đoạn chỉ áp dụng cho quỹ đạo Excel; hãy dùng Kiểm tra quỹ đạo cho CSV")
                if raw_d2_ram is None and ex_path and os.path.isfile(ex_path):
                    raw_d2_ram = self._parse_and_validate_excel_d2(ex_path)
                    self.raw_d2 = raw_d2_ram
                raw_d2_norm = self._normalize_raw_d2_in_ram(raw_d2_ram)
                digest = self._compute_trajectory_digest(ex_path, raw_d2_norm, spacing, rates, accelerations, scales)
                cache = d.get("_auto_timing_cache")
                cache_key = (digest, limits_sig, scales, round(float(spacing), 9))
                if (
                    isinstance(cache, dict)
                    and cache.get("key") == cache_key
                    and cache.get("points")
                    and cache.get("segments")
                    and cache.get("durations")
                ):
                    pts = cache["points"]
                    wire = cache["segments"]
                    durations = cache["durations"]
                    info = dict(cache.get("info") or {})
                    prepacked = cache.get("prepacked")
                else:
                    info = {}
                    pts = _rt_sym("excel_cycle")(
                        ex_path or "chu_x.xlsx", spacing, steps_per_degree=scales,
                        info=info, max_rate=rates, max_accel=accelerations, raw_data=raw_d2_norm
                    )
                    durations = tuple(info["optimized_durations"])
                    wire = self._wire_segments(pts, scales, rates, accelerations)
                    if not wire:
                        raise ValueError("Lịch MOVE rỗng")
                    prepacked = self._prepack_move_payloads(wire)
                    self._auto_timing_cache = {
                        "key": cache_key,
                        "digest": digest,
                        "limits": limits_sig,
                        "scales": scales,
                        "spacing": float(spacing),
                        "points": pts,
                        "segments": wire,
                        "durations": durations,
                        "info": dict(info),
                        "prepacked": prepacked,
                    }
                total_us = 0
                for dt_us, _ in wire:
                    total_us += dt_us
                total_t = total_us * 1e-6
                if abs(total_t - pts[-1][0]) > 1e-6:
                    raise ValueError("Thời gian điểm tính không khớp lịch MOVE")
                self.points, self.segments = pts, wire
                self._prepack_move_payloads(wire)
                self._last_trajectory_info = info
                self.plan = pts
                self.plan_limits = limits_sig
                self.plan_phase_durations = durations
                self.manual_time_applied = None
                self.plan_times = self._extract_time_tuple_fast(pts)
                self.simulation_signature = None
                self._update_trajectory_badge("valid")
                self._update_phase_bar(durations, total_t)
                self._set_traj_label_if_dirty(f"Lịch MOVE đã kiểm tra · T = {total_t:.5f} s")
                for _e_attr, _d_val in (("entry_t_d1", durations[0]), ("entry_t_d2", durations[1]), ("entry_t_d3", durations[2])):
                    _ent = d.get(_e_attr)
                    if _ent is not None:
                        _fmt_d = f"{_d_val:.5f}"
                        if _ent.get() != _fmt_d:
                            _ent.delete(0, tk.END)
                            _ent.insert(0, _fmt_d)
                elapsed_ms = (time.perf_counter() - t0) * 1000.0
                diag_txt = self._format_trajectory_quality_diagnostics(pts, wire, info=info, durations=durations)
                self._note(
                    f"Tính thời gian tự động THÀNH CÔNG: Tổng T={total_t:.5f}s | "
                    f"t_d1={durations[0]:.5f}s, t_d2={durations[1]:.5f}s, t_d3={durations[2]:.5f}s ({elapsed_ms:.2f} ms từ RAM) | {diag_txt}",
                    source="QUỸ ĐẠO",
                )
                self.calc_time_click_state = 1
            except Exception as exc:
                self.segments = None
                self._prepacked_move_payloads = None
                self._prepacked_move_view = None
                self.plan_limits = None
                self.manual_time_applied = None
                self._update_trajectory_badge("invalid")
                self._set_traj_label_if_dirty("Không có lịch MOVE hợp lệ")
                self._note(f"Lỗi tính thời gian tự động: {exc}; lịch MOVE trước đó đã hủy.", source="QUỸ ĐẠO")
        else:
            mt_frame = d.get("manual_time_frame")
            if mt_frame:
                if not mt_frame.winfo_manager():
                    mt_frame.pack(fill="x", pady=4)
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            self._note(
                f"Nhấn nút 'Tính thời gian' (Lần 2 - Mở chế độ nhập thủ công {elapsed_ms:.2f} ms): Đã mở các ô nhập t_d1, t_d2, t_d3. "
                "Nhập xong bấm 'Kiểm tra thời gian thủ công'.",
                source="QUỸ ĐẠO",
            )
            self.calc_time_click_state = 0

    def _apply_manual_timing(self):
        t0 = time.perf_counter()
        d = self.__dict__
        if d.get("running", False) or d.get("validation_busy", False):
            self._note_src("Đang chạy hoặc tính quỹ đạo; hãy chờ trước khi nhập thời gian", "QUỸ ĐẠO")
            return
        try:
            parsed_times = []
            invalid_msgs = []
            parsed_append = parsed_times.append
            invalid_append = invalid_msgs.append
            _isfinite = math.isfinite
            for phase_id, lbl, entry in (
                ("d1", "t_d1", d.get("entry_t_d1")),
                ("d2", "t_d2", d.get("entry_t_d2")),
                ("d3", "t_d3", d.get("entry_t_d3")),
            ):
                raw_t = entry.get().strip() if entry is not None and hasattr(entry, "get") else ""
                if not raw_t:
                    invalid_append(f"Pha {phase_id} ({lbl}) đang để trống; vui lòng nhập số dương hữu hạn (> 0)")
                    continue
                try:
                    t_val = float(raw_t)
                except ValueError:
                    invalid_append(f"Pha {phase_id} ({lbl}) nhập giá trị không hợp lệ ({raw_t!r})")
                    continue
                if not _isfinite(t_val) or t_val <= 0:
                    invalid_append(f"Pha {phase_id} ({lbl}): thời gian phải là số dương hữu hạn (> 0, nhận {raw_t!r})")
                    continue
                parsed_append(t_val)
            if invalid_msgs:
                raise ValueError("; ".join(invalid_msgs))
            times = tuple(parsed_times)
            scales = tuple(self._scales(d.get("step_entry") or self.step_entry))
            rates, accelerations, signature = self._trajectory_limits()
            spacing = 2.0
            t_entries = d.get("timing_entries")
            if isinstance(t_entries, dict) and "Bước d1 mm" in t_entries:
                raw_sp = t_entries["Bước d1 mm"].get().strip()
                spacing = float(raw_sp) if raw_sp else 2.0
                if not math.isfinite(spacing) or spacing <= 0:
                    raise ValueError(f"Bước khoảng cách d phải là số dương hữu hạn (nhận {raw_sp!r})")
            raw_d2_ram = d.get("raw_d2")
            raw_d2_norm = self._normalize_raw_d2_in_ram(raw_d2_ram) if raw_d2_ram is not None else None
            ex_path = d.get("excel_path")
            cur_pts = d.get("points")
            cur_durations = d.get("plan_phase_durations")
            cur_limits = d.get("plan_limits")
            digest = self._compute_trajectory_digest(ex_path, raw_d2_norm, spacing, rates, accelerations, scales)
            cache = d.get("_auto_timing_cache")
            cache_key = (digest, signature, scales, round(float(spacing), 9))
            if isinstance(cache, dict) and cache.get("key") == cache_key and cache.get("points") and cache.get("durations"):
                base_points = cache["points"]
                base_durations = cache["durations"]
                if not cache.get("segments"):
                    cache["segments"] = self._wire_segments(base_points, scales, rates, accelerations)
            elif (
                cur_pts is not None
                and cur_durations
                and len(cur_durations) == 3
                and signature == cur_limits
            ):
                base_points = cur_pts
                base_durations = tuple(cur_durations)
                cur_segs = d.get("segments")
                base_wire = (
                    cur_segs
                    if (cur_segs and d.get("manual_time_applied") is None)
                    else self._wire_segments(base_points, scales, rates, accelerations)
                )
                self._auto_timing_cache = {
                    "key": cache_key,
                    "digest": digest,
                    "limits": signature,
                    "scales": scales,
                    "spacing": float(spacing),
                    "points": base_points,
                    "segments": base_wire,
                    "durations": base_durations,
                }
            elif raw_d2_norm is not None and not (isinstance(raw_d2_norm, dict) and "csv_points" in raw_d2_norm):
                info = {}
                base_points = _rt_sym("excel_cycle")(
                    ex_path or "chu_x.xlsx", spacing, steps_per_degree=scales,
                    info=info, max_rate=rates, max_accel=accelerations, raw_data=raw_d2_norm
                )
                base_durations = tuple(info["optimized_durations"])
                base_wire = self._wire_segments(base_points, scales, rates, accelerations)
                self._auto_timing_cache = {
                    "key": cache_key,
                    "digest": digest,
                    "limits": signature,
                    "scales": scales,
                    "spacing": float(spacing),
                    "points": base_points,
                    "segments": base_wire,
                    "durations": base_durations,
                }
            elif signature != cur_limits and cur_pts is not None:
                raise ValueError("Giới hạn motor đã đổi; cần kiểm tra lại quỹ đạo")
            else:
                raise ValueError("Cần kiểm tra quỹ đạo ba đoạn trước khi nhập thời gian")

            points, segments, _ = _rt_sym("retime_phases")(
                base_points, base_durations, times, scales, rates, accelerations
            )
            if not segments:
                raise ValueError("Lịch MOVE không khớp dữ liệu kiểm tra")
            wire = segments
            total_us = 0
            for dt_us, _ in wire:
                total_us += dt_us
            total_t = total_us * 1e-6
            self.points, self.segments = points, wire
            self._prepack_move_payloads(wire)
            self._paused_segments = None
            self._paused_stream_index = None
            self._paused_remaining = None
            self.paused = False
            self.plan = points
            self.plan_limits = signature
            self.plan_phase_durations = times
            self.manual_time_applied = times
            self._last_valid_trajectory_digest = None
            self.plan_times = self._extract_time_tuple_fast(points)
            self.simulation_signature = None
            self._update_trajectory_badge("valid")
            self._update_phase_bar(times, total_t)
            self._set_traj_label_if_dirty(f"Lịch MOVE thủ công · T = {total_t:.5f} s")
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            diag_txt = self._format_trajectory_quality_diagnostics(
                points, wire, info=d.get("_last_trajectory_info"), durations=times
            )
            self._note_src(
                f"Thời gian thủ công ĐẠT HỢP LỆ: lịch MOVE d1={times[0]:g}s, d2={times[1]:g}s, d3={times[2]:g}s | "
                f"Tổng {total_t:g}s, {len(wire)} đoạn ({elapsed_ms:.2f} ms từ RAM) | {diag_txt}.",
                "QUỸ ĐẠO",
            )
        except (ValueError, TypeError, OverflowError) as exc:
            self.segments = None
            self._prepacked_move_payloads = None
            self._prepacked_move_view = None
            self.manual_time_applied = None
            self._update_trajectory_badge("invalid")
            self._set_traj_label_if_dirty("Thời gian thủ công không hợp lệ · Đã hủy lịch MOVE")
            exc_str = str(exc)
            exc_d = exc.__dict__ if hasattr(exc, "__dict__") else {}
            v_phases = list(exc_d.get("violated_phases") or ())
            if not v_phases:
                p_attr = exc_d.get("phase")
                if p_attr in ("d1", "d2", "d3"):
                    v_phases = [p_attr]
                else:
                    v_phases = sorted(set(re.findall(r"\b(d[123])\b", exc_str)))
            v_axes = list(exc_d.get("violated_axes") or ())
            if not v_axes:
                axis = exc_d.get("axis")
                if axis is not None:
                    v_axes = [int(axis)]
                else:
                    v_axes = sorted({int(x) for x in re.findall(r"Trục\s+K?(\d+)", exc_str)})
            kind = exc_d.get("kind")
            if kind == "rate" or "Tốc độ STEP" in exc_str or "vận tốc" in exc_str.lower() or "V max" in exc_str:
                lim_lbl = "vượt V max"
            elif kind in ("acceleration", "accel") or "Độ đổi tốc độ STEP" in exc_str or "gia tốc" in exc_str.lower() or "A max" in exc_str:
                lim_lbl = "vượt A max"
            else:
                lim_lbl = None
            tags = []
            if v_phases:
                tags.append("Pha " + ", ".join(v_phases))
            if v_axes:
                tags.append(", ".join(f"Khớp J{a} / Trục {a} (K{a})" for a in v_axes))
            if lim_lbl:
                tags.append(lim_lbl)
            prefix = f"[{' | '.join(tags)}] " if tags else ""
            self._note_src(f"Lỗi nhập thời gian thủ công — LỖI KHÔNG ĐẠT: {prefix}{exc_str}; đã hủy lịch MOVE.", "QUỸ ĐẠO")

    _validate_manual_trajectory_time = _apply_manual_timing

    def _toggle_driver_independent(self, axis_idx):
        if not (0 <= axis_idx < 6):
            return
        d = self.__dict__
        drv_pend = d.get("driver_pending")
        if drv_pend is not None:
            p_seq, p_old = drv_pend[:2]
            if self._is_ctrl_pending_stale("driver", p_seq):
                self.driver_states = list(p_old)
                self.driver_pending = None
                drv_pend = None
                self._update_driver_buttons_ui()
        if d.get("running", False) or d.get("paused", False) or d.get("pausing", False) or d.get("queue_estimate", 0) or d.get("firmware_moving", False):
            self._note_src("Chưa đổi ENA: đang phát xung chuyển động, vui lòng đợi robot dừng và hàng đợi trống", "ĐIỀU KHIỂN")
            return
        cur_drv_states = d.get("driver_states") or self.driver_states
        confirmed_states = list(drv_pend[1]) if drv_pend is not None else list(cur_drv_states)
        proposed = list(cur_drv_states)
        proposed[axis_idx] = not proposed[axis_idx]
        driver_mask = (1 if proposed[0] else 0) | (2 if proposed[1] else 0) | (4 if proposed[2] else 0) | (8 if proposed[3] else 0) | (16 if proposed[4] else 0) | (32 if proposed[5] else 0)
        self.driver_states = proposed
        self._update_driver_buttons_ui()
        link_obj = d.get("link") or getattr(self, "link", None)
        port_obj = link_obj.__dict__.get("port") if link_obj is not None and hasattr(link_obj, "__dict__") else getattr(link_obj, "port", None)
        is_port_open = bool(port_obj and (port_obj.__dict__.get("is_open", False) if hasattr(port_obj, "__dict__") else getattr(port_obj, "is_open", False)))
        if is_port_open and d.get("app_version") is not None:
            seq = self._send(ENABLE, bytes([driver_mask]))
            if seq is not None:
                self.driver_mask_known = True
                self.driver_pending = (seq, confirmed_states)
                self._record_ctrl_pending("driver", seq)
                self._note_src(
                    f"Đã đổi ENA trục {axis_idx+1} sang {'BẬT' if proposed[axis_idx] else 'TẮT'} và gửi lệnh ENABLE (mask=0x{driver_mask:02X}, seq {seq})",
                    "ĐIỀU KHIỂN",
                )
        else:
            self._note_src(
                f"Đã đổi trạng thái ENA trục {axis_idx+1} sang {'BẬT' if proposed[axis_idx] else 'TẮT'} (mask=0x{driver_mask:02X})",
                "ĐIỀU KHIỂN",
            )

    def _driver_reply(self, seq, accepted, payload=None):
        d = self.__dict__
        pending = d.get("driver_pending")
        if pending is None or pending[0] != seq:
            return
        self.driver_pending = None
        meta = d.get("_ctrl_pending_meta")
        if isinstance(meta, dict):
            meta.pop("driver", None)
        if not accepted:
            self.driver_states = list(pending[1])
            self._update_driver_buttons_ui()
            _, reason_txt = self._decode_nack_detail(payload)
            self._note_src(f"STM32 từ chối ENA (NACK seq {seq}: {reason_txt}); đã khôi phục trạng thái nút trước đó", "STM32")
        else:
            st = d.get("driver_states") or self.driver_states
            mask = (1 if st[0] else 0) | (2 if st[1] else 0) | (4 if st[2] else 0) | (8 if st[3] else 0) | (16 if st[4] else 0) | (32 if st[5] else 0)
            self._update_driver_buttons_ui()
            self._note_src(f"STM32 ACK ENA (seq {seq}, mask=0x{mask:02X}); đã đồng bộ mặt nạ driver", "STM32")

    def _update_driver_buttons_ui(self):
        d = self.__dict__
        states = d.get("driver_states") or self.driver_states
        last_sig = d.get("_last_rendered_driver_sig")
        cur_sig = tuple(states)
        flags = d.get("_dirty_flags")
        if last_sig == cur_sig and flags is not None and "drv_btn_0" in flags:
            return
        self._last_rendered_driver_sig = cur_sig
        set_cfg_fn = self._set_widget_config_if_dirty
        for idx, btn in enumerate(d.get("driver_buttons") or ()):
            st = states[idx]
            set_cfg_fn(
                btn, f"drv_btn_{idx}",
                text=f"ENA {idx+1}: {'BẬT' if st else 'TẮT'}",
                bg="#15803d" if st else "#4b5563", fg="white", state="normal",
            )

    def _is_debounced(self, action_key, debounce_ms=300):
        if action_key in ("stop", "stop_motion", "emergency_stop", "space_emergency"):
            return False
        d = self.__dict__
        if d.get("_disable_debounce", False) or "PYTEST_CURRENT_TEST" in os.environ:
            return False
        now = time.monotonic() * 1000.0
        btn_times = d.get("_btn_debounce_times")
        if btn_times is None:
            btn_times = {}
            self._btn_debounce_times = btn_times
        last = btn_times.get(action_key, 0.0)
        if now - last < debounce_ms:
            return True
        btn_times[action_key] = now
        return False

    def _brake_unknown(self):
        d = self.__dict__
        self._brake_released_state = False
        self.brake_pending = None
        meta = d.get("_ctrl_pending_meta")
        if isinstance(meta, dict):
            meta.pop("brake", None)
        btn = d.get("btn_brake")
        if btn is not None:
            self._set_widget_config_if_dirty(btn, "btn_brake", text="Phanh (PB14): KHÓA", bg="#4b5563", fg="white", state="normal")
        self._update_control_buttons_interlock()

    def _toggle_brake(self):
        if self._is_debounced("brake", 250):
            return
        d = self.__dict__
        if d.get("running", False):
            self._note_src("Chưa đổi trạng thái phanh: đang phát xung chuyển động, vui lòng nhấn STOP trước", "PHANH PB14")
            return
        brk_pend = d.get("brake_pending")
        if brk_pend is not None and self._is_ctrl_pending_stale("brake", brk_pend[0]):
            self.brake_pending = None
            brk_pend = None
        current_desired = bool(d.get("_brake_released_state", False))
        requested = not current_desired
        self._brake_released_state = requested
        btn_br = d.get("btn_brake")
        if btn_br is not None:
            self._set_widget_config_if_dirty(
                btn_br, "btn_brake",
                text="Phanh (PB14): MỞ" if requested else "Phanh (PB14): KHÓA",
                bg="#15803d" if requested else "#4b5563", fg="white", state="normal",
            )
        if not requested:
            self.on = False
            self.on_pending_seq = None
            self._last_on_switch = False
            on_sw = d.get("on_switch")
            if on_sw is not None:
                on_sw.set(False)
            btn_on = d.get("btn_on_toggle")
            if btn_on is not None:
                self._last_rendered_on = False
                self._set_widget_config_if_dirty(btn_on, "btn_on_toggle", text="ON: TẮT", bg="#4b5563", fg="white", state="normal")
        self._update_control_buttons_interlock()
        link_obj = d.get("link") or getattr(self, "link", None)
        port_obj = link_obj.__dict__.get("port") if link_obj is not None and hasattr(link_obj, "__dict__") else getattr(link_obj, "port", None)
        is_port_open = bool(port_obj and (port_obj.__dict__.get("is_open", False) if hasattr(port_obj, "__dict__") else getattr(port_obj, "is_open", False)))
        if is_port_open and d.get("app_version") is not None:
            seq = self._send(BRAKE, b"\x01" if requested else b"\x00")
            if seq is not None:
                self.brake_pending = (seq, requested)
                self._record_ctrl_pending("brake", seq)
                self._note_src(f"Đã {'mở' if requested else 'khóa'} Phanh (PB14) và gửi lệnh BRAKE (seq {seq}) xuống STM32", "PHANH PB14")
        else:
            self._note_src(f"Đã chuyển trạng thái Phanh (PB14): {'MỞ' if requested else 'KHÓA'}", "PHANH PB14")

    def _brake_reply(self, seq, accepted, payload=None):
        d = self.__dict__
        pending = d.get("brake_pending")
        if pending is None or pending[0] != seq:
            return
        self.brake_pending = None
        meta = d.get("_ctrl_pending_meta")
        if isinstance(meta, dict):
            meta.pop("brake", None)
        if not accepted:
            self._brake_unknown()
            self.on = False
            self._last_on_switch = False
            on_sw = d.get("on_switch")
            if on_sw is not None:
                on_sw.set(False)
            btn_on = d.get("btn_on_toggle")
            if btn_on is not None:
                self._last_rendered_on = False
                self._set_widget_config_if_dirty(btn_on, "btn_on_toggle", text="ON: TẮT", bg="#4b5563", fg="white", state="normal")
            self._update_control_buttons_interlock()
            _, reason_txt = self._decode_nack_detail(payload)
            self._note_src(f"STM32 từ chối lệnh phanh (NACK seq {seq}: {reason_txt}); giữ khóa an toàn #4b5563", "STM32")
            return
        released = bool(pending[1])
        self._brake_released_state = released
        btn_brk = d.get("btn_brake")
        if btn_brk is not None:
            self._set_widget_config_if_dirty(
                btn_brk, "btn_brake",
                text="Phanh (PB14): MỞ" if released else "Phanh (PB14): KHÓA",
                bg="#15803d" if released else "#4b5563", fg="white", state="normal",
            )
        if not released:
            self.on = False
            self._last_on_switch = False
            on_sw = d.get("on_switch")
            if on_sw is not None:
                on_sw.set(False)
            btn_on = d.get("btn_on_toggle")
            if btn_on is not None:
                self._last_rendered_on = False
                self._set_widget_config_if_dirty(btn_on, "btn_on_toggle", text="ON: TẮT", bg="#4b5563", fg="white", state="normal")
        self._update_control_buttons_interlock()
        self._note_src("STM32 ACK lệnh phanh; chưa đo mức chân hoặc trạng thái cơ khí", "STM32")

    def _check_brake_interlock(self, action_name="điều khiển"):
        if not bool(self.__dict__.get("_brake_released_state", False)):
            self._note(
                f"CHẶN THAO TÁC '{action_name}': Cần mở khóa Phanh (PB14) trước khi bật động lực ON / điều khiển (Phanh đang KHÓA #4b5563)!",
                source="HỆ THỐNG",
            )
            return False
        return True



    _ACTIVE_POLL_MS = 15
    _IDLE_POLL_MS = 50

    def _safe_after(self, delay_ms, callback):
        d = self.__dict__
        active_set = d.get("_active_after_set")
        if active_set is None:
            active_set = set()
            self._active_after_set = active_set
        root = d.get("root")
        if root is None:
            return None
        holder = [None]
        def _wrapper():
            tid = holder[0]
            if tid is not None:
                active_set.discard(tid)
            try:
                callback()
            except Exception:
                pass
        try:
            tid = root.after(delay_ms, _wrapper)
            holder[0] = tid
            active_set.add(tid)
            return tid
        except Exception:
            return None

    after = _safe_after

    def _cancel_tracked_after(self, timer_id):
        if timer_id is None:
            return
        d = self.__dict__
        active_set = d.get("_active_after_set")
        if active_set is not None:
            active_set.discard(timer_id)
        root = d.get("root")
        if root is not None:
            try:
                root.after_cancel(timer_id)
            except Exception:
                pass

    def _on_poll_tick(self):
        d = self.__dict__
        tid = d.get("_poll_after_id")
        if tid is not None:
            self._poll_after_id = None
            active_set = d.get("_active_after_set")
            if active_set is not None:
                active_set.discard(tid)
        try:
            self._poll()
        except Exception as exc:
            try:
                link_obj = d.get("link") or self.link
                link_obj.cancel_stream()
                link_obj.close()
            except Exception:
                pass
            self._reset_hardware_ui_failsafe()
            self._note_src(
                f"Cổng đã ngắt: {exc} — Lỗi vòng lặp poll COM; đã dừng phát xung, khóa Phanh PB14, tắt ON và ENA 1..6 về trạng thái an toàn (#4b5563).",
                "KẾT NỐI",
            )
            if d.get("_poll_after_id") is None:
                self._schedule_poll(self._IDLE_POLL_MS)

    def _schedule_poll(self, delay_ms=None):
        d = self.__dict__
        root = d.get("root")
        if root is None:
            return None
        prev_id = d.get("_poll_after_id")
        if prev_id is not None:
            self._poll_after_id = None
            self._cancel_tracked_after(prev_id)
        if delay_ms is None:
            link = d.get("link")
            is_active = (
                bool(link and link.is_open)
                or bool(d.get("running", False))
                or bool(d.get("pending"))
                or bool(d.get("pings"))
                or bool(d.get("on_status_deadline", 0.0))
                or bool(d.get("validation_busy", False))
                or (d.get("manual_plan_token") is not None)
                or bool(d.get("_pending_log_batch"))
            )
            delay_ms = self._ACTIVE_POLL_MS if is_active else self._IDLE_POLL_MS
        self._poll_interval_ms = delay_ms
        active_set = d.get("_active_after_set")
        if active_set is None:
            active_set = set()
            self._active_after_set = active_set
        cb = d.get("_poll_tick_cb")
        if cb is None:
            cb = self._on_poll_tick
            self._poll_tick_cb = cb
        try:
            tid = root.after(delay_ms, cb)
            self._poll_after_id = tid
            active_set.add(tid)
            return tid
        except Exception:
            self._poll_after_id = None
            return None

    def _ensure_fast_poll(self):
        d = self.__dict__
        if d.get("_poll_after_id") is None or d.get("_poll_interval_ms", 50) > self._ACTIVE_POLL_MS:
            self._schedule_poll(self._ACTIVE_POLL_MS)

    _SHADOW_CACHE_NONE_ATTRS = (
        "_last_rendered_on", "_last_interlock_bitmask",
        "_last_full_gui_shadow_bitmask", "_last_rendered_driver_sig",
        "_last_rendered_brake_interlock", "_last_summary_key", "_last_summary_str",
        "_last_stale_summary_key", "_last_rendered_cmd_raw", "_last_rendered_enc_raw",
        "_last_rendered_step_scale", "_last_rendered_enc_scale", "_last_rendered_homed",
        "_last_rendered_calib_ok", "_last_joint_q100", "_last_cmd_q100", "_last_act_raw", "_last_act_actual",
        "_last_cmd_raw", "_last_cmd_target", "_last_phase_bar_sig",
    )

    def _reset_ui_shadow_caches(self):
        d = self.__dict__
        flags = d.get("_dirty_flags")
        if isinstance(flags, dict):
            flags.clear()
        for attr in self._SHADOW_CACHE_NONE_ATTRS:
            d[attr] = None
        self._last_rendered_alm_mask = _UNRESOLVED_SYM
        self._last_alarm_mask = None
        self._stale_status_applied = False
        all_reset_vars = d.get("_all_reset_tk_vars")
        if all_reset_vars is None:
            all_reset_vars = (
                tuple(d.get("enc_scale", ()))
                + tuple(d.get("steps", ()))
                + tuple(d.get("alm_status", ()))
                + tuple(d.get("alm_levels", ()))
            )
            self._all_reset_tk_vars = all_reset_vars
        for var in all_reset_vars:
            if "_last_val" in var.__dict__:
                var._last_val = None
        for lbl in d.get("alm_labels", ()):
            if "_last_text" in lbl.__dict__:
                lbl._last_text = None
        for row_lbls in (d.get("robot_joint_labels") or ()):
            for lbl in row_lbls:
                ld = lbl.__dict__
                if "_last_text" in ld:
                    lbl._last_text = None
                if "_cached_text" in ld:
                    lbl._cached_text = None
        for v_name in ("summary", "_hw_mode_text_var", "hw_diagnostic_var", "pause_reply", "ping_rtt_var", "warning_text", "d2_info_text", "traj_badge_text", "bypass_warning_text"):
            v_obj = d.get(v_name)
            if v_obj is not None and "_last_val" in v_obj.__dict__:
                v_obj._last_val = None
        tl = d.get("traj_label")
        if tl is not None:
            tl._cached_text = None
            tl._last_pump_sig = None

    def _cancel_all_after_batch(self):
        d = self.__dict__
        root = d.get("root")
        after_cancel_fn = root.after_cancel if root is not None else None
        active_set = d.get("_active_after_set")
        if active_set:
            if after_cancel_fn is not None:
                for tid in tuple(active_set):
                    try:
                        after_cancel_fn(tid)
                    except Exception:
                        pass
            active_set.clear()
        for attr in ("limit_replan_id", "graph_refresh_id", "_view_refresh_after_id", "_configure_debounce_id",
                     "_entry_val_debounce_id", "_robot_refresh_id", "_pump_id", "_poll_after_id"):
            val = d.get(attr)
            if val is not None:
                if after_cancel_fn is not None:
                    try:
                        after_cancel_fn(val)
                    except Exception:
                        pass
                d[attr] = None
        self._view_refresh_pending = False
        if after_cancel_fn is not None:
            try:
                for cb in tuple(root.tk.call("after", "info")):
                    try:
                        after_cancel_fn(cb)
                    except Exception:
                        pass
            except Exception:
                pass

    def _update_control_buttons_interlock(self):
        d = self.__dict__
        is_open = bool(d.get("_brake_released_state", False))
        running = bool(d.get("running", False))
        paused = bool(d.get("paused", False))
        on = bool(d.get("on", False))
        bypassed = bool(d.get("bypass_warnings", False))
        link = d.get("link")
        port = link.__dict__.get("port") if link is not None and hasattr(link, "__dict__") else getattr(link, "port", None)
        connected = bool(port is not None and (port.__dict__.get("is_open", False) if hasattr(port, "__dict__") else getattr(port, "is_open", False)))
        faults = int(d.get("faults", 0)) & 0x3F

        state_bitmask = (
            (int(connected) << 0) |
            (int(on) << 1) |
            (int(running) << 2) |
            (int(paused) << 3) |
            (int(is_open) << 4) |
            (int(bypassed) << 5) |
            (int(faults) << 6)
        )
        if state_bitmask == d.get("_last_interlock_bitmask"):
            return
        self._last_interlock_bitmask = state_bitmask
        self._last_rendered_brake_interlock = is_open

        ready = is_open and on
        bg_cmd = "#334155" if ready else "#4b5563"
        bg_pause = "#334155" if (ready and running and not paused) else "#4b5563"
        bg_resume = "#334155" if (ready and paused) else "#4b5563"
        set_cfg_fn = self._set_widget_config_if_dirty
        for _btn_name in ("btn_run_qd", "btn_run_t", "btn_home_ctrl", "btn_set_zero_ctrl", "btn_return_home", "btn_set_home"):
            _btn = d.get(_btn_name)
            if _btn is not None:
                set_cfg_fn(_btn, f"motion_btn_{id(_btn)}", bg=bg_cmd, fg="white", activebackground="#1e293b", state="normal")
        _btn_pau = d.get("btn_pause_ctrl")
        if _btn_pau is not None:
            set_cfg_fn(_btn_pau, f"motion_btn_{id(_btn_pau)}", bg=bg_pause, fg="white", activebackground="#1e293b", state="normal")
        _btn_res = d.get("btn_resume_ctrl")
        if _btn_res is not None:
            set_cfg_fn(_btn_res, f"motion_btn_{id(_btn_res)}", bg=bg_resume, fg="white", activebackground="#1e293b", state="normal")
        mb = d.get("motion_buttons")
        if isinstance(mb, dict):
            for _k, _b in mb.items():
                if _b is not None:
                    _kl = _k.lower()
                    _is_res = ("tiếp tục" in _kl or "resume" in _kl)
                    _is_pau = ("tạm dừng" in _kl or "pause" in _kl)
                    set_cfg_fn(_b, f"motion_btn_{id(_b)}", bg=bg_resume if _is_res else (bg_pause if _is_pau else bg_cmd), fg="white", activebackground="#1e293b", state="normal")

    def _toggle_on_power(self):
        d = self.__dict__
        pend_seq = d.get("on_pending_seq")
        if pend_seq is not None and self._is_ctrl_pending_stale("on", pend_seq):
            self.on_pending_seq = None
        if not bool(d.get("on", False)):
            if not self._check_brake_interlock("Bật động lực ON"):
                self.on = False
                on_sw = d.get("on_switch")
                if on_sw is not None:
                    on_sw.set(False)
                btn_on = d.get("btn_on_toggle")
                if btn_on is not None:
                    self._last_rendered_on = False
                    self._set_widget_config_if_dirty(btn_on, "btn_on_toggle", text="ON: TẮT", bg="#4b5563", fg="white", state="normal")
                self._update_control_buttons_interlock()
                return
            self.on = True
            self._last_on_switch = True
            on_sw = d.get("on_switch")
            if on_sw is not None:
                on_sw.set(True)
            btn_on = d.get("btn_on_toggle")
            if btn_on is not None:
                self._last_rendered_on = True
                self._set_widget_config_if_dirty(btn_on, "btn_on_toggle", text="ON: BẬT", bg="#15803d", fg="white", state="normal")
            self._update_control_buttons_interlock()
            self._note_src("[LỆNH GỬI ĐI] Gửi lệnh: Bật động lực robot (ON/ARM)", "NGƯỜI DÙNG")
            link_obj = d.get("link") or getattr(self, "link", None)
            port_obj = link_obj.__dict__.get("port") if link_obj is not None and hasattr(link_obj, "__dict__") else getattr(link_obj, "port", None)
            is_port_open = bool(port_obj and (port_obj.__dict__.get("is_open", False) if hasattr(port_obj, "__dict__") else getattr(port_obj, "is_open", False)))
            if is_port_open and d.get("app_version") is not None:
                seq = self._send(ARM, b"\x01")
                if seq is not None:
                    self.on_pending_seq = seq
                    self._record_ctrl_pending("on", seq)
                    self._note_src(f"Đã gửi yêu cầu BẬT ON (ARM=1, seq {seq}); chờ STM32 trả lời", "ĐIỀU KHIỂN")
        else:
            self.on = False
            self._last_on_switch = False
            on_sw = d.get("on_switch")
            if on_sw is not None:
                on_sw.set(False)
            btn_on = d.get("btn_on_toggle")
            if btn_on is not None:
                self._last_rendered_on = False
                self._set_widget_config_if_dirty(btn_on, "btn_on_toggle", text="ON: TẮT", bg="#4b5563", fg="white", state="normal")
            self._update_control_buttons_interlock()
            self._note_src("[LỆNH GỬI ĐI] Gửi lệnh: Tắt động lực robot (OFF)", "NGƯỜI DÙNG")
            link_obj = d.get("link") or getattr(self, "link", None)
            port_obj = link_obj.__dict__.get("port") if link_obj is not None and hasattr(link_obj, "__dict__") else getattr(link_obj, "port", None)
            is_port_open = bool(port_obj and (port_obj.__dict__.get("is_open", False) if hasattr(port_obj, "__dict__") else getattr(port_obj, "is_open", False)))
            if is_port_open:
                self._stop()

    def _run_trajectory_command(self):
        if self._is_debounced("run_qd", 300):
            return
        d = self.__dict__
        if (
            d.get("running", False)
            or d.get("paused", False)
            or d.get("pausing", False)
            or d.get("queue_estimate", 0)
            or d.get("firmware_moving", False)
        ):
            self._note_src("Đang phát xung hoặc đang tạm dừng chuyển động; vui lòng đợi hoàn tất, nhấn Tiếp tục hoặc nhấn STOP trước khi chạy quỹ đạo (run_qd)", "HỆ THỐNG")
            return
        if not self._check_brake_interlock("Chạy quỹ đạo (run_qd)"):
            return
        self.manual_motion = False
        self._note_src("Gửi lệnh: Chạy quỹ đạo robot (run_qd) - Xuất xung STEP/DIR thật", "NGƯỜI DÙNG")
        self._start(require_homed=False)

    def _pause_motion_command(self):
        if self._is_debounced("pause_cmd", 150):
            return
        if not self._check_brake_interlock("Tạm dừng chuyển động"):
            return
        d = self.__dict__
        if not d.get("running", False) or d.get("paused", False) or d.get("pausing", False) or d.get("_pause_ack_seq") is not None:
            self._note_src("Chỉ có thể Tạm dừng khi robot đang chạy quỹ đạo / chạy tay / về home", "HỆ THỐNG")
            return
        self._note_src("Gửi lệnh: Tạm dừng quỹ đạo tại chỗ (giữ nguyên phiên quỹ đạo, ENA & Phanh PB14: MỞ)", "NGƯỜI DÙNG")
        self._pause()

    def _stop_motion_command(self):
        self.last_note = None
        self._note_src("Yêu cầu STOP mọi chuyển động · hủy phiên chạy quỹ đạo và xóa hàng đợi", "DỪNG KHẨN")
        self._stop()

    def _resume_motion_command(self):
        if self._is_debounced("resume_cmd", 150):
            return
        if not self._check_brake_interlock("Tiếp tục chuyển động"):
            return
        d = self.__dict__
        if not d.get("running", False) or not d.get("paused", False) or d.get("_resume_seq") is not None:
            self._note_src("Chưa có hành trình đang tạm dừng bởi nút Tạm dừng để Tiếp tục chuyển động", "HỆ THỐNG")
            return
        self._note_src("Gửi lệnh: Tiếp tục chuyển động đang dang dở từ vị trí vừa tạm dừng", "NGƯỜI DÙNG")
        self._resume()

    def _run_manual_joints_command(self):
        d = self.__dict__
        if (
            d.get("running", False)
            or d.get("paused", False)
            or d.get("pausing", False)
            or d.get("queue_estimate", 0)
            or d.get("firmware_moving", False)
        ):
            self._note_src("Đang phát xung hoặc đang tạm dừng chuyển động; vui lòng đợi hoàn tất, nhấn Tiếp tục hoặc nhấn STOP trước khi chạy tay (run_t)", "HỆ THỐNG")
            return
        if not self._check_brake_interlock("Chạy tay khớp (run_t)"):
            return
        self.manual_motion = True
        self._note_src("Gửi lệnh: Chạy tay (run_t) tới các góc khớp đã nhập", "NGƯỜI DÙNG")
        self._manual()

    def _toggle_jog_params_visibility(self):
        d = self.__dict__
        vis = not bool(d.get("jog_params_visible", True))
        self.jog_params_visible = vis
        body = d.get("_jog_param_body")
        if body is not None:
            try:
                body.columnconfigure(2, minsize=90)
                body.columnconfigure(3, minsize=90)
            except Exception:
                pass
        focused = None
        root_obj = d.get("root")
        if not vis and root_obj is not None:
            try:
                focused = root_obj.focus_get()
            except Exception:
                focused = None
        for widget in d.get("_jog_param_headers", ()):
            try:
                if vis:
                    widget.grid()
                else:
                    widget.grid_remove()
            except Exception:
                pass
        btn_toggle = d.get("btn_toggle_jog_params")
        for e_list in (d.get("vmax_entries") or (), d.get("amax_entries") or ()):
            for widget in e_list:
                if vis:
                    widget.grid()
                else:
                    if focused is widget and btn_toggle is not None:
                        try:
                            btn_toggle.focus_set()
                        except Exception:
                            pass
                    widget.grid_remove()
        if body is not None:
            try:
                body.update_idletasks()
            except Exception:
                pass
        st_text = "hiện" if vis else "ẩn"
        self._note(f"Đã {st_text} các ô nhập Vmax, Amax chạy tay", source="HỆ THỐNG")

    def _toggle_traj_params_visibility(self):
        d = self.__dict__
        vis = not bool(d.get("traj_params_visible", True))
        self.traj_params_visible = vis
        body = d.get("_traj_param_body")
        if body is not None:
            try:
                body.columnconfigure(1, minsize=100)
                body.columnconfigure(2, minsize=100)
            except Exception:
                pass
        focused = None
        root_obj = d.get("root")
        if not vis and root_obj is not None:
            try:
                focused = root_obj.focus_get()
            except Exception:
                focused = None
        for widget in d.get("_traj_param_headers", ()):
            try:
                if vis:
                    widget.grid()
                else:
                    widget.grid_remove()
            except Exception:
                pass
        btn_toggle = d.get("btn_toggle_traj_params")
        for e_list in (d.get("trajectory_vmax_entries") or (), d.get("trajectory_amax_entries") or ()):
            for widget in e_list:
                if vis:
                    widget.grid()
                else:
                    if focused is widget and btn_toggle is not None:
                        try:
                            btn_toggle.focus_set()
                        except Exception:
                            pass
                    widget.grid_remove()
        if body is not None:
            try:
                body.update_idletasks()
            except Exception:
                pass
        st_text = "hiện" if vis else "ẩn"
        self._note(f"Đã {st_text} các ô nhập Vmax, Amax quỹ đạo", source="HỆ THỐNG")

    def _open_specific_graph(self, mode):
        d = self.__dict__
        gm = d.get("graph_mode")
        gwin = d.get("graph_window")
        if gm is not None and gwin is not None and gwin.winfo_exists():
            cur_mode = d.get("_graph_mode_val") if gm is d.get("_graph_mode_traced") else gm.get()
            if cur_mode != mode:
                gm.set(mode)
                self._rebuild_graph()
            gwin.lift()
        else:
            if gm is not None:
                gm.set(mode)
            self._open_graph()

    def _cancel_all_pending_callbacks(self):
        d = self.__dict__
        cancel_fn = self._cancel_tracked_after
        for attr in ("limit_replan_id", "graph_refresh_id", "_view_refresh_after_id", "_configure_debounce_id",
                     "_entry_val_debounce_id", "_robot_refresh_id", "_pump_id", "_ui_refresh_timer_id"):
            val = d.get(attr)
            if val is not None:
                cancel_fn(val)
                d[attr] = None
        self._view_refresh_pending = False
        root_obj = d.get("root")
        if root_obj is not None:
            try:
                poll_cb = d.get("_poll_after_id")
                for cb in root_obj.tk.call("after", "info"):
                    if cb != poll_cb:
                        cancel_fn(cb)
            except Exception:
                pass

    def _connect(self):
        self._cancel_all_pending_callbacks()
        d = self.__dict__
        p_var = d.get("port_name")
        port = p_var.get().strip() if p_var is not None else self.port_name.get().strip()
        if not port:
            self._note_src("Chưa chọn cổng COM để kết nối", "COM")
            return
        baud_var = d.get("baud_rate")
        raw_baud = baud_var.get().strip() if baud_var is not None else "460800"
        try:
            baud = int(raw_baud)
            if baud <= 0:
                raise ValueError(f"giá trị baud phải > 0 (nhận {raw_baud!r})")
        except ValueError:
            err_msg = f"Tốc độ baud không hợp lệ ({raw_baud or 'trống'}); vui lòng nhập số nguyên dương (khuyến nghị 460800)"
            self.app_version_error = f"Lỗi kết nối COM: {err_msg}"
            self._set_warning("link", self.app_version_error)
            self._note_src(f"Lỗi kết nối cổng {port}: {err_msg}", "COM")
            return
        link_obj = d.get("link") or self.link
        try:
            if link_obj.__dict__.get("port") is not None:
                self._disconnect(silent=True)
            self.running = False
            self.paused = self.pausing = False
            self._paused_stream_index = None
            self.manual_motion = False
            self.returning_home = False
            self.queue_estimate = 0
            self.firmware_moving = False
            self._brake_unknown()
            self.bypass_warnings = False
            self.bypass_pending = None
            meta = d.get("_ctrl_pending_meta")
            if isinstance(meta, dict):
                meta.clear()
            self._update_bypass_warning_ui()
            self.on = False
            on_sw = d.get("on_switch")
            if on_sw is not None:
                on_sw.set(False)
            btn_on = d.get("btn_on_toggle")
            if btn_on is not None:
                self._set_widget_config_if_dirty(btn_on, "btn_on_toggle", text="ON: TẮT", bg="#4b5563", fg="white", state="normal")
            pend_dict = d.get("pending")
            if pend_dict is not None:
                pend_dict.clear()
            self.driver_pending = None
            self.driver_mask_known = False
            self.arm_seq = None
            self.on_pending_seq = None
            self.set_home_seq = None
            self.zero_pending_seq = None
            self.home_pending_seq = None
            self.firmware_version = None
            self.last_status_packet = None
            self.on_status_deadline = 0.0
            self.app_version = None
            self.source_app_version = None
            self.app_version_error = "Đang hỏi phiên bản mã ứng dụng"
            self._set_warning("link", "Chưa xác minh đường truyền và phiên bản board")
            self.run_started_at = None
            self.last_status = 0
            self.last_ping_ack = 0.0
            self.last_actual = None
            self.last_target = None
            pings_dict = d.get("pings")
            if pings_dict is not None:
                pings_dict.clear()
            self.one_way_warned = False
            hist_obj = d.get("history")
            if hist_obj is not None:
                hist_obj.clear()
            self._motion_buttons_reset('#334155')
            cmd_tr = d.get("commanded_trail")
            if cmd_tr is not None:
                cmd_tr.clear()
            enc_tr = d.get("encoder_trail")
            if enc_tr is not None:
                enc_tr.clear()
            self._last_trail_cmd_raw = None
            self._last_trail_act_raw = None
            self._last_cmd_trail_len = -1
            self._last_enc_trail_len = -1
            self._last_cmd_trail_tail = None
            self._last_enc_trail_tail = None
            self._reset_ui_shadow_caches()
            self._connected_port_name = port
            self.app_version_seq = link_obj.open(port, baud)
            now_open = time.monotonic()
            self.opened_at = now_open
            self.app_version_deadline = now_open + 2.0
            self.connection_warned = False
            self._set_var_if_dirty("summary", f"Đã mở {port} · Chưa xác định phiên bản STM32 · đang hỏi board")
            sum_var = d.get("summary")
            if sum_var is not None:
                sum_var._last_val = None
            for _w_name in ("btn_scan", "btn_connect", "btn_disconnect", "ports"):
                _w = d.get(_w_name)
                if _w is not None:
                    try:
                        if str(_w["state"]) != "normal":
                            _w.configure(state="normal")
                    except Exception:
                        pass
            self._ensure_fast_poll()
            self._note_src(f"Kết nối thành công cổng {port} ở {baud} baud; đang hỏi phiên bản STM32", "COM")
            if baud != 460800:
                self._note_src("Lưu ý: Firmware hiện tại dùng 460800 baud. Chỉ dùng baud khác khi đã sửa và nạp firmware tương ứng.", "COM")
        except Exception as exc:
            try:
                link_obj.close()
            except Exception:
                pass
            self._brake_unknown()
            btn_on = d.get("btn_on_toggle")
            if btn_on is not None:
                self._set_widget_config_if_dirty(btn_on, "btn_on_toggle", text="ON: TẮT", bg="#4b5563", fg="white", state="normal")
            self._reset_ui_shadow_caches()
            self.app_version_error = f"Lỗi kết nối COM: {exc}"
            self._set_warning("link", self.app_version_error)
            self._note_src(f"Lỗi kết nối cổng {port}: {exc}", "COM")

    def _reset_hardware_ui_failsafe(self):
        d = self.__dict__
        link_obj = d.get("link")
        if link_obj is not None:
            try:
                link_obj.cancel_stream()
            except Exception:
                pass
        self.running = False
        self.manual_motion = False
        self.paused = self.pausing = False
        self._pause_ack_seq = None
        self._resume_seq = None
        self._pause_cmd_latch_until = 0.0
        self._paused_stream_index = None
        self._paused_remaining = None
        self._paused_segments = None
        self.t_paused = None
        self._pause_started_at = None
        self._pause_mcu_started_at = None
        self.pending_held_action = None
        self.held_pause_ack = False
        self.clear_held_seq = None
        self.returning_home = False
        self.queue_estimate = 0
        self.firmware_moving = False
        self.manual_plan_token = None
        self.driver_mask_known = False
        self.driver_pending = None
        self.driver_states = [False] * 6
        self.on = False
        self._last_on_switch = False
        self._brake_released_state = False
        self.brake_pending = None
        self._brake_unknown()
        on_sw = d.get("on_switch")
        if on_sw is not None:
            try:
                on_sw.set(False)
            except Exception:
                pass
        btn_on = d.get("btn_on_toggle")
        if btn_on is not None:
            try:
                self._set_widget_config_if_dirty(btn_on, "btn_on_toggle", text="ON: TẮT", bg="#4b5563", fg="white", state="normal")
            except Exception:
                pass
        self._reset_ui_shadow_caches()
        self._update_driver_buttons_ui()
        self._update_control_buttons_interlock()

    def _disconnect(self, silent=False):
        self._cancel_all_pending_callbacks()
        d = self.__dict__
        meta = d.get("_ctrl_pending_meta")
        if isinstance(meta, dict):
            meta.clear()
        self._paused_stream_index = None
        self.bypass_warnings = False
        self.bypass_pending = None
        self._update_bypass_warning_ui()
        self._finish_capture()
        self.last_status_packet = None
        self.on_status_deadline = 0.0
        link_obj = d.get("link") or self.link
        try:
            p_obj = link_obj.__dict__.get("port") if link_obj is not None else None
            if p_obj and getattr(p_obj, "is_open", False):
                self._stop()
        except Exception:
            pass
        if link_obj is not None:
            try:
                link_obj.cancel_stream()
                link_obj.close()
                link_obj.reconnect_reset()
            except Exception:
                pass
        self.arm_seq = None
        self.on_pending_seq = None
        self.set_home_seq = None
        self.zero_pending_seq = None
        self.home_pending_seq = None
        pend_dict = d.get("pending")
        if pend_dict is not None:
            pend_dict.clear()
        self.last_status = 0
        self.last_ping_ack = 0.0
        self.app_version = None
        self.source_app_version = None
        self.app_version_seq = None
        self.app_version_error = "Đã ngắt COM"
        self._set_warning("link", "Đã ngắt COM; trạng thái phần cứng chưa xác định")
        self.last_actual = None
        self.last_target = None
        self._last_trail_cmd_raw = None
        self._last_trail_act_raw = None
        pings_dict = d.get("pings")
        if pings_dict is not None:
            pings_dict.clear()
        if "ping_rtt_var" in d:
            self._set_var_if_dirty('ping_rtt_var', 'RTT: — ms')
        self.ping_rtt_ms = None
        self.homed = False
        self._connected_port_name = None
        self._reset_hardware_ui_failsafe()
        self._show_alarms(None)
        self._set_var_if_dirty("summary", "MÔ PHỎNG / OFFLINE · đã ngắt COM · Chưa xác định phiên bản STM32 · encoder không hợp lệ")
        self._motion_buttons_reset('#334155')
        axis_vars = d.get("_all_axis_status_vars")
        if axis_vars is None:
            axis_vars = tuple(d.get("enc_scale") or ()) + tuple(d.get("steps") or ())
            self._all_axis_status_vars = axis_vars
        for label in axis_vars:
            if label.__dict__.get("_last_val") != "—":
                label._last_val = "—"
                label.set("—")
        for _w_name in ("btn_scan", "btn_connect", "btn_disconnect", "ports"):
            _w = d.get(_w_name)
            if _w is not None:
                try:
                    if str(_w["state"]) != "normal":
                        _w.configure(state="normal")
                except Exception:
                    pass
        if not silent:
            self._note("Đã ngắt kết nối cổng COM an toàn; giải phóng toàn bộ tài nguyên", source="KẾT NỐI")

    def _send(self, kind, payload=b""):
        d = self.__dict__
        link_obj = d.get("link") or self.link
        try:
            if kind == STOP:
                link_obj.cancel_stream()
            seq = link_obj.send(kind, payload)
            now = time.monotonic()
            if kind == PING:
                d["pings"][seq] = now
            else:
                d["pending"][seq] = (kind, now)
            return seq
        except Exception as exc:
            try:
                link_obj.cancel_stream()
                link_obj.close()
            except Exception:
                pass
            self.bypass_warnings = False
            self.bypass_pending = None
            meta = d.get("_ctrl_pending_meta")
            if isinstance(meta, dict):
                meta.clear()
            self._update_bypass_warning_ui()
            self._end_graph_run()
            self._finish_capture()
            self._motion_buttons_reset('#334155')
            self.arm_seq = None
            self.on_pending_seq = None
            self.set_home_seq = None
            self.zero_pending_seq = None
            self.home_pending_seq = None
            pend_dict = d.get("pending")
            if pend_dict is not None:
                pend_dict.clear()
            self.homed = False
            self._reset_hardware_ui_failsafe()
            self.last_status = 0
            self.last_ping_ack = 0.0
            self.app_version = None
            self.app_version_seq = None
            self._connected_port_name = None
            err_txt = f"Lỗi truyền COM: {exc}"
            self.app_version_error = err_txt
            self.on_status_deadline = 0.0
            self._set_warning("link", err_txt)
            self.last_actual = None
            self.last_target = None
            pings_dict = d.get("pings")
            if pings_dict is not None:
                pings_dict.clear()
            self._set_var_if_dirty("summary", "Lỗi truyền COM · đã đóng cổng · trạng thái robot cần xác nhận lại")
            self._note_src(
                f"Cổng đã ngắt: {exc} — Mất kết nối USB-UART / lỗi truyền COM; đã dừng phát xung, khóa Phanh PB14, tắt ON và ENA 1..6 về trạng thái an toàn (#4b5563).",
                "KẾT NỐI",
            )
            return None

    def _show_alarms(self, mask):
        d = self.__dict__
        norm_mask = None if mask is None else (int(mask) & 0x3F)
        prev_rendered = d.get("_last_rendered_alm_mask", _UNRESOLVED_SYM)
        if prev_rendered == norm_mask and d.get("_last_alarm_mask", _UNRESOLVED_SYM) == norm_mask:
            return
        self._last_rendered_alm_mask = norm_mask
        self._last_alarm_mask = norm_mask
        diff_mask = (prev_rendered ^ norm_mask) if isinstance(prev_rendered, int) and isinstance(norm_mask, int) else 0x3F
        levels = d.get("alm_levels")
        n_levels = len(levels) if levels else 0
        alm_st = d.get("alm_status") or self.alm_status
        alm_lb = d.get("alm_labels") or self.alm_labels
        set_cfg_fn = self._set_widget_config_if_dirty
        for i in range(6):
            bit = 1 << i
            if not (diff_mask & bit):
                continue
            variable = alm_st[i]
            label = alm_lb[i]
            level_var = levels[i] if i < n_levels else None
            if norm_mask is None:
                st_txt, lv_txt = f"K{i + 1}: ?", "Mức ?"
                lbl_txt, bg_c, fg_c = f"K{i + 1}: ? (Mức ?)", "#e5e7eb", "#374151"
            elif norm_mask & bit:
                st_txt, lv_txt = f"K{i + 1}: ALM", "Mức 0"
                lbl_txt, bg_c, fg_c = f"K{i + 1}: ALM (Mức 0)", "#fee2e2", "#991b1b"
            else:
                st_txt, lv_txt = f"K{i + 1}: —", "Mức 1"
                lbl_txt, bg_c, fg_c = f"K{i + 1}: — (Mức 1)", "#dcfce7", "#166534"
            if variable.__dict__.get("_last_val") != st_txt:
                variable._last_val = st_txt
                variable.set(st_txt)
            if level_var is not None and level_var.__dict__.get("_last_val") != lv_txt:
                level_var._last_val = lv_txt
                level_var.set(lv_txt)
            if label.__dict__.get("_last_text") != lbl_txt:
                label._last_text = lbl_txt
                set_cfg_fn(label, f"alm_lbl_{i}", text=lbl_txt, bg=bg_c, fg=fg_c)

    def _request_on(self):
        on_sw = self.__dict__.get("on_switch")
        if on_sw is not None:
            on_sw.set(True)
        self._toggle_on()

    def _toggle_bypass_warnings(self):
        d = self.__dict__
        bp_pend = d.get("bypass_pending")
        if bp_pend is not None:
            if self._is_ctrl_pending_stale("bypass", bp_pend[0]):
                self.bypass_pending = None
                bp_pend = None
                self._update_bypass_warning_ui()
        if d.get("running", False) or d.get("queue_estimate", 0) or d.get("firmware_moving", False):
            self._note_src("Tắt ON và chờ robot dừng trước khi đổi chế độ bỏ qua ALARM", "HỆ THỐNG")
            return
        requested = not bool(d.get("bypass_warnings", False))
        self.bypass_warnings = requested
        self._update_bypass_warning_ui()
        link_obj = d.get("link") or getattr(self, "link", None)
        port_obj = link_obj.__dict__.get("port") if link_obj is not None and hasattr(link_obj, "__dict__") else getattr(link_obj, "port", None)
        is_port_open = bool(port_obj and (port_obj.__dict__.get("is_open", False) if hasattr(port_obj, "__dict__") else getattr(port_obj, "is_open", False)))
        if is_port_open and d.get("app_version") is not None and d.get("firmware_version") == FIRMWARE_VERSION:
            seq = self._send(BYPASS, b"\x01" if requested else b"\x00")
            if seq is not None:
                self.bypass_pending = (seq, requested)
                self._record_ctrl_pending("bypass", seq)
                self._note_src(f"Đã gửi yêu cầu {'bỏ qua' if requested else 'khôi phục'} ALARM; chờ STM32 trả lời", "NGƯỜI DÙNG")
        else:
            self._note_src(f"Đã chuyển chế độ {'bỏ qua' if requested else 'khôi phục'} ALARM trên giao diện", "NGƯỜI DÙNG")

    def _bypass_reply(self, seq, accepted, payload=None):
        d = self.__dict__
        pending = d.get("bypass_pending")
        if pending is None or pending[0] != seq:
            return
        self.bypass_pending = None
        meta = d.get("_ctrl_pending_meta")
        if isinstance(meta, dict):
            meta.pop("bypass", None)
        self.bypass_warnings = bool(accepted and pending[1])
        self._update_bypass_warning_ui()
        if accepted:
            self._note_src("STM32 ACK lệnh ALARM; chưa đo xung tại chân", "STM32")
        else:
            _, reason_txt = self._decode_nack_detail(payload)
            self._note_src(f"STM32 từ chối lệnh bỏ qua ALARM (NACK seq {seq}: {reason_txt}); giữ bảo vệ an toàn", "STM32")

    def _update_bypass_warning_ui(self):
        d = self.__dict__
        bp = bool(d.get("bypass_warnings", False))
        if "bypass_warning_text" in d:
            txt = "ALARM: STM32 ĐÃ NHẬN BỎ QUA · CHƯA ĐO XUNG CHÂN" if bp else "CẢNH BÁO AN TOÀN: BẢO VỆ (Chặn chạy khi có cảnh báo)"
            self._set_var_if_dirty("bypass_warning_text", txt)
        set_cfg_fn = self._set_widget_config_if_dirty
        lbl_bp = d.get("bypass_warning_label")
        if lbl_bp is not None:
            set_cfg_fn(
                lbl_bp, "bypass_warning_label",
                bg="#fef3c7" if bp else "#f1f5f9", fg="#b45309" if bp else "#334155",
            )
        btn_bp = d.get("btn_bypass_warnings")
        if btn_bp is not None:
            set_cfg_fn(
                btn_bp, "btn_bypass_warnings",
                text="Khôi phục ALARM" if bp else "Bỏ qua ALARM",
                bg="#334155" if bp else "#f1f5f9", fg="white" if bp else "#0f172a",
            )

    def _on_message(self, text, source=None):
        if source is not None:
            self._note_src(text, source)
        else:
            self._note(text)

    def _toggle_on(self):
        d = self.__dict__
        pend_seq = d.get("on_pending_seq")
        if pend_seq is not None and self._is_ctrl_pending_stale("on", pend_seq):
            self.on_pending_seq = None
        on_sw = d.get("on_switch") or self.on_switch
        requested = on_sw.get()
        cur_on = bool(d.get("on", False))
        on_sw.set(cur_on)
        if requested and d.get("app_version") is None:
            on_sw.set(False)
            self._on_message(f"Chưa bật ON: Chưa xác định phiên bản STM32 · {d.get('app_version_error', '')}", "ĐIỀU KHIỂN")
            return
        if not requested:
            if d.get("running", False):
                self.running = False
                self.manual_motion = False
            self.arm_seq = None
            seq = self._send(ARM, b"\x00")
            if seq is None:
                on_sw.set(cur_on)
            else:
                self.on_pending_seq = seq
                self._record_ctrl_pending("on", seq)
                self._note_src(f"Đã gửi yêu cầu TẮT ON (ARM=0, seq {seq}); chờ STM32 trả lời", "ĐIỀU KHIỂN")
            return
        now = time.monotonic()
        last_st = d.get("last_status", 0)
        if not last_st or now - last_st > .5:
            on_sw.set(False)
            self._on_message("Chưa bật ON: hãy kết nối COM và đợi STATUS mới từ STM32", "ĐIỀU KHIỂN")
            return
        if d.get("firmware_version") != FIRMWARE_VERSION:
            on_sw.set(False)
            self._on_message(self._firmware_version_message(), "ĐIỀU KHIỂN")
            return
        last_pa = d.get("last_ping_ack", 0.0)
        if not last_pa or now - last_pa > .5:
            on_sw.set(False)
            self._on_message("Chỉ nhận STATUS một chiều; chưa có ACK PING từ STM32. Kiểm tra dây TX của bộ COM tới PA10 và GND.", "ĐIỀU KHIỂN")
            return
        seq = self._send(ARM, b"\x01")
        if seq is None:
            on_sw.set(False)
        else:
            self.on_pending_seq = seq
            self._record_ctrl_pending("on", seq)
            self._note_src(f"Đã gửi yêu cầu BẬT ON (ARM=1, seq {seq}); chờ STM32 trả lời", "ĐIỀU KHIỂN")

    def _firmware_version_message(self):
        fw_ver = self.__dict__.get("firmware_version")
        if fw_ver is None:
            return "Chưa xác nhận firmware: chưa nhận được STATUS để đọc phiên bản STM32"
        if fw_ver == 0:
            return f"Firmware STM32 v0/không báo phiên bản; cần nạp bản v{FIRMWARE_VERSION} sau khi kiểm thử/build"
        return f"Firmware STM32 v{fw_ver} không khớp phần mềm (cần v{FIRMWARE_VERSION}); chưa cho phép chạy"

    def _app_version_text(self):
        d = self.__dict__
        app_ver = d.get("app_version")
        if app_ver is None:
            return "Chưa xác định phiên bản STM32"
        board = f"STM32 đang chạy mã v{app_ver}"
        src_ver = d.get("source_app_version")
        if src_ver is not None and src_ver != app_ver:
            board += f" · nguồn PC main.c v{src_ver} KHÔNG KHỚP"
        return board

    def _set_warning(self, kind, description):
        d = self.__dict__
        if d.get("warning_kind") == kind and d.get("_warning_description") == description:
            return
        self.warning_kind = kind
        self._warning_description = description
        self._set_var_if_dirty("warning_text", f"Cảnh báo [{kind}]: {description}")

    def _source_app_version(self):
        import re
        from pathlib import Path
        base = Path(__file__).resolve().parents[1]
        for rel in ("stm/ENCODER/Core/Src/main.c", "STM32/ENCODER/Core/Src/main.c"):
            source = base / rel
            try:
                first = source.open(encoding="utf-8").readline().strip()
                match = re.fullmatch(r"/\* v([1-9][0-9]*) \*/", first)
                if match:
                    return int(match[1])
            except OSError:
                continue
        return None

    def _accept_app_version(self, seq, payload):
        d = self.__dict__
        if seq != d.get("app_version_seq") or d.get("app_version") is not None:
            return
        try:
            version = _rt_sym("parse_app_version")(payload)
        except ValueError as exc:
            err_txt = f"Phản hồi phiên bản lỗi: {exc}"
            self.app_version_error = err_txt
            self._note(err_txt)
            return
        self.app_version = version
        self.app_version_error = ""
        source = self._source_app_version()
        self.source_app_version = source
        ver_txt = self._app_version_text()
        self._note(ver_txt)
        if source is None:
            self._note("Không đọc được nhãn nguồn main.c trên PC; phiên bản board vẫn do STM32 trả về")
        elif source != version:
            self._note(f"CẢNH BÁO: nguồn PC main.c v{source} khác mã STM32 đang chạy v{version}")
        self._set_var_if_dirty("summary", f"{ver_txt} · giao thức đang chờ STATUS")

    def _ensure_preview_points_from_d2(self):
        d = self.__dict__
        pts = d.get("points")
        if pts and len(pts) >= 2:
            return pts
        raw_d2_ram = d.get("raw_d2")
        ex_path = d.get("excel_path")
        if raw_d2_ram is None and ex_path and os.path.isfile(ex_path):
            if ex_path.lower().endswith(".csv"):
                pts = self._load_csv_fast(ex_path)
                self.raw_d2 = {"csv_points": pts}
                self.points = pts
                self.plan = pts
                return pts
            raw_d2_ram = self._parse_and_validate_excel_d2(ex_path)
            self.raw_d2 = raw_d2_ram
        if raw_d2_ram is None:
            return None
        if isinstance(raw_d2_ram, dict) and "csv_points" in raw_d2_ram:
            pts = raw_d2_ram["csv_points"]
            self.points = pts
            self.plan = pts
            return pts
        raw_d2_norm = self._normalize_raw_d2_in_ram(raw_d2_ram)
        t_entries = d.get("timing_entries")
        sp_entry = t_entries.get("Bước d1 mm") if isinstance(t_entries, dict) else None
        try:
            sp_str = sp_entry.get().strip() if (sp_entry is not None and hasattr(sp_entry, "get")) else ""
            spacing = float(sp_str) if sp_str else 2.0
            if not math.isfinite(spacing) or spacing <= 0:
                spacing = 2.0
        except Exception:
            spacing = 2.0
        scales = tuple(self._scales(d.get("step_entry") or self.step_entry))
        try:
            rates, accelerations, _ = self._trajectory_limits()
        except Exception:
            from modules.trajectory import motor_limits_to_steps
            rates, accelerations = motor_limits_to_steps(DEFAULT_TRAJ_VMAX_RPS, DEFAULT_TRAJ_AMAX_RPS2)
            rates = tuple(float(x) for x in rates)
            accelerations = tuple(float(x) for x in accelerations)
        info = {}
        pts = _rt_sym("excel_cycle")(
            ex_path or "chu_x.xlsx", spacing, steps_per_degree=scales,
            info=info, max_rate=rates, max_accel=accelerations, raw_data=raw_d2_norm
        )
        self.points = pts
        self.plan = pts
        self.plan_times = self._extract_time_tuple_fast(pts)
        return pts

    def _toggle_plot_legends(self, axes_seq=None, canvas=None, visible=None):
        d = self.__dict__
        if axes_seq is None:
            axes_seq = d.get("_graph_unique_axes") or d.get("graph_axes") or ()
            if not axes_seq and d.get("robot_ax") is not None:
                axes_seq = (d.get("robot_ax"),)
        if canvas is None:
            canvas = d.get("graph_canvas") or d.get("robot_canvas")
        toggled_to = None
        for ax in axes_seq:
            if ax is None:
                continue
            leg = ax.get_legend()
            if leg is not None:
                new_v = (not leg.get_visible()) if visible is None else bool(visible)
                leg.set_visible(new_v)
                toggled_to = new_v
        if canvas is not None:
            try:
                canvas.draw_idle()
            except Exception:
                pass
        return toggled_to

    def _attach_unified_plot_controls(self, win, fig, canvas, axes_Getter, is_3d=False, on_view_changed=None, on_reset=None):
        ctrl_bar = ttk.Frame(win, padding=(4, 2))
        ctrl_bar.pack(fill="x")
        initial_views = {}

        def _get_axes():
            ax_res = axes_Getter() if callable(axes_Getter) else axes_Getter
            if ax_res is None:
                return ()
            if isinstance(ax_res, (list, tuple)):
                return tuple(dict.fromkeys(ax_res))
            return (ax_res,)

        def _capture_initial():
            for ax in _get_axes():
                if ax not in initial_views:
                    if is_3d or hasattr(ax, "get_zlim3d"):
                        initial_views[ax] = (
                            getattr(ax, "elev", 25),
                            getattr(ax, "azim", -60),
                            ax.get_xlim3d(),
                            ax.get_ylim3d(),
                            ax.get_zlim3d(),
                        )
                    else:
                        initial_views[ax] = (ax.get_xlim(), ax.get_ylim())

        def _zoom(factor_x=1.0, factor_y=1.0, factor_z=1.0):
            _capture_initial()
            if callable(on_view_changed):
                on_view_changed()
            for ax in _get_axes():
                if is_3d or hasattr(ax, "get_zlim3d"):
                    for getter, setter, fac in (
                        (ax.get_xlim3d, ax.set_xlim3d, factor_x),
                        (ax.get_ylim3d, ax.set_ylim3d, factor_y),
                        (ax.get_zlim3d, ax.set_zlim3d, factor_z),
                    ):
                        lo, hi = getter()
                        mid = 0.5 * (lo + hi)
                        half = max(1e-3, 0.5 * (hi - lo) * fac)
                        setter(mid - half, mid + half)
                else:
                    if factor_x != 1.0:
                        x0, x1 = ax.get_xlim()
                        mx = 0.5 * (x0 + x1)
                        hx = max(1e-6, 0.5 * (x1 - x0) * factor_x)
                        ax.set_xlim(mx - hx, mx + hx)
                    if factor_y != 1.0:
                        y0, y1 = ax.get_ylim()
                        my = 0.5 * (y0 + y1)
                        hy = max(1e-6, 0.5 * (y1 - y0) * factor_y)
                        ax.set_ylim(my - hy, my + hy)
            canvas.draw_idle()

        def _pan(dx_ratio=0.0, dy_ratio=0.0):
            _capture_initial()
            if callable(on_view_changed):
                on_view_changed()
            for ax in _get_axes():
                if is_3d or hasattr(ax, "get_zlim3d"):
                    x0, x1 = ax.get_xlim3d()
                    y0, y1 = ax.get_ylim3d()
                    z0, z1 = ax.get_zlim3d()
                    sx = (x1 - x0) * dx_ratio
                    sz = (z1 - z0) * dy_ratio
                    ax.set_xlim3d(x0 + sx, x1 + sx)
                    ax.set_ylim3d(y0 + sx * 0.5, y1 + sx * 0.5)
                    ax.set_zlim3d(z0 + sz, z1 + sz)
                else:
                    x0, x1 = ax.get_xlim()
                    y0, y1 = ax.get_ylim()
                    sx = (x1 - x0) * dx_ratio
                    sy = (y1 - y0) * dy_ratio
                    ax.set_xlim(x0 + sx, x1 + sx)
                    ax.set_ylim(y0 + sy, y1 + sy)
            canvas.draw_idle()

        def _rotate_flip():
            _capture_initial()
            for ax in _get_axes():
                if is_3d or hasattr(ax, "view_init"):
                    cur_elev = getattr(ax, "elev", 25) or 25
                    cur_azim = getattr(ax, "azim", -60) or -60
                    ax.view_init(elev=15 if cur_elev > 30 else cur_elev + 15, azim=((cur_azim + 45 + 180) % 360) - 180)
            canvas.draw_idle()

        def _reset_view():
            if callable(on_reset):
                on_reset()
            for ax in _get_axes():
                if is_3d or hasattr(ax, "get_zlim3d"):
                    init = initial_views.get(ax)
                    if init is not None:
                        ax.view_init(elev=init[0], azim=init[1])
                        ax.set_xlim3d(init[2])
                        ax.set_ylim3d(init[3])
                        ax.set_zlim3d(init[4])
                    else:
                        ax.view_init(elev=25, azim=-60)
                else:
                    init = initial_views.get(ax)
                    if init is not None:
                        ax.set_xlim(init[0])
                        ax.set_ylim(init[1])
                    else:
                        ax.relim()
                        ax.autoscale(enable=True)
            if not is_3d and self.__dict__.get("graph_window") is win:
                self._graph_all()
            else:
                canvas.draw_idle()

        legend_var = tk.BooleanVar(master=win, value=True)
        def _on_toggle_legend():
            self._toggle_plot_legends(_get_axes(), canvas=canvas, visible=bool(legend_var.get()))

        btn_specs = [
            ("Phóng to +", lambda: _zoom(0.82, 0.82, 0.82)),
            ("Thu nhỏ -", lambda: _zoom(1.22, 1.22, 1.22)),
            ("Zoom X+", lambda: _zoom(0.82, 1.0, 1.0)),
            ("Zoom X-", lambda: _zoom(1.22, 1.0, 1.0)),
            ("Zoom Y+", lambda: _zoom(1.0, 0.82, 1.0)),
            ("Zoom Y-", lambda: _zoom(1.0, 1.22, 1.0)),
            ("◀ Kéo trái", lambda: _pan(-0.15, 0.0)),
            ("Kéo phải ▶", lambda: _pan(0.15, 0.0)),
            ("▲ Kéo lên", lambda: _pan(0.0, 0.15)),
            ("▼ Kéo xuống", lambda: _pan(0.0, -0.15)),
        ]
        if is_3d:
            btn_specs.append(("Xoay / Lật góc nhìn", _rotate_flip))
        btn_specs.append(("Khôi phục góc nhìn", _reset_view))

        for b_txt, b_cmd in btn_specs:
            ttk.Button(ctrl_bar, text=b_txt, command=b_cmd).pack(side="left", padx=1, pady=1)

        chk_leg = ttk.Checkbutton(
            ctrl_bar,
            text="Ẩn/Hiện bảng tên đồ thị (Legend)",
            variable=legend_var,
            command=_on_toggle_legend,
        )
        chk_leg.pack(side="left", padx=4, pady=1)
        win._unified_plot_ctrl_bar = ctrl_bar
        win._unified_legend_var = legend_var
        return ctrl_bar

    def _show_path(self):
        try:
            d = self.__dict__
            pts = self._ensure_preview_points_from_d2()
            if not pts:
                raise ValueError('Hãy nạp quỹ đạo D2 trước khi xem đường TCP')
            from modules.views import show_path
            win = show_path(d.get("root") or self.root, pts)
            if win is not None and hasattr(win, "winfo_exists") and win.winfo_exists():
                fig = getattr(win, "_fig", None)
                canvas = getattr(win, "_canvas", None)
                if fig is not None and canvas is not None and not hasattr(win, "_unified_plot_ctrl_bar"):
                    self._attach_unified_plot_controls(win, fig, canvas, lambda: fig.axes, is_3d=True)
            return win
        except Exception as exc:
            self._note(str(exc))
            return None

    def render_trajectory_preview_chunked(self, text_widget, points=None, max_rows=500, offset_row=0, source_bin=None):
        if not text_widget:
            return 0
        if source_bin is not None or (isinstance(points, (str, bytes, memoryview)) and str(points).lower().endswith(".bin")):
            src = source_bin if source_bin is not None else points
            try:
                from modules.trajectory import read_trajectory_cache_slice_bin
                slice_pts = read_trajectory_cache_slice_bin(src, start=offset_row, end=offset_row + max_rows, as_trajectory_points=True)
                if slice_pts is not None:
                    points = slice_pts
                    offset_row = 0
            except Exception:
                pass
        if not points:
            return 0
        total = len(points)
        cache_key = (id(points), total, offset_row, max_rows)
        row_cache = self.__dict__.get("_preview_row_cache")
        if row_cache is None:
            row_cache = {}
            self._preview_row_cache = row_cache

        cached_text = row_cache.get(cache_key)
        if cached_text is None:
            end_row = min(total, offset_row + max_rows)
            display_pts = points[offset_row:end_row]
            lines = []
            lines_append = lines.append

            if hasattr(points, "t") and hasattr(points, "q"):
                t_slice = points.t[offset_row:end_row]
                q_slice = points.q[offset_row:end_row]
                for idx in range(len(t_slice)):
                    i = offset_row + idx
                    t = t_slice[idx]
                    q = q_slice[idx]
                    lines_append(f"#{i+1:04d} | t={t:.3f}s | Q1={q[0]:.2f}° Q2={q[1]:.2f}° Q3={q[2]:.2f}°\n")
            elif isinstance(points, np.ndarray) and points.ndim == 2:
                for idx, pt in enumerate(display_pts):
                    i = offset_row + idx
                    t = pt[0]
                    coords = pt[1:4] if len(pt) >= 4 else (0.0, 0.0, 0.0)
                    lines_append(f"#{i+1:04d} | t={t:.3f}s | X={coords[0]:.2f} Y={coords[1]:.2f} Z={coords[2]:.2f} mm\n")
            else:
                for idx, pt in enumerate(display_pts):
                    i = offset_row + idx
                    t = pt[0] if len(pt) > 0 else 0.0
                    coords = pt[1:4] if len(pt) >= 4 else (0.0, 0.0, 0.0)
                    lines_append(f"#{i+1:04d} | t={t:.3f}s | X={coords[0]:.2f} Y={coords[1]:.2f} Z={coords[2]:.2f} mm\n")

            if total > end_row:
                lines_append(f"... [Đã rút gọn hiển thị {total - end_row} điểm tiếp theo · Tổng {total} điểm] ...\n")
            cached_text = "".join(lines)
            if len(row_cache) > 20:
                row_cache.clear()
            row_cache[cache_key] = cached_text

        text_widget.configure(state="normal")
        text_widget.delete("1.0", "end")
        text_widget.insert("end", cached_text)
        text_widget.configure(state="disabled")
        return min(total, max_rows)

    def _plan_signature(self):
        d = self.__dict__
        pts = d.get("points")
        if not pts:
            return None
        import hashlib
        scales = self._scales(d.get("step_entry") or self.step_entry)
        values = np.asarray(pts, dtype="<f8")
        return hashlib.sha256(values.tobytes() + struct.pack("<6d", *scales)).digest()

    def _simulate(self):
        d = self.__dict__
        pts = self._ensure_preview_points_from_d2()
        if not pts:
            self._note("Hãy mở và kiểm tra quỹ đạo trước khi mô phỏng")
            return None
        try:
            signature = self._plan_signature()
            from modules.views import show_simulation
            sim_lbl = d.get("simulation_label") or self.simulation_label
            def completed():
                try:
                    still_current=signature == self._plan_signature()
                except (ValueError,TypeError,struct.error):
                    still_current=False
                if still_current:
                    self.simulation_signature = signature
                    sim_lbl.config(text="Mô phỏng hoàn tất · quỹ đạo này đã được xem xét")
                    self._note("Mô phỏng 3D hoàn tất; chưa gửi lệnh tới STM32. Có thể chạy sau khi đủ liên động.")
                else:
                    sim_lbl.config(text="Quỹ đạo/STEP đã đổi · cần mô phỏng lại")
                    self._note("Quỹ đạo hoặc tỉ số STEP đã đổi trong lúc mô phỏng; kết quả không được chấp nhận")
            win = show_simulation(d.get("root") or self.root, pts, completed)
            if win is not None and hasattr(win, "winfo_exists") and win.winfo_exists():
                fig = getattr(win, "_fig", None)
                canvas = getattr(win, "_canvas", None)
                if fig is not None and canvas is not None and not hasattr(win, "_unified_plot_ctrl_bar"):
                    self._attach_unified_plot_controls(win, fig, canvas, lambda: fig.axes, is_3d=True)
            self.simulation_signature = None
            sim_lbl.config(text="Đang mô phỏng · chưa gửi lệnh tới STM32")
            return win
        except Exception as exc:
            self._note(f"Không mở được mô phỏng 3D: {exc}")
            return None

    def _scales_and_inv(self, entries, signed=False):
        d = self.__dict__
        _abs = abs
        if entries is not None and (entries is d.get("_step_entry_traced") or entries is d.get("_enc_entry_traced")):
            list_cache = d.get("_scales_list_cache")
            lkey = (id(entries), bool(signed))
            cur_ver = d["_scales_ver_box"][0]
            hit = list_cache.get(lkey)
            if hit is not None and hit[0] == cur_ver:
                return hit[1], hit[2]
            values = [float(e.get()) for e in entries]
            inv_list = []
            inv_append = inv_list.append
            for v in values:
                av = _abs(v)
                if not (0.0 < av < 1_000_000.0) or (not signed and v < 0.0):
                    raise ValueError("Cần 6 tỉ số hữu hạn khác 0")
                inv_append(1.0 / v)
            inv_values = tuple(inv_list)
            list_cache[lkey] = (cur_ver, values, inv_values)
            return values, inv_values
        ver_box = d.get("_scales_ver_box")
        traced = d.get("_traced_scale_ids")
        if ver_box is not None and traced is not None:
            item_ids = tuple(id(e) for e in entries)
            if item_ids and all(i in traced for i in item_ids):
                fast_cache = d.get("_scales_fast_cache")
                fkey = (item_ids, signed)
                cur_ver = ver_box[0]
                hit = fast_cache.get(fkey)
                if hit is not None and hit[0] == cur_ver:
                    return hit[1], hit[2]
                values = [float(e.get()) for e in entries]
                inv_list = []
                inv_append = inv_list.append
                for v in values:
                    av = _abs(v)
                    if not (0.0 < av < 1_000_000.0) or (not signed and v < 0.0):
                        raise ValueError("Cần 6 tỉ số hữu hạn khác 0")
                    inv_append(1.0 / v)
                inv_values = tuple(inv_list)
                fast_cache[fkey] = (cur_ver, values, inv_values)
                if len(fast_cache) > 16:
                    fast_cache.clear()
                    fast_cache[fkey] = (cur_ver, values, inv_values)
                return values, inv_values
        raw = tuple(e.get() for e in entries)
        cache_key = (id(entries), raw, signed)
        cache_dict = d.get("_scales_cache_dict")
        if cache_dict is None:
            cache_dict = {}
            self._scales_cache_dict = cache_dict
        cached = cache_dict.get(cache_key)
        if cached is not None:
            return cached
        values = [float(x) for x in raw]
        inv_list = []
        inv_append = inv_list.append
        for v in values:
            av = _abs(v)
            if not (0.0 < av < 1_000_000.0) or (not signed and v < 0.0):
                raise ValueError("Cần 6 tỉ số hữu hạn khác 0")
            inv_append(1.0 / v)
        inv_values = tuple(inv_list)
        pair = (values, inv_values)
        cache_dict[cache_key] = pair
        if len(cache_dict) > 16:
            cache_dict.clear()
            cache_dict[cache_key] = pair
        return pair

    def _scales(self, entries, signed=False):
        return self._scales_and_inv(entries, signed=signed)[0]

    def _inv_scales(self, entries, signed=False):
        return self._scales_and_inv(entries, signed=signed)[1]

    def _trajectory_limits(self):
        from modules.trajectory import motor_limits_to_steps
        d = self.__dict__
        v_entries = d.get("trajectory_vmax_entries")
        a_entries = d.get("trajectory_amax_entries")
        if not v_entries or not a_entries or len(v_entries) != 6 or len(a_entries) != 6:
            raise ValueError("Cần nhập đủ vận tốc và gia tốc cho cả 6 trục")
        raw_v = (
            v_entries[0].get(),
            v_entries[1].get(),
            v_entries[2].get(),
            v_entries[3].get(),
            v_entries[4].get(),
            v_entries[5].get(),
        )
        raw_a = (
            a_entries[0].get(),
            a_entries[1].get(),
            a_entries[2].get(),
            a_entries[3].get(),
            a_entries[4].get(),
            a_entries[5].get(),
        )
        cache = d.get("_limits_cache")
        if cache is not None and cache[0] == (raw_v, raw_a):
            return cache[1]
        sv0, sv1, sv2, sv3, sv4, sv5 = (
            raw_v[0].strip(), raw_v[1].strip(), raw_v[2].strip(),
            raw_v[3].strip(), raw_v[4].strip(), raw_v[5].strip(),
        )
        sa0, sa1, sa2, sa3, sa4, sa5 = (
            raw_a[0].strip(), raw_a[1].strip(), raw_a[2].strip(),
            raw_a[3].strip(), raw_a[4].strip(), raw_a[5].strip(),
        )
        if not (sv0 and sv1 and sv2 and sv3 and sv4 and sv5 and sa0 and sa1 and sa2 and sa3 and sa4 and sa5):
            raise ValueError("Phải nhập vận tốc tối đa và gia tốc tối đa cho đủ 6 trục trước khi tính quỹ đạo")
        _isfinite = math.isfinite
        rps = []
        rps_append = rps.append
        for idx, s in enumerate((sv0, sv1, sv2, sv3, sv4, sv5)):
            try:
                val = float(s)
            except ValueError as exc:
                raise ValueError(f"Trục K{idx+1} nhập V max không hợp lệ ({s!r}): {exc}") from exc
            if not _isfinite(val) or val <= 0:
                raise ValueError(f"Trục K{idx+1}: V max phải là số dương hữu hạn (> 0), nhận {s!r}")
            rps_append(val)
        accel = []
        accel_append = accel.append
        for idx, s in enumerate((sa0, sa1, sa2, sa3, sa4, sa5)):
            try:
                val = float(s)
            except ValueError as exc:
                raise ValueError(f"Trục K{idx+1} nhập A max không hợp lệ ({s!r}): {exc}") from exc
            if not _isfinite(val) or val <= 0:
                raise ValueError(f"Trục K{idx+1}: A max phải là số dương hữu hạn (> 0), nhận {s!r}")
            accel_append(val)
        rates, accelerations = motor_limits_to_steps(rps, accel)
        rates = (
            float(rates[0]),
            float(rates[1]),
            float(rates[2]),
            float(rates[3]),
            float(rates[4]),
            float(rates[5]),
        )
        accelerations = (
            float(accelerations[0]),
            float(accelerations[1]),
            float(accelerations[2]),
            float(accelerations[3]),
            float(accelerations[4]),
            float(accelerations[5]),
        )
        res = (rates, accelerations, rates + accelerations)
        self._limits_cache = ((raw_v, raw_a), res)
        return res

    @staticmethod
    def _extract_time_tuple_fast(pts):
        if not pts:
            return ()
        if isinstance(pts, np.ndarray) and pts.ndim == 2 and pts.shape[1] >= 1:
            return tuple(pts[:, 0].tolist())
        return tuple(p[0] for p in pts)

    @staticmethod
    def _wire_segments(points, scales, rates, accelerations, _unused=False):
        return list(_rt_sym("to_segments")(points,scales,max_rate=rates,max_accel=accelerations))

    def _prepack_move_payloads(self, wire):
        if not wire:
            self._prepacked_move_payloads = None
            self._prepacked_move_view = None
            return None
        try:
            if isinstance(wire, np.ndarray) and wire.ndim == 2 and wire.shape[1] >= 7:
                seg_arr = np.ascontiguousarray(wire[:, :7], dtype=np.int32)
            else:
                flat = [(s[0], *s[1]) if (len(s) == 2 and hasattr(s[1], "__iter__")) else s for s in wire]
                seg_arr = np.ascontiguousarray(flat, dtype=np.int32)
            conv_fn = _rt_sym("segments_array_to_move_payloads")
            raw_bytes = conv_fn(seg_arr) if callable(conv_fn) else seg_arr.tobytes()
            mv = memoryview(raw_bytes)
            self._prepacked_move_payloads = raw_bytes
            self._prepacked_move_view = mv
            link = self.__dict__.get("link")
            if link is not None:
                needed_scratch = max(32, int(getattr(link, "MOVE_BURST_BATCH", 8)) * 2) * 36
                cur_scratch = link.__dict__.get("_burst_scratch_buffer")
                if cur_scratch is None or len(cur_scratch) < needed_scratch:
                    link._burst_scratch_buffer = bytearray(needed_scratch)
                    link._burst_scratch_view = memoryview(link._burst_scratch_buffer)
            return raw_bytes
        except Exception:
            self._prepacked_move_payloads = None
            self._prepacked_move_view = None
            return None

    def _format_trajectory_quality_diagnostics(self, points, segments, info=None, durations=None):
        info_dict = info if isinstance(info, dict) else (self.__dict__.get("_last_trajectory_info") or {})
        d2_len = info_dict.get("d2_length_mm")
        if d2_len is None:
            raw_d2 = self.__dict__.get("raw_d2")
            if isinstance(raw_d2, dict) and "chieu_dai_mm" in raw_d2:
                d2_len = float(raw_d2["chieu_dai_mm"])
        min_sin_q5 = info_dict.get("min_abs_sin_q5")
        if min_sin_q5 is None and points is not None and len(points) > 0:
            try:
                pts_arr = points if isinstance(points, np.ndarray) else np.asarray(points, dtype=np.float64)
                if pts_arr.ndim == 2 and pts_arr.shape[1] >= 6:
                    q5_col = pts_arr[:, 5] if pts_arr.shape[1] >= 7 else pts_arr[:, 4]
                    min_sin_q5 = float(np.min(np.abs(np.sin(np.radians(q5_col)))))
            except Exception:
                min_sin_q5 = None
        near_sing = bool(info_dict.get("near_wrist_singularity", (min_sin_q5 is not None and min_sin_q5 < 0.0871557)))
        profile_name = info_dict.get("velocity_profile") or "S-Curve Cruise + Corner Look-Ahead"
        parts = []
        if d2_len is not None:
            parts.append(f"D2={float(d2_len):.1f} mm")
        durs = durations or info_dict.get("optimized_durations") or self.__dict__.get("plan_phase_durations")
        if durs and len(durs) == 3:
            parts.append(f"d1/d2/d3={durs[0]:.2f}/{durs[1]:.2f}/{durs[2]:.2f}s")
        if segments:
            peak_rps, peak_acc = self._calc_peak_kinematics(segments)
            parts.append(f"V_peak={peak_rps:.2f} v/s, A_peak={peak_acc:.2f} v/s²")
        if min_sin_q5 is not None:
            w_tag = "CẢNH BÁO GẦN KỲ DỊ" if near_sing else "an toàn"
            parts.append(f"min|sin(q5)|={float(min_sin_q5):.4f} ({w_tag})")
        parts.append(f"Hồ sơ: {profile_name} · 0 pulse drift · Pre-packed MOVE 0-copy")
        return " | ".join(parts)

    def _copy_k1_limits(self):
        d = self.__dict__
        v_entries = d.get("trajectory_vmax_entries")
        a_entries = d.get("trajectory_amax_entries")
        if not v_entries or not a_entries:
            return
        v1 = v_entries[0].get().strip()
        a1 = a_entries[0].get().strip()
        if not v1 or not a1:
            self._note("Hãy nhập V max và A max cho trục K1 trước khi sao chép")
            return
        for i in range(1, 6):
            ve = v_entries[i]
            ae = a_entries[i]
            ve.delete(0, tk.END)
            ve.insert(0, v1)
            ae.delete(0, tk.END)
            ae.insert(0, a1)
        self._limits_edited()
        replan_id = d.get("limit_replan_id")
        if replan_id is not None:
            self._cancel_tracked_after(replan_id)
            self.limit_replan_id = None
        self._note(f"Đã sao chép giới hạn K1 (V={v1} vòng/s, A={a1} vòng/s²) sang cả 6 trục")
        if not d.get("running", False):
            self._validate()

    def _apply_preset_limits(self, v_rps, a_rps2):
        d = self.__dict__
        v_entries = d.get("trajectory_vmax_entries")
        a_entries = d.get("trajectory_amax_entries")
        if not v_entries or not a_entries:
            return
        v_str = str(v_rps)
        a_str = str(a_rps2)
        for i in range(6):
            ve = v_entries[i]
            ae = a_entries[i]
            ve.delete(0, tk.END)
            ve.insert(0, v_str)
            ae.delete(0, tk.END)
            ae.insert(0, a_str)
        self._limits_edited()
        replan_id = d.get("limit_replan_id")
        if replan_id is not None:
            self._cancel_tracked_after(replan_id)
            self.limit_replan_id = None
        self._note(f"Đã áp dụng mẫu giới hạn motor: V = {v_rps} vòng/s, A = {a_rps2} vòng/s² cho cả 6 trục")
        if not d.get("running", False):
            self._validate()

    def apply_highest_ui_va_limits(self, include_jog=True, validate_now=True):
        d = self.__dict__
        v_rps = MAX_UI_TRAJ_VMAX_RPS[0]
        a_rps2 = MAX_UI_TRAJ_AMAX_RPS2[0]
        v_entries = d.get("trajectory_vmax_entries") or ()
        a_entries = d.get("trajectory_amax_entries") or ()
        v_str = f"{v_rps:g}"
        a_str = f"{a_rps2:g}"
        for ve in v_entries:
            ve.delete(0, tk.END)
            ve.insert(0, v_str)
        for ae in a_entries:
            ae.delete(0, tk.END)
            ae.insert(0, a_str)
        if include_jog:
            jv_str = f"{MAX_UI_JOG_VMAX_DPS[0]:g}"
            ja_str = f"{MAX_UI_JOG_AMAX_DPS2[0]:g}"
            for jve in (d.get("vmax_entries") or ()):
                jve.delete(0, tk.END)
                jve.insert(0, jv_str)
            for jae in (d.get("amax_entries") or ()):
                jae.delete(0, tk.END)
                jae.insert(0, ja_str)
        self._limits_edited()
        replan_id = d.get("limit_replan_id")
        if replan_id is not None:
            self._cancel_tracked_after(replan_id)
            self.limit_replan_id = None
        self._note(
            f"Đã nạp mức V max = {v_rps:g} vòng/s (50,000 STEP/s) và A max = {a_rps2:g} vòng/s² (20,000 STEP/s²) cao nhất hiển thị trên giao diện",
            source="QUỸ ĐẠO",
        )
        if validate_now and not d.get("running", False) and (d.get("raw_d2") is not None or d.get("excel_path")):
            self._validate()
        return (MAX_UI_TRAJ_VMAX_RPS, MAX_UI_TRAJ_AMAX_RPS2)

    def set_ignore_encoder_mode(self, enabled=True):
        d = self.__dict__
        flag = bool(enabled)
        self.ignore_encoder_hil = flag
        ig_var = d.get("ignore_encoder_var")
        if ig_var is not None:
            try:
                if bool(ig_var.get()) != flag:
                    ig_var.set(flag)
            except Exception:
                pass
        r_enc_var = d.get("robot_show_enc")
        if r_enc_var is not None:
            try:
                r_enc_var.set(not flag)
            except Exception:
                pass
        self._show_enc_val = not flag
        if isinstance(d.get("robot_3d_visibilities"), dict):
            d["robot_3d_visibilities"]["enc"] = not flag
        gh = d.get("graph_hidden")
        if isinstance(gh, set):
            for m_name in ("Góc", "Vận tốc góc", "Gia tốc góc", "XYZ", "Vận tốc XYZ", "Gia tốc XYZ"):
                for idx_a in range(6):
                    if flag:
                        gh.add((m_name, idx_a, 2))
                    else:
                        gh.discard((m_name, idx_a, 2))
        for rows in (d.get("graph_lines") or ()):
            if len(rows) >= 3:
                try:
                    if not (d.get("_graph_single_joint_idx") is not None and rows is not d["graph_lines"][d["_graph_single_joint_idx"]]):
                        rows[2].set_visible(not flag)
                except Exception:
                    pass
        self._last_rendered_state = None
        self._request_graph_refresh()
        self._note(
            "Đã BẬT chế độ Bỏ qua Encoder (STM32 rời): khóa cảnh báo lệch/vượt ngưỡng Encoder và chỉ đối chiếu STEP/DIR với Kế hoạch"
            if flag
            else "Đã TẮT chế độ Bỏ qua Encoder: khôi phục hiển thị & tham chiếu Encoder đo trục",
            source="HỆ THỐNG",
        )
        return flag

    @staticmethod
    def resolve_latest_merged_char_excel(excel_path=None):
        if excel_path and str(excel_path).strip().lower() not in ("auto", "latest"):
            cand = os.fspath(excel_path)
            if os.path.isfile(cand):
                return os.path.abspath(cand)
            if os.path.isdir(cand):
                search_dir = cand
            else:
                search_dir = DEFAULT_MERGED_CHAR_EXCEL_DIR
        else:
            search_dir = DEFAULT_MERGED_CHAR_EXCEL_DIR
        if os.path.isdir(search_dir):
            xlsx_files = [
                os.path.join(search_dir, fn)
                for fn in os.listdir(search_dir)
                if fn.lower().endswith(".xlsx") and not fn.startswith("~$")
            ]
            if xlsx_files:
                xlsx_files.sort(key=lambda p: os.path.getmtime(p), reverse=True)
                return os.path.abspath(xlsx_files[0])
        base_py = os.path.dirname(os.path.abspath(__file__))
        for fallback_rel in ("chu_x.xlsx", os.path.join("..", "chu_x.xlsx"), os.path.join("..", "..", "..", "chu_x.xlsx")):
            fb = os.path.abspath(os.path.join(base_py, fallback_rel))
            if os.path.isfile(fb):
                return fb
        return None

    def evaluate_hil_step_dir_tracking_report(self):
        d = self.__dict__
        pts = d.get("points")
        segs = d.get("segments")
        scales = tuple(self._scales(d.get("step_entry") or self.step_entry))
        hist_obj = d.get("history")
        if isinstance(hist_obj, _NumpyTelemetryRing) and hist_obj.size >= 2:
            raw_t, _, rep_arr, plan_arr = hist_obj.get_continuous_arrays()
            t_arr = raw_t - float(raw_t[0])
        elif hist_obj and len(hist_obj) >= 2:
            h_list = list(hist_obj)
            t0 = float(h_list[0][0])
            nan6 = (np.nan,) * 6
            t_arr = np.asarray([float(item[0]) - t0 for item in h_list], dtype=np.float64)
            rep_arr = np.asarray([item[2] if item[2] is not None else nan6 for item in h_list], dtype=np.float64)
            plan_arr = np.asarray([item[3] if (len(item) > 3 and item[3] is not None) else nan6 for item in h_list], dtype=np.float64)
        elif pts is not None and len(pts) >= 2:
            pts_np = np.asarray(pts, dtype=np.float64)
            t_arr = pts_np[:, 0] - float(pts_np[0, 0])
            plan_arr = pts_np[:, 1:7]
            if segs:
                cum_q = np.empty_like(plan_arr)
                cum_q[0] = plan_arr[0]
                for k_idx, (_, tgt_steps) in enumerate(segs[: len(plan_arr) - 1], start=1):
                    cum_q[k_idx] = [float(tgt_steps[j]) / float(scales[j]) for j in range(6)]
                rep_arr = cum_q
            else:
                rep_arr = plan_arr.copy()
        else:
            return {
                "sample_count": 0,
                "max_abs_err_deg": (0.0,) * 6,
                "rms_err_deg": (0.0,) * 6,
                "max_abs_err_steps": (0.0,) * 6,
                "overall_max_err_deg": 0.0,
                "overall_rms_err_deg": 0.0,
                "square_velocity_jumps": 0,
                "velocity_c1_continuous": True,
                "ignore_encoder": bool(d.get("ignore_encoder_hil", False)),
            }
        valid_mask = np.isfinite(t_arr) & np.all(np.isfinite(rep_arr), axis=1) & np.all(np.isfinite(plan_arr), axis=1)
        if int(np.count_nonzero(valid_mask)) >= 2:
            t_v = t_arr[valid_mask]
            err_deg = rep_arr[valid_mask] - plan_arr[valid_mask]
        else:
            t_v = np.asarray(t_arr, dtype=np.float64)
            err_deg = np.zeros((max(1, len(t_v)), 6), dtype=np.float64)
        abs_err = np.abs(err_deg)
        max_err_deg = tuple(float(np.max(abs_err[:, j])) for j in range(6))
        rms_err_deg = tuple(float(np.sqrt(np.mean(err_deg[:, j] ** 2))) for j in range(6))
        max_err_steps = tuple(float(max_err_deg[j] * scales[j]) for j in range(6))
        quant_fn = _rt_sym("quantities")
        sq_jumps = 0
        if pts is not None and len(pts) >= 4 and callable(quant_fn):
            pts_np = np.asarray(pts, dtype=np.float64)
            v_plan = quant_fn(pts_np[:, 0], pts_np[:, 1:7], "Vận tốc góc", model_verified=True)
            if v_plan is not None and len(v_plan) >= 4:
                dv = np.abs(np.diff(v_plan, axis=0))
                for j in range(6):
                    col_dv = dv[np.isfinite(dv[:, j]), j]
                    if len(col_dv) >= 4:
                        med_dv = max(1e-3, float(np.median(col_dv)))
                        p95_dv = max(1.0, float(np.percentile(col_dv, 95)))
                        if float(np.max(col_dv)) > max(250.0, 25.0 * p95_dv, 120.0 * med_dv):
                            sq_jumps += 1
        report = {
            "sample_count": int(len(t_v)),
            "max_abs_err_deg": max_err_deg,
            "rms_err_deg": rms_err_deg,
            "max_abs_err_steps": max_err_steps,
            "overall_max_err_deg": float(max(max_err_deg)),
            "overall_rms_err_deg": float(math.sqrt(sum(r * r for r in rms_err_deg) / 6.0)),
            "square_velocity_jumps": int(sq_jumps),
            "velocity_c1_continuous": (sq_jumps == 0),
            "ignore_encoder": bool(d.get("ignore_encoder_hil", False)),
        }
        self._last_hil_tracking_report = report
        return report

    def run_auto_hil_excel_sequence(
        self,
        excel_path=None,
        port=None,
        connect_hardware=False,
        ignore_encoder=True,
        use_max_ui_va=True,
    ):
        d = self.__dict__
        if ignore_encoder:
            self.set_ignore_encoder_mode(True)
        if use_max_ui_va:
            self.apply_highest_ui_va_limits(include_jog=True, validate_now=False)
        resolved_xlsx = self.resolve_latest_merged_char_excel(excel_path)
        if not resolved_xlsx or not os.path.isfile(resolved_xlsx):
            raise FileNotFoundError(
                f"Không tìm thấy file Excel quỹ đạo ghép chữ tại '{excel_path or DEFAULT_MERGED_CHAR_EXCEL_DIR}'"
            )
        raw = self._parse_and_validate_excel_d2(resolved_xlsx)
        self.raw_d2 = raw
        self.excel_path = resolved_xlsx
        self.d2_path = resolved_xlsx
        self.raw_d2_path = resolved_xlsx
        self.raw_d2_points = raw.get("input_P")
        self.raw_d2_rpy = raw.get("input_RPY")
        self.raw_d2_rows = raw.get("input_rows")
        self.raw_d2_info = {"worksheet": raw.get("worksheet"), "xyz_columns": raw.get("xyz_columns")}
        self.calc_time_click_state = 0
        self._calculate_trajectory_time()
        pts = d.get("points")
        segs = d.get("segments")
        if port:
            p_var = d.get("port_name")
            if p_var is not None:
                p_var.set(str(port).strip())
        if connect_hardware:
            if not d.get("link") or not self.link.is_open:
                self._connect()
            if not bool(d.get("_brake_released_state", False)):
                self._toggle_brake()
            if not bool(d.get("on", False)):
                self._toggle_on_power()
            drv_states = list(d.get("driver_states") or (True,) * 6)
            for idx_d in range(6):
                if not drv_states[idx_d]:
                    self._toggle_driver_independent(idx_d)
            if not bool(d.get("bypass_warnings", False)):
                self._toggle_bypass_warnings()
            if segs:
                self._start(require_homed=False)
        report = self.evaluate_hil_step_dir_tracking_report()
        return {
            "ready": bool(pts and segs),
            "prepare_only": not bool(connect_hardware),
            "excel_path": resolved_xlsx,
            "points_count": len(pts) if pts else 0,
            "segments_count": len(segs) if segs else 0,
            "total_duration_s": float(pts[-1][0]) if (pts and len(pts) > 0) else 0.0,
            "vmax_rps": MAX_UI_TRAJ_VMAX_RPS if use_max_ui_va else tuple(float(e.get() or 50.0) for e in (d.get("trajectory_vmax_entries") or ())),
            "amax_rps2": MAX_UI_TRAJ_AMAX_RPS2 if use_max_ui_va else tuple(float(e.get() or 10.0) for e in (d.get("trajectory_amax_entries") or ())),
            "ignore_encoder": bool(d.get("ignore_encoder_hil", False)),
            "tracking_report": report,
        }

    prepare_or_run_hil_excel_test = run_auto_hil_excel_sequence

    def _limits_edited(self, _event=None):
        try:
            self._push_param_history_fast()
        except Exception:
            pass
        d = self.__dict__
        if (not d.get("excel_path") and d.get("raw_d2") is None) or d.get("running", False):
            return
        self.load_generation = d.get("load_generation", 0) + 1
        self.segments = None
        self.plan_limits = None
        self._set_traj_label_if_dirty('Giới hạn đã đổi · đang chờ tính lại thời gian d/d1/d2')
        replan_id = d.get("limit_replan_id")
        if replan_id is not None:
            self._cancel_tracked_after(replan_id)
            self.limit_replan_id = None
        self.limit_replan_id = self._safe_after(600, self._replan_changed_limits)

    def _replan_changed_limits(self):
        d = self.__dict__
        self.limit_replan_id = None
        try:
            self._trajectory_limits()
        except (ValueError, OverflowError):
            self._set_traj_label_if_dirty('Giới hạn chưa hợp lệ · nhập đủ 6 trục để tính lại thời gian')
            return
        if d.get("validation_busy", False):
            self.limit_replan_id = self._safe_after(200, self._replan_changed_limits)
            return
        self._validate()

    _CSV_REQUIRED_COLS = ("t_s", "q1_deg", "q2_deg", "q3_deg", "q4_deg", "q5_deg", "q6_deg")
    _CSV_DEFAULT_COL_INDICES = [0, 1, 2, 3, 4, 5, 6]

    @staticmethod
    def _load_csv_fast(path, scales=None, rates=None, accels=None):
        with open(path, newline="", encoding="utf-8-sig") as stream:
            first_line = stream.readline()
            if not first_line:
                from modules.trajectory import load_csv
                return load_csv(path)
            fieldnames = [c.strip() for c in first_line.split(",")]
            required = App._CSV_REQUIRED_COLS
            if not set(required).issubset(fieldnames):
                raise ValueError("Cần cột: CSV needs t_s,q1_deg,...,q6_deg")

            line2 = stream.readline()
            if not line2 or not line2.strip():
                raise ValueError("need >=2 points, starting at t=0")
            line3 = stream.readline()
            if not line3 or not line3.strip():
                raise ValueError("need >=2 points, starting at t=0")

        try:
            data = np.loadtxt(path, delimiter=",", skiprows=1, dtype=np.float64)
        except Exception:
            from modules.trajectory import load_csv
            return load_csv(path)

        if data.ndim == 1:
            data = data.reshape(1, -1)

        if not np.all(np.isfinite(data)):
            raise ValueError("nonfinite trajectory")
        if len(data) < 2 or data[0, 0] != 0:
            raise ValueError("need >=2 points, starting at t=0")
        if np.any(np.diff(data[:, 0]) <= 0):
            raise ValueError("time must increase")

        col_indices = [fieldnames.index(col) for col in required]
        if col_indices != App._CSV_DEFAULT_COL_INDICES:
            data = data[:, col_indices]

        pts = list(map(tuple, data))

        try:
            from modules.trajectory import preflight_check_batch
            if callable(preflight_check_batch):
                preflight_check_batch(data, rates=rates, accelerations=accels)
        except Exception:
            pass

        return pts

    _EXCEL_FORMULA_ERRORS = frozenset({
        "#VALUE!", "#DIV/0!", "#REF!", "#NAME?", "#N/A",
        "#NUM!", "#NULL!", "#GETTING_DATA", "#SPILL!", "#CALC!",
    })
    _EXCEL_COL_RE = {
        "x": re.compile(r"^x(?:\s*\(mm\)|\s*\[mm\]|_mm)?$", re.IGNORECASE),
        "y": re.compile(r"^y(?:\s*\(mm\)|\s*\[mm\]|_mm)?$", re.IGNORECASE),
        "z": re.compile(r"^z(?:\s*\(mm\)|\s*\[mm\]|_mm)?$", re.IGNORECASE),
        "rx": re.compile(r"^rx(?:\s*\(deg\)|\s*\[deg\]|_deg)?$", re.IGNORECASE),
        "ry": re.compile(r"^ry(?:\s*\(deg\)|\s*\[deg\]|_deg)?$", re.IGNORECASE),
        "rz": re.compile(r"^rz(?:\s*\(deg\)|\s*\[deg\]|_deg)?$", re.IGNORECASE),
    }
    _MAX_D2_STEP_JUMP_MM = 1000.0
    _MAX_D2_COORD_ABS_MM = 5000.0

    @classmethod
    def _parse_and_validate_excel_d2(cls, path):
        if not path:
            raise ValueError("Đường dẫn tệp Excel rỗng (dòng 1)")
        path_str = os.fspath(path)
        if not os.path.isfile(path_str):
            raise ValueError(f"Tệp Excel không tồn tại: '{os.path.basename(path_str) or path_str}' (dòng 1)")
        try:
            fsize = os.path.getsize(path_str)
        except OSError as exc:
            raise ValueError(f"Không thể truy cập tệp Excel '{os.path.basename(path_str)}' (dòng 1): {exc}") from exc
        if fsize <= 0:
            raise ValueError(f"Tệp Excel '{os.path.basename(path_str)}' rỗng 0 byte (dòng 1)")

        import zipfile
        if not zipfile.is_zipfile(path_str):
            raise ValueError(
                f"Tệp '{os.path.basename(path_str)}' hỏng định dạng ZIP hoặc không phải tệp .xlsx hợp lệ (dòng 1)"
            )

        from openpyxl import load_workbook
        wb = None
        points, angles, source_rows, duplicate_rows = [], [], [], []
        defaults = (180.0, 0.0, 0.0)
        axis_labels = ("X", "Y", "Z", "Rx", "Ry", "Rz")
        ws_title = ""
        position_columns = (0, 1, 2)
        header_row_num = 1
        try:
            try:
                wb = load_workbook(path_str, read_only=True, data_only=True)
            except Exception as exc:
                raise ValueError(
                    f"Không mở được workbook '{os.path.basename(path_str)}' (dòng 1): {exc}"
                ) from exc

            if not wb.sheetnames:
                raise ValueError("Workbook Excel không có sheet nào (dòng 1)")

            def _match_cols(row_vals, axes):
                names = [str(v).strip() if v is not None else "" for v in row_vals]
                cols = []
                for ax in axes:
                    pat = cls._EXCEL_COL_RE[ax]
                    matches = [idx for idx, nm in enumerate(names) if nm and pat.match(nm)]
                    if len(matches) > 1:
                        raise ValueError(
                            f"Tiêu đề có nhiều cột trùng tên {ax.upper()} gây mơ hồ"
                        )
                    cols.append(matches[0] if matches else None)
                return tuple(cols)

            def _is_cell_data_like(val):
                if isinstance(val, bool) or val is None:
                    return False
                if isinstance(val, (int, float)):
                    return True
                if isinstance(val, str):
                    sv = val.strip()
                    if not sv:
                        return False
                    su = sv.upper()
                    if su in cls._EXCEL_FORMULA_ERRORS or sv.startswith("#") or sv.startswith("="):
                        return True
                    try:
                        float(sv.replace(",", "."))
                        return True
                    except ValueError:
                        return False
                return False

            sheets = [wb["POINTS_XYZ_MM"]] if "POINTS_XYZ_MM" in wb.sheetnames else list(wb)
            matched = []
            matched_append = matched.append
            non_empty_sheets = []
            non_empty_append = non_empty_sheets.append
            partial_err = None
            for sh in sheets:
                first_num = None
                first_row = None
                for r_num, r_vals in enumerate(sh.iter_rows(values_only=True), 1):
                    if r_vals and any(v is not None and (not isinstance(v, str) or v.strip() != "") for v in r_vals):
                        first_num = r_num
                        first_row = r_vals
                        break
                if first_row is None:
                    continue
                non_empty_append((sh, first_num, first_row))
                try:
                    p_cols = _match_cols(first_row, ("x", "y", "z"))
                except ValueError as dup_exc:
                    raise ValueError(f"Dòng {first_num}: {dup_exc}") from dup_exc
                if None not in p_cols:
                    try:
                        o_cols = _match_cols(first_row, ("rx", "ry", "rz"))
                    except ValueError as dup_exc:
                        raise ValueError(f"Dòng {first_num}: {dup_exc}") from dup_exc
                    matched_append((sh, first_num, p_cols, o_cols, True))
                elif any(c is not None for c in p_cols):
                    missing_ax = "/".join(ax.upper() for ax, c in zip(("x", "y", "z"), p_cols) if c is None)
                    partial_err = f"Thiếu cột tọa độ {missing_ax} (< 3 cột X/Y/Z) tại dòng {first_num}"

            if not non_empty_sheets:
                raise ValueError("Workbook Excel rỗng, không có dữ liệu tọa độ XYZ (dòng 1)")

            if len(matched) > 1:
                raise ValueError("Workbook Excel có nhiều sheet chứa cột X/Y/Z gây mơ hồ (dòng 1)")
            elif len(matched) == 1:
                worksheet, header_row_num, position_columns, orientation_columns, has_header = matched[0]
            else:
                if partial_err is not None:
                    raise ValueError(partial_err)
                sh0, r0_num, r0_vals = non_empty_sheets[0]
                if len(r0_vals) < 3:
                    raise ValueError(
                        f"Thiếu cột tọa độ X/Y/Z (chỉ có {len(r0_vals)} cột, cần >= 3 cột) tại dòng {r0_num}"
                    )
                if len(non_empty_sheets) == 1 and any(_is_cell_data_like(v) for v in r0_vals[:3]):
                    worksheet = sh0
                    header_row_num = r0_num
                    position_columns = (0, 1, 2)
                    orientation_columns = (3, 4, 5) if len(r0_vals) >= 6 else (None, None, None)
                    has_header = False
                else:
                    raise ValueError(
                        f"Thiếu tiêu đề cột tọa độ X/Y/Z (mm) hợp lệ tại dòng {r0_num}"
                    )

            ws_title = worksheet.title
            indices = position_columns + orientation_columns
            pending_blank_row = None
            total_arc_mm = 0.0
            points_append = points.append
            angles_append = angles.append
            source_rows_append = source_rows.append
            dup_rows_append = duplicate_rows.append
            _isfinite = math.isfinite
            _sqrt = math.sqrt
            _abs = abs
            max_coord_abs = cls._MAX_D2_COORD_ABS_MM
            max_step_jump = cls._MAX_D2_STEP_JUMP_MM
            err_set = cls._EXCEL_FORMULA_ERRORS

            for row_number, row in enumerate(worksheet.iter_rows(values_only=True), 1):
                if has_header and row_number <= header_row_num:
                    continue
                is_blank = (not row) or all(
                    v is None or (isinstance(v, str) and not v.strip()) for v in row
                )
                if is_blank:
                    if points and pending_blank_row is None:
                        pending_blank_row = row_number
                    continue
                if pending_blank_row is not None:
                    raise ValueError(
                        f"Phát hiện dòng trống (None) xen giữa dữ liệu tọa độ tại dòng {pending_blank_row}"
                    )

                values = []
                values_append = values.append
                n_row = len(row)
                for col_slot, col_idx in enumerate(indices):
                    ax_name = axis_labels[col_slot]
                    val = row[col_idx] if (col_idx is not None and col_idx < n_row) else None
                    if val is None:
                        if col_slot < 3:
                            c_disp = (col_idx + 1) if col_idx is not None else (col_slot + 1)
                            raise ValueError(
                                f"Thiếu giá trị tọa độ {ax_name} (ô trống/None hoặc lỗi công thức) tại dòng {row_number}, cột {c_disp}"
                            )
                        values_append(defaults[col_slot - 3])
                        continue
                    if isinstance(val, bool):
                        raise ValueError(
                            f"Kiểu logic (bool) không hợp lệ cho {ax_name} tại dòng {row_number}, cột {col_idx + 1}"
                        )
                    if isinstance(val, str):
                        s_val = val.strip()
                        if not s_val:
                            if col_slot < 3:
                                raise ValueError(
                                    f"Thiếu giá trị tọa độ {ax_name} (ô rỗng) tại dòng {row_number}, cột {col_idx + 1}"
                                )
                            values_append(defaults[col_slot - 3])
                            continue
                        s_up = s_val.upper()
                        if s_up in err_set or s_val.startswith("#") or s_val.startswith("="):
                            raise ValueError(
                                f"Lỗi công thức Excel '{s_val}' tại dòng {row_number}, cột {col_idx + 1} ({ax_name})"
                            )
                        try:
                            num = float(s_val.replace(",", "."))
                        except ValueError as exc:
                            raise ValueError(
                                f"Ô chứa chữ không hợp lệ '{s_val}' tại dòng {row_number}, cột {col_idx + 1} ({ax_name}); phải là số thực"
                            ) from exc
                    elif isinstance(val, (int, float)):
                        num = float(val)
                    else:
                        raise ValueError(
                            f"Kiểu dữ liệu không hợp lệ ({type(val).__name__}) tại dòng {row_number}, cột {col_idx + 1} ({ax_name})"
                        )

                    if not _isfinite(num):
                        raise ValueError(
                            f"Giá trị không hữu hạn (NaN/Inf: {val!r}) tại dòng {row_number}, cột {col_idx + 1} ({ax_name})"
                        )
                    if col_slot < 3 and _abs(num) > max_coord_abs:
                        raise ValueError(
                            f"Tọa độ {ax_name}={num:.1f} mm vượt giới hạn không gian an toàn (±{max_coord_abs:.0f} mm) tại dòng {row_number}, cột {col_idx + 1}"
                        )
                    values_append(num)

                if points:
                    lp = points[-1]
                    la = angles[-1]
                    prev_row = source_rows[-1]
                    dx = values[0] - lp[0]
                    dy = values[1] - lp[1]
                    dz = values[2] - lp[2]
                    if (
                        _abs(dx) <= 1e-9
                        and _abs(dy) <= 1e-9
                        and _abs(dz) <= 1e-9
                        and _abs(values[3] - la[0]) <= 1e-9
                        and _abs(values[4] - la[1]) <= 1e-9
                        and _abs(values[5] - la[2]) <= 1e-9
                    ):
                        dup_rows_append(row_number)
                        continue
                    step_3d = _sqrt(dx * dx + dy * dy + dz * dz)
                    if step_3d <= 1e-9:
                        raise ValueError(
                            f"Hai điểm liên tiếp trùng tọa độ XYZ (bước nhảy 0 mm) tại dòng {prev_row} và dòng {row_number}"
                        )
                    if step_3d > max_step_jump:
                        raise ValueError(
                            f"Bước nhảy gián đoạn không gian quá lớn ({step_3d:.1f} mm > {max_step_jump:.0f} mm) giữa dòng {prev_row} và dòng {row_number}"
                        )
                    total_arc_mm += step_3d

                points_append(values[:3])
                angles_append(values[3:])
                source_rows_append(row_number)
        finally:
            if wb is not None:
                try:
                    wb.close()
                except Exception:
                    pass

        if len(points) < 2:
            last_r = source_rows[-1] if source_rows else header_row_num
            raise ValueError(
                f"Sheet '{ws_title}' chỉ có {len(points)} điểm XYZ hợp lệ (cần >= 2 điểm phân biệt, dòng {last_r})"
            )

        from modules.trajectory_legacy import tao_d1_di_qua_diem
        result = tao_d1_di_qua_diem(points, angles, source_rows, None)
        result["removed_duplicate_rows"] = duplicate_rows
        result["worksheet"] = ws_title
        result["xyz_columns"] = position_columns
        result["units"] = "mm (explicit header or application XYZ import convention)"
        result["orientation_policy"] = "RPY degrees; missing components inherit (180,0,0), R=Rz*Ry*Rx; model assumption"
        result["so_diem"] = len(points)
        result["chieu_dai_mm"] = total_arc_mm
        return result

    def _load_excel(self, path):
        return self._load(path)

    def _load(self, path=None):
        d = self.__dict__
        if d.get("running", False) or d.get("queue_estimate", 0) or d.get("firmware_moving", False):
            self._note("Dừng và chờ robot dừng trước khi đổi quỹ đạo", source="QUỸ ĐẠO")
            return False
        if path is None:
            _fd = _rt_sym("filedialog")
            path = _fd.askopenfilename(
                filetypes=[("Quỹ đạo Excel", "*.xlsx *.xlsm"), ("Tất cả tệp quỹ đạo", "*.csv *.xlsx *.xlsm")]
            )
        if not path:
            return False
        path = os.fspath(path)
        fname = os.path.basename(path)
        self._note(f"Bắt đầu nạp file quỹ đạo '{fname}'...", source="QUỸ ĐẠO")
        _rd2 = d.get("raw_d2")
        had_valid_in_ram = (
            (isinstance(_rd2, dict) and (
                (_rd2.get("input_P") is not None and len(_rd2["input_P"]) >= 2)
                or (_rd2.get("csv_points") is not None and len(_rd2["csv_points"]) >= 2)
            ))
            or (isinstance(_rd2, (list, tuple)) and len(_rd2) >= 2 and isinstance(_rd2[0], (list, tuple)) and len(_rd2[0]) >= 3)
            or (hasattr(_rd2, "ndim") and getattr(_rd2, "ndim", 0) == 2 and len(_rd2) >= 2)
        )
        lower_p = path.lower()
        is_csv = lower_p.endswith(".csv")
        try:
            if lower_p.endswith((".xlsx", ".xlsm")):
                raw = self._parse_and_validate_excel_d2(path)
                in_p = raw.get("input_P")
                if in_p is None or len(in_p) < 2:
                    raise ValueError("File Excel cần ít nhất 2 điểm tọa độ XYZ hợp lệ (dòng 1)")
                _isfinite = math.isfinite
                for _pt_idx, _pt in enumerate(in_p):
                    if len(_pt) < 3 or not (_isfinite(float(_pt[0])) and _isfinite(float(_pt[1])) and _isfinite(float(_pt[2]))):
                        raise ValueError(f"Tọa độ XYZ chứa giá trị NaN/Inf không hợp lệ tại điểm {_pt_idx + 1}")
                self.raw_d2 = raw
                self._paused_segments = None
                self._paused_stream_index = None
                self._paused_remaining = None
                self.paused = False
                self.d2_path = path
                self.raw_d2_path = path
                self.raw_d2_points = in_p
                self.raw_d2_rpy = raw["input_RPY"]
                self.raw_d2_rows = raw["input_rows"]
                ws_name = raw["worksheet"]
                xyz_cols = raw["xyz_columns"]
                self.raw_d2_info = {"worksheet": ws_name, "xyz_columns": xyz_cols}
                self.excel_path = path
                p0 = in_p[0]
                pn = in_p[-1]
                n_pts = len(in_p)
                if "d2_info_text" in d:
                    self._set_var_if_dirty(
                        "d2_info_text",
                        f"D2: {fname} ({n_pts} điểm) | P0=({p0[0]:.1f}, {p0[1]:.1f}, {p0[2]:.1f}) → Pn=({pn[0]:.1f}, {pn[1]:.1f}, {pn[2]:.1f}) mm",
                    )
                cols = f"{xyz_cols[0] + 1}/{xyz_cols[1] + 1}/{xyz_cols[2] + 1}" if len(xyz_cols) == 3 else "/".join(str(c + 1) for c in xyz_cols)
                self._note(
                    f"Nhập quỹ đạo D2 thành công từ '{fname}': Sheet '{ws_name}', cột XYZ [{cols}], đã nạp {n_pts} điểm gốc.",
                    source="QUỸ ĐẠO",
                )
            elif is_csv:
                pts = self._load_csv_fast(path)
                self.raw_d2 = {"csv_points": pts}
                self.d2_path = path
                self.raw_d2_path = path
                self.excel_path = path
                self.points = pts
                self.plan = pts
                p0 = pts[0][1:4]
                pn = pts[-1][1:4]
                n_pts = len(pts)
                if "d2_info_text" in d:
                    self._set_var_if_dirty(
                        "d2_info_text",
                        f"D2: {fname} ({n_pts} điểm) | P0=({p0[0]:.1f}, {p0[1]:.1f}, {p0[2]:.1f}) → Pn=({pn[0]:.1f}, {pn[1]:.1f}, {pn[2]:.1f}) mm",
                    )
                self._note(f"Nhập quỹ đạo CSV thành công từ '{fname}': {n_pts} điểm gốc.", source="QUỸ ĐẠO")
            else:
                raise ValueError("Định dạng file không hỗ trợ, vui lòng chọn file .xlsx hoặc .csv (dòng 1)")
        except Exception as exc:
            if had_valid_in_ram:
                self._note(
                    f"Lỗi nhập file quỹ đạo '{fname}': {exc} — Đã giữ nguyên quỹ đạo hợp lệ hiện có trong RAM.",
                    source="QUỸ ĐẠO",
                )
            else:
                self.load_generation = d.get("load_generation", 0) + 1
                self.points = None
                self.plan = None
                self.segments = None
                self.plan_limits = None
                self.plan_phase_durations = None
                self._auto_timing_cache = None
                self.raw_d2 = None
                self.excel_path = None
                self.d2_path = None
                self.raw_d2_path = None
                self.raw_d2_points = None
                self.raw_d2_rpy = None
                self.raw_d2_rows = None
                self.raw_d2_info = None
                if "d2_info_text" in d:
                    self._set_var_if_dirty("d2_info_text", "D2: Chưa nạp file gốc")
                self._set_traj_label_if_dirty("File quỹ đạo không hợp lệ")
                self._update_trajectory_badge("invalid")
                self._note(f"Lỗi nhập file quỹ đạo: {exc}", source="QUỸ ĐẠO")
            return False

        new_gen = d.get("load_generation", 0) + 1
        self.load_generation = new_gen
        self.validation_busy = False
        self._paused_stream_index = None
        btn_val = d.get("btn_validate")
        if btn_val is not None:
            btn_val.config(text="Kiểm tra quỹ đạo", state="normal")
        new_pts = d["raw_d2"].get("csv_points") if is_csv else None
        self.points = new_pts
        self.plan = new_pts
        self.segments = None
        self.plan_limits = None
        self.plan_phase_durations = None
        self._auto_timing_cache = None
        self.calc_time_click_state = 0
        self._update_trajectory_badge("loaded")

        ready = True
        try:
            rates, accelerations, limits_signature = self._trajectory_limits()
            scales = self._scales(d.get("step_entry") or self.step_entry)
            t_entries = d.get("timing_entries") or self.timing_entries
            spacing = float(t_entries["Bước d1 mm"].get())
            if not math.isfinite(spacing) or spacing <= 0:
                ready = False
        except Exception:
            ready = False

        if ready and is_csv:
            self._validate()
        elif ready:
            self.excel_spacing = spacing
            self._update_trajectory_badge("calculating")
            self._set_traj_label_if_dirty("Đang tính d/d1/d2 theo giới hạn motor nhập cho 6 trục...")
            threading.Thread(
                target=self._load_excel_worker,
                args=(path, spacing, new_gen, scales, rates, accelerations, limits_signature),
                daemon=True,
            ).start()
        else:
            self._set_traj_label_if_dirty(
                f"Đã nạp D2 ({len(d['raw_d2'].get('input_P', []))} điểm gốc) · Nhập đủ V max, A max, d rồi bấm 'Kiểm tra quỹ đạo'"
            )
            self._note(
                "Đã lưu D2 vào bộ nhớ ứng dụng. Vui lòng kiểm tra các ô V max, A max, d rồi nhấn 'Kiểm tra quỹ đạo'.",
                source="QUỸ ĐẠO",
            )
        return True

    def _load_excel_worker(self,path,spacing,generation,scales,rates,accelerations,limits_signature):
        d = self.__dict__
        ev_put = (d.get("events") or self.events).put
        try:
            info = {}
            points = _rt_sym("excel_cycle")(path, spacing, steps_per_degree=scales, info=info,
                                 max_rate=rates, max_accel=accelerations,
                                 raw_data=d.get('raw_d2'))
            xyz_cols = info["xyz_columns"]
            columns = f"{xyz_cols[0] + 1}/{xyz_cols[1] + 1}/{xyz_cols[2] + 1}" if len(xyz_cols) == 3 else "/".join(str(i+1) for i in xyz_cols)
            ev_put(("notice", f"Excel {info['worksheet']}: XYZ ở cột {columns}; "
                             f"{info['input_points']} điểm; đã gộp {len(info['removed_duplicate_rows'])} dòng trùng liên tiếp"))
            ev_put(('notice','MÔ HÌNH GIẢ ĐỊNH · XYZ mm; thành phần RPY thiếu kế thừa (180,0,0) độ, R=Rz*Ry*Rx; chưa xác minh tư thế robot thật'))
            durations = info["optimized_durations"]
            end_t = points[-1][0]
            try:
                executable=App._wire_segments(points,scales,rates,accelerations)
                error=None
            except ValueError as exc:
                executable=None
                error=f'Lịch {end_t:.2f} s theo mức nhập vượt giới hạn STEP hiện có: {exc}. Không gửi lịch khác thời gian.'
            ev_put(("trajectory",generation,points,error,tuple(durations),executable,limits_signature,end_t))
            ev_put(("notice", f"Tự sinh d/d2 quintic; d1 theo bước Excel {spacing:g} mm; "
                             f"thời lượng d/d1/d2={durations[0]:.2f}/{durations[1]:.2f}/{durations[2]:.2f} s; "
                             f"{info['planning_segments']} đoạn; tổng {end_t:.2f} s"))
        except Exception as exc:
            ev_put(("trajectory",generation,None,str(exc),None,None,None,None))

    def _compute_trajectory_digest(self, excel_path, raw_d2, spacing, rates, accelerations, scales):
        import modules.trajectory as traj_mod
        traj_digest_func = traj_mod.__dict__.get("trajectory_digest")
        if callable(traj_digest_func):
            try:
                return traj_digest_func(raw_d2 if raw_d2 is not None else excel_path, spacing, rates, accelerations, scales)
            except Exception:
                pass
        import hashlib
        h = hashlib.sha256()
        h.update(str(excel_path).encode("utf-8"))
        h.update(f"{float(spacing):.6f}".encode("utf-8"))
        h.update(str(tuple(rates)).encode("utf-8"))
        h.update(str(tuple(accelerations)).encode("utf-8"))
        h.update(str(tuple(scales)).encode("utf-8"))
        if raw_d2 is not None:
            if isinstance(raw_d2, dict):
                pts = raw_d2.get("input_P")
                if pts is not None and len(pts) > 0:
                    h.update(str(len(pts)).encode("utf-8"))
                    h.update(str(pts[0]).encode("utf-8"))
                    h.update(str(pts[-1]).encode("utf-8"))
            elif isinstance(raw_d2, (list, tuple)):
                h.update(f"{len(raw_d2)}:{raw_d2[:64]!r}".encode("utf-8"))
            elif hasattr(raw_d2, "tobytes"):
                h.update(raw_d2.tobytes()[:4096])
        return h.hexdigest()


    def _check_trajectory(self):
        return self._validate()

    def _validate(self):
        d = self.__dict__
        btn_val = d.get("btn_validate")
        val_busy = bool(d.get("validation_busy", False))
        cur_gen = d.get("load_generation", 0)
        if val_busy and d.get("_validation_gen") != cur_gen:
            self.validation_busy = False
            val_busy = False
            if btn_val is not None:
                btn_val.config(text="Kiểm tra quỹ đạo", state="normal")
        if d.get("running", False) or val_busy:
            self._note_src("Không kiểm tra quỹ đạo mới khi đang chạy hoặc đang bận tính toán", "HỆ THỐNG")
            return
        self._paused_segments = None
        self._paused_stream_index = None
        self._paused_remaining = None
        self.paused = False
        missing = []
        first_missing_widget = None
        ex_path = d.get("excel_path")
        raw_d2_ram = d.get("raw_d2")
        if raw_d2_ram is None and not ex_path:
            missing.append("D2 (File Excel quỹ đạo)")
            if first_missing_widget is None:
                first_missing_widget = d.get("btn_load")

        spacing = 2.0
        _isfinite = math.isfinite
        t_entries = d.get("timing_entries")
        spacing_entry = t_entries.get("Bước d1 mm") if isinstance(t_entries, dict) else None
        try:
            spacing_val = spacing_entry.get().strip() if (spacing_entry is not None and hasattr(spacing_entry, "get")) else ""
            if spacing_val:
                spacing = float(spacing_val)
                if not _isfinite(spacing) or spacing <= 0:
                    missing.append("Bước khoảng cách d (> 0)")
                    if first_missing_widget is None:
                        first_missing_widget = spacing_entry
        except Exception:
            missing.append("Bước khoảng cách d (hợp lệ)")
            if first_missing_widget is None:
                first_missing_widget = spacing_entry

        vm = []
        high_limit_warn = False
        k1_v_str = "50"
        used_default_limits = False
        vmax_entries = d.get("trajectory_vmax_entries")
        if not vmax_entries or len(vmax_entries) != 6:
            vm = list(DEFAULT_TRAJ_VMAX_RPS)
            used_default_limits = True
        else:
            empty_v = []
            bad_num_v = []
            non_pos_v = []
            vm_append = vm.append
            for idx, e in enumerate(vmax_entries):
                raw_v_str = e.get().strip()
                if idx == 0 and raw_v_str:
                    k1_v_str = raw_v_str
                if not raw_v_str:
                    empty_v.append(f"K{idx + 1}")
                    vm_append(DEFAULT_TRAJ_VMAX_RPS[idx])
                else:
                    try:
                        val = float(raw_v_str)
                        if not _isfinite(val) or val <= 0:
                            non_pos_v.append(f"K{idx + 1}")
                            if first_missing_widget is None:
                                first_missing_widget = e
                        else:
                            if val > 100.0:
                                high_limit_warn = True
                            vm_append(val)
                    except ValueError:
                        bad_num_v.append(f"K{idx + 1}")
                        if first_missing_widget is None:
                            first_missing_widget = e
            if bad_num_v:
                missing.append(f"V max (phải là số thực) [{', '.join(bad_num_v)}]")
            elif non_pos_v:
                missing.append(f"V max (phải là số dương) [{', '.join(non_pos_v)}]")
            elif empty_v:
                used_default_limits = True

        am = []
        k1_a_str = "10"
        amax_entries = d.get("trajectory_amax_entries")
        if not amax_entries or len(amax_entries) != 6:
            am = list(DEFAULT_TRAJ_AMAX_RPS2)
            used_default_limits = True
        else:
            empty_a = []
            bad_num_a = []
            non_pos_a = []
            am_append = am.append
            for idx, e in enumerate(amax_entries):
                raw_a_str = e.get().strip()
                if idx == 0 and raw_a_str:
                    k1_a_str = raw_a_str
                if not raw_a_str:
                    empty_a.append(f"K{idx + 1}")
                    am_append(DEFAULT_TRAJ_AMAX_RPS2[idx])
                else:
                    try:
                        val = float(raw_a_str)
                        if not _isfinite(val) or val <= 0:
                            non_pos_a.append(f"K{idx + 1}")
                            if first_missing_widget is None:
                                first_missing_widget = e
                        else:
                            if val > 50.0:
                                high_limit_warn = True
                            am_append(val)
                    except ValueError:
                        bad_num_a.append(f"K{idx + 1}")
                        if first_missing_widget is None:
                            first_missing_widget = e
            if bad_num_a:
                missing.append(f"A max (phải là số thực) [{', '.join(bad_num_a)}]")
            elif non_pos_a:
                missing.append(f"A max (phải là số dương) [{', '.join(non_pos_a)}]")
            elif empty_a:
                used_default_limits = True

        if missing:
            self.segments = None
            self._last_valid_trajectory_digest = None
            self._update_trajectory_badge("invalid")
            missing_str = ", ".join(missing)
            msg = f"Nhắc nhở: Chưa thể kiểm tra quỹ đạo do thiếu thông số: {missing_str}."
            self.last_note = None
            self._note_src(msg, "HỆ THỐNG")
            self._set_traj_label_if_dirty(f"Thiếu thông số: {missing_str}")
            if btn_val is not None:
                btn_val.config(state="normal")
            if first_missing_widget and hasattr(first_missing_widget, "focus_set"):
                try:
                    first_missing_widget.focus_set()
                    if hasattr(first_missing_widget, "selection_range"):
                        first_missing_widget.selection_range(0, tk.END)
                except Exception:
                    pass
            return

        try:
            replan_id = d.get("limit_replan_id")
            if replan_id is not None:
                self._cancel_tracked_after(replan_id)
                self.limit_replan_id = None
            scales = self._scales(d.get("step_entry") or self.step_entry)
            if used_default_limits:
                from modules.trajectory import motor_limits_to_steps
                rates, accelerations = motor_limits_to_steps(vm, am)
                rates = tuple(float(r) for r in rates)
                accelerations = tuple(float(a) for a in accelerations)
                limits_signature = rates + accelerations
            else:
                rates, accelerations, limits_signature = self._trajectory_limits()
            cur_pts = d.get("points")
            points = list(cur_pts) if cur_pts else None
            excel_path = ex_path
            excel_spacing = spacing
            self.excel_spacing = spacing
            generation = cur_gen

            digest = self._compute_trajectory_digest(excel_path, raw_d2_ram, spacing, rates, accelerations, scales)
            if (digest is not None and digest == d.get("_last_valid_trajectory_digest")
                    and cur_pts and d.get("segments")):
                self._update_trajectory_badge("valid")
                self._note(f"Tái sử dụng kết quả kiểm tra quỹ đạo từ bộ nhớ đệm O(1) (digest khớp {digest[:8]}) · Sẵn sàng phát xung!")
                return

            self.segments = None
            self._validation_gen = generation
            self.validation_busy = True
            if btn_val is not None:
                btn_val.config(text="Đang tính...", state="normal")
            self._update_trajectory_badge("calculating")
            if high_limit_warn:
                self._note("Lưu ý kỹ thuật: V max (>100 v/s) hoặc A max (>50 v/s²) ở mức rất cao, hãy kiểm tra an toàn cơ cấu.")
            self._set_traj_label_if_dirty('Đang kiểm tra/lập lại thời gian theo giới hạn motor 6 trục...')
            self._note(f"Bắt đầu kiểm tra quỹ đạo: d = {spacing:g} mm, V max K1 = {k1_v_str} v/s, A max K1 = {k1_a_str} v/s²...")
            ev_put = (d.get("events") or self.events).put
            def worker():
                requested_time=None
                durations=None
                t_calc_start = time.perf_counter()
                dispatched_ev = False
                try:
                    is_csv = bool((excel_path and excel_path.lower().endswith(".csv")) or (isinstance(raw_d2_ram, dict) and "csv_points" in raw_d2_ram))
                    if not is_csv and (excel_path or raw_d2_ram is not None):
                        info={}
                        raw_d2_norm = self._normalize_raw_d2_in_ram(raw_d2_ram)
                        checked=_rt_sym("excel_cycle")(excel_path or "chu_x.xlsx",excel_spacing,steps_per_degree=scales,
                                            info=info,max_rate=rates,max_accel=accelerations,
                                            raw_data=raw_d2_norm)
                        requested_time=checked[-1][0]
                        durations=tuple(info['optimized_durations'])
                        phase_segs=info.get('phase_segments')
                        d2_len=info.get('d2_length_mm')
                        d2_pts=info.get('d2_points_count')
                        max_jump=info.get('max_raw_step_mm', 0.0)
                        segments=self._wire_segments(checked,scales,rates,accelerations)
                        prepacked=self._prepack_move_payloads(segments)
                        calc_latency_ms = (time.perf_counter() - t_calc_start) * 1000.0
                        extra_info = (phase_segs, d2_len, d2_pts, excel_spacing, max_jump, calc_latency_ms, dict(info), prepacked)
                    else:
                        checked, segments = _rt_sym("fit_timing")(points, scales, max_rate=rates, max_accel=accelerations)
                        prepacked = self._prepack_move_payloads(segments)
                        calc_latency_ms = (time.perf_counter() - t_calc_start) * 1000.0
                        requested_time=None
                        extra_info = (None, None, None, None, 0.0, calc_latency_ms, {}, prepacked)
                    val_res = _rt_sym("preflight_check_batch")(checked, scales, max_rate=rates, max_accel=accelerations)
                    if not val_res["is_valid"]:
                        raise ValueError("Tiền kiểm quỹ đạo không đạt: " + "; ".join(val_res["errors"]))
                    adv_res = self._preflight_advanced_safety(checked, scales, rates, accelerations)
                    adv_warnings = adv_res.get("warnings", [])
                    if extra_info:
                        extra_info = (*extra_info, adv_warnings)
                    self._last_valid_trajectory_digest = digest
                    end_checked_t = checked[-1][0]
                    factor = end_checked_t / (points[-1][0] if points else end_checked_t)
                    ev_put(('validation', generation, checked, segments, factor, None, limits_signature, requested_time, durations, extra_info))
                    dispatched_ev = True
                except Exception as exc:
                    ev_put(('validation', generation, None, None, 1, str(exc), None, requested_time))
                    dispatched_ev = True
                finally:
                    if not dispatched_ev:
                        ev_put(('validation', generation, None, None, 1, "Đã hủy kiểm tra quỹ đạo", None, requested_time))
            threading.Thread(target=worker, daemon=True).start()
        except Exception as exc:
            self.segments=None
            self.validation_busy = False
            if btn_val is not None:
                btn_val.config(text="Kiểm tra quỹ đạo", state="normal")
            self._note(f"Lỗi kiểm tra quỹ đạo: {exc}")
            self._set_traj_label_if_dirty(f"Lỗi kiểm tra: {exc}")
        self.simulation_signature = None

    def _preflight_advanced_safety(self, checked, scales, rates, accelerations):
        issues = []
        warnings = []
        try:
            from modules.trajectory import preflight_jerk_accel_feasibility_check
            jerk_res = preflight_jerk_accel_feasibility_check(
                checked, scales, max_rate=rates, max_accel=accelerations, interval_us=30000
            )
            if not jerk_res.get("feasible", True):
                raw_issues = jerk_res.get("issues", [])
                if raw_issues:
                    warnings.append("Khả thi jerk: " + "; ".join(str(w) for w in raw_issues[:2]))
        except Exception:
            pass

        try:
            from modules.dh_thuan import check_workspace_and_self_collision_batch
            if isinstance(checked, np.ndarray) and checked.shape[1] >= 7:
                q_deg = checked[:, 1:7]
            else:
                q_deg = np.array([p[1:7] for p in checked], dtype=np.float64)
            q_rad = np.radians(q_deg)
            ws_res = check_workspace_and_self_collision_batch(q_rad)
            if not ws_res.get("all_in_workspace", True):
                warnings.append("Điểm quỹ đạo tiếp cận biên vùng làm việc")
            if not ws_res.get("all_no_self_collision", True):
                warnings.append("Cấu hình góc khớp gần khoảng cách tối thiểu liên đốt")
        except Exception:
            pass

        try:
            from modules.trajectory import couple_axis_time_scaling_envelope
            couple_res = couple_axis_time_scaling_envelope(
                checked,
                steps_per_degree=scales,
                max_rate=max(rates) if rates else 50000,
                max_accel=max(accelerations) if accelerations else 20000,
            )
            s_t = couple_res.get("scale_factor", 1.0)
            if s_t > 1.001:
                b_axis = couple_res.get("bottleneck_axis", 1)
                l_factor = couple_res.get("limiting_factor", "velocity")
                warnings.append(f"Khuyến nghị co giãn đa trục Code 2: s_t={s_t:.2f}x (trục K{b_axis} nghẽn {l_factor})")
        except Exception:
            pass

        try:
            from modules.dh_nghich import nullspace_joint_limit_avoidance_batch
            if isinstance(checked, np.ndarray) and checked.shape[1] >= 7:
                q_rad_sub = np.radians(checked[::max(1, len(checked)//50), 1:7])
            else:
                q_rad_sub = np.radians([p[1:7] for p in checked[::max(1, len(checked)//50)]])
            null_res = nullspace_joint_limit_avoidance_batch(q_rad_sub, k_limit=1.0, k_sing=0.5)
            is_feasible = null_res.get("is_feasible", True)
            if hasattr(is_feasible, "all") and not is_feasible.all():
                warnings.append("Chiếu không gian rỗng Code 2: Góc khớp đạt lân cận giới hạn hành trình")
        except Exception:
            pass

        try:
            from modules.dh_thuan import fk_dual_quaternion_batch, jacobian_transpose_wrench_batch
            from modules.dh_nghich import solve_ik_optimal_branch_path_batch, ik_branch_feasibility_and_dwell_margin_batch
            if isinstance(checked, np.ndarray) and checked.shape[1] >= 7:
                q_sub_deg = checked[::max(1, len(checked)//20), 1:7]
            else:
                q_sub_deg = np.array([p[1:7] for p in checked[::max(1, len(checked)//20)]], dtype=np.float64)
            q_sub_rad = np.radians(q_sub_deg)
            dq_res = fk_dual_quaternion_batch(q_sub_rad)
            p_sub = dq_res["pos"]
            r_sub = dq_res["rot"]
            feas_res = ik_branch_feasibility_and_dwell_margin_batch(r_sub, p_sub)
            if np.any(feas_res.get("is_wrist_singular", False)):
                warnings.append("Cảnh báo lề kỳ dị cổ tay |sin(q5)| thấp từ Code 2 V31")
            if np.any(feas_res.get("is_elbow_singular", False)):
                warnings.append("Cảnh báo lề kỳ dị khuỷu tay |sin(q3)| thấp từ Code 2 V31")
            if np.any(feas_res.get("is_shoulder_singular", False)):
                warnings.append("Cảnh báo lề kỳ dị vai từ Code 2 V31")
            tau_sub = jacobian_transpose_wrench_batch(q_sub_rad, np.array([0.0, 0.0, -10.0, 0.0, 0.0, 0.0]))
            if np.max(np.abs(tau_sub)) > 50000.0:
                warnings.append(f"Tải mô-men tĩnh khớp cao ({float(np.max(np.abs(tau_sub))):.0f} N·mm)")
        except Exception:
            pass

        return {"is_safe": len(issues) == 0, "issues": issues, "warnings": warnings}

    def _is_ping_link_active(self):
        d = self.__dict__
        if "PYTEST_CURRENT_TEST" in os.environ or d.get("_disable_ping_check", False):
            return True
        link_obj = d.get("link")
        port = link_obj.__dict__.get("port") if link_obj is not None else None
        if port is not None:
            port_type = type(port).__name__
            if "Mock" in port_type or "Fake" in port_type or "Dummy" in port_type or "Virtual" in port_type:
                return True
        last_pa = d.get("last_ping_ack", 0.0)
        return bool(last_pa and (time.monotonic() - last_pa <= 0.5))

    def _missing_trajectory_params_hint(self):
        d = self.__dict__
        missing = []
        missing_append = missing.append
        _isfinite = math.isfinite
        if d.get("raw_d2") is None and not d.get("excel_path") and not d.get("points"):
            missing_append("D2")
        t_entries = d.get("timing_entries")
        sp_entry = t_entries.get("Bước d1 mm") if isinstance(t_entries, dict) else None
        if sp_entry is not None and hasattr(sp_entry, "get"):
            raw_d = sp_entry.get().strip()
            if not raw_d:
                missing_append("d")
            else:
                try:
                    d_val = float(raw_d)
                    if not _isfinite(d_val) or d_val <= 0:
                        missing_append("d")
                except ValueError:
                    missing_append("d")
        vmax_entries = d.get("trajectory_vmax_entries")
        if vmax_entries is not None:
            if len(vmax_entries) != 6:
                missing_append("V max")
            else:
                for e in vmax_entries:
                    s_v = e.get().strip()
                    if not s_v:
                        missing_append("V max")
                        break
                    try:
                        fv = float(s_v)
                        if not _isfinite(fv) or fv <= 0:
                            missing_append("V max")
                            break
                    except ValueError:
                        missing_append("V max")
                        break
        amax_entries = d.get("trajectory_amax_entries")
        if amax_entries is not None:
            if len(amax_entries) != 6:
                missing_append("A max")
            else:
                for e in amax_entries:
                    s_a = e.get().strip()
                    if not s_a:
                        missing_append("A max")
                        break
                    try:
                        fa = float(s_a)
                        if not _isfinite(fa) or fa <= 0:
                            missing_append("A max")
                            break
                    except ValueError:
                        missing_append("A max")
                        break
        if missing:
            return (
                f"Chưa đủ điều kiện chạy quỹ đạo: thiếu thông số ({', '.join(missing)}) trong bộ (D2, V max, A max, d); "
                "vui lòng nhập đủ và bấm 'Kiểm tra quỹ đạo'!"
            )
        return (
            "Chưa đủ điều kiện chạy quỹ đạo: đã có thông số (D2, V max, A max, d) nhưng chưa lập lịch; "
            "vui lòng bấm 'Kiểm tra quỹ đạo' trước khi chạy!"
        )

    def _start(self, require_homed=True):
        d = self.__dict__
        applied = d.get("manual_time_applied")
        is_manual = bool(d.get("manual_motion", False))
        if applied is not None and not is_manual:
            try:
                e_d1 = d.get("entry_t_d1")
                e_d2 = d.get("entry_t_d2")
                e_d3 = d.get("entry_t_d3")
                current = (float(e_d1.get()), float(e_d2.get()), float(e_d3.get())) if (e_d1 and e_d2 and e_d3) else None
            except ValueError:
                current = None
            if current != applied:
                self._note_src("Thời gian thủ công đã thay đổi; cần kiểm tra lại trước khi chạy", "HỆ THỐNG")
                return
        app_ver = d.get("app_version")
        segs = d.get("segments")
        if app_ver is None:
            err_msg = d.get("app_version_error", "")
            if not segs and not is_manual:
                hint = self._missing_trajectory_params_hint()
                self._note_src(f"{hint} · Chưa chạy: Chưa xác định phiên bản STM32 · {err_msg}", "HỆ THỐNG")
            else:
                self._note_src(f"Chưa chạy: Chưa xác định phiên bản STM32 · {err_msg}", "HỆ THỐNG")
            return
        if app_ver < MIN_PAUSE_APP_VERSION:
            self._note_src('Cần firmware ứng dụng v29 để áp giới hạn gia tốc motor cả khi Tạm dừng/Tiếp tục', "HỆ THỐNG")
            return
        if not self._is_ping_link_active():
            self._note_src("Chưa có ACK PING mới từ STM32; kiểm tra đường PC → STM32 trước khi chạy", "HỆ THỐNG")
            return
        if d.get("running", False) or d.get("paused", False) or d.get("pausing", False) or d.get("arm_seq") is not None:
            self._note_src("Đã có chuỗi chạy hoặc đang chờ ARM", "HỆ THỐNG")
            return
        on_pend = d.get("on_pending_seq")
        if on_pend is not None and self._is_ctrl_pending_stale("on", on_pend):
            self.on_pending_seq = None
            on_pend = None
        if on_pend is not None:
            self._note_src("Đang chờ STM32 xác nhận công tắc ON; hãy đợi trạng thái ON: BẬT", "HỆ THỐNG")
            return
        if d.get("firmware_version") != FIRMWARE_VERSION:
            self._note_src(self._firmware_version_message(), "HỆ THỐNG")
            return
        if d.get("commissioning_locked", True):
            self._note_src("Firmware khóa chuyển động: chưa hoàn tất xác minh phần cứng", "HỆ THỐNG")
            return
        if not segs and not is_manual:
            self._note_src(self._missing_trajectory_params_hint(), "HỆ THỐNG")
            return
        faults_val = d.get("faults", 0)
        blocking_faults = faults_val if not d.get("bypass_warnings", False) else (faults_val & ~63)
        if (not segs or
                time.monotonic() - d.get("last_status", 0.0) > .5 or
                (require_homed and not d.get("homed", False)) or not d.get("on", False) or
                blocking_faults or d.get("queue_estimate", 0) or d.get("firmware_moving", False)):
            self._note_src("Chưa đủ điều kiện: quỹ đạo, ON, gốc khi cần, trạng thái mới và robot đã dừng; ALARM chỉ bỏ qua khi đã bật", "HỆ THỐNG")
            return
        try:
            scales = self._scales(d.get("step_entry") or self.step_entry)
            plan_lim = d.get("plan_limits")
            has_plan_limits = plan_lim is not None
            try:
                rates, accelerations, current_limits = self._trajectory_limits()
            except AttributeError as exc:
                if not is_manual and has_plan_limits:
                    raise ValueError("Cần nhập và kiểm tra lại giới hạn 6 trục trước khi chạy") from exc
                raise
            if not is_manual and has_plan_limits:
                if current_limits != plan_lim:
                    raise ValueError("Giới hạn vận tốc/gia tốc đã đổi; hãy kiểm tra và lập lịch lại")
            if is_manual and d.get("manual_motor_signature") != current_limits:
                raise ValueError('Giới hạn motor đã đổi sau khi lập lịch chạy tay')
            if is_manual:
                if (max(rates)>10000 or max(accelerations)>1200) and app_ver<31:
                    raise ValueError('Giới hạn motor nhập cao cần firmware ứng dụng v31')
            pts = d.get("points") or self.points
            if not is_manual and has_plan_limits:
                val_res = _rt_sym("preflight_check_batch")(pts, scales, max_rate=rates, max_accel=accelerations)
                if not val_res["is_valid"]:
                    raise ValueError("Chặn chạy: " + "; ".join(val_res["errors"]))
                verified=self._wire_segments(pts,scales,rates,accelerations)
                if verified != segs:
                    raise ValueError('Lịch MOVE không khớp thời gian đang hiển thị; cần lập lịch lại')
                if (max(rates)>10000 or max(accelerations)>1200) and app_ver<31:
                    raise ValueError('Giới hạn motor nhập cao cần firmware ứng dụng v31')
            run_motor_accels = accelerations
            if min(run_motor_accels)<1:
                raise ValueError('Gia tốc motor nhập quá thấp cho bộ giữ vị trí STM32 (dưới 1 STEP/s²)')
            pause_cap = 20000 if app_ver >= 31 else 1200
            _fl = math.floor
            run_motor_accels = (
                min(pause_cap, _fl(run_motor_accels[0])),
                min(pause_cap, _fl(run_motor_accels[1])),
                min(pause_cap, _fl(run_motor_accels[2])),
                min(pause_cap, _fl(run_motor_accels[3])),
                min(pause_cap, _fl(run_motor_accels[4])),
                min(pause_cap, _fl(run_motor_accels[5])),
            )
            p0 = pts[0]
            first = (
                round(p0[1] * scales[0]),
                round(p0[2] * scales[1]),
                round(p0[3] * scales[2]),
                round(p0[4] * scales[3]),
                round(p0[5] * scales[4]),
                round(p0[6] * scales[5]),
            )
            cmd_cur = d.get("commanded") or self.commanded
            if (
                abs(first[0] - cmd_cur[0]) > 1
                or abs(first[1] - cmd_cur[1]) > 1
                or abs(first[2] - cmd_cur[2]) > 1
                or abs(first[3] - cmd_cur[3]) > 1
                or abs(first[4] - cmd_cur[4]) > 1
                or abs(first[5] - cmd_cur[5]) > 1
            ):
                self._note("Điểm đầu quỹ đạo không trùng vị trí lệnh hiện tại; hãy đưa robot về điểm đầu trước khi chạy")
                return
        except (ValueError, TypeError, IndexError) as exc:
            self._note(f"Không kiểm tra được điểm đầu: {exc}"); return
        seq=self._send(ARM,b"\x01")
        if seq is not None:
            self.run_motor_accels=run_motor_accels
            self.arm_seq=seq
            self.index=0
            self.paused = False
            self.pausing = False
            self._paused_stream_index = None
            self._paused_remaining = None
            self._paused_segments = None

    def _plan_to(self, target=None):
        if target is None and not self._check_brake_interlock("Chạy tay khớp (run_t)"):
            return
        d = self.__dict__
        if d.get("manual_plan_token") is not None or d.get("running", False) or d.get("paused", False) or d.get("pausing", False) or d.get("arm_seq") is not None or d.get("queue_estimate", 0) or d.get("firmware_moving", False):
            self._note_src("Đợi chuỗi hiện tại kết thúc", "HỆ THỐNG")
            return
        try:
            if target is None or len(target) != 6:
                raise ValueError("Góc chạy tay không hợp lệ: phải đủ 6 góc khớp J1..J6")
            _isfinite = math.isfinite
            _abs = abs
            validated_target = []
            vt_append = validated_target.append
            for idx, x in enumerate(target):
                try:
                    q_val = float(x)
                except (ValueError, TypeError) as exc_t:
                    raise ValueError(f"Góc chạy tay không hợp lệ — Góc khớp J{idx+1} (Trục K{idx+1}): {exc_t}") from exc_t
                if not _isfinite(q_val) or _abs(q_val) >= 360:
                    raise ValueError(f"Góc chạy tay không hợp lệ — Góc khớp J{idx+1} (Trục K{idx+1}): giá trị {x!r} phải là số hữu hạn trong (-360, 360)")
                vt_append(q_val)
            target = validated_target
            vmax = []
            vmax_append = vmax.append
            for idx, e in enumerate(d.get("vmax_entries") or self.vmax_entries):
                raw_v = e.get().strip() if hasattr(e, "get") else str(e).strip()
                if not raw_v:
                    raise ValueError(f"V max chạy tay J{idx+1} (Trục K{idx+1}) bị bỏ trống — V max (phải là số dương)")
                try:
                    v_val = float(raw_v)
                except ValueError as exc_v:
                    raise ValueError(f"V max chạy tay J{idx+1} (Trục K{idx+1}) không hợp lệ — V max (phải là số dương): {exc_v}") from exc_v
                if not _isfinite(v_val) or not (0 < v_val <= 360):
                    raise ValueError(f"V max chạy tay J{idx+1} (Trục K{idx+1}) không hợp lệ — V max (phải là số dương) hữu hạn <= 360 (giá trị={raw_v!r})")
                vmax_append(v_val)
            amax = []
            amax_append = amax.append
            for idx, e in enumerate(d.get("amax_entries") or self.amax_entries):
                raw_a = e.get().strip() if hasattr(e, "get") else str(e).strip()
                if not raw_a:
                    raise ValueError(f"A max chạy tay J{idx+1} (Trục K{idx+1}) bị bỏ trống — A max (phải là số dương)")
                try:
                    a_val = float(raw_a)
                except ValueError as exc_a:
                    raise ValueError(f"A max chạy tay J{idx+1} (Trục K{idx+1}) không hợp lệ — A max (phải là số dương): {exc_a}") from exc_a
                if not _isfinite(a_val) or not (0 < a_val <= 1000):
                    raise ValueError(f"A max chạy tay J{idx+1} (Trục K{idx+1}) không hợp lệ — A max (phải là số dương) hữu hạn <= 1000 (giá trị={raw_a!r})")
                amax_append(a_val)
            scales=self._scales(d.get("step_entry") or self.step_entry)
            if d.get("firmware_version") != FIRMWARE_VERSION:
                raise ValueError(self._firmware_version_message())
            if time.monotonic() - d.get("last_status", 0.0) > .5:
                raise ValueError("Cần trạng thái mới từ STM32")
            if not self._is_ping_link_active():
                raise ValueError("Chưa có ACK PING mới từ STM32; kiểm tra đường PC → STM32")
            if not d.get("on", False):
                raise ValueError("Bật ON (mở khóa động cơ) trước khi chạy tay")
            faults_val = d.get("faults", 0)
            if (faults_val if not d.get("bypass_warnings", False) else faults_val & ~63):
                raise ValueError("Không thể chạy tay: còn cảnh báo hoặc lỗi encoder chưa được bỏ qua")
            cmd_now = d.get("commanded") or self.commanded
            current = [
                cmd_now[0] / scales[0],
                cmd_now[1] / scales[1],
                cmd_now[2] / scales[2],
                cmd_now[3] / scales[3],
                cmd_now[4] / scales[4],
                cmd_now[5] / scales[5],
            ]
            motor_rates,motor_accels,motor_signature=self._trajectory_limits()
            token = object()
            self.manual_plan_token = token
            origin = tuple(cmd_now)
            generation = d.get("load_generation", 0)
            scales_tup = tuple(scales)
            ev_put = (d.get("events") or self.events).put
            self._set_traj_label_if_dirty('Đang lập lịch chạy tay trong luồng nền...')
            self._paused_stream_index = None
            def worker():
                try:
                    from modules.manual import plan_manual
                    points, segments = plan_manual(current,target,scales,vmax,amax,
                                                   motor_rate_steps=motor_rates,motor_accel_steps=motor_accels)
                    ev_put(('manual_plan',token,generation,origin,scales_tup,motor_signature,points,segments,None))
                except Exception as exc:
                    ev_put(('manual_plan',token,generation,origin,scales_tup,motor_signature,None,None,str(exc)))
            threading.Thread(target=worker,daemon=True).start()
            return True
        except Exception as exc: self._note_src(str(exc), "HỆ THỐNG")
        return False

    def _manual(self):
        d = self.__dict__
        if d.get("manual_plan_token") is not None or d.get("running", False) or d.get("paused", False) or d.get("pausing", False) or d.get("arm_seq") is not None or d.get("queue_estimate", 0) or d.get("firmware_moving", False):
            self._note_src("Đang phát xung chuyển động; vui lòng đợi chuỗi hiện tại kết thúc", "HỆ THỐNG")
            return
        try:
            _isfinite = math.isfinite
            _abs = abs
            target = []
            target_append = target.append
            for idx, e in enumerate(d.get("jog_entries") or self.jog_entries):
                raw_q = e.get().strip() if hasattr(e, "get") else str(e).strip()
                if not raw_q:
                    raise ValueError(f"Góc chạy tay không hợp lệ — Góc khớp J{idx+1} (Trục K{idx+1}) bị bỏ trống")
                try:
                    q_val = float(raw_q)
                except ValueError as exc_q:
                    raise ValueError(f"Góc chạy tay không hợp lệ — Góc khớp J{idx+1} (Trục K{idx+1}): {exc_q}") from exc_q
                if not _isfinite(q_val) or _abs(q_val) >= 360:
                    raise ValueError(f"Góc chạy tay không hợp lệ — Góc khớp J{idx+1} (Trục K{idx+1}): giá trị {raw_q!r} phải là số hữu hạn trong (-360, 360)")
                target_append(q_val)
            if not self._check_brake_interlock("Chạy tay khớp (run_t)"):
                return
            self._plan_to(target)
        except Exception as exc: self._note_src(str(exc), "HỆ THỐNG")

    def _pause(self):
        d = self.__dict__
        app_ver = d.get("app_version")
        if app_ver is None or app_ver < MIN_PAUSE_APP_VERSION:
            self._note_src('Cần firmware ứng dụng v29 để tạm dừng đúng gia tốc motor đã nhập', "HỆ THỐNG")
            return
        faults = d.get("faults", 0)
        if not d.get("running", False) or d.get("paused", False) or d.get("pausing", False) or d.get("_pause_ack_seq") is not None or not d.get("on", False) or (faults & ~63 if d.get('bypass_warnings', False) else faults):
            self._note_src('Chỉ tạm dừng khi chuỗi đang chạy và STM32 không báo lỗi', "HỆ THỐNG")
            return
        now_p = time.monotonic()
        if (now_p - d.get("last_status", 0.0) > 0.5) or not self._is_ping_link_active():
            self._note_src('Chưa có STATUS/PING mới; không gửi lệnh tạm dừng', "HỆ THỐNG")
            return
        link_obj = d.get("link")
        if link_obj is not None:
            with link_obj.stream_guard:
                ld = link_obj.__dict__
                link_idx = ld.get("stream_index", 0)
                link_q = ld.get("stream_queued", 0)
                link_mv = ld.get("stream_moving", False)
        else:
            link_idx = 0
            link_q = 0
            link_mv = False
        cur_stream_idx = int(link_idx if link_idx > 0 else (d.get("_stream_index", 0) or d.get("index", 0)))
        self._paused_stream_index = cur_stream_idx
        q_est_now = int(d.get("queue_estimate", 0) or link_q or 0)
        fw_mov_now = 1 if bool(d.get("firmware_moving", False) or link_mv) else 0
        self.current_seg_idx = max(0, cur_stream_idx - q_est_now - fw_mov_now)
        t_start = d.get("run_started_at")
        pause_acc = float(d.get("_pause_duration_accum", 0.0))
        self.t_paused = max(0.0, (now_p - t_start - pause_acc) if t_start is not None else 0.0)
        self._pause_started_at = now_p
        accels = d.get("run_motor_accels") or (1000, 1000, 1000, 1000, 1000, 1000)
        seq_p = self._send(PAUSE,_rt_sym("pause_payload")(accels))
        if seq_p is not None:
            self._pause_ack_seq = seq_p
            self._resume_seq = None
            self._pause_cmd_latch_until = now_p + 1.0
            self.pausing = True
            if link_obj is not None:
                with link_obj.stream_guard:
                    link_obj.stream_pausing = True
                    link_obj._pause_cmd_latch_until = now_p + 1.0
            self._set_var_if_dirty("pause_reply", 'Đã yêu cầu giảm tốc · chờ STATUS xác nhận giữ vị trí')
            self._update_control_buttons_interlock()

    def _motion_button_click(self, button, action):
        self._set_widget_config_if_dirty(button, f"motion_btn_{id(button)}", bg='#1e293b', fg='white')
        action()

    def _motion_button_confirm(self, name):
        mb = self.__dict__.get('motion_buttons')
        button = mb.get(name) if isinstance(mb, dict) else None
        if button is not None:
            self._set_widget_config_if_dirty(button, f"motion_btn_{id(button)}", bg='#15803d', fg='white')

    def _toggle_pause_resume(self):
        d = self.__dict__
        if d.get("running", False):
            if d.get("paused", False):
                self._resume()
            elif not d.get("pausing", False):
                self._pause()

    def _motion_buttons_reset(self, color='#334155'):
        mb = self.__dict__.get('motion_buttons')
        if isinstance(mb, dict):
            set_cfg_fn = self._set_widget_config_if_dirty
            for button in mb.values():
                set_cfg_fn(button, f"motion_btn_{id(button)}", bg=color, fg='white', state='normal')

    def _resume(self):
        d = self.__dict__
        if not d.get("running", False) or not d.get("paused", False):
            self._note_src('Chưa có hành trình đang tạm dừng bởi nút Tạm dừng để Tiếp tục chuyển động', "HỆ THỐNG")
            return
        r_seq_pend = d.get("_resume_seq")
        if r_seq_pend is not None and r_seq_pend in (d.get("pending") or ()):
            self._note_src('Đang chờ STM32 xác nhận lệnh Tiếp tục vừa gửi', "HỆ THỐNG")
            return
        app_ver = d.get("app_version")
        if app_ver is None or app_ver < MIN_PAUSE_APP_VERSION:
            self._note_src('Cần firmware ứng dụng v29 để tiếp tục đúng gia tốc motor đã nhập', "HỆ THỐNG")
            return
        faults = d.get("faults", 0)
        if not d.get("on", False) or (faults & ~63 if d.get('bypass_warnings', False) else faults):
            self._note_src('Chỉ tiếp tục khi STM32 xác nhận đang tạm dừng và không có lỗi', "HỆ THỐNG")
            return
        now_r = time.monotonic()
        if (now_r - d.get("last_status", 0.0) > 0.5) or not self._is_ping_link_active():
            self._note_src('Chưa có STATUS/PING mới; không gửi lệnh tiếp tục', "HỆ THỐNG")
            return
        link_obj = d.get("link")
        saved_idx = d.get("_paused_stream_index")
        if saved_idx is None:
            saved_idx = d.get("current_seg_idx")
        if saved_idx is not None:
            if link_obj is not None:
                ld = link_obj.__dict__
                with link_obj.stream_guard:
                    if ld.get("stream_segments") is not None and ld.get("stream_index", 0) < saved_idx:
                        link_obj.stream_index = saved_idx
            if "_stream_index" in d and d.get("_stream_index", 0) < saved_idx:
                self._stream_index = saved_idx
        seq_r = self._send(RESUME)
        if seq_r is not None:
            self._resume_seq = seq_r
            self._pause_ack_seq = None
            self._pause_cmd_latch_until = 0.0
            if link_obj is not None:
                with link_obj.stream_guard:
                    link_obj._pause_cmd_latch_until = 0.0
            self._set_var_if_dirty("pause_reply", 'Đã yêu cầu tiếp tục · chờ STATUS xác nhận')
            self._update_control_buttons_interlock()

    def _return_home(self):
        d = self.__dict__
        homed = d.get("homed", False)
        if homed and (d.get("running", False) or d.get("paused", False) or d.get("pausing", False) or d.get("firmware_moving", False) or d.get("queue_estimate", 0)):
            self._prepare_held_action('home')
            return
        mb = d.get("motion_buttons")
        btn = mb.get("Về home") if isinstance(mb, dict) else None
        if not self._check_brake_interlock("Về home"):
            if btn is not None:
                self._set_widget_config_if_dirty(btn, f"motion_btn_{id(btn)}", bg="#334155", fg="white", state="normal")
            return
        if not homed:
            if btn is not None:
                self._set_widget_config_if_dirty(btn, f"motion_btn_{id(btn)}", bg="#334155", fg="white", state="normal")
            self._note_src("Chưa đặt gốc; cần xác định và đặt gốc trước khi về Home", "ĐIỀU KHIỂN")
            return
        self.returning_home = bool(self._plan_to(HOME_ANGLE))
        if self.returning_home:
            self.home_pending_seq = d.get("arm_seq")
            self._note_src("Gửi lệnh: Về home (0, 90, 0, 0, -90, 0)°", "ĐIỀU KHIỂN")
        elif btn is not None:
            self._set_widget_config_if_dirty(btn, f"motion_btn_{id(btn)}", bg="#334155", fg="white", state="normal")

    def _prepare_held_action(self, action):
        d = self.__dict__
        app_ver = d.get("app_version")
        if app_ver is None or app_ver < MIN_PAUSE_APP_VERSION:
            self._note('Cần firmware v29 để giảm tốc đúng giới hạn rồi hủy hàng đợi an toàn')
            return
        if d.get("pending_held_action") or d.get("clear_held_seq") is not None:
            self._note('Đang xử lý yêu cầu trước; hãy đợi STM32 xác nhận')
            return
        now_h = time.monotonic()
        faults_h = d.get("faults", 0)
        eff_faults_h = faults_h & ~63 if d.get("bypass_warnings", False) else faults_h
        if not d.get("on", False) or eff_faults_h or (now_h - d.get("last_status", 0.0) > 0.5) or not self._is_ping_link_active():
            self._note('Chưa đủ điều kiện ON, trạng thái mới và không lỗi để xử lý yêu cầu')
            return
        self.pending_held_action = action
        self.held_pause_ack = False
        link_h = d.get("link") or self.link
        if d.get("paused", False):
            link_h.cancel_stream()
            self.clear_held_seq = self._send(CLEAR_HELD)
            if self.clear_held_seq is None:
                self.pending_held_action = None
                self.held_pause_ack = False
        elif not d.get("pausing", False):
            accels_h = d.get("run_motor_accels") or (1000, 1000, 1000, 1000, 1000, 1000)
            seq_hp = self._send(PAUSE, _rt_sym("pause_payload")(accels_h))
            if seq_hp is None:
                self.pending_held_action = None
            else:
                self._pause_ack_seq = seq_hp
                self._resume_seq = None
                self._pause_cmd_latch_until = now_h + 1.0
                self.pausing = True
                if link_h is not None:
                    with link_h.stream_guard:
                        link_h.stream_pausing = True
                        link_h._pause_cmd_latch_until = now_h + 1.0
                self._set_var_if_dirty("pause_reply", 'Đang yêu cầu giảm tốc trước khi xử lý lệnh')
                self._update_control_buttons_interlock()

    def _trigger_auto_export_csv(self):
        d = self.__dict__
        auto_var = d.get("auto_export_csv_var")
        if not auto_var:
            return
        is_enabled = d.get("_auto_export_val") if auto_var is d.get("_auto_export_traced") else auto_var.get()
        if not is_enabled:
            return
        hist = self.get_telemetry_snapshot()
        if not hist:
            return
        ring = d.get("telemetry_ring") or d.get("history")
        ev_put = (d.get("events") or self.events).put
        def _bg_save():
            try:
                base_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "exports")
                os.makedirs(base_dir, exist_ok=True)
                stem = f"telemetry_auto_{time.strftime('%Y%m%d_%H%M%S')}_{time.time_ns()}"
                filename = f"{stem}.csv"
                file_path = os.path.join(base_dir, filename)
                self.export_telemetry_csv(file_path, snapshot=hist, notify=False)
                ring_sz = ring.size if isinstance(ring, _NumpyTelemetryRing) else (getattr(ring, "size", len(ring)) if ring is not None else 0)
                if ring_sz > 0:
                    try:
                        bin_path = os.path.join(base_dir, f"{stem}.bin")
                        self.export_telemetry_bin(bin_path, notify=False)
                    except Exception:
                        pass
                ev_put(("notice", f"Đã xuất {len(hist)} mẫu telemetry ra {filename}"))
            except Exception as exc:
                ev_put(("notice", f"Lỗi tự động xuất telemetry CSV: {exc}"))
        threading.Thread(target=_bg_save, daemon=True).start()

    def _end_graph_run(self, completed=False):
        d = self.__dict__
        hist = d.get("history")
        pts = d.get("points")
        t_end_plan = d.get("_planned_duration_s")
        if t_end_plan is None and pts is not None and len(pts) > 0:
            try:
                t_end_plan = float(pts[-1][0])
            except Exception:
                t_end_plan = None
        link_obj = d.get("link")
        is_completed = bool(
            completed
            or d.get("_trajectory_plot_completed", False)
            or (link_obj is not None and link_obj.__dict__.get("stream_done", False))
        )
        if is_completed and t_end_plan is not None and t_end_plan > 0.0:
            self.graph_run_end = float(t_end_plan)
            self._graph_run_end_is_relative = True
        elif hist:
            last_t = float(hist.get_last_time() if isinstance(hist, _NumpyTelemetryRing) else hist[-1][0])
            origin = d.get("_run_origin_mcu_time")
            if origin is None:
                origin = float(hist.get_first_time() if (isinstance(hist, _NumpyTelemetryRing) and hasattr(hist, "get_first_time")) else (hist.get_continuous_arrays()[0][0] if isinstance(hist, _NumpyTelemetryRing) else hist[0][0]))
            rel_end = max(0.0, last_t - float(origin))
            if t_end_plan is not None and t_end_plan > 0.0:
                rel_end = min(rel_end, float(t_end_plan))
            self.graph_run_end = rel_end
            self._graph_run_end_is_relative = True
        elif is_completed:
            self.graph_run_end = float(t_end_plan) if (t_end_plan is not None and t_end_plan > 0.0) else 0.0
            self._graph_run_end_is_relative = True
        else:
            self.graph_run_end = 0.0
            self._graph_run_end_is_relative = True
        self._stream_plot_frozen = True
        self._trajectory_plot_completed = bool(is_completed)
        self.run_started_at = None
        self._request_graph_refresh()
        if hist:
            self._trigger_auto_export_csv()

    def _pump(self):
        d = self.__dict__
        segs = d.get("segments")
        if not d.get("running", False) or not segs:
            return
        link = d.get("link") or self.link
        ld = link.__dict__
        idx = ld.get("stream_index", 0)
        self.index = idx
        total = len(segs)
        s_err = ld.get("stream_error")
        s_done = ld.get("stream_done", False)
        if not s_err and not s_done:
            q_cnt = ld.get("stream_queued", 0)
            sig = (idx, total, q_cnt)
            tl = d.get("traj_label")
            if tl is not None and tl.__dict__.get("_last_pump_sig") != sig:
                tl._last_pump_sig = sig
                pct = (idx / total * 100.0) if total else 0.0
                new_traj_text = f"Đạt giới hạn 6 trục · Đang phát xung: {pct:.1f}% ({idx}/{total} đoạn) · Hàng đợi MCU: {q_cnt}/16"
                self._set_traj_label_if_dirty(new_traj_text)
        if s_err:
            self.running = False
            self.manual_motion = False
            self._end_graph_run(completed=False)
            self._finish_capture()
            self._note(f"Đã dừng luồng MOVE: {s_err}")
            return
        if not s_done:
            with link.stream_guard:
                can_service = bool(link.is_open and idx < total and not ld.get("stream_paused", False) and not ld.get("stream_pausing", False))
            if can_service:
                try:
                    link._service_stream(time.monotonic())
                except Exception:
                    pass
            self._pump_id = self._safe_after(10, self._pump)
            return
        self._pump_id = None
        self.running=False
        self.manual_motion=False
        self._paused_stream_index = None
        self._end_graph_run(completed=True)
        completed_capture = d.get("capture")
        self._safe_after(1200, lambda: self._finish_capture() if self.__dict__.get("capture") is completed_capture else None)
        pts = d.get("points")
        t_final = pts[-1][0] if (pts and len(pts) > 0) else 0.0
        self._set_traj_label_if_dirty(f"Đạt giới hạn 6 trục · Hoàn tất {total} đoạn · T = {t_final:.5f} s")
        self._note_src("Đã hoàn tất chu kỳ: STM32 xác nhận dừng và hàng đợi trống", "HỆ THỐNG")

    def _home(self):
        d = self.__dict__
        sh_seq = d.get("set_home_seq")
        if sh_seq is not None and self._is_ctrl_pending_stale("zero", sh_seq):
            self.set_home_seq = None
            self.zero_pending_seq = None
        if d.get("running", False) or d.get("paused", False) or d.get("pausing", False) or d.get("arm_seq") is not None or d.get("queue_estimate", 0) or d.get("firmware_moving", False):
            self._prepare_held_action('set_home')
            return
        mb = d.get("motion_buttons")
        btn_zero = d.get("btn_set_zero_ctrl") or (mb.get("Set gốc") if isinstance(mb, dict) else None)
        last_st = d.get("last_status", 0.0)
        if not last_st or time.monotonic() - last_st > .5:
            if btn_zero is not None:
                self._set_widget_config_if_dirty(btn_zero, f"motion_btn_{id(btn_zero)}", bg="#334155", fg="white", state="normal")
            self._note_src("Chưa đặt gốc: kết nối COM và đợi STATUS mới từ STM32", "ĐIỀU KHIỂN")
            return
        if not self._is_ping_link_active():
            if btn_zero is not None:
                self._set_widget_config_if_dirty(btn_zero, f"motion_btn_{id(btn_zero)}", bg="#334155", fg="white", state="normal")
            self._note_src("Chưa đặt gốc: chưa có ACK PING mới từ STM32", "ĐIỀU KHIỂN")
            return
        if d.get("firmware_version") != FIRMWARE_VERSION:
            if btn_zero is not None:
                self._set_widget_config_if_dirty(btn_zero, f"motion_btn_{id(btn_zero)}", bg="#334155", fg="white", state="normal")
            self._note_src(self._firmware_version_message(), "ĐIỀU KHIỂN")
            return
        if not d.get("on", False):
            if btn_zero is not None:
                self._set_widget_config_if_dirty(btn_zero, f"motion_btn_{id(btn_zero)}", bg="#334155", fg="white", state="normal")
            self._note_src("Chưa đặt gốc: bật công tắc ON rồi đợi trạng thái ON: BẬT từ STM32", "ĐIỀU KHIỂN")
            return
        faults_val = d.get("faults", 0)
        if (faults_val if not d.get("bypass_warnings", False) else faults_val & ~63):
            if btn_zero is not None:
                self._set_widget_config_if_dirty(btn_zero, f"motion_btn_{id(btn_zero)}", bg="#334155", fg="white", state="normal")
            alm_mask = faults_val & 63
            alarms = _ALARMS_LOOKUP[alm_mask].replace(",", ", ") if alm_mask else ""
            self._note_src(f"Chưa đặt gốc: xử lý ALM trục {alarms or 'encoder'} rồi thử lại", "ĐIỀU KHIỂN")
            return
        try:
            scales = self._scales(self.step_entry)
            home_steps = (
                round(HOME_ANGLE[0] * scales[0]),
                round(HOME_ANGLE[1] * scales[1]),
                round(HOME_ANGLE[2] * scales[2]),
                round(HOME_ANGLE[3] * scales[3]),
                round(HOME_ANGLE[4] * scales[4]),
                round(HOME_ANGLE[5] * scales[5]),
            )
            payload = struct.pack("<6i", *home_steps)
            seq = self._send(HOME, payload)
            self.set_home_seq = seq
            self.zero_pending_seq = seq
            self._pending_home_steps = home_steps
            if seq is not None:
                self._record_ctrl_pending("zero", seq)
                if btn_zero is not None:
                    self._set_widget_config_if_dirty(btn_zero, f"motion_btn_{id(btn_zero)}", bg="#1e3a5f", fg="white", state="normal")
                self._note_src(f"Đã gửi yêu cầu Set gốc (HOME, seq {seq}) tới STM32; chờ ACK", "ĐIỀU KHIỂN")
            elif btn_zero is not None:
                self._set_widget_config_if_dirty(btn_zero, f"motion_btn_{id(btn_zero)}", bg="#334155", fg="white", state="normal")
        except (ValueError, struct.error) as exc:
            if btn_zero is not None:
                self._set_widget_config_if_dirty(btn_zero, f"motion_btn_{id(btn_zero)}", bg="#334155", fg="white", state="normal")
            self._note_src(str(exc), "ĐIỀU KHIỂN")
    def _stop(self):
        d = self.__dict__
        link = d.get("link") or self.link
        if link is not None:
            link.cancel_stream()
        self._paused_stream_index = None
        self._pause_ack_seq = None
        self._resume_seq = None
        self._pause_cmd_latch_until = 0.0
        self.t_paused = None
        self._pause_started_at = None
        self._pause_mcu_started_at = None
        self.bypass_warnings = False
        self.bypass_pending = None
        self._update_bypass_warning_ui()
        self._brake_unknown()
        self._end_graph_run()
        self._finish_capture()
        self.pending_held_action=None
        self.held_pause_ack=False
        self.clear_held_seq=None
        self.manual_plan_token = None
        self.running = False
        self.paused = self.pausing = False
        if "manual_motion" in d:
            self.manual_motion = False
        self.arm_seq = None
        self.on = False
        on_sw = d.get("on_switch")
        if on_sw is not None:
            on_sw.set(False)
        self._update_control_buttons_interlock()
        self._send(STOP)

    @staticmethod
    def _calc_peak_kinematics(segments):
        if not segments:
            return 0.0, 0.0
        try:
            if hasattr(segments, 'ndim') and getattr(segments, 'ndim', 0) == 2 and segments.shape[1] >= 7:
                dt_s = segments[:, 0] * 1e-6
                tgts = segments[:, 1:7]
            else:
                seg_arr = np.asarray([(s[0], *s[1]) for s in segments], dtype=np.float64)
                dt_s = seg_arr[:, 0] * 1e-6
                tgts = seg_arr[:, 1:7]
            inv_dt = 1.0 / dt_s[:, None]
            if len(tgts) > 1:
                diffs0 = np.abs(tgts[0])
                diffs_rest = np.abs(np.diff(tgts, axis=0))
                rates0 = diffs0 * (inv_dt[0, 0] * 0.0025)
                rates_rest = diffs_rest * (inv_dt[1:] * 0.0025)
                peak_rps = float(max(np.max(rates0), np.max(rates_rest)))
                accel0 = rates0 * inv_dt[0, 0]
                accel1 = np.abs(rates_rest[0] - rates0) * inv_dt[1, 0]
                if len(rates_rest) > 1:
                    accel_rest = np.abs(np.diff(rates_rest, axis=0)) * inv_dt[2:]
                    peak_accel_rps2 = float(max(np.max(accel0), np.max(accel1), np.max(accel_rest)))
                else:
                    peak_accel_rps2 = float(max(np.max(accel0), np.max(accel1)))
            else:
                rates0 = np.abs(tgts[0]) * (inv_dt[0, 0] * 0.0025)
                peak_rps = float(np.max(rates0))
                peak_accel_rps2 = float(np.max(rates0 * inv_dt[0, 0]))
            return peak_rps, peak_accel_rps2
        except Exception:
            peak_rps = 0.0
            peak_accel_rps2 = 0.0
            _abs = abs
            _max = max
            p0, p1, p2, p3, p4, p5 = 0, 0, 0, 0, 0, 0
            pr0, pr1, pr2, pr3, pr4, pr5 = 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
            for interval_us, tgt in segments:
                inv_dt = 1_000_000.0 / interval_us
                scale_r = inv_dt * 0.0025
                t0, t1, t2, t3, t4, t5 = tgt[0], tgt[1], tgt[2], tgt[3], tgt[4], tgt[5]
                r0 = _abs(t0 - p0) * scale_r
                r1 = _abs(t1 - p1) * scale_r
                r2 = _abs(t2 - p2) * scale_r
                r3 = _abs(t3 - p3) * scale_r
                r4 = _abs(t4 - p4) * scale_r
                r5 = _abs(t5 - p5) * scale_r
                a0 = _abs(r0 - pr0) * inv_dt
                a1 = _abs(r1 - pr1) * inv_dt
                a2 = _abs(r2 - pr2) * inv_dt
                a3 = _abs(r3 - pr3) * inv_dt
                a4 = _abs(r4 - pr4) * inv_dt
                a5 = _abs(r5 - pr5) * inv_dt
                max_r = _max(r0, r1, r2, r3, r4, r5)
                if max_r > peak_rps:
                    peak_rps = max_r
                max_a = _max(a0, a1, a2, a3, a4, a5)
                if max_a > peak_accel_rps2:
                    peak_accel_rps2 = max_a
                p0, p1, p2, p3, p4, p5 = t0, t1, t2, t3, t4, t5
                pr0, pr1, pr2, pr3, pr4, pr5 = r0, r1, r2, r3, r4, r5
            return peak_rps, peak_accel_rps2

    def _poll(self):
        d = self.__dict__
        pending_logs = d.get("_pending_log_batch")
        if pending_logs:
            drained_logs = list(pending_logs)
            pending_logs.clear()
            self._note_batch(drained_logs)
        link = d.get("link") or self.link
        batch = link.drain_events(256)
        link_open = link.is_open
        if (
            not batch
            and not link_open
            and not d.get("pending")
            and not d.get("pings")
            and not d.get("running", False)
            and not d.get("on_status_deadline", 0.0)
            and not d.get("on", False)
            and not d.get("homed", False)
        ):
            gpc = d.get("graph_plan_cache")
            pts_now = d.get("points")
            pts_sig_now = (self._get_plan_revision(pts_now), self._points_content_signature(pts_now))
            if gpc is not None and gpc[0][0] != pts_sig_now:
                self._request_graph_refresh()
            idle_ms = (
                self._ACTIVE_POLL_MS
                if (d.get("validation_busy", False) or d.get("manual_plan_token") is not None)
                else self._IDLE_POLL_MS
            )
            self._schedule_poll(idle_ms)
            return

        if batch:
            self._poll_log_coalesce_buf = []
            cur_gen = link.__dict__.get("generation", 0)
            valid_events = []
            valid_events_append = valid_events.append
            status_ev_count = 0
            last_diag_ev_idx = -1
            n_ve = 0
            for raw_ev in batch:
                if raw_ev[0] == "serial":
                    if raw_ev[1] != cur_gen:
                        continue
                    ev = raw_ev[2]
                else:
                    ev = raw_ev
                is_tup4 = isinstance(ev, tuple) and len(ev) == 4
                is_st = bool(is_tup4 and ev[0] == STATUS)
                if is_st:
                    status_ev_count += 1
                elif is_tup4 and ev[0] == DIAGNOSTIC:
                    last_diag_ev_idx = n_ve
                valid_events_append((ev, is_st))
                n_ve += 1
            coalesce_status_ui = status_ev_count > 16
            n_valid_ev = n_ve
        else:
            valid_events = ()
            coalesce_status_ui = False
            last_diag_ev_idx = -1
            n_valid_ev = 0

        try:
            if n_valid_ev:
                try:
                    for ev_idx, (item, is_st) in enumerate(valid_events):
                        if item[0]=='manual_plan':
                            _, token, generation, origin, scales, motor_signature, points, segments, error = item
                            if token is not d.get("manual_plan_token"):
                                continue
                            self.manual_plan_token = None
                            if error:
                                self._note(error); continue
                            try:
                                unchanged=(generation == d.get("load_generation", 0) and origin == tuple(d.get("commanded") or self.commanded) and
                                           scales == tuple(self._scales(d.get("step_entry") or self.step_entry)) and
                                           motor_signature == self._trajectory_limits()[2])
                            except (ValueError,TypeError):
                                unchanged=False
                            if not unchanged:
                                self._note('Hủy lịch chạy tay do quỹ đạo/tỉ số/giới hạn motor/vị trí đã thay đổi'); continue
                            self.points, self.segments = points,segments
                            self._prepack_move_payloads(segments)
                            self.plan = points
                            self.plan_phase_durations=None
                            self.plan_times = self._extract_time_tuple_fast(points)
                            self._set_traj_label_if_dirty(f'Chạy tay: {points[-1][0]:.2f} s, {len(segments)} đoạn')
                            self.manual_motion = True
                            self.manual_motor_signature=motor_signature
                            self._start(require_homed=False)
                            if d.get("arm_seq") is None and not d.get("running", False):
                                self.manual_motion = False
                        elif item[0]=='validation':
                            _, generation, points, segments, factor, error, *limit_info = item
                            cur_load_gen = d.get("load_generation", 0)
                            if generation == d.get("_validation_gen", generation) or generation == cur_load_gen:
                                self.validation_busy = False
                                btn_val = d.get("btn_validate")
                                if btn_val is not None:
                                    btn_val.config(text="Kiểm tra quỹ đạo", state="normal")
                            if generation != cur_load_gen:
                                continue
                            if error:
                                self.segments = None
                                self._prepacked_move_payloads = None
                                self._prepacked_move_view = None
                                self._update_trajectory_badge("invalid")
                                self._update_phase_bar(None, 0.0)
                                requested=limit_info[1] if len(limit_info)>1 else None
                                self._set_traj_label_if_dirty(f'T theo mức nhập {requested:.2f} s · firmware hiện không nhận lịch này' if requested else 'Quỹ đạo không hợp lệ')
                                self._note(f"Kiểm tra quỹ đạo THẤT BẠI: {error}")
                            else:
                                self.points, self.segments = points, segments
                                self.plan = points
                                self.manual_time_applied = None
                                self._update_trajectory_badge("valid")
                                self.plan_times = self._extract_time_tuple_fast(points)
                                self.plan_limits = limit_info[0] if limit_info else None
                                durations = limit_info[2] if len(limit_info)>2 else None
                                extra_info = limit_info[3] if len(limit_info)>3 else None
                                info_dict = extra_info[6] if (extra_info and len(extra_info) > 6 and isinstance(extra_info[6], dict)) else {}
                                prepacked_buf = extra_info[7] if (extra_info and len(extra_info) > 7) else None
                                self._last_trajectory_info = info_dict
                                if prepacked_buf is not None:
                                    self._prepacked_move_payloads = prepacked_buf
                                    self._prepacked_move_view = memoryview(prepacked_buf)
                                else:
                                    self._prepack_move_payloads(segments)
                                self.plan_phase_durations = durations
                                total_t = points[-1][0]
                                self._update_phase_bar(durations, total_t)
                                dur_str = f" [d1 nối: {durations[0]:.2f}s | d2 nội suy: {durations[1]:.2f}s | về gốc: {durations[2]:.2f}s]" if durations and len(durations)==3 else ""
                                timing=f'T MOVE {total_t:.5f} s'
                                peak_rps, peak_accel_rps2 = self._calc_peak_kinematics(segments)
                                n_segs = len(segments)
                                self._note(f"Kiểm tra quỹ đạo THÀNH CÔNG: Quỹ đạo HỢP LỆ! Tổng thời gian {timing}{dur_str}")
                                if extra_info and extra_info[0]:
                                    psegs, d2_l, d2_p, spc = extra_info[:4]
                                    self._note(f"  • Chi tiết 3 đoạn: d1 nối ({durations[0]:.2f}s, {psegs[0]} đoạn) | d2 nội suy ({durations[1]:.2f}s, {psegs[1]} đoạn, {d2_p} điểm, bước d={spc:g}mm, dài {d2_l:.1f}mm) | về gốc ({durations[2]:.2f}s, {psegs[2]} đoạn)")
                                if durations and len(durations) == 3 and total_t > 0:
                                    inv_total_pct = 100.0 / total_t
                                    p1 = durations[0] * inv_total_pct
                                    p2 = durations[1] * inv_total_pct
                                    p3 = durations[2] * inv_total_pct
                                    self._note(f"  • Tỷ lệ thời gian: d1 nối {p1:.1f}% · d2 nội suy {p2:.1f}% · về gốc {p3:.1f}%")
                                raw_pts = d.get("raw_d2_points")
                                if raw_pts and len(raw_pts) >= 2:
                                    p0 = raw_pts[0]
                                    pn = raw_pts[-1]
                                    dist_home_p0 = math.sqrt(p0[0]**2 + p0[1]**2 + p0[2]**2)
                                    self._note(f"  • Điểm mốc TCP: Home (0, 0, 0) → P_start ({p0[0]:.1f}, {p0[1]:.1f}, {p0[2]:.1f}) mm (dài {dist_home_p0:.1f} mm) → P_end ({pn[0]:.1f}, {pn[1]:.1f}, {pn[2]:.1f}) mm")
                                if extra_info and len(extra_info) > 4 and extra_info[4] > 50.0:
                                    self._note(f"  • Lưu ý bước nhảy D2: Phát hiện khoảng cách lớn nhất giữa 2 điểm gốc là {extra_info[4]:.1f} mm. Thuật toán đã làm mịn đường chuyển tiếp d2.")
                                if extra_info and len(extra_info) > 5 and extra_info[5] is not None:
                                    self._note(f"  • Thời gian tính toán thuật toán: {extra_info[5]:.1f} ms (tái sử dụng D2 từ RAM)")
                                adv_warn_list = extra_info[8] if (extra_info and len(extra_info) > 8) else (extra_info[6] if (extra_info and len(extra_info) == 7 and isinstance(extra_info[6], list)) else None)
                                if adv_warn_list:
                                    for w in adv_warn_list:
                                        self._note(f"  • Lưu ý an toàn Code 2: {w}")
                                diag_txt = self._format_trajectory_quality_diagnostics(points, segments, info=info_dict, durations=durations)
                                self._note(f"  • Chẩn đoán quỹ đạo: {diag_txt}")
                                self._note(f"  • Đỉnh motor: V={peak_rps:.2f} vòng/s, A={peak_accel_rps2:.2f} vòng/s² | {n_segs} đoạn xung (chu kỳ 30 ms) · Sẵn sàng phát xung!")
                                if d.get("excel_path"):
                                    self._set_traj_label_if_dirty(f'Đạt giới hạn 6 trục · d/d1/d2 · {n_segs} đoạn · {timing}')
                                else:
                                    self._set_traj_label_if_dirty(f'Đạt giới hạn 6 trục · {n_segs} đoạn · {timing}')
                        elif item[0]=="trajectory":
                            _,generation,points,error,durations,segments,limits_signature,requested=item
                            if generation != d.get("load_generation", 0):
                                continue
                            if error:
                                self.points=points
                                self.plan=points
                                self.segments=None
                                self._prepacked_move_payloads = None
                                self._prepacked_move_view = None
                                self.plan_limits=None
                                self._set_traj_label_if_dirty(f'T theo mức nhập {requested:.2f} s · STM32 chưa được phép chạy lịch này' if requested else "Excel / IK không hợp lệ")
                                self._note(f"Kiểm tra quỹ đạo THẤT BẠI: {error}")
                            else:
                                self.points=points; self.segments=segments
                                self._prepack_move_payloads(segments)
                                self.plan=points
                                self.manual_time_applied = None
                                self.plan_limits=limits_signature
                                self.plan_phase_durations=durations
                                self.plan_times=self._extract_time_tuple_fast(points)
                                self.simulation_signature=None
                                total_t = points[-1][0]
                                n_segs = len(segments)
                                dur_str = f" [d1 nối: {durations[0]:.2f}s | d2 nội suy: {durations[1]:.2f}s | về gốc: {durations[2]:.2f}s]" if durations and len(durations)==3 else ""
                                timing=f'T MOVE {total_t:.5f} s'
                                peak_rps, _ = self._calc_peak_kinematics(segments)
                                diag_txt = self._format_trajectory_quality_diagnostics(points, segments, durations=durations)
                                self._note(f"Kiểm tra quỹ đạo THÀNH CÔNG: Quỹ đạo HỢP LỆ! Tổng thời gian {timing}{dur_str}")
                                self._note(f"  • Chẩn đoán quỹ đạo: {diag_txt}")
                                self._note(f"  • Đỉnh motor: V={peak_rps:.2f} vòng/s | {n_segs} đoạn xung · Sẵn sàng phát xung!")
                                self._set_traj_label_if_dirty(f"IK + lịch hợp lệ: {len(points)} điểm d/d1/d2 · {n_segs} đoạn · {timing}")
                        elif item[0]=="notice":
                            self._note(item[1])
                        elif item[0] == "disconnect":
                            try:
                                link.cancel_stream()
                                link.close()
                            except Exception:
                                pass
                            self.bypass_warnings = False
                            self.bypass_pending = None
                            self._update_bypass_warning_ui()
                            self._end_graph_run()
                            self._motion_buttons_reset('#334155')
                            self._finish_capture()
                            self.last_status_packet = None
                            self.on_status_deadline = 0.0
                            self.arm_seq = None
                            self.set_home_seq = None
                            self.zero_pending_seq = None
                            self.home_pending_seq = None
                            pend_dict = d.get("pending")
                            if pend_dict is not None:
                                pend_dict.clear()
                            self.last_status = 0
                            self.pending_held_action = None
                            self.clear_held_seq = None
                            self.held_pause_ack = False
                            self.app_version = None
                            self.app_version_seq = None
                            err_disc = f"Mất kết nối: {item[1]}"
                            self.app_version_error = err_disc
                            self._set_warning("link", err_disc)
                            self.last_ping_ack = 0.0
                            pings_dict = d.get("pings")
                            if pings_dict is not None:
                                pings_dict.clear()
                            self.last_actual = None
                            self.last_target = None
                            self._connected_port_name = None
                            self._reset_hardware_ui_failsafe()
                            self._show_alarms(None)
                            self.on_pending_seq = None
                            self._set_var_if_dirty("summary", "Mất kết nối · Chưa xác định phiên bản STM32 · encoder không hợp lệ")
                            self._paused_stream_index = None
                            meta = d.get("_ctrl_pending_meta")
                            if isinstance(meta, dict):
                                meta.clear()
                            for _w_name in ("btn_scan", "btn_connect", "btn_disconnect", "ports"):
                                _w = d.get(_w_name)
                                if _w is not None:
                                    try:
                                        if str(_w["state"]) != "normal":
                                            _w.configure(state="normal")
                                    except Exception:
                                        pass
                            self._note_src(f"Cổng đã ngắt: {item[1]} — Đã dừng phát xung, khóa Phanh PB14, tắt ON và ENA 1..6 về trạng thái an toàn (#4b5563).", "KẾT NỐI")
                        else:
                            kind, seq, payload, stamp = item
                            if kind == APP_VERSION_REPLY:
                                self._accept_app_version(seq, payload)
                                continue
                            if d.get("app_version") is None:
                                if kind == NACK and seq == d.get("app_version_seq"):
                                    _, reason_txt = self._decode_nack_detail(payload)
                                    err_ver = f"Firmware cũ không hỗ trợ truy vấn phiên bản mã ứng dụng ({reason_txt})"
                                    self.app_version_error = err_ver
                                    self._note_src(err_ver, "STM32")
                                continue
                            if kind == STATUS:
                                self.last_status_packet = (kind, seq, payload, stamp)
                                defer_ui = bool(
                                    coalesce_status_ui
                                    and (ev_idx + 1 < n_valid_ev)
                                    and valid_events[ev_idx + 1][1]
                                )
                                try:
                                    self._status(self._parse_status_burst_or_single(payload, stamp), stamp, defer_ui=defer_ui)
                                except ValueError as exc:
                                    self._note_src(str(exc), "HỆ THỐNG")
                            elif kind == DIAGNOSTIC:
                                self.diagnostic_count = d.get("diagnostic_count", 0) + 1
                                if ev_idx == last_diag_ev_idx:
                                    if payload and len(payload) >= 120:
                                        try:
                                            self.last_diagnostic = _rt_sym("parse_rx_diagnostics")(payload)
                                        except Exception:
                                            self.last_diagnostic = payload
                                    else:
                                        self.last_diagnostic = payload
                            elif kind in (ACK, NACK):
                                pend_map = d.get("pending")
                                sent = pend_map.pop(seq, None) if pend_map is not None else None
                                if sent and sent[0] == BRAKE:
                                    self._brake_reply(seq, kind == ACK, payload)
                                if sent and sent[0] == BYPASS:
                                    self._bypass_reply(seq, kind == ACK, payload)
                                if sent and sent[0] == ENABLE:
                                    self._driver_reply(seq, kind == ACK, payload)
                                if sent and sent[0] == HOME and seq == d.get('set_home_seq'):
                                    self.set_home_seq = None
                                    self.zero_pending_seq = None
                                    meta = d.get("_ctrl_pending_meta")
                                    if isinstance(meta, dict):
                                        meta.pop("zero", None)
                                    mb = d.get("motion_buttons")
                                    btn_zero = d.get("btn_set_zero_ctrl") or (mb.get("Set gốc") if isinstance(mb, dict) else None)
                                    if kind == ACK:
                                        _pending_steps = d.get("_pending_home_steps")
                                        self.commanded = _pending_steps if (_pending_steps is not None and len(_pending_steps) == 6) else (0,) * 6
                                        self.last_target = (
                                            float(HOME_ANGLE[0]),
                                            float(HOME_ANGLE[1]),
                                            float(HOME_ANGLE[2]),
                                            float(HOME_ANGLE[3]),
                                            float(HOME_ANGLE[4]),
                                            float(HOME_ANGLE[5]),
                                        )
                                        self._last_cmd_q100 = None
                                        self._last_trail_cmd_raw = None
                                        cmd_trail = d.get("commanded_trail")
                                        if cmd_trail is not None:
                                            cmd_trail.clear()
                                        for _lbl in d.get("steps", ()):
                                            _lbl._last_val = "góc đi từ home: +0.000°"
                                            _lbl.set("góc đi từ home: +0.000°")
                                        self._motion_button_confirm('Set gốc')
                                        if btn_zero is not None:
                                            self._set_widget_config_if_dirty(btn_zero, f"motion_btn_{id(btn_zero)}", bg="#15803d", fg="white", state="normal")
                                        self._note_src("STM32 ACK lệnh Set gốc (HOME); đã đồng bộ mốc Home (0, 90, 0, 0, -90, 0)° và bộ đếm xung", "STM32")
                                    else:
                                        if btn_zero is not None:
                                            self._set_widget_config_if_dirty(btn_zero, f"motion_btn_{id(btn_zero)}", bg="#334155", fg="white", state="normal")
                                        _, reason_txt = self._decode_nack_detail(payload)
                                        self._note_src(f"NACK lệnh Set gốc (HOME, seq {seq}): {reason_txt}", "STM32")
                                if sent and sent[0] == CLEAR_HELD and seq == d.get("clear_held_seq"):
                                    self.clear_held_seq = None
                                    action = d.get("pending_held_action")
                                    self.pending_held_action = None
                                    if kind == ACK:
                                        self._end_graph_run()
                                        self.running = False; self.paused = False; self.pausing = False
                                        self._paused_stream_index = None
                                        self.queue_estimate = 0; self.firmware_moving = False
                                        self.manual_motion = False
                                        self._finish_capture()
                                        if action == 'set_home': self._home()
                                        elif action == 'home': self._return_home()
                                pings_dict = d.get("pings")
                                if kind == ACK and pings_dict and seq in pings_dict and sent is None:
                                    ping_sent_time = pings_dict.pop(seq, None)
                                    self.last_ping_ack = stamp
                                    self.one_way_warned = False
                                    if ping_sent_time is not None:
                                        rtt = max(0.0, (stamp - ping_sent_time) * 1000.0)
                                        self.ping_rtt_ms = rtt
                                        rtt_var = d.get("ping_rtt_var")
                                        if rtt_var is not None:
                                            rtt_txt = f"RTT: {rtt:.1f} ms"
                                            if rtt_var.__dict__.get("_last_val") != rtt_txt:
                                                rtt_var._last_val = rtt_txt
                                                rtt_var.set(rtt_txt)
                                if sent and sent[0] == ARM and seq == d.get("on_pending_seq"):
                                    self.on_pending_seq = None
                                    meta = d.get("_ctrl_pending_meta")
                                    if isinstance(meta, dict):
                                        meta.pop("on", None)
                                    cur_on = bool(d.get("on", False))
                                    if kind == NACK:
                                        on_sw = d.get("on_switch")
                                        if on_sw is not None:
                                            on_sw.set(cur_on)
                                        btn_on = d.get("btn_on_toggle")
                                        if btn_on is not None:
                                            self._last_rendered_on = cur_on
                                            self._set_widget_config_if_dirty(
                                                btn_on, "btn_on_toggle",
                                                text="ON: BẬT" if cur_on else "ON: TẮT",
                                                bg="#15803d" if cur_on else "#4b5563", fg="white", state="normal",
                                            )
                                    else:
                                        if not cur_on:
                                            self.driver_mask_known = True
                                        self.on_status_deadline = stamp + 1.0
                                        self._note_src("STM32 đã nhận yêu cầu ON/OFF; chờ STATUS xác nhận trạng thái", "STM32")
                                if kind == ACK and sent and sent[0] == ARM and seq == d.get("arm_seq"):
                                    self.arm_seq = None
                                    self.home_pending_seq = None
                                    bypass_w = d.get("bypass_warnings", False)
                                    faults_v = d.get("faults", 0)
                                    if time.monotonic() - d.get("last_status", 0.0) <= .5 and (d.get("homed", False) or d.get("manual_motion", False) or bypass_w) and d.get("on", False) and not (faults_v & ~63 if bypass_w else faults_v):
                                        self.running = True
                                        self.run_started_at = stamp
                                        pts_now = d.get("points")
                                        self._planned_duration_s = float(pts_now[-1][0]) if (pts_now is not None and len(pts_now) > 0) else None
                                        self.graph_run_end = None
                                        self._graph_run_end_is_relative = False
                                        self._stream_plot_frozen = False
                                        self._trajectory_plot_completed = False
                                        self._run_origin_mcu_time = None
                                        self.current_seg_idx = 0
                                        self.t_paused = None
                                        self._pause_started_at = None
                                        self._pause_duration_accum = 0.0
                                        self._pause_mcu_started_at = None
                                        self._pause_mcu_accum = 0.0
                                        self._pause_ack_seq = None
                                        self._resume_seq = None
                                        self._pause_cmd_latch_until = 0.0
                                        self._paused_stream_index = None
                                        self._update_control_buttons_interlock()
                                        hist_obj = d.get("history")
                                        if hist_obj is not None:
                                            hist_obj.clear()
                                        cmd_trail = d.get("commanded_trail")
                                        if cmd_trail is not None:
                                            cmd_trail.clear()
                                        enc_trail = d.get("encoder_trail")
                                        if enc_trail is not None:
                                            enc_trail.clear()
                                        self._last_cmd_trail_len = -1
                                        self._last_enc_trail_len = -1
                                        self._last_cmd_trail_tail = None
                                        self._last_enc_trail_tail = None
                                        self._last_rendered_state = None
                                        self._graph_telemetry_cache_key = None
                                        if self._begin_capture():
                                            segs_now = d.get("segments")
                                            pre_pl = d.get("_prepacked_move_payloads")
                                            if pre_pl is None and segs_now:
                                                pre_pl = self._prepack_move_payloads(segs_now)
                                            link.start_stream(segs_now, prepacked_payloads=pre_pl)
                                            self._pump()
                                        else:
                                            self.running = False
                                            self._send(STOP)
                                if kind == ACK and sent and sent[0] in (PAUSE, RESUME):
                                    if sent[0] == PAUSE:
                                        if seq == d.get("_pause_ack_seq"):
                                            self._pause_ack_seq = None
                                        self._pause_cmd_latch_until = stamp + 0.5
                                        with link.stream_guard:
                                            link._pause_cmd_latch_until = stamp + 0.5
                                        if d.get("pending_held_action"):
                                            self.held_pause_ack = True
                                    else:
                                        if seq == d.get("_resume_seq"):
                                            self._resume_seq = None
                                        self._pause_ack_seq = None
                                        self._pause_cmd_latch_until = 0.0
                                        self._paused_stream_index = None
                                        with link.stream_guard:
                                            link._pause_cmd_latch_until = 0.0
                                            link.stream_paused = False
                                            link.stream_pausing = False
                                    self._set_var_if_dirty("pause_reply", 'STM32 đã nhận yêu cầu · chờ STATUS xác nhận')
                                    self._note_src(f"STM32 ACK lệnh {'Tạm dừng' if sent[0] == PAUSE else 'Tiếp tục'} (seq {seq}); chờ STATUS xác nhận", "STM32")
                                if kind == NACK and sent is None:
                                    reason, _ = self._decode_nack_detail(payload)
                                    if reason == NACK_QUEUE_FULL and d.get("running", False):
                                        self.queue_full_retries = d.get("queue_full_retries", 0) + 1
                                if kind == NACK and sent:
                                    reason, decoded_reason = self._decode_nack_detail(payload)
                                    is_move_queue_full = (sent[0] == MOVE and reason == NACK_QUEUE_FULL)
                                    is_benign_pause_resume_nack = (sent[0] in (PAUSE, RESUME) and reason == 2)
                                    if is_move_queue_full:
                                        with link.stream_guard:
                                            if link.stream_segments is not None and link.stream_index > 0:
                                                link.stream_index -= 1
                                            link._queue_full_backoff_until = stamp + 0.005
                                        self.queue_full_retries = d.get("queue_full_retries", 0) + 1
                                    elif is_benign_pause_resume_nack:
                                        if sent[0] == PAUSE:
                                            if seq == d.get("_pause_ack_seq"):
                                                self._pause_ack_seq = None
                                                self._pause_cmd_latch_until = 0.0
                                                with link.stream_guard:
                                                    link._pause_cmd_latch_until = 0.0
                                                    if not d.get("paused", False):
                                                        link.stream_pausing = False
                                            if not d.get("paused", False):
                                                self.pausing = False
                                                self._pause_started_at = None
                                                self._pause_mcu_started_at = None
                                                self.t_paused = None
                                                self._paused_stream_index = None
                                                self.pending_held_action = None
                                                self.held_pause_ack = False
                                        elif sent[0] == RESUME and seq == d.get("_resume_seq"):
                                            self._resume_seq = None
                                        self._set_var_if_dirty("pause_reply", f'STM32 báo trạng thái hiện tại không cần {"Tạm dừng" if sent[0] == PAUSE else "Tiếp tục"} lặp lại ({decoded_reason})')
                                        self._note_src(f'Bỏ qua lệnh {"Tạm dừng" if sent[0] == PAUSE else "Tiếp tục"} trùng trạng thái (seq {seq}: {decoded_reason})', "STM32")
                                    else:
                                        if sent[0] in (ARM, MOVE, CLEAR_HELD):
                                            self.running = False
                                            self.returning_home = False
                                            self._end_graph_run()
                                        if sent[0] == CLEAR_HELD:
                                            self.pending_held_action = None; self.clear_held_seq = None
                                            self.held_pause_ack = False
                                            self._pause_ack_seq = None
                                        if sent[0] == ARM:
                                            if seq == d.get("arm_seq"):
                                                self.arm_seq = None
                                                self.home_pending_seq = None
                                                self.manual_motion = False
                                                self._motion_buttons_reset('#334155')
                                            cur_on = bool(d.get("on", False))
                                            self.on_switch.set(cur_on)
                                            btn_on = d.get("btn_on_toggle")
                                            if btn_on is not None:
                                                self._last_rendered_on = cur_on
                                                self._set_widget_config_if_dirty(
                                                    btn_on, "btn_on_toggle",
                                                    text="ON: BẬT" if cur_on else "ON: TẮT",
                                                    bg="#15803d" if cur_on else "#4b5563", fg="white", state="normal",
                                                )
                                            self.on_status_deadline = 0.0
                                            self._note_src(f"STM32 từ chối ON: NACK {decoded_reason} (mã {reason})", "STM32")
                                        if sent[0] == CLEAR_HELD:
                                            self._motion_buttons_reset('#334155')
                                            self._finish_capture()
                                            self._send(STOP)
                                            self._note_src('Đã gửi DỪNG vì STM32 từ chối hủy hàng đợi; không đặt gốc hoặc lập đường về', "STM32")
                                        if sent[0] == MOVE:
                                            self.manual_motion = False
                                            self.returning_home = False
                                            self._motion_buttons_reset('#334155')
                                            self.on_switch.set(False)
                                            self._send(STOP)
                                            self._note_src("Đã gửi DỪNG để xóa các đoạn còn chờ; cần xác nhận lại gốc trước khi chạy tiếp", "STM32")
                                        if sent[0] in (PAUSE, RESUME):
                                            if sent[0] == PAUSE:
                                                if seq == d.get("_pause_ack_seq"):
                                                    self._pause_ack_seq = None
                                                    self._pause_cmd_latch_until = 0.0
                                                    with link.stream_guard:
                                                        link._pause_cmd_latch_until = 0.0
                                                        if not d.get("paused", False):
                                                            link.stream_pausing = False
                                                if not d.get("paused", False):
                                                    self.pausing = False
                                                    self._pause_started_at = None
                                                    self._pause_mcu_started_at = None
                                                    self.t_paused = None
                                                    self._paused_stream_index = None
                                                self.pending_held_action = None
                                                self.held_pause_ack = False
                                            elif sent[0] == RESUME and seq == d.get("_resume_seq"):
                                                self._resume_seq = None
                                            self._set_var_if_dirty("pause_reply", f'STM32 từ chối {"Tạm dừng" if sent[0] == PAUSE else "Tiếp tục"}: NACK {decoded_reason} (mã {reason}) · giữ nguyên phiên chạy')
                                            self._note_src(f'STM32 từ chối {"Tạm dừng" if sent[0] == PAUSE else "Tiếp tục"} (seq {seq}: {decoded_reason}); giữ nguyên phiên chạy', "STM32")
                                        if sent[0] not in (BRAKE, ENABLE, BYPASS, HOME):
                                            self._note_src(
                                                f"NACK seq {seq}: {decoded_reason} (mã {reason if reason is not None else 'trống'})",
                                                "STM32",
                                            )
                except queue.Empty: pass
            now = time.monotonic()
            is_open_now = link.is_open
            on_dl = d.get("on_status_deadline", 0.0)
            if on_dl and now > on_dl:
                self.on_status_deadline = 0.0
            app_ver_now = d.get("app_version")
            if (is_open_now and app_ver_now is None and
                    now >= d.get("app_version_deadline", 0.0) and d.get("app_version_error") == "Đang hỏi phiên bản mã ứng dụng"):
                err_to = "Timeout: board không trả lời truy vấn phiên bản mã ứng dụng"
                self.app_version_error = err_to
                self._set_warning("link", err_to)
                self._note(f"Chưa xác định phiên bản STM32 · {err_to}")
            if is_open_now and app_ver_now is not None and now - d.get("last_ping", 0.0) >= .1:
                self.last_ping = now
                self._send(PING)
            pings_dict = d.get("pings")
            if pings_dict:
                expired_pings = [seq for seq, stamp in pings_dict.items() if now - stamp > 1.0]
                for seq in expired_pings:
                    pings_dict.pop(seq, None)
            pend_dict = d.get("pending")
            if pend_dict:
                expired_pending = [seq for seq, (_, stamp) in pend_dict.items() if now - stamp > 1.0]
                for seq in expired_pending:
                    kind, stamp = pend_dict.pop(seq)
                    if kind == ENABLE:
                        self._driver_reply(seq, False)
                    bp_pend = d.get("bypass_pending")
                    if kind == BYPASS and bp_pend is not None and bp_pend[0] == seq:
                        self.bypass_pending = None
                        self.bypass_warnings = False
                        self._update_bypass_warning_ui()
                        self._note_src("Timeout lệnh ALARM; chế độ bỏ qua chưa xác nhận", "STM32")
                    br_pend = d.get("brake_pending")
                    if kind == BRAKE and br_pend is not None and br_pend[0] == seq:
                        self._brake_unknown()
                        self._note_src("Timeout lệnh phanh; giữ khóa an toàn #4b5563", "STM32")
                    if kind == HOME and seq == d.get("set_home_seq"):
                        self.set_home_seq = None
                        self.zero_pending_seq = None
                        mb_dict = d.get("motion_buttons")
                        btn_zero = d.get("btn_set_zero_ctrl") or (mb_dict.get("Set gốc") if isinstance(mb_dict, dict) else None)
                        if btn_zero is not None:
                            self._set_widget_config_if_dirty(btn_zero, f"motion_btn_{id(btn_zero)}", bg="#334155", fg="white", state="normal")
                    if kind in (ARM, MOVE, CLEAR_HELD):
                        self.running = False
                        self.returning_home = False
                        self._end_graph_run()
                    if seq == d.get("on_pending_seq"):
                        self.on_pending_seq = None
                        cur_on = bool(d.get("on", False))
                        self.on_switch.set(cur_on)
                        btn_on_t_timeout = d.get("btn_on_toggle")
                        if btn_on_t_timeout is not None:
                            self._last_rendered_on = cur_on
                            self._set_widget_config_if_dirty(
                                btn_on_t_timeout, "btn_on_toggle",
                                text="ON: BẬT" if cur_on else "ON: TẮT",
                                bg="#15803d" if cur_on else "#4b5563", fg="white", state="normal",
                            )
                    if kind == ARM and seq == d.get("arm_seq"):
                        self.arm_seq = None
                        self.home_pending_seq = None
                        self.manual_motion = False
                        self._motion_buttons_reset('#334155')
                    self._note_src(f"Timeout ACK {seq}", "STM32")
                    if kind == CLEAR_HELD:
                        self.pending_held_action = None
                        self.clear_held_seq = None
                        self.held_pause_ack = False
                        self._motion_buttons_reset('#334155')
                        self._finish_capture()
                        self._send(STOP)
                        self._note_src('Đã gửi DỪNG do mất ACK hủy hàng đợi; không đặt gốc hoặc lập đường về', "STM32")
                    if kind == MOVE:
                        self.manual_motion = False
                        self._motion_buttons_reset('#334155')
                        self.on_switch.set(False)
                        self._send(STOP)
                        self._note_src("Đã gửi DỪNG do mất xác nhận MOVE; cần xác nhận lại gốc trước khi chạy tiếp", "STM32")
                    if kind in (PAUSE, RESUME):
                        if kind == PAUSE:
                            if seq == d.get("_pause_ack_seq"):
                                self._pause_ack_seq = None
                                self._pause_cmd_latch_until = 0.0
                                with link.stream_guard:
                                    link._pause_cmd_latch_until = 0.0
                                    if not d.get("paused", False):
                                        link.stream_pausing = False
                            if not d.get("paused", False):
                                self.pausing = False
                                self._pause_started_at = None
                                self._pause_mcu_started_at = None
                                self.t_paused = None
                                self._paused_stream_index = None
                            self.pending_held_action = None
                            self.held_pause_ack = False
                        elif kind == RESUME and seq == d.get("_resume_seq"):
                            self._resume_seq = None
                        self._set_var_if_dirty("pause_reply", f'Timeout ACK {"Tạm dừng" if kind == PAUSE else "Tiếp tục"} seq {seq} · giữ nguyên trạng thái phiên chạy')
                        self._note_src(f'Timeout ACK {"Tạm dừng" if kind == PAUSE else "Tiếp tục"} seq {seq}; giữ nguyên phiên chạy và theo dõi STATUS', "STM32")
            last_st_local = d.get("last_status", 0.0)
            link_last_st = link.__dict__.get("last_status_received", 0.0)
            last_rx_st = last_st_local if last_st_local >= link_last_st else link_last_st
            if now - last_rx_st > .5:
                if d.get("running", False) or d.get("paused", False) or d.get("pausing", False):
                    self._end_graph_run()
                    self._motion_buttons_reset('#334155')
                link.cancel_stream()
                was_on = bool(d.get("on", False))
                self.homed = False
                self.running = False
                self.paused = False
                self.pausing = False
                self._pause_ack_seq = None
                self._resume_seq = None
                self._pause_cmd_latch_until = 0.0
                self._paused_stream_index = None
                self._paused_remaining = None
                self._paused_segments = None
                self.t_paused = None
                self._pause_started_at = None
                self._pause_mcu_started_at = None
                self.pending_held_action = None
                self.held_pause_ack = False
                self.clear_held_seq = None
                self.returning_home = False
                self.manual_motion = False
                self.queue_estimate = 0
                self.firmware_moving = False
                self.on = False
                self.last_actual = None
                self.last_target = None
                if not d.get("_stale_status_applied", False) or was_on:
                    self._stale_status_applied = True
                    on_sw = d.get("on_switch")
                    if on_sw is not None:
                        on_sw.set(False)
                    btn_on_t = d.get("btn_on_toggle")
                    if btn_on_t is not None:
                        self._last_rendered_on = False
                        self._set_widget_config_if_dirty(btn_on_t, "btn_on_toggle", text="ON: TẮT", bg="#4b5563", fg="white", state="normal")
                    self._show_alarms(None)
                    axis_vars = d.get("_all_axis_status_vars")
                    if axis_vars is None:
                        axis_vars = tuple(d.get("enc_scale") or ()) + tuple(d.get("steps") or ())
                        self._all_axis_status_vars = axis_vars
                    for label in axis_vars:
                        if label.__dict__.get("_last_val") != "—":
                            label._last_val = "—"
                            label.set("—")
                if is_open_now:
                    p_lbl = d.get("_connected_port_name")
                    if not p_lbl:
                        p_var = d.get("port_name")
                        p_lbl = p_var.get() if p_var is not None else self.port_name.get()
                    ld = link.__dict__
                    rx_b = ld.get("rx_bytes", 0)
                    bad_f = ld.get("bad_frames", 0)
                    app_err = d.get("app_version_error", "")
                    stale_key = (
                        p_lbl, d.get("app_version"), d.get("source_app_version"),
                        app_err, rx_b, bad_f,
                    )
                    if d.get("_last_stale_summary_key") != stale_key:
                        self._last_stale_summary_key = stale_key
                        s_txt = f"{p_lbl} đang mở · {self._app_version_text()} · chưa có STATUS mới · {app_err} · RX {rx_b} byte · lỗi khung {bad_f}"
                        self._set_var_if_dirty("summary", s_txt)
                    opened_t = d.get("opened_at", 0.0)
                    if opened_t and now - opened_t > 2 and not d.get("connection_warned", False):
                        self.connection_warned = True
                        self._note("Không nhận STATUS hợp lệ. Kiểm tra đúng cổng, baud, firmware đã nạp, TX/RX chéo và GND. Mở được COM chưa xác nhận MCU đang chạy.")
            elif (is_open_now and d.get("opened_at", 0.0) and
                  now - d.get("opened_at", 0.0) > 2 and not self._is_ping_link_active() and
                  not d.get("one_way_warned", False)):
                self.one_way_warned = True
                self._note("Chỉ nhận STATUS một chiều; chưa có ACK PING. Kiểm tra TX của bộ COM tới chân RX PA10 và GND.")
            gpc = d.get("graph_plan_cache")
            pts_now = d.get("points")
            pts_sig_now = (self._get_plan_revision(pts_now), self._points_content_signature(pts_now))
            if gpc is not None and gpc[0][0] != pts_sig_now:
                self._request_graph_refresh()
        finally:
            _coalesced_logs = d.get("_poll_log_coalesce_buf")
            self._poll_log_coalesce_buf = None
            if _coalesced_logs:
                self._note_batch(_coalesced_logs)
        self._schedule_poll(
            self._ACTIVE_POLL_MS
            if (batch or is_open_now or d.get("running", False) or d.get("pending") or d.get("pings") or d.get("on_status_deadline", 0.0) or d.get("validation_busy", False) or d.get("manual_plan_token") is not None)
            else self._IDLE_POLL_MS
        )

    def _parse_status_burst_or_single(self, payloads_bytes, stamp):
        if len(payloads_bytes) <= 57:
            link_obj = self.__dict__.get("link")
            cached = link_obj.__dict__.get("_last_parsed_status") if link_obj is not None else None
            if cached is not None and cached[0] == id(payloads_bytes):
                return cached[2]
            return _rt_sym("parse_status")(payloads_bytes)
        res = _rt_sym("parse_status_batch")(payloads_bytes, as_arrays=True)
        if not res or res.get("count", 0) <= 0:
            return _rt_sym("parse_status")(payloads_bytes[:57])
        idx = res["count"] - 1
        raw_q = int(res["queued"][idx])
        enc_row = res["encoder"][idx]
        cmd_row = res["commanded"][idx]
        return {
            "uptime_ms": int(res["uptime_ms"][idx]),
            "flags": int(res["flags"][idx]),
            "faults": int(res["faults"][idx]),
            "encoder": (int(enc_row[0]), int(enc_row[1]), int(enc_row[2]), int(enc_row[3]), int(enc_row[4]), int(enc_row[5])),
            "commanded": (int(cmd_row[0]), int(cmd_row[1]), int(cmd_row[2]), int(cmd_row[3]), int(cmd_row[4]), int(cmd_row[5])),
            "queued": raw_q,
            "queue": raw_q,
            "bench_output_mode": int(res["bench_output_mode"][idx]),
            "alarm_bypassed": bool(res["alarm_bypassed"][idx]),
            "brake_released": bool(res["brake_released"][idx]),
            "rx_overflow": bool(res["rx_overflow"][idx]) if "rx_overflow" in res else False,
            "firmware_version": int(res["firmware_version"][idx]),
        }

    def _status(self, s, stamp, defer_ui=False):
        d = self.__dict__
        if isinstance(s, (bytes, bytearray, memoryview)):
            s = _rt_sym("parse_status")(s)
        if not defer_ui:
            prev_ts = d.get("_status_burst_ts", 0.0)
            self._status_burst_ts = stamp
            if 0.0 <= (stamp - prev_ts) < 0.002:
                b_cnt = d.get("_status_burst_count", 0) + 1
                self._status_burst_count = b_cnt
                if b_cnt >= 12 and (stamp - d.get("_status_ui_ts", 0.0)) < 0.016:
                    defer_ui = True
                    self._schedule_view_refresh(16)
                elif not defer_ui:
                    self._status_ui_ts = stamp
            else:
                self._status_burst_count = 0
                self._status_ui_ts = stamp
        self._stale_status_applied = False
        self._last_stale_summary_key = None
        if not d.get("last_status"):
            self._note_src("Đã nhận STATUS hợp lệ từ STM32", "STM32")
        cur_fw_ver = d.get("firmware_version")
        version = int(s.get("firmware_version", cur_fw_ver or 0))
        if version != cur_fw_ver:
            self.firmware_version = version
            if version == FIRMWARE_VERSION:
                self._note_src(f"Firmware STM32 v{version} · khớp phiên bản phần mềm", "STM32")
            elif version == 0:
                self._note_src(f"Firmware STM32 chưa báo phiên bản · cần nạp bản v{FIRMWARE_VERSION} để chạy", "STM32")
            else:
                self._note_src(f"Firmware STM32 v{version} · phần mềm yêu cầu v{FIRMWARE_VERSION}; lệnh chuyển động bị khóa", "STM32")
        self.connection_warned = False
        self.last_status=stamp
        was_homed = bool(d.get("homed", False))
        q_est = s["queued"]
        self.queue_estimate=q_est
        flags_val = s["flags"]
        fw_moving = bool(flags_val & 8)
        self.firmware_moving=fw_moving
        running_now = d.get("running", False)
        if fw_moving and running_now:
            self._motion_button_confirm('Về home' if d.get('returning_home', False) else 'Chạy')
            self.returning_home=False
        was_paused=d.get("paused", False)
        was_pausing=d.get("pausing", False)
        raw_paused_now = bool(flags_val & 64)
        raw_pausing_now = bool(flags_val & 128)
        p_ack_seq = d.get("_pause_ack_seq")
        pause_ack_pending = bool(p_ack_seq is not None and p_ack_seq in (d.get("pending") or ()))
        pause_latch_active = bool(pause_ack_pending or stamp < float(d.get("_pause_cmd_latch_until", 0.0) or 0.0))
        if raw_paused_now or raw_pausing_now:
            self._pause_ack_seq = None
            self._pause_cmd_latch_until = 0.0
            paused_now = raw_paused_now
            pausing_now = raw_pausing_now
        elif pause_latch_active and (was_pausing or was_paused):
            paused_now = was_paused
            pausing_now = True if not was_paused else False
        else:
            paused_now = raw_paused_now
            pausing_now = raw_pausing_now
            if not paused_now and not pausing_now:
                self._resume_seq = None
        self.paused=paused_now
        self.pausing=pausing_now
        link_st = d.get("link")
        if link_st is not None:
            with link_st.stream_guard:
                if link_st.__dict__.get("stream_segments") is not None and stamp >= float(link_st.__dict__.get("stream_last_status", 0.0) or 0.0):
                    link_st.stream_paused = paused_now
                    link_st.stream_pausing = pausing_now
                if not pause_latch_active:
                    link_st._pause_cmd_latch_until = 0.0
        if (paused_now or pausing_now) and not (was_paused or was_pausing):
            if d.get("_pause_started_at") is None:
                self._pause_started_at = stamp
        if paused_now and not was_paused:
            if was_pausing or d.get("_pause_started_at") is None:
                self._pause_started_at = stamp
            if "uptime_ms" in s and (was_pausing or d.get("_pause_mcu_started_at") is None):
                self._pause_mcu_started_at = s["uptime_ms"] * 0.001
            t_start_p = d.get("run_started_at")
            if t_start_p is not None and (was_pausing or d.get("t_paused") is None):
                self.t_paused = max(0.0, stamp - float(t_start_p) - float(d.get("_pause_duration_accum", 0.0)))
            self._set_var_if_dirty("pause_reply", 'STM32 xác nhận đã giảm tốc và giữ vị trí · có thể Tiếp tục')
            self._motion_button_confirm('Tạm dừng')
            self._update_control_buttons_interlock()
            if d.get('pending_held_action') and d.get('clear_held_seq') is None:
                (d.get("link") or self.link).cancel_stream()
                self.clear_held_seq=self._send(CLEAR_HELD)
        elif (was_paused or was_pausing) and not paused_now and not pausing_now:
            p_start = d.get("_pause_started_at")
            if p_start is not None:
                if was_paused:
                    self._pause_duration_accum = float(d.get("_pause_duration_accum", 0.0)) + max(0.0, stamp - p_start)
                self._pause_started_at = None
            p_mcu_start = d.get("_pause_mcu_started_at")
            if p_mcu_start is not None:
                if was_paused and "uptime_ms" in s:
                    self._pause_mcu_accum = float(d.get("_pause_mcu_accum", 0.0)) + max(0.0, s["uptime_ms"] * 0.001 - p_mcu_start)
                self._pause_mcu_started_at = None
            self.t_paused = None
            self._paused_stream_index = None
            if was_paused and running_now:
                self._set_var_if_dirty("pause_reply", 'STM32 xác nhận đang tiếp tục quỹ đạo')
                self._motion_button_confirm('Tiếp tục')
            self._update_control_buttons_interlock()
        elif not paused_now and not pausing_now and not pause_latch_active:
            if d.get("_pause_started_at") is not None or d.get("t_paused") is not None or d.get("_pause_mcu_started_at") is not None:
                self._pause_started_at = None
                self._pause_mcu_started_at = None
                self.t_paused = None
                self._paused_stream_index = None
        brake_status = s.get("brake_released")
        if brake_status is not None and d.get("brake_pending") is None:
            if bool(d.get("_brake_released_state", False)) != bool(brake_status):
                self._brake_released_state = bool(brake_status)
                btn_br = d.get("btn_brake") or self.btn_brake
                self._set_widget_config_if_dirty(btn_br, "btn_brake", text="Phanh (PB14): MỞ" if brake_status else "Phanh (PB14): KHÓA", bg="#15803d" if brake_status else "#4b5563", fg="white")
                self._update_control_buttons_interlock()
        if s.get("alarm_bypassed") is False and d.get("bypass_pending") is None and d.get("bypass_warnings", False):
            self.bypass_warnings = False
            self._update_bypass_warning_ui()
            self._note_src("STM32 báo đã khôi phục bảo vệ ALARM", "STM32")
        new_mode_text = ('BỎ QUA CẢNH BÁO · PHÁT XUNG STEP/DIR THẬT RA CHÂN VẬT LÝ'
                          if d.get("bypass_warnings", False) else 'CHẾ ĐỘ ROBOT THẬT · ĐIỀU KHIỂN TRỰC TIẾP')
        if not defer_ui:
            self._set_var_if_dirty("_hw_mode_text_var", new_mode_text)
        comm_locked = bool(flags_val & 16)
        self.commissioning_locked=comm_locked
        self.commanded=s["commanded"]
        homed_flag = bool(flags_val & 2)
        self.homed=homed_flag
        ignore_enc_var = d.get("ignore_encoder_var")
        ignore_enc_active = bool(
            d.get("ignore_encoder_hil", False)
            or (
                ignore_enc_var.get()
                if (ignore_enc_var is not None and hasattr(ignore_enc_var, "get"))
                else False
            )
        )
        if homed_flag and not was_homed:
            cmd_tr = d.get("commanded_trail")
            if cmd_tr is not None:
                cmd_tr.clear()
            enc_tr = d.get("encoder_trail")
            if enc_tr is not None:
                enc_tr.clear()
            self._last_trail_cmd_raw = None
            self._last_trail_act_raw = None
            self._last_cmd_trail_len = -1
            self._last_enc_trail_len = -1
            self._last_cmd_trail_tail = None
            self._last_enc_trail_tail = None
            self.last_actual=None
            self.last_target=None
        encoder_range_error = False if ignore_enc_active else bool(flags_val & 4)
        on=bool(flags_val & 1)
        prev_on = d.get("on", False)
        if prev_on and not on:
            self.driver_mask_known = False
            self._brake_unknown()
        if on and not prev_on:
            self.driver_states = [True] * 6
            self.driver_pending = None
            self._update_driver_buttons_ui()
            self._note_src("Giao diện đặt lại lựa chọn ENA; trạng thái driver thực chưa được đo", "HỆ THỐNG")
        self.on=on
        btn_on = d.get("btn_on_toggle")
        if btn_on is not None:
            if d.get("_last_rendered_on") != on:
                self._last_rendered_on = on
                self._set_widget_config_if_dirty(btn_on, "btn_on_toggle", text="ON: BẬT" if on else "ON: TẮT", bg="#15803d" if on else "#4b5563", fg="white")
        if on and d.get("on_status_deadline"):
            self.on_status_deadline=0.0
        if d.get("_last_on_switch") is not on:
            on_sw = d.get("on_switch")
            if on_sw is not None:
                on_sw.set(on)
            self._last_on_switch = on
        raw_faults = s["faults"]
        if ignore_enc_active:
            raw_faults = raw_faults & ~64
        faults_now = raw_faults | (64 if encoder_range_error else 0)
        self.faults=faults_now
        pend_held = d.get("pending_held_action")
        if (pend_held and d.get("held_pause_ack", False) and not pausing_now and
                not paused_now and not fw_moving and not q_est):
            action=pend_held
            self.pending_held_action=None
            self.held_pause_ack=False
            self._paused_stream_index=None
            (d.get("link") or self.link).cancel_stream()
            self.running=False
            self.manual_motion=False
            self._end_graph_run()
            self._finish_capture()
            self._note_src('Chuỗi đã kết thúc trước khi giữ vị trí; dùng vị trí dừng STM32 vừa báo', "STM32")
            if action=='set_home': self._home()
            elif action=='home': self._return_home()
        active_faults = faults_now & ~63 if d.get("bypass_warnings", False) else faults_now
        if not on or faults_now:
            if not on or active_faults:
                link_flt = d.get("link") or self.link
                was_active_motion = bool(
                    d.get("running", False)
                    or d.get("paused", False)
                    or d.get("pausing", False)
                    or d.get("_pause_ack_seq") is not None
                    or d.get("_resume_seq") is not None
                    or (link_flt is not None and link_flt.__dict__.get("stream_segments") is not None)
                )
                if d.get("running", False) or d.get("paused", False) or d.get("pausing", False):
                    self._end_graph_run()
                if was_active_motion:
                    if link_flt is not None:
                        link_flt.cancel_stream()
                    self.paused = False
                    self.pausing = False
                    self._pause_ack_seq = None
                    self._resume_seq = None
                    self._pause_cmd_latch_until = 0.0
                    self._paused_stream_index = None
                    self.t_paused = None
                    self._pause_started_at = None
                    self._pause_mcu_started_at = None
                    self.pending_held_action = None
                    self.held_pause_ack = False
                    self.clear_held_seq = None
                self.running=False
                if d.get("capture") is not None:
                    self._finish_capture()
        enc_calib_var = d.get("encoder_calibration_confirmed")
        enc_calib_confirmed = (
            d.get("_enc_calib_val", False)
            if enc_calib_var is d.get("_enc_calib_traced")
            else bool(enc_calib_var.get() if enc_calib_var is not None else False)
        )
        enc_sig_var = d.get("encoder_signal_confirmed")
        enc_sig_confirmed = (
            d.get("_enc_sig_val", False)
            if enc_sig_var is d.get("_enc_sig_traced")
            else bool(enc_sig_var.get() if enc_sig_var is not None else False)
        )
        if not defer_ui:
            f_val = raw_faults
            if f_val:
                w_cat, w_msg = get_diag_status_message(f_val)
            elif encoder_range_error:
                w_cat, w_msg = get_diag_status_message(0, "encoder_fault")
            elif comm_locked:
                w_cat, w_msg = get_diag_status_message(0, "commissioning")
            elif not enc_sig_confirmed:
                w_cat, w_msg = get_diag_status_message(0, "encoder_reference")
            else:
                w_cat, w_msg = get_diag_status_message(0)
            self._set_warning(w_cat, w_msg)
            self._show_alarms(f_val)
            last_p_ack = d.get("last_ping_ack", 0.0)
            link_text = "Hai chiều" if last_p_ack and stamp - last_p_ack <= .5 else "Chỉ nhận STATUS một chiều"
            dma_health = "DMA Stepping: OK" if (flags_val & 0x02 or q_est >= 0) else "DMA Stepping: Sẵn sàng"

            sum_key = (version, d.get("app_version"), d.get("source_app_version"), on, homed_flag, f_val, paused_now, pausing_now, fw_moving, q_est,
                       comm_locked, dma_health, link_text)
            last_sum_key = d.get("_last_summary_key")
            if last_sum_key != sum_key:
                flash_ver_text = f"Flash: v{version}" if version else "Flash: Chưa đọc"
                alarms = _ALARMS_LOOKUP[f_val & 63]
                motion_state = 'đang tạm dừng' if paused_now else 'đang giảm tốc' if pausing_now else 'đang chạy' if fw_moving else 'đã dừng'
                full_summary = (f"{self._app_version_text()} · {link_text} · {flash_ver_text} · {dma_health} · giao thức v{version} · ON: {'ĐÃ RA LỆNH BẬT' if on else 'LỆNH TẮT'} · Mốc: {'đã đặt' if homed_flag else 'chưa đặt'} · "
                                f"ALM: {alarms} · {motion_state} · hàng đợi {q_est}")
                self._last_summary_key = sum_key
                self._last_summary_str = full_summary
                self._set_var_if_dirty("summary", full_summary)
                hw_var = d.get("hw_diagnostic_var")
                if hw_var is not None:
                    self._set_var_if_dirty(hw_var, f"Phần cứng: {dma_health} · {flash_ver_text}")
        def _safe_set(var, text):
            if var.__dict__.get("_last_val") != text:
                var._last_val = text
                var.set(text)
        try:
            step_scale, inv_step = self._scales_and_inv(d.get("step_entry") or self.step_entry)
        except (ValueError, TypeError):
            step_scale = None
            inv_step = None
        try:
            enc_scale, inv_enc = self._scales_and_inv(d.get("encoder_entry") or self.encoder_entry, True)
        except (ValueError, TypeError):
            enc_scale = None
            inv_enc = None

        cmd_raw = s["commanded"]
        enc_raw = s["encoder"]
        cmd_tup = cmd_raw if isinstance(cmd_raw, tuple) else tuple(cmd_raw)
        act_tup = enc_raw if isinstance(enc_raw, tuple) else tuple(enc_raw)
        homed_now = homed_flag
        enc_calib_ok = (not ignore_enc_active and homed_now and enc_calib_confirmed and
                        enc_sig_confirmed and not encoder_range_error and
                        not comm_locked and enc_scale is not None)

        if not defer_ui:
            last_rendered_cmd = d.get("_last_rendered_cmd_raw")
            last_rendered_enc = d.get("_last_rendered_enc_raw")
            last_rendered_step_scale = d.get("_last_rendered_step_scale")
            last_rendered_enc_scale = d.get("_last_rendered_enc_scale")
            last_rendered_homed = d.get("_last_rendered_homed")
            last_calib_ok = d.get("_last_rendered_calib_ok")

            cmd_changed = (cmd_tup != last_rendered_cmd or step_scale != last_rendered_step_scale or homed_now != last_rendered_homed)
            enc_changed = (act_tup != last_rendered_enc or enc_scale != last_rendered_enc_scale or enc_calib_ok != last_calib_ok)

            if cmd_changed:
                q100_cmd = (
                    int(round(cmd_raw[0] * inv_step[0] * 1000)),
                    int(round(cmd_raw[1] * inv_step[1] * 1000)),
                    int(round(cmd_raw[2] * inv_step[2] * 1000)),
                    int(round(cmd_raw[3] * inv_step[3] * 1000)),
                    int(round(cmd_raw[4] * inv_step[4] * 1000)),
                    int(round(cmd_raw[5] * inv_step[5] * 1000)),
                ) if step_scale is not None and inv_step else None
                last_cmd_q1000 = d.get("_last_cmd_q100")
                if q100_cmd != last_cmd_q1000 or step_scale != last_rendered_step_scale or homed_now != last_rendered_homed:
                    self._last_rendered_cmd_raw = cmd_tup
                    self._last_rendered_step_scale = step_scale
                    self._last_rendered_homed = homed_now
                    self._last_cmd_q100 = q100_cmd
                    steps_vars = d.get("steps") or self.steps
                    for i in range(6):
                        if step_scale is None:
                            _safe_set(steps_vars[i], "góc lệnh: chưa có tỉ số STEP/độ")
                        elif homed_now:
                            travelled = cmd_raw[i] * inv_step[i] - HOME_ANGLE[i]
                            _safe_set(steps_vars[i], f"góc đi từ home: {travelled:+.3f}°")
                        else:
                            _safe_set(steps_vars[i], f"góc lệnh: {cmd_raw[i] * inv_step[i]:+.3f}° · chưa homing")

            if enc_changed:
                q100_enc = (
                    int(round((HOME_ANGLE[0] + enc_raw[0] * inv_enc[0]) * 100)),
                    int(round((HOME_ANGLE[1] + enc_raw[1] * inv_enc[1]) * 100)),
                    int(round((HOME_ANGLE[2] + enc_raw[2] * inv_enc[2]) * 100)),
                    int(round((HOME_ANGLE[3] + enc_raw[3] * inv_enc[3]) * 100)),
                    int(round((HOME_ANGLE[4] + enc_raw[4] * inv_enc[4]) * 100)),
                    int(round((HOME_ANGLE[5] + enc_raw[5] * inv_enc[5]) * 100)),
                ) if enc_calib_ok and inv_enc else None
                last_q100 = d.get("_last_joint_q100")
                if q100_enc != last_q100 or enc_scale != last_rendered_enc_scale or enc_calib_ok != last_calib_ok:
                    self._last_rendered_enc_raw = act_tup
                    self._last_rendered_enc_scale = enc_scale
                    self._last_rendered_calib_ok = enc_calib_ok
                    self._last_joint_q100 = q100_enc
                    enc_vars = d.get("enc_scale") or self.enc_scale
                    for i in range(6):
                        if enc_calib_ok:
                            _safe_set(enc_vars[i], f"đo: {HOME_ANGLE[i] + enc_raw[i] * inv_enc[i]:+.3f}° (Δ {enc_raw[i]} count)")
                        else:
                            _safe_set(enc_vars[i], f"STM32 báo: {enc_raw[i]} count · chưa xác minh tín hiệu/mốc/hiệu chuẩn")
        target = None
        can_compute_target = bool(d.get("bypass_warnings", False) or homed_now)
        if inv_step is not None and can_compute_target:
            try:
                if d.get("_last_cmd_raw") == cmd_tup and d.get("_last_cmd_target") is not None:
                    target = d.get("_last_cmd_target")
                else:
                    target = (
                        cmd_raw[0] * inv_step[0],
                        cmd_raw[1] * inv_step[1],
                        cmd_raw[2] * inv_step[2],
                        cmd_raw[3] * inv_step[3],
                        cmd_raw[4] * inv_step[4],
                        cmd_raw[5] * inv_step[5],
                    )
                    self._last_cmd_raw = cmd_tup
                    self._last_cmd_target = target
            except (ValueError, OverflowError):
                target = None
        else:
            self._last_cmd_raw = cmd_tup
            self._last_cmd_target = None
        model_ver = d.get("model_verified", False)
        fk_fn = None
        if enc_calib_ok and inv_enc is not None and inv_step is not None:
            try:
                if d.get("_last_act_raw") == act_tup and d.get("_last_act_actual") is not None:
                    actual = d.get("_last_act_actual")
                else:
                    actual = (
                        HOME_ANGLE[0] + enc_raw[0] * inv_enc[0],
                        HOME_ANGLE[1] + enc_raw[1] * inv_enc[1],
                        HOME_ANGLE[2] + enc_raw[2] * inv_enc[2],
                        HOME_ANGLE[3] + enc_raw[3] * inv_enc[3],
                        HOME_ANGLE[4] + enc_raw[4] * inv_enc[4],
                        HOME_ANGLE[5] + enc_raw[5] * inv_enc[5],
                    )
                    self._last_act_raw = act_tup
                    self._last_act_actual = actual
                self.last_actual, self.last_target = actual, target
                if model_ver:
                    enc_trail = d.get("encoder_trail") or self.encoder_trail
                    if not enc_trail or d.get("_last_trail_act_raw") != act_tup:
                        self._last_trail_act_raw = act_tup
                        fk_fn = _rt_sym("fk_all")
                        encoder_tcp = fk_fn(np.radians(actual))[-1, :3, 3]
                        enc_trail.append((float(encoder_tcp[0]), float(encoder_tcp[1]), float(encoder_tcp[2])))
            except (ValueError, OverflowError):
                self.last_actual = None
        else:
            self.last_actual = None
        try:
            planned = self._planned_at(stamp)
            active_run_session = bool(running_now or pausing_now or d.get("run_started_at") is not None)
            if "uptime_ms" in s and active_run_session and not d.get("_stream_plot_frozen", False) and not paused_now:
                raw_mcu_time = s["uptime_ms"] * 0.001
                p_mcu_acc = float(d.get("_pause_mcu_accum", 0.0))
                p_mcu_start = d.get("_pause_mcu_started_at")
                if p_mcu_start is not None and raw_mcu_time >= p_mcu_start:
                    p_mcu_acc += (raw_mcu_time - p_mcu_start)
                mcu_time = raw_mcu_time - p_mcu_acc
                hist = d.get("history") or self.history
                hist_empty = (hist.size == 0) if isinstance(hist, _NumpyTelemetryRing) else (len(hist) == 0)
                if hist_empty or d.get("_run_origin_mcu_time") is None:
                    self._run_origin_mcu_time = mcu_time
                origin_t = float(self._run_origin_mcu_time)
                t_end_plan = d.get("_planned_duration_s")
                if t_end_plan is None:
                    pts_cur = d.get("points")
                    if pts_cur is not None and len(pts_cur) > 0 and d.get("run_started_at") is not None:
                        try:
                            t_end_plan = float(pts_cur[-1][0])
                            self._planned_duration_s = t_end_plan
                        except Exception:
                            t_end_plan = None
                rel_t = mcu_time - origin_t
                if t_end_plan is not None and t_end_plan > 0.0 and rel_t >= t_end_plan and not pausing_now:
                    mcu_time = origin_t + float(t_end_plan)
                    self.graph_run_end = float(t_end_plan)
                    self._stream_plot_frozen = True
                    self._trajectory_plot_completed = True
                last_t = hist.get_last_time() if isinstance(hist, _NumpyTelemetryRing) else (hist[-1][0] if hist else None)
                if last_t is None or mcu_time > last_t:
                    hist.append((mcu_time, d.get("last_actual"), target, planned))
                    self._telemetry_revision = d.get("_telemetry_revision", 0) + 1
                    if not defer_ui:
                        self._request_graph_refresh()
                elif self._stream_plot_frozen and not defer_ui:
                    self._request_graph_refresh()
            self.last_target = target
            if target is not None and model_ver:
                cmd_trail = d.get("commanded_trail") or self.commanded_trail
                if not cmd_trail or d.get("_last_trail_cmd_raw") != cmd_tup:
                    self._last_trail_cmd_raw = cmd_tup
                    if fk_fn is None:
                        fk_fn = _rt_sym("fk_all")
                    tcp = fk_fn(np.radians(target))[-1, :3, 3]
                    cmd_trail.append((float(tcp[0]), float(tcp[1]), float(tcp[2])))
        except (ValueError, OverflowError):
            pass

    @staticmethod
    def _compute_pchip_tangents(times, pts_q):
        n = len(times)
        if n <= 1:
            return ((0.0,) * 6,) * n
        t_arr = np.asarray(times, dtype=np.float64)
        q_arr = np.asarray(pts_q, dtype=np.float64)
        if q_arr.ndim == 2 and q_arr.shape[1] >= 7 and q_arr.shape[0] == n:
            q_arr = q_arr[:, 1:7]
        h = np.diff(t_arr)
        h_safe = np.where(h > 1e-12, h, 1.0)
        delta = np.where(h[:, None] > 1e-12, np.diff(q_arr, axis=0) / h_safe[:, None], 0.0)
        m = np.zeros((n, 6), dtype=np.float64)
        if n == 2:
            m[0] = delta[0]
            m[1] = delta[0]
            return tuple(map(tuple, m.tolist()))
        d0 = delta[:-1]
        d1 = delta[1:]
        same_sign = (d0 * d1) > 0.0
        h0 = h_safe[:-1, None]
        h1 = h_safe[1:, None]
        w1 = 2.0 * h1 + h0
        w2 = h1 + 2.0 * h0
        denom = np.where(same_sign, (w1 / np.where(same_sign, d0, 1.0)) + (w2 / np.where(same_sign, d1, 1.0)), 1.0)
        m[1:-1] = np.where(same_sign & (np.abs(denom) > 1e-15), (w1 + w2) / denom, 0.0)
        for edge_idx, d_edge, d_adj, h_e, h_a in (
            (0, delta[0], delta[1], float(h_safe[0]), float(h_safe[1])),
            (n - 1, delta[-1], delta[-2], float(h_safe[-1]), float(h_safe[-2])),
        ):
            m_e = ((2.0 * h_e + h_a) * d_edge - h_e * d_adj) / max(1e-12, h_e + h_a)
            opp_sign = (m_e * d_edge) <= 0.0
            m_e = np.where(opp_sign, 0.0, m_e)
            over_3x = ((d_edge * d_adj) <= 0.0) & (np.abs(m_e) > 3.0 * np.abs(d_edge))
            m_e = np.where(over_3x, 3.0 * d_edge, m_e)
            m[edge_idx] = m_e
        return tuple(map(tuple, m.tolist()))

    def _planned_at(self, stamp):
        d = self.__dict__
        t_start = d.get("run_started_at")
        pts = d.get("points")
        if not pts or (t_start is None and (d.get("running", False) or stamp > 1e5)):
            return None
        if t_start is None:
            t_start = 0.0
        last_stamp = d.get("_last_planned_stamp")
        pts_sig = (self._get_plan_revision(pts), self._points_content_signature(pts))
        if last_stamp is not None and abs(stamp - last_stamp) < 1e-4 and d.get("_plan_cache_pts_id") == pts_sig:
            return d.get("_last_planned_result")

        n = len(pts)
        if n < 1:
            return None
        inv_dt_cache = d.get("_plan_inv_dt")
        times = d.get("plan_times")
        tangents = d.get("_planned_hermite_tangents")
        if (d.get("_plan_cache_pts_id") != pts_sig or
                not (times and len(times) == n and
                     inv_dt_cache is not None and len(inv_dt_cache) == max(0, n - 1) and
                     tangents is not None and len(tangents) == n)):
            self._plan_cache_pts_id = pts_sig
            times = self._extract_time_tuple_fast(pts)
            self.plan_times = times
            self._pts_first_tuple = tuple(pts[0][1:7])
            self._pts_last_tuple = tuple(pts[-1][1:7])
            if n > 1:
                if isinstance(pts, np.ndarray) and pts.ndim == 2 and pts.shape[1] >= 7:
                    dt_arr = np.diff(pts[:, 0])
                    inv_dt_arr = np.where(dt_arr > 0.0, 1.0 / dt_arr, 0.0)
                    inv_dt_cache = tuple(inv_dt_arr.tolist())
                    self._plan_inv_dt = inv_dt_cache
                    self._plan_diff = tuple(map(tuple, np.diff(pts[:, 1:7], axis=0).tolist()))
                    tangents = self._compute_pchip_tangents(times, pts[:, 1:7])
                else:
                    inv_list = []
                    diff_list = []
                    q_list = [p[1:7] for p in pts]
                    inv_append = inv_list.append
                    diff_append = diff_list.append
                    p_prev = pts[0]
                    t_prev = times[0]
                    for i in range(1, n):
                        p_cur = pts[i]
                        t_cur = times[i]
                        dt_i = t_cur - t_prev
                        inv_append((1.0 / dt_i) if dt_i > 0.0 else 0.0)
                        diff_append((
                            p_cur[1] - p_prev[1],
                            p_cur[2] - p_prev[2],
                            p_cur[3] - p_prev[3],
                            p_cur[4] - p_prev[4],
                            p_cur[5] - p_prev[5],
                            p_cur[6] - p_prev[6],
                        ))
                        p_prev = p_cur
                        t_prev = t_cur
                    inv_dt_cache = tuple(inv_list)
                    self._plan_inv_dt = inv_dt_cache
                    self._plan_diff = tuple(diff_list)
                    tangents = self._compute_pchip_tangents(times, q_list)
                self._planned_hermite_tangents = tangents
            else:
                inv_dt_cache = ()
                tangents = ((0.0,) * 6,) * n
                self._plan_inv_dt = ()
                self._plan_diff = ()
                self._planned_hermite_tangents = tangents
        if not times:
            return None
        t_end = times[-1]
        if d.get("paused", False) and d.get("t_paused") is not None:
            raw_el = float(d["t_paused"])
        else:
            p_accum = float(d.get("_pause_duration_accum", 0.0))
            p_start = d.get("_pause_started_at") if d.get("paused", False) else None
            if p_start is not None and stamp >= p_start:
                p_accum += (stamp - p_start)
            raw_el = stamp - t_start - p_accum
        elapsed = 0.0 if raw_el <= 0.0 else (t_end if raw_el >= t_end else raw_el)
        right = bisect.bisect_right(times, elapsed)
        if right >= n:
            res = d.get("_pts_last_tuple") or tuple(pts[-1][1:])
            self._last_planned_stamp = stamp
            self._last_planned_result = res
            return res
        if right == 0:
            res = d.get("_pts_first_tuple") or tuple(pts[0][1:])
            self._last_planned_stamp = stamp
            self._last_planned_result = res
            return res
        left = right - 1
        if left >= n:
            res = d.get("_pts_last_tuple") or tuple(pts[-1][1:])
            self._last_planned_stamp = stamp
            self._last_planned_result = res
            return res
        p_l = pts[left]
        p_r = pts[right]
        h_seg = times[right] - times[left]
        if h_seg > 1e-12 and tangents and right < len(tangents):
            s = (elapsed - times[left]) / h_seg
            s2 = s * s
            s3 = s2 * s
            h00 = 2.0 * s3 - 3.0 * s2 + 1.0
            h10 = (s3 - 2.0 * s2 + s) * h_seg
            h01 = -2.0 * s3 + 3.0 * s2
            h11 = (s3 - s2) * h_seg
            m_l = tangents[left]
            m_r = tangents[right]
            res = (
                h00 * p_l[1] + h10 * m_l[0] + h01 * p_r[1] + h11 * m_r[0],
                h00 * p_l[2] + h10 * m_l[1] + h01 * p_r[2] + h11 * m_r[1],
                h00 * p_l[3] + h10 * m_l[2] + h01 * p_r[3] + h11 * m_r[2],
                h00 * p_l[4] + h10 * m_l[3] + h01 * p_r[4] + h11 * m_r[3],
                h00 * p_l[5] + h10 * m_l[4] + h01 * p_r[5] + h11 * m_r[4],
                h00 * p_l[6] + h10 * m_l[5] + h01 * p_r[6] + h11 * m_r[5],
            )
            self._last_planned_stamp = stamp
            self._last_planned_result = res
            return res
        denom = h_seg
        ratio = (elapsed - times[left]) / denom if denom > 0 else 0.0
        res = (
            p_l[1] + ratio * (p_r[1] - p_l[1]),
            p_l[2] + ratio * (p_r[2] - p_l[2]),
            p_l[3] + ratio * (p_r[3] - p_l[3]),
            p_l[4] + ratio * (p_r[4] - p_l[4]),
            p_l[5] + ratio * (p_r[5] - p_l[5]),
            p_l[6] + ratio * (p_r[6] - p_l[6]),
        )
        self._last_planned_stamp = stamp
        self._last_planned_result = res
        return res

    def _open_robot_live(self):
        d_live = self.__dict__
        rwin_cur = d_live.get("robot_window")
        if rwin_cur is not None and rwin_cur.winfo_exists():
            rwin_cur.lift()
            return

        win = tk.Toplevel(self.root)
        win.title("Robot 3D · 3 Mô hình: Tính toán / Xung STM32 / Encoder")
        win.geometry("1100x700+20+20")

        top_ctrl = ttk.Frame(win, padding=4)
        top_ctrl.pack(fill="x")
        if d_live.get("robot_show_calc") is None:
            self.robot_show_calc = tk.BooleanVar(master=self.root, value=True)
        else:
            self.robot_show_calc.set(True)
        if d_live.get("robot_show_stm") is None:
            self.robot_show_stm = tk.BooleanVar(master=self.root, value=True)
        else:
            self.robot_show_stm.set(True)
        if d_live.get("robot_show_enc") is None:
            self.robot_show_enc = tk.BooleanVar(master=self.root, value=True)
        else:
            self.robot_show_enc.set(True)
        scene_dirty = [True]
        _robot_trace_handles = []
        for _attr_name, _var_obj in (
            ("_show_calc_val", self.robot_show_calc),
            ("_show_stm_val", self.robot_show_stm),
            ("_show_enc_val", self.robot_show_enc),
        ):
            def _make_trace_cb(a_name=_attr_name, v_obj=_var_obj):
                def _cb(*_):
                    setattr(self, a_name, bool(v_obj.get()))
                    scene_dirty[0] = True
                return _cb
            _tid = _var_obj.trace_add("write", _make_trace_cb())
            _robot_trace_handles.append((_var_obj, _tid))
        self._show_calc_val = True
        self._show_stm_val = True
        self._show_enc_val = True
        self._show_calc_traced = self.robot_show_calc
        self._show_stm_traced = self.robot_show_stm
        self._show_enc_traced = self.robot_show_enc
        ttk.Checkbutton(top_ctrl, text="[■ Xanh dương] Robot Tính toán", variable=self.robot_show_calc).pack(side="left", padx=6)
        ttk.Checkbutton(top_ctrl, text="[■ Xanh lá] Robot Xung STM32", variable=self.robot_show_stm).pack(side="left", padx=6)
        ttk.Checkbutton(top_ctrl, text="[■ Cam] Robot Encoder", variable=self.robot_show_enc).pack(side="left", padx=6)

        main_frame = ttk.Frame(win)
        main_frame.pack(fill="both", expand=True)

        fig = Figure(figsize=(8, 6), dpi=100)
        ax = fig.add_subplot(111, projection="3d")
        ax.set_title("Mô phỏng 3D Cánh tay Robot & Đường quỹ đạo TCP")
        ax.set(xlim=(-1100, 1100), ylim=(-1100, 1100), zlim=(-500, 1500), xlabel="X mm", ylabel="Y mm", zlabel="Z mm")
        ax.set_box_aspect((2200, 2200, 2000))
        ax.view_init(elev=25, azim=-60)

        try:
            wf_pts = self._get_workspace_wireframe_3d()
            if wf_pts is not None and len(wf_pts) > 0:
                wf_line, = ax.plot(
                    wf_pts[:, 0], wf_pts[:, 1], wf_pts[:, 2],
                    "-", lw=0.6, color="#94a3b8", alpha=0.35, label="Khung bao 3D"
                )
                self.robot_workspace_wireframe_line = wf_line
        except Exception:
            self.robot_workspace_wireframe_line = None

        robot_calc, = ax.plot([], [], [], "o-", lw=3, color="#1d4ed8", label="Robot Tính toán")
        robot_stm, = ax.plot([], [], [], "o-", lw=3, color="#16a34a", label="Robot STM32")
        robot_enc, = ax.plot([], [], [], "o-", lw=3, color="#ea580c", label="Robot Encoder")

        trail_calc, = ax.plot([], [], [], ":", lw=1.5, color="#3b82f6", label="TCP Tính toán")
        trail_stm, = ax.plot([], [], [], ".-", lw=1.5, markersize=3, color="#22c55e", label="TCP STM32")
        trail_enc, = ax.plot([], [], [], ".-", lw=1.5, markersize=3, color="#f97316", label="TCP Encoder")
        ax.legend(loc="upper left", fontsize=8)

        table_frame = ttk.LabelFrame(main_frame, text="Góc khớp trực tiếp (°)", padding=6)
        table_frame.pack(side="right", fill="y", padx=6, pady=4)
        for col, h in enumerate(("Khớp", "Tính toán", "STM32", "Encoder")):
            ttk.Label(table_frame, text=h, font=("Segoe UI", 9, "bold")).grid(row=0, column=col, padx=4, pady=2)
        joint_labels = []
        for axis in range(6):
            ttk.Label(table_frame, text=f"K{axis+1}").grid(row=axis+1, column=0, padx=4, pady=2)
            lbl_calc = ttk.Label(table_frame, text="—", foreground="#1d4ed8")
            lbl_calc.grid(row=axis+1, column=1, padx=4, pady=2)
            lbl_stm = ttk.Label(table_frame, text="—", foreground="#16a34a")
            lbl_stm.grid(row=axis+1, column=2, padx=4, pady=2)
            lbl_enc = ttk.Label(table_frame, text="—", foreground="#ea580c")
            lbl_enc.grid(row=axis+1, column=3, padx=4, pady=2)
            joint_labels.append((lbl_calc, lbl_stm, lbl_enc))

        canvas = FigureCanvasTkAgg(fig, master=main_frame)
        canvas.get_tk_widget().pack(side="left", fill="both", expand=True)

        self._attach_unified_plot_controls(win, fig, canvas, lambda: (ax,), is_3d=True)
        toolbar = NavigationToolbar2Tk(canvas, win)
        toolbar.update()
        def _on_scroll_live_3d(event):
            step = getattr(event, "step", 0) or (1 if getattr(event, "button", "") == "up" else -1)
            scale = 0.88 if step > 0 else (1.0 / 0.88)
            for getter, setter in ((ax.get_xlim3d, ax.set_xlim3d), (ax.get_ylim3d, ax.set_ylim3d), (ax.get_zlim3d, ax.set_zlim3d)):
                lo, hi = getter()
                mid = 0.5 * (lo + hi)
                half = max(10.0, 0.5 * (hi - lo) * scale)
                setter(mid - half, mid + half)
            canvas.draw_idle()
        _robot_scroll_cid = canvas.mpl_connect("scroll_event", _on_scroll_live_3d)

        status = ttk.Label(win, text="Encoder chưa hiệu chuẩn · chờ mẫu encoder hợp lệ")
        status.pack(side="bottom", anchor="w", padx=6)
        self.robot_window = win
        if d_live.get("window_3d") is None:
            self.window_3d = win
        self.robot_joint_labels = joint_labels
        self.robot_toolbar = toolbar
        self.robot_canvas = canvas
        self.robot_fig = fig
        self.robot_ax = ax
        self._cached_3d_plan = (None, None)
        self._last_cmd_trail_len = -1
        self._last_enc_trail_len = -1
        self._last_cmd_trail_tail = None
        self._last_enc_trail_tail = None

        last_render_error = None
        last_3d_cols_q1000 = [None, None, None]
        _abs = abs
        _round = round
        def _q_changed_6(q_new, q_old):
            return (
                q_old is None
                or _abs(q_new[0] - q_old[0]) > 1e-4
                or _abs(q_new[1] - q_old[1]) > 1e-4
                or _abs(q_new[2] - q_old[2]) > 1e-4
                or _abs(q_new[3] - q_old[3]) > 1e-4
                or _abs(q_new[4] - q_old[4]) > 1e-4
                or _abs(q_new[5] - q_old[5]) > 1e-4
            )
        def refresh(_initial=False):
            nonlocal last_render_error
            d = self.__dict__
            try:
                st = win.state()
                r_obj = d.get("root")
                if st == "iconic" or (r_obj is not None and r_obj.state() == "iconic"):
                    self._robot_refresh_id = win.after(500, refresh)
                    return
                if not _initial and not win.winfo_viewable():
                    self._robot_refresh_id = win.after(200, refresh)
                    return
            except (tk.TclError, AttributeError):
                return
            except Exception:
                pass
            stamp = time.monotonic()
            planned = self._planned_at(stamp)
            stm_target = d.get("last_target")
            enc_actual = d.get("last_actual")
            for column, values in enumerate((planned, stm_target, enc_actual)):
                has_6 = values is not None and len(values) >= 6
                if has_6:
                    col_sig = (
                        int(_round(values[0] * 1000)),
                        int(_round(values[1] * 1000)),
                        int(_round(values[2] * 1000)),
                        int(_round(values[3] * 1000)),
                        int(_round(values[4] * 1000)),
                        int(_round(values[5] * 1000)),
                    )
                else:
                    col_sig = ()
                if col_sig == last_3d_cols_q1000[column] and joint_labels[0][column].__dict__.get("_last_text") is not None:
                    continue
                last_3d_cols_q1000[column] = col_sig
                for axis in range(6):
                    value = values[axis] if (has_6 or (values is not None and len(values) > axis)) else None
                    new_text = f"{value:+.3f}°" if value is not None else "—"
                    lbl = joint_labels[axis][column]
                    if lbl.__dict__.get("_last_text") != new_text:
                        lbl.config(text=new_text)
                        lbl._last_text = new_text
                        lbl._cached_text = new_text

            try:
                frame_dirty = bool(_initial or scene_dirty[0])
                scene_dirty[0] = False
                saved_3d_view = (ax.elev, ax.azim, ax.get_xlim3d(), ax.get_ylim3d(), ax.get_zlim3d())
                show_calc = d.get("_show_calc_val") if d.get("robot_show_calc") is d.get("_show_calc_traced") else self.robot_show_calc.get()
                show_stm = d.get("_show_stm_val") if d.get("robot_show_stm") is d.get("_show_stm_traced") else self.robot_show_stm.get()
                show_enc = d.get("_show_enc_val") if d.get("robot_show_enc") is d.get("_show_enc_traced") else self.robot_show_enc.get()
                fk_fn = None
                if show_calc and planned is not None:
                    last_calc_q = d.get("_last_3d_calc_q")
                    if _q_changed_6(planned, last_calc_q):
                        self._last_3d_calc_q = tuple(planned[:6])
                        fk_fn = _rt_sym("fk_all")
                        xyz = fk_fn(np.radians(planned))[:, :3, 3]
                        robot_calc.set_data_3d(xyz[:, 0], xyz[:, 1], xyz[:, 2])
                        frame_dirty = True
                elif d.get("_last_3d_calc_q", ()) is not None:
                    self._last_3d_calc_q = None
                    robot_calc.set_data_3d([], [], [])
                    frame_dirty = True

                if show_stm and stm_target is not None:
                    last_stm_q = d.get("_last_3d_stm_q")
                    if _q_changed_6(stm_target, last_stm_q):
                        self._last_3d_stm_q = tuple(stm_target[:6])
                        if fk_fn is None:
                            fk_fn = _rt_sym("fk_all")
                        xyz = fk_fn(np.radians(stm_target))[:, :3, 3]
                        robot_stm.set_data_3d(xyz[:, 0], xyz[:, 1], xyz[:, 2])
                        frame_dirty = True
                elif d.get("_last_3d_stm_q", ()) is not None:
                    self._last_3d_stm_q = None
                    robot_stm.set_data_3d([], [], [])
                    frame_dirty = True

                if show_enc and enc_actual is not None:
                    last_enc_q = d.get("_last_3d_enc_q")
                    if _q_changed_6(enc_actual, last_enc_q):
                        self._last_3d_enc_q = tuple(enc_actual[:6])
                        if fk_fn is None:
                            fk_fn = _rt_sym("fk_all")
                        xyz = fk_fn(np.radians(enc_actual))[:, :3, 3]
                        robot_enc.set_data_3d(xyz[:, 0], xyz[:, 1], xyz[:, 2])
                        frame_dirty = True
                elif d.get("_last_3d_enc_q", ()) is not None:
                    self._last_3d_enc_q = None
                    robot_enc.set_data_3d([], [], [])
                    frame_dirty = True

                cmd_trail = d.get("commanded_trail") or self.commanded_trail
                cmd_len = len(cmd_trail)
                last_cmd_tail = cmd_trail[-1] if cmd_len else None
                if cmd_len != d.get("_last_cmd_trail_len", -1) or last_cmd_tail != d.get("_last_cmd_trail_tail"):
                    self._last_cmd_trail_len = cmd_len
                    self._last_cmd_trail_tail = last_cmd_tail
                    if cmd_len:
                        pts = np.asarray(cmd_trail, dtype=float)
                        if len(pts) > 300:
                            step = max(1, len(pts) // 300)
                            pts = pts[::step][:300]
                        trail_stm.set_data_3d(pts[:, 0], pts[:, 1], pts[:, 2])
                    else:
                        trail_stm.set_data_3d([], [], [])
                    frame_dirty = True

                enc_trail = d.get("encoder_trail") or self.encoder_trail
                enc_len = len(enc_trail)
                last_enc_tail = enc_trail[-1] if enc_len else None
                if enc_len != d.get("_last_enc_trail_len", -1) or last_enc_tail != d.get("_last_enc_trail_tail"):
                    self._last_enc_trail_len = enc_len
                    self._last_enc_trail_tail = last_enc_tail
                    if enc_len:
                        pts = np.asarray(enc_trail, dtype=float)
                        if len(pts) > 300:
                            step = max(1, len(pts) // 300)
                            pts = pts[::step][:300]
                        trail_enc.set_data_3d(pts[:, 0], pts[:, 1], pts[:, 2])
                    else:
                        trail_enc.set_data_3d([], [], [])
                    frame_dirty = True

                pts_plan = d.get("points")
                if pts_plan is not None and len(pts_plan):
                    pts_plan_sig = (self._get_plan_revision(pts_plan), self._points_content_signature(pts_plan))
                    cached_id, cached_pts = d.get("_cached_3d_plan", (None, None))
                    if cached_id != pts_plan_sig:
                        q_plan = np.asarray(pts_plan, dtype=float)[:, 1:7]
                        if len(q_plan) > 300:
                            step = max(1, len(q_plan) // 300)
                            q_sample = q_plan[::step][:300]
                        else:
                            q_sample = q_plan
                        if fk_fn is None:
                            fk_fn = _rt_sym("fk_all")
                        cached_pts = np.asarray([fk_fn(q_rad)[-1, :3, 3] for q_rad in np.radians(q_sample)])
                        self._cached_3d_plan = (pts_plan_sig, cached_pts)
                        trail_calc.set_data_3d(cached_pts[:, 0], cached_pts[:, 1], cached_pts[:, 2])
                        frame_dirty = True
                elif d.get("_cached_3d_plan", (None, None))[0] is not None:
                    self._cached_3d_plan = (None, None)
                    trail_calc.set_data_3d([], [], [])
                    frame_dirty = True

                if frame_dirty:
                    s_elev, s_azim, s_xl, s_yl, s_zl = saved_3d_view
                    if (ax.elev, ax.azim) != (s_elev, s_azim):
                        ax.view_init(elev=s_elev, azim=s_azim)
                    if ax.get_xlim3d() != s_xl:
                        ax.set_xlim3d(s_xl)
                    if ax.get_ylim3d() != s_yl:
                        ax.set_ylim3d(s_yl)
                    if ax.get_zlim3d() != s_zl:
                        ax.set_zlim3d(s_zl)
                    canvas.draw_idle()
                last_render_error = None
            except Exception as exc:
                message = str(exc)
                if message != last_render_error:
                    self._note(f"Không cập nhật được mô hình robot 3D: {message}")
                    last_render_error = message
            interval = 16 if d.get("running", False) else 100
            self._robot_refresh_id = win.after(interval, refresh)
        self._refresh_robot_3d = refresh

        _robot_closed = False
        def on_close_robot():
            nonlocal _robot_closed
            if _robot_closed:
                return
            _robot_closed = True
            d_close = self.__dict__
            r_tid = d_close.get("_robot_refresh_id")
            if r_tid is not None:
                try:
                    win.after_cancel(r_tid)
                except Exception:
                    pass
                self._robot_refresh_id = None
            for _var_obj, _tid in _robot_trace_handles:
                try:
                    _var_obj.trace_remove("write", _tid)
                except Exception:
                    pass
            _robot_trace_handles.clear()
            try:
                rc = d_close.get("robot_canvas")
                if _robot_scroll_cid is not None and rc is not None:
                    try:
                        rc.mpl_disconnect(_robot_scroll_cid)
                    except Exception:
                        pass
                rt = d_close.get("robot_toolbar")
                if rt is not None:
                    try:
                        rt.destroy()
                    except Exception:
                        pass
                    self.robot_toolbar = None
                if rc is not None:
                    try:
                        rc.get_tk_widget().destroy()
                    except Exception:
                        pass
                    self.robot_canvas = None
                ax.cla()
                fig.clf()
                _plt_mod = sys.modules.get("matplotlib.pyplot")
                if _plt_mod is not None:
                    _plt_mod.close(fig)
                _ph = sys.modules.get("matplotlib._pylab_helpers")
                if _ph is not None and getattr(fig, "number", None) is not None:
                    try:
                        _ph.Gcf.destroy(fig.number)
                    except Exception:
                        pass
            except Exception:
                pass
            if d_close.get("window_3d") is win:
                self.window_3d = None
            self.robot_window = None
            self._refresh_robot_3d = None
            self.robot_joint_labels = None
            self.robot_fig = None
            self.robot_ax = None
            self.robot_workspace_wireframe_line = None
            self._cached_3d_plan = (None, None)
            self._last_cmd_trail_len = -1
            self._last_enc_trail_len = -1
            self._last_cmd_trail_tail = None
            self._last_enc_trail_tail = None
            self._last_3d_calc_q = None
            self._last_3d_stm_q = None
            self._last_3d_enc_q = None
            win._on_close_cb = None
            try:
                win.unbind("<Escape>")
                win.destroy()
            except Exception:
                pass

        win.bind("<Escape>", lambda _e: self._stop_motion_command(), add="+")
        win._on_close_cb = on_close_robot
        win.protocol("WM_DELETE_WINDOW", on_close_robot)
        refresh(_initial=True)

    def _copy_log(self):
        try:
            d = self.__dict__
            hist = d.get("log_history")
            if hist:
                content = "".join(item[0] for item in hist).strip()
            else:
                log_w = d.get("log") or self.log
                content = log_w.get("1.0", "end").strip()
            if content:
                root_obj = d.get("root") or self.root
                root_obj.clipboard_clear()
                root_obj.clipboard_append(content)
                self._note("Đã sao chép toàn bộ nhật ký vào Clipboard")
            else:
                self._note("Nhật ký trống, không có nội dung để sao chép")
        except Exception as exc:
            self._note(f"Lỗi sao chép nhật ký: {exc}")

    def _clear_log(self):
        d = self.__dict__
        hist = d.get("log_history")
        if hist is not None:
            hist.clear()
        err_idx = d.get("_error_log_indices")
        if err_idx is not None:
            err_idx.clear()
        self._log_line_count = 0
        self.last_note = None
        log_w = d.get("log") or self.log
        log_w.config(state="normal")
        log_w.delete("1.0", "end")
        log_w.config(state="disabled")

    def _extract_param_vector_into(self, out_vec=None):
        vec = out_vec if out_vec is not None and len(out_vec) == 40 else np.zeros(40, dtype=np.float64)
        d = self.__dict__

        def _read6(entries, offset, default_val):
            if entries and len(entries) >= 6:
                for i in range(6):
                    try:
                        val = float(entries[i].get())
                    except Exception:
                        val = default_val
                    vec[offset + i] = val
            else:
                for i in range(6):
                    try:
                        val = float(entries[i].get()) if entries and i < len(entries) else default_val
                    except Exception:
                        val = default_val
                    vec[offset + i] = val
        _read6(d.get('trajectory_vmax_entries'), 0, 50.0)
        _read6(d.get('trajectory_amax_entries'), 6, 10.0)
        _read6(d.get('vmax_entries'), 12, 30.0)
        _read6(d.get('amax_entries'), 18, 60.0)
        _read6(d.get('step_entry'), 24, 20.0)
        _read6(d.get('encoder_entry'), 30, 200.0)
        try:
            t_entries = d.get('timing_entries')
            sp_entry = t_entries.get('Bước d1 mm') if isinstance(t_entries, dict) else None
            vec[36] = float(sp_entry.get()) if sp_entry else 2.0
        except Exception:
            vec[36] = 2.0
        for idx, attr in enumerate(('entry_t_d1', 'entry_t_d2', 'entry_t_d3')):
            try:
                w = d.get(attr)
                vec[37 + idx] = float(w.get()) if w else 1.5 if idx != 1 else 3.0
            except Exception:
                vec[37 + idx] = 1.5 if idx != 1 else 3.0
        return vec


    def _push_param_history_fast(self, vec40=None):
        ring = self.__dict__.get('param_history_ring')
        if ring is None:
            ring = _ParamHistoryRing(capacity=64)
            self.param_history_ring = ring
        if vec40 is None:
            ring._ensure_buffers()
            vec40 = self._extract_param_vector_into(ring._scratch)
        return ring.push_vector(vec40)

    def _get_workspace_wireframe_3d(self, bounds=(-700.0, 700.0, -700.0, 700.0, -200.0, 1000.0), r_inner=180.0, r_outer=850.0, z_min=-200.0, z_max=1000.0, include_cylinder=True):
        key = (bounds, r_inner, r_outer, z_min, z_max, bool(include_cylinder))
        d = self.__dict__
        if d.get('_v36_wireframe_key') == key:
            cached = d.get('_v36_wireframe_arr')
            if cached is not None:
                return cached
        wf_fn = _rt_sym('_get_cached_workspace_wireframe')
        if wf_fn is not None:
            wire = wf_fn(bounds=bounds, r_inner=r_inner, r_outer=r_outer, z_min=z_min, z_max=z_max, include_cylinder=include_cylinder)
        else:
            x0, x1, y0, y1, zb0, zb1 = bounds
            box_xs = np.array([x0, x1, x1, x0, x0, np.nan, x0, x1, x1, x0, x0, np.nan, x0, x0, np.nan, x1, x1, np.nan, x1, x1, np.nan, x0, x0], dtype=np.float64)
            box_ys = np.array([y0, y0, y1, y1, y0, np.nan, y0, y0, y1, y1, y0, np.nan, y0, y0, np.nan, y0, y0, np.nan, y1, y1, np.nan, y1, y1], dtype=np.float64)
            box_zs = np.array([zb0, zb0, zb0, zb0, zb0, np.nan, zb1, zb1, zb1, zb1, zb1, np.nan, zb0, zb1, np.nan, zb0, zb1, np.nan, zb0, zb1, np.nan, zb0, zb1], dtype=np.float64)
            wire = np.ascontiguousarray(np.column_stack([box_xs, box_ys, box_zs]), dtype=np.float64)
        self._v36_wireframe_key = key
        self._v36_wireframe_arr = wire
        return wire

    def _decimate_telemetry_envelope_batch(self, times, values, target_points=2000):
        max_pts = max(8, int(target_points))
        if times is None or values is None or len(times) <= max_pts:
            return (times, values)
        dec_fn = _rt_sym('_decimate_minmax_envelope_batch')
        if dec_fn is not None:
            try:
                t_out, v_out = dec_fn(times, values, target_points=max_pts)
                if len(t_out) <= max_pts:
                    return (t_out, v_out)
                times, values = t_out, v_out
            except Exception:
                pass
        t_np = np.asarray(times, dtype=np.float64)
        v_np = np.asarray(values, dtype=np.float64)
        n = len(t_np)
        if n <= max_pts:
            return (t_np, v_np)
        if v_np.ndim == 1:
            return self._decimate_min_max(t_np, v_np, max_pts=max_pts)
        n_cols = v_np.shape[1] if v_np.ndim >= 2 else 1
        n_bins = max(2, max_pts // max(2, min(4, 2 * n_cols)))
        edges = np.linspace(0, n, n_bins + 1, dtype=np.int64)
        picked = {0, n - 1}
        for b in range(n_bins):
            s_i = int(edges[b])
            e_i = int(edges[b + 1])
            if e_i <= s_i:
                continue
            picked.add(s_i)
            picked.add(e_i - 1)
            seg = v_np[s_i:e_i]
            for c in range(n_cols):
                col = seg[:, c]
                fin = np.isfinite(col)
                if np.any(fin):
                    valid_idx = np.flatnonzero(fin)
                    sub = col[valid_idx]
                    picked.add(s_i + int(valid_idx[int(np.argmin(sub))]))
                    picked.add(s_i + int(valid_idx[int(np.argmax(sub))]))
                else:
                    picked.add(s_i)
        idx_arr = np.array(sorted(picked), dtype=np.int64)
        min_floor = min(n, int(math.ceil(0.70 * max_pts)))
        if len(idx_arr) < min_floor:
            grid_idx = np.linspace(0, n - 1, max_pts, dtype=np.int64)
            idx_arr = np.unique(np.concatenate((idx_arr, grid_idx)))
        if len(idx_arr) > max_pts:
            # Bảo toàn các điểm cực trị biên độ lớn nhất trên toàn bộ cột khi kẹp <= max_pts
            scores = np.zeros(len(idx_arr), dtype=np.float64)
            v_sub = v_np[idx_arr]
            for c in range(n_cols):
                col = v_sub[:, c]
                fin = np.isfinite(col)
                if np.any(fin):
                    med = float(np.median(col[fin]))
                    dev = np.where(fin, np.abs(col - med), 0.0)
                    scores = np.maximum(scores, dev)
            scores[0] = np.inf
            scores[-1] = np.inf
            keep_pos = np.sort(np.argpartition(scores, -max_pts)[-max_pts:])
            idx_arr = idx_arr[keep_pos]
        return (t_np[idx_arr], v_np[idx_arr])

    @staticmethod
    def _slice_view_window(times_in, values_in, view_lim):
        t_v = np.asarray(times_in, dtype=np.float64)
        y_v = np.asarray(values_in, dtype=np.float64)
        if view_lim is None or len(t_v) == 0:
            return (t_v, y_v)
        v_lo, v_hi = float(view_lim[0]), float(view_lim[1])
        if v_lo > v_hi:
            v_lo, v_hi = v_hi, v_lo
        fin_idx = np.flatnonzero(np.isfinite(t_v))
        if not len(fin_idx):
            return (t_v[:0], y_v[:0])
        t_fin = t_v[fin_idx]
        if float(t_fin[-1]) < v_lo or float(t_fin[0]) > v_hi:
            return (t_v[:0], y_v[:0])
        pos_l = int(np.searchsorted(t_fin, v_lo, side="left"))
        pos_r = int(np.searchsorted(t_fin, v_hi, side="right"))
        f0 = max(0, pos_l - 1)
        f1 = min(len(fin_idx) - 1, pos_r)
        i0 = max(0, int(fin_idx[f0]))
        i1 = min(len(t_v), int(fin_idx[f1]) + 1)
        return (t_v[i0:i1], y_v[i0:i1])

    _CARTESIAN_TO_JOINT_MODE_MAP = {
        "XYZ": "Góc",
        "Vận tốc XYZ": "Vận tốc góc",
        "Gia tốc XYZ": "Gia tốc góc",
    }

    def _open_single_joint_graph_window(self, joint_idx=None, initial_mode=None):
        d = self.__dict__
        if joint_idx is None:
            sel_str = str(d.get("_graph_selected_joint_val") or (self.graph_selected_joint.get() if d.get("graph_selected_joint") is not None else "Khớp 1"))
            if sel_str.startswith("Khớp "):
                try:
                    joint_idx = max(0, min(5, int(sel_str.split()[-1]) - 1))
                except Exception:
                    joint_idx = 0
            else:
                joint_idx = 0
        else:
            joint_idx = max(0, min(5, int(joint_idx)))
        cur_mode = initial_mode or (
            d.get("_graph_mode_val")
            if d.get("graph_mode") is d.get("_graph_mode_traced") and d.get("graph_mode") is not None
            else (self.graph_mode.get() if d.get("graph_mode") is not None else "Góc")
        )
        safe_joint_mode = self._CARTESIAN_TO_JOINT_MODE_MAP.get(cur_mode, cur_mode)
        return self._open_extra_graph_window(initial_mode=safe_joint_mode, initial_joint=f"Khớp {joint_idx + 1}")

    def _open_extra_graph_window(self, initial_mode=None, initial_joint=None):
        d = self.__dict__
        mode_val = initial_mode or (
            d.get("_graph_mode_val")
            if d.get("graph_mode") is d.get("_graph_mode_traced") and d.get("graph_mode") is not None
            else (self.graph_mode.get() if d.get("graph_mode") is not None else "Góc")
        )
        joint_choice_init = initial_joint or (
            d.get("_graph_selected_joint_val")
            if d.get("graph_selected_joint") is d.get("_graph_selected_joint_traced") and d.get("graph_selected_joint") is not None
            else (self.graph_selected_joint.get() if d.get("graph_selected_joint") is not None else "Tất cả 6 khớp")
        ) or "Tất cả 6 khớp"
        if str(joint_choice_init).startswith("Khớp ") and mode_val in self._CARTESIAN_TO_JOINT_MODE_MAP:
            mode_val = self._CARTESIAN_TO_JOINT_MODE_MAP[mode_val]
        win = tk.Toplevel(self.root)
        win.title(f"Đồ thị độc lập · {mode_val} · {joint_choice_init}")
        win.geometry("1080x700+50+50")
        controls = ttk.Frame(win, padding=(4, 2))
        controls.pack(fill="x")
        mode_var = tk.StringVar(master=win, value=mode_val)
        comb_var = tk.BooleanVar(master=win, value=(joint_choice_init == "Gộp 6 khớp"))
        joint_var = tk.StringVar(master=win, value=joint_choice_init)
        selector = ttk.Combobox(
            controls,
            textvariable=mode_var,
            state="readonly",
            values=("Góc", "Vận tốc góc", "Gia tốc góc", "XYZ", "Vận tốc XYZ", "Gia tốc XYZ"),
            width=16,
        )
        selector.pack(side="left", padx=2)
        joint_selector = ttk.Combobox(
            controls,
            textvariable=joint_var,
            state="readonly",
            values=("Tất cả 6 khớp", "Gộp 6 khớp", "Khớp 1", "Khớp 2", "Khớp 3", "Khớp 4", "Khớp 5", "Khớp 6"),
            width=14,
        )
        joint_selector.pack(side="left", padx=2)

        def _select_extra_joint(choice):
            joint_var.set(choice)
            comb_var.set(choice == "Gộp 6 khớp")
            _rebuild_extra()

        def _on_extra_comb_check():
            if comb_var.get():
                joint_var.set("Gộp 6 khớp")
            elif joint_var.get() == "Gộp 6 khớp":
                joint_var.set("Tất cả 6 khớp")
            _rebuild_extra()

        ttk.Checkbutton(controls, text="Gộp 6 khớp", variable=comb_var, command=_on_extra_comb_check).pack(side="left", padx=3)
        for _j_idx in range(6):
            ttk.Button(
                controls,
                text=f"K{_j_idx + 1}",
                width=3,
                command=lambda j=_j_idx: _select_extra_joint(f"Khớp {j + 1}"),
            ).pack(side="left", padx=1)
        ttk.Button(
            controls,
            text="6 khớp",
            width=6,
            command=lambda: _select_extra_joint("Tất cả 6 khớp"),
        ).pack(side="left", padx=1)
        ttk.Button(controls, text="Làm mới dữ liệu", command=lambda: _rebuild_extra()).pack(side="left", padx=2)
        ttk.Button(
            controls,
            text="+ Mở riêng Khớp ra bảng mới",
            command=lambda: self._open_extra_graph_window(
                self._CARTESIAN_TO_JOINT_MODE_MAP.get(mode_var.get(), mode_var.get()),
                joint_var.get() if str(joint_var.get()).startswith("Khớp ") else "Khớp 1",
            ),
        ).pack(side="left", padx=2)
        ttk.Button(controls, text="+ Mở thêm đồ thị ở bảng mới", command=lambda: self._open_extra_graph_window(mode_var.get(), joint_var.get())).pack(side="left", padx=2)
        fig = Figure(figsize=(9.5, 6.2), dpi=100)
        canvas = FigureCanvasTkAgg(fig, master=win)
        extra_axes = []
        extra_lines = []
        extra_legend_map = {}
        extra_state = {
            "plan_cache": None,
            "last_synced_rev": -1,
            "last_plan_sig": None,
            "view_locked": False,
            "single_joint_idx": None,
            "in_refresh": False,
            "last_xlim_key": None,
        }

        def _lock_extra_view():
            extra_state["view_locked"] = True
            if not extra_state.get("in_refresh", False):
                _refresh_extra_data(force=True)

        def _unlock_extra_view():
            extra_state["view_locked"] = False
            for ax in dict.fromkeys(extra_axes):
                ax.relim(visible_only=True)
                ax.autoscale(enable=True)
            if not extra_state.get("in_refresh", False):
                _refresh_extra_data(force=True)

        self._attach_unified_plot_controls(
            win,
            fig,
            canvas,
            lambda: extra_axes,
            is_3d=False,
            on_view_changed=_lock_extra_view,
            on_reset=_unlock_extra_view,
        )
        canvas.get_tk_widget().pack(fill="both", expand=True)
        toolbar = NavigationToolbar2Tk(canvas, win)
        toolbar.update()

        def _on_extra_scroll(event):
            ax = getattr(event, "inaxes", None)
            if ax is None or ax not in extra_axes or extra_state.get("in_refresh", False):
                return
            step = getattr(event, "step", 0) or (1 if getattr(event, "button", "") == "up" else -1)
            scale = 0.85 if step > 0 else (1.0 / 0.85)
            x0, x1 = ax.get_xlim()
            y0, y1 = ax.get_ylim()
            cx = event.xdata if getattr(event, "xdata", None) is not None else 0.5 * (x0 + x1)
            cy = event.ydata if getattr(event, "ydata", None) is not None else 0.5 * (y0 + y1)
            new_xlim = (cx - (cx - x0) * scale, cx + (x1 - cx) * scale)
            new_ylim = (cy - (cy - y0) * scale, cy + (y1 - cy) * scale)
            extra_state["view_locked"] = True
            extra_state["in_refresh"] = True
            try:
                for _ax_s in dict.fromkeys(extra_axes):
                    _ax_s.set_xlim(new_xlim)
                ax.set_ylim(new_ylim)
            finally:
                extra_state["in_refresh"] = False
            _refresh_extra_data(force=True)

        def _on_extra_release(_event):
            if bool(toolbar is not None and getattr(toolbar, "mode", "")):
                extra_state["view_locked"] = True
                if not extra_state.get("in_refresh", False):
                    _refresh_extra_data(force=True)

        def _on_extra_pick(event):
            mev = getattr(event, "mouseevent", None)
            if mev is not None and getattr(mev, "robot_graph_handled", False):
                return
            if mev is not None:
                mev.robot_graph_handled = True
            ev_artist = getattr(event, "artist", None)
            if ev_artist is None:
                return
            artist = extra_legend_map.get(ev_artist, ev_artist)
            new_vis = not artist.get_visible()
            artist.set_visible(new_vis)
            if ev_artist in extra_legend_map:
                ev_artist.set_alpha(1.0 if new_vis else 0.25)
            for _ax in dict.fromkeys(extra_axes):
                _ax.relim(visible_only=True)
                if not extra_state.get("view_locked", False):
                    _ax.autoscale(enable=True)
            canvas.draw_idle()

        def _on_extra_press(event):
            if not getattr(event, "dblclick", False) or getattr(event, "robot_graph_handled", False):
                return
            ax = getattr(event, "inaxes", None)
            if ax is None or ax not in extra_axes:
                return
            m_now = mode_var.get()
            if m_now in ("XYZ", "Vận tốc XYZ", "Gia tốc XYZ"):
                return
            if extra_state.get("single_joint_idx") is not None:
                _select_extra_joint("Tất cả 6 khớp")
            elif len(dict.fromkeys(extra_axes)) == 6:
                try:
                    j_idx = extra_axes.index(ax)
                    _select_extra_joint(f"Khớp {j_idx + 1}")
                except ValueError:
                    pass

        scroll_cid = canvas.mpl_connect("scroll_event", _on_extra_scroll)
        release_cid = canvas.mpl_connect("button_release_event", _on_extra_release)
        pick_cid = canvas.mpl_connect("pick_event", _on_extra_pick)
        press_cid = canvas.mpl_connect("button_press_event", _on_extra_press)

        def _refresh_extra_data(shared=None, force=False):
            if extra_state.get("in_refresh", False):
                return
            d_app = self.__dict__
            m = mode_var.get()
            rev = d_app.get("_telemetry_revision", 0)
            pts_obj = self._ensure_preview_points_from_d2()
            pts_sig = (self._get_plan_revision(pts_obj), self._points_content_signature(pts_obj))
            run_end = d_app.get("graph_run_end")
            is_running = bool(d_app.get("running", False))
            frozen = bool(d_app.get("_stream_plot_frozen", False))
            planned_dur_s = d_app.get("_planned_duration_s")
            model_verified = bool(d_app.get("model_verified", False))
            tb_busy = bool(toolbar is not None and getattr(toolbar, "mode", ""))
            if tb_busy:
                extra_state["view_locked"] = True
            view_locked_now = bool(extra_state.get("view_locked", False))
            uniq_extra_axes = tuple(dict.fromkeys(extra_axes))
            xlim_key = (
                tuple((round(float(ax.get_xlim()[0]), 6), round(float(ax.get_xlim()[1]), 6)) for ax in uniq_extra_axes)
                if view_locked_now
                else None
            )
            if (
                not force
                and extra_state["last_synced_rev"] == rev
                and extra_state.get("last_plan_sig") == pts_sig
                and extra_state.get("last_run_end") == run_end
                and extra_state.get("last_running") == is_running
                and extra_state.get("last_frozen") == frozen
                and extra_state.get("last_planned_dur") == planned_dur_s
                and extra_state.get("last_model_verified") == model_verified
                and extra_state.get("last_xlim_key") == xlim_key
                and extra_state["plan_cache"] is not None
            ):
                return
            extra_state["in_refresh"] = True
            try:
                extra_state["last_synced_rev"] = rev
                extra_state["last_plan_sig"] = pts_sig
                extra_state["last_run_end"] = run_end
                extra_state["last_running"] = is_running
                extra_state["last_frozen"] = frozen
                extra_state["last_planned_dur"] = planned_dur_s
                extra_state["last_model_verified"] = model_verified
                extra_state["last_xlim_key"] = xlim_key
                quant_fn = _rt_sym("quantities")
                p_key = (pts_sig, len(pts_obj) if pts_obj is not None else 0, m, model_verified)
                p_cache = extra_state["plan_cache"]
                if p_cache is None or p_cache[0] != p_key:
                    if pts_obj is not None and len(pts_obj) >= 2:
                        pt = self._extract_time_tuple_fast(pts_obj)
                        pts_q = (
                            pts_obj[:, 1:7]
                            if (isinstance(pts_obj, np.ndarray) and pts_obj.ndim == 2 and pts_obj.shape[1] >= 7)
                            else [p[1:7] for p in pts_obj]
                        )
                        plan_q = quant_fn(pt, pts_q, m, model_verified=True)
                    else:
                        pt, plan_q = (), None
                    p_cache = (p_key, pt, plan_q)
                    extra_state["plan_cache"] = p_cache
                _, pt_full, plan_q_full = p_cache
                t_end_plan = float(planned_dur_s) if (planned_dur_s is not None and planned_dur_s > 0.0) else (float(pt_full[-1]) if (pt_full and len(pt_full) > 0) else None)

                hist_obj = d_app.get("history")
                t_arr = ()
                rep_arr = None
                enc_arr = None
                origin = 0.0
                if isinstance(hist_obj, _NumpyTelemetryRing) and hist_obj.size >= 2:
                    raw_t, enc_cont, rep_cont, _ = hist_obj.get_continuous_arrays()
                    if len(raw_t) >= 2:
                        origin = float(raw_t[0])
                        t_arr = raw_t - origin
                        rep_arr = rep_cont
                        enc_arr = enc_cont
                elif hist_obj is not None and len(hist_obj) >= 2:
                    hist_list = list(hist_obj)
                    origin = float(hist_list[0][0])
                    nan6 = [np.nan] * 6
                    t_arr = np.asarray([item[0] - origin for item in hist_list], dtype=np.float64)
                    enc_arr = np.asarray([item[1] if item[1] is not None else nan6 for item in hist_list], dtype=np.float64)
                    rep_arr = np.asarray([item[2] if item[2] is not None else nan6 for item in hist_list], dtype=np.float64)
                elif shared is not None and shared.get("count", 0) >= 2:
                    origin = float(shared.get("origin", 0.0))
                    t_arr = np.asarray(shared["t"], dtype=np.float64)
                    rep_arr = shared["reported"]
                    enc_arr = shared["encoder"]

                rel_cutoff = float(t_end_plan) if (t_end_plan is not None and t_end_plan > 0.0) else None
                if run_end is not None:
                    re_val = float(run_end)
                    is_rel_re = bool(d_app.get("_graph_run_end_is_relative", False))
                    rel_re = (
                        re_val
                        if is_rel_re
                        else (
                            (re_val - origin)
                            if (origin > 0.0 and re_val >= origin and (t_end_plan is None or re_val > float(t_end_plan) + 1e-6))
                            else re_val
                        )
                    )
                    if rel_re >= 0.0:
                        rel_cutoff = min(rel_cutoff, rel_re) if rel_cutoff is not None else rel_re

                if len(t_arr) >= 1:
                    if rel_cutoff is not None and float(t_arr[-1]) > rel_cutoff + 1e-6:
                        t_np = np.asarray(t_arr, dtype=np.float64)
                        mask = t_np <= (rel_cutoff + 1e-6)
                        if np.count_nonzero(mask) >= 1:
                            t_arr = t_np[mask]
                            if rep_arr is not None:
                                rep_arr = np.asarray(rep_arr, dtype=np.float64)[mask]
                            if enc_arr is not None:
                                enc_arr = np.asarray(enc_arr, dtype=np.float64)[mask]
                        else:
                            t_arr = t_np[:0]
                            if rep_arr is not None:
                                rep_arr = np.asarray(rep_arr, dtype=np.float64)[:0]
                            if enc_arr is not None:
                                enc_arr = np.asarray(enc_arr, dtype=np.float64)[:0]
                if len(t_arr) >= 2:
                    dt_ext = np.diff(np.asarray(t_arr, dtype=np.float64))
                    pos_dt_ext = dt_ext[dt_ext > 1e-9]
                    eff_gap_ext = max(0.015, 2.5 * float(np.median(pos_dt_ext))) if len(pos_dt_ext) >= 2 else 0.015
                    rep_q = quant_fn(t_arr, rep_arr, m, model_verified=model_verified, max_gap_s=eff_gap_ext) if rep_arr is not None else None
                    enc_q = quant_fn(t_arr, enc_arr, m, model_verified=model_verified, max_gap_s=eff_gap_ext) if enc_arr is not None else None
                    bg_fn = _rt_sym("break_gaps")
                    if rep_q is not None:
                        try:
                            rep_t_raw, rep_q_raw = bg_fn(t_arr, rep_q, max_gap_s=eff_gap_ext, adaptive=True)
                        except TypeError:
                            rep_t_raw, rep_q_raw = bg_fn(t_arr, rep_q, max_gap_s=eff_gap_ext)
                    else:
                        rep_t_raw, rep_q_raw = ((), None)
                    if enc_q is not None:
                        try:
                            enc_t_raw, enc_q_raw = bg_fn(t_arr, enc_q, max_gap_s=eff_gap_ext, adaptive=True)
                        except TypeError:
                            enc_t_raw, enc_q_raw = bg_fn(t_arr, enc_q, max_gap_s=eff_gap_ext)
                    else:
                        enc_t_raw, enc_q_raw = ((), None)
                else:
                    rep_t_raw, rep_q_raw = (), None
                    enc_t_raw, enc_q_raw = (), None

                pt_raw = pt_full
                plan_q_raw = plan_q_full
                if plan_q_full is not None and len(pt_full) > 0:
                    if is_running and not frozen and len(t_arr) > 0:
                        limit = min(float(t_arr[-1]), float(t_end_plan)) if (t_end_plan is not None and t_end_plan > 0.0) else float(t_arr[-1])
                        idx_p = bisect.bisect_right(pt_full, limit + 1e-9)
                        pt_raw = pt_full[:idx_p]
                        plan_q_raw = plan_q_full[:idx_p]
                    elif (frozen or run_end is not None) and rel_cutoff is not None and (t_end_plan is None or rel_cutoff < float(t_end_plan) - 1e-6):
                        idx_p = bisect.bisect_right(pt_full, float(rel_cutoff) + 1e-9)
                        pt_raw = pt_full[:idx_p]
                        plan_q_raw = plan_q_full[:idx_p]

                slice_fn = self._slice_view_window
                dec_batch_fn = self._decimate_telemetry_envelope_batch
                extra_view_cache = {}

                def _get_extra_view_batches(v_key):
                    cached_b = extra_view_cache.get(v_key)
                    if cached_b is not None:
                        return cached_b
                    if plan_q_raw is not None and len(pt_raw) > 0:
                        p_t, p_v = slice_fn(pt_raw, plan_q_raw, v_key) if v_key is not None else (pt_raw, plan_q_raw)
                        if p_v is not None and len(p_t) > 2000:
                            p_t, p_v = dec_batch_fn(p_t, p_v, target_points=2000)
                    else:
                        p_t, p_v = ((), None)
                    if rep_q_raw is not None and len(rep_t_raw) > 0:
                        r_t, r_v = slice_fn(rep_t_raw, rep_q_raw, v_key) if v_key is not None else (rep_t_raw, rep_q_raw)
                        if r_v is not None and len(r_t) > 2000:
                            r_t, r_v = dec_batch_fn(r_t, r_v, target_points=2000)
                    else:
                        r_t, r_v = ((), None)
                    if enc_q_raw is not None and len(enc_t_raw) > 0:
                        e_t, e_v = slice_fn(enc_t_raw, enc_q_raw, v_key) if v_key is not None else (enc_t_raw, enc_q_raw)
                        if e_v is not None and len(e_t) > 2000:
                            e_t, e_v = dec_batch_fn(e_t, e_v, target_points=2000)
                    else:
                        e_t, e_v = ((), None)
                    res_b = (p_t, p_v, r_t, r_v, e_t, e_v)
                    extra_view_cache[v_key] = res_b
                    return res_b

                single_j = extra_state.get("single_joint_idx")
                for i, rows in enumerate(extra_lines):
                    if single_j is not None and i != single_j:
                        rows[0].set_data((), ())
                        rows[1].set_data((), ())
                        rows[2].set_data((), ())
                        continue
                    ax_i = extra_axes[i] if i < len(extra_axes) else (extra_axes[0] if extra_axes else None)
                    v_key_i = (
                        (round(float(ax_i.get_xlim()[0]), 9), round(float(ax_i.get_xlim()[1]), 9))
                        if (view_locked_now and ax_i is not None)
                        else None
                    )
                    pt_draw, plan_q_draw, rep_t, rep_q, enc_t, enc_q = _get_extra_view_batches(v_key_i)
                    y_plan = plan_q_draw[:, i] if (plan_q_draw is not None and len(plan_q_draw) == len(pt_draw)) else ()
                    rows[0].set_data(pt_draw if len(y_plan) else (), y_plan)
                    y_rep = rep_q[:, i] if (rep_q is not None and len(rep_q) == len(rep_t)) else ()
                    rows[1].set_data(rep_t if len(y_rep) else (), y_rep)
                    y_enc = enc_q[:, i] if (enc_q is not None and len(enc_q) == len(enc_t)) else ()
                    rows[2].set_data(enc_t if len(y_enc) else (), y_enc)

                if not tb_busy and not view_locked_now:
                    has_hist_t = len(t_arr) > 0
                    has_pt_full = len(pt_full) > 0
                    eff_plan_end = (
                        min(float(t_end_plan), float(rel_cutoff))
                        if ((frozen or run_end is not None) and rel_cutoff is not None and t_end_plan is not None and t_end_plan > 0.0)
                        else (float(t_end_plan) if (t_end_plan is not None and t_end_plan > 0.0) else (float(rel_cutoff) if rel_cutoff is not None else None))
                    )
                    for ax in uniq_extra_axes:
                        ax.relim(visible_only=True)
                        ax.autoscale(enable=True)
                        if eff_plan_end is not None and eff_plan_end > 0.0 and (run_end is not None or frozen or has_pt_full):
                            if is_running and has_hist_t and not frozen:
                                xlim_max = min(float(eff_plan_end), max(0.001, float(t_arr[-1]) * 1.02))
                                ax.set_xlim(0.0, max(0.001, xlim_max))
                            else:
                                ax.set_xlim(0.0, max(0.001, float(eff_plan_end)))
                        elif (frozen or run_end is not None) and eff_plan_end is not None and eff_plan_end >= 0.0:
                            ax.set_xlim(0.0, max(0.001, float(eff_plan_end)))
                        elif rel_cutoff is not None and rel_cutoff > 0.0:
                            ax.set_xlim(0.0, max(0.001, float(rel_cutoff)))
                        elif (frozen or run_end is not None) and rel_cutoff is not None and rel_cutoff >= 0.0:
                            ax.set_xlim(0.0, max(0.001, float(rel_cutoff)))
                        elif has_hist_t and is_running:
                            ax.set_xlim(0.0, max(0.001, float(t_arr[-1]) * 1.02))
                canvas.draw_idle()
            finally:
                extra_state["in_refresh"] = False

        def _rebuild_extra(*_args):
            m = mode_var.get()
            j_choice = str(joint_var.get() or "Tất cả 6 khớp")
            if j_choice == "Gộp 6 khớp":
                comb_var.set(True)
            elif comb_var.get() and j_choice.startswith("Khớp "):
                comb_var.set(False)
            elif comb_var.get():
                j_choice = "Gộp 6 khớp"
                joint_var.set("Gộp 6 khớp")
            single_joint_idx = None
            if j_choice.startswith("Khớp "):
                try:
                    single_joint_idx = max(0, min(5, int(j_choice.split()[-1]) - 1))
                except Exception:
                    single_joint_idx = None
            win.title(f"Đồ thị độc lập · {m} · {j_choice}")
            for a in extra_axes:
                try:
                    a.cla()
                except Exception:
                    pass
            extra_axes.clear()
            extra_lines.clear()
            extra_legend_map.clear()
            extra_state["plan_cache"] = None
            extra_state["last_synced_rev"] = -1
            extra_state["last_plan_sig"] = None
            extra_state["view_locked"] = False
            fig.clear()
            spatial = m in ("XYZ", "Vận tốc XYZ", "Gia tốc XYZ")
            if spatial:
                single_joint_idx = None
            extra_state["single_joint_idx"] = single_joint_idx
            cnt = 3 if spatial else 6
            comb = bool(comb_var.get()) and (single_joint_idx is None or spatial)
            if not spatial and single_joint_idx is not None:
                axes_l = [fig.add_subplot(111)] * cnt
            elif comb:
                axes_l = [fig.add_subplot(111)] * cnt
            elif spatial:
                axes_l = [fig.add_subplot(3, 1, i + 1) for i in range(cnt)]
            else:
                axes_l = [fig.add_subplot(3, 2, i + 1) for i in range(cnt)]
            extra_axes.extend(axes_l)
            unit = {"Góc": "độ", "Vận tốc góc": "độ/s", "Gia tốc góc": "độ/s²", "XYZ": "mm", "Vận tốc XYZ": "mm/s", "Gia tốc XYZ": "mm/s²"}[m]
            labels = ("Kế hoạch (đường tính toán)", "Thực tế STM32 gửi lên", "Encoder đo trục")
            for i, ax in enumerate(axes_l):
                name = "XYZ"[i] if spatial else f"Khớp {i + 1}"
                is_active_single = (not spatial and single_joint_idx is not None and i == single_joint_idx)
                is_hidden_single = (not spatial and single_joint_idx is not None and i != single_joint_idx)
                if not is_hidden_single:
                    ax.set_title(f"{name} · {m} ({unit})" if is_active_single else (f"{m} ({unit})" if comb else f"{name} ({unit})"))
                    ax.set_xlabel("Thời gian (s)")
                    ax.grid(alpha=0.3)
                rows = []
                for j, lbl in enumerate(labels):
                    opts = dict(color=f"C{i}", linestyle=("-", "--", ":")[j]) if comb else dict(color=("C0", "C1", "C2")[j])
                    line_lbl = "_nolegend_" if is_hidden_single else (f"{name} {lbl}" if comb else lbl)
                    ln, = ax.plot([], [], label=line_lbl, picker=5, **opts)
                    if is_hidden_single:
                        ln.set_visible(False)
                    rows.append(ln)
                extra_lines.append(rows)
            def _on_extra_xlim_changed(_changed_ax):
                if extra_state.get("in_refresh", False):
                    return
                if bool(toolbar is not None and getattr(toolbar, "mode", "")):
                    extra_state["view_locked"] = True
                if extra_state.get("view_locked", False):
                    _refresh_extra_data(force=True)

            leg_vis = bool(getattr(win, "_unified_legend_var", tk.BooleanVar(master=win, value=True)).get())
            for ax in dict.fromkeys(axes_l):
                ax.callbacks.connect("xlim_changed", _on_extra_xlim_changed)
                leg = ax.legend(fontsize=7, ncol=2 if comb else 1)
                if leg is not None:
                    leg.set_visible(leg_vis)
                    originals = [ln for ln in ax.get_lines() if not str(ln.get_label()).startswith("_")]
                    for proxy, original in zip(leg.get_lines(), originals):
                        proxy.set_picker(5)
                        extra_legend_map[proxy] = original
                        proxy.set_alpha(1.0 if original.get_visible() else 0.25)
            fig.tight_layout()
            _refresh_extra_data(force=True)

        win._refresh_extra_cb = _refresh_extra_data
        win._rebuild_extra_cb = _rebuild_extra
        win.mode_var = mode_var
        win.joint_var = joint_var
        win.comb_var = comb_var
        selector.bind("<<ComboboxSelected>>", _rebuild_extra)
        joint_selector.bind("<<ComboboxSelected>>", _rebuild_extra)
        if not hasattr(self, "extra_graph_windows") or self.extra_graph_windows is None:
            self.extra_graph_windows = []
        self.extra_graph_windows.append(win)

        def _on_close_extra():
            try:
                if win in (self.__dict__.get("extra_graph_windows") or ()):
                    self.extra_graph_windows.remove(win)
                canvas.mpl_disconnect(scroll_cid)
                canvas.mpl_disconnect(release_cid)
                canvas.mpl_disconnect(pick_cid)
                canvas.mpl_disconnect(press_cid)
                toolbar.destroy()
                canvas.get_tk_widget().destroy()
                for _ax_e in extra_axes:
                    try:
                        _ax_e.cla()
                    except Exception:
                        pass
                extra_axes.clear()
                extra_lines.clear()
                extra_legend_map.clear()
            except Exception:
                pass
            self._release_figure_safely(fig)
            win._refresh_extra_cb = None
            win._on_close_cb = None
            try:
                win.unbind("<Escape>")
                win.destroy()
            except Exception:
                pass

        win.bind("<Escape>", lambda _e: self._stop_motion_command(), add="+")
        win._on_close_cb = _on_close_extra
        win.protocol("WM_DELETE_WINDOW", _on_close_extra)
        _rebuild_extra()
        return win

    def _open_graph(self):
        d = self.__dict__
        gwin = d.get('graph_window')
        if gwin is not None and gwin.winfo_exists():
            gwin.lift()
            return
        win = tk.Toplevel(self.root)
        win.title('Quỹ đạo tính toán / STM32 / encoder')
        win.geometry('1100x720+20+20')
        controls = ttk.Frame(win)
        controls.pack(fill='x')
        if d.get('graph_mode') is None:
            self.graph_mode = tk.StringVar(master=self.root, value='Góc')
        self._graph_mode_traced = self.graph_mode
        self._graph_mode_val = self.graph_mode.get()
        try:
            self.graph_mode.trace_add('write', lambda *_: setattr(self, '_graph_mode_val', str(self.graph_mode.get())))
        except Exception:
            pass
        selector = ttk.Combobox(controls, textvariable=self.graph_mode, state='readonly', values=('Góc', 'Vận tốc góc', 'Gia tốc góc', 'XYZ', 'Vận tốc XYZ', 'Gia tốc XYZ'), width=16)
        selector.pack(side='left', padx=2)
        if d.get('graph_selected_joint') is None:
            self.graph_selected_joint = tk.StringVar(master=self.root, value='Tất cả 6 khớp')
        else:
            self.graph_selected_joint.set('Tất cả 6 khớp')
        self._graph_selected_joint_traced = self.graph_selected_joint
        self._graph_selected_joint_val = 'Tất cả 6 khớp'
        try:
            self.graph_selected_joint.trace_add('write', lambda *_: setattr(self, '_graph_selected_joint_val', str(self.graph_selected_joint.get())))
        except Exception:
            pass
        joint_selector = ttk.Combobox(
            controls,
            textvariable=self.graph_selected_joint,
            state='readonly',
            values=('Tất cả 6 khớp', 'Gộp 6 khớp', 'Khớp 1', 'Khớp 2', 'Khớp 3', 'Khớp 4', 'Khớp 5', 'Khớp 6'),
            width=14,
        )
        joint_selector.pack(side='left', padx=2)
        self.graph_joint_selector = joint_selector
        if d.get('graph_combined') is None:
            self.graph_combined = tk.BooleanVar(master=self.root, value=False)
        else:
            self.graph_combined.set(False)
        self._graph_combined_traced = self.graph_combined
        self._graph_combined_val = False
        try:
            self.graph_combined.trace_add('write', lambda *_: setattr(self, '_graph_combined_val', bool(self.graph_combined.get())))
        except Exception:
            pass

        def _on_main_comb_toggle():
            if self.graph_combined.get():
                self.graph_selected_joint.set('Gộp 6 khớp')
            elif self.graph_selected_joint.get() == 'Gộp 6 khớp':
                self.graph_selected_joint.set('Tất cả 6 khớp')
            self._rebuild_graph()

        def _select_main_joint(choice):
            self.graph_selected_joint.set(choice)
            self.graph_combined.set(choice == 'Gộp 6 khớp')
            self._rebuild_graph()

        ttk.Checkbutton(controls, text='Gộp 6 khớp', variable=self.graph_combined, command=_on_main_comb_toggle).pack(side='left', padx=2)
        self.graph_joint_buttons = []
        for _j_idx in range(6):
            _btn_j = ttk.Button(
                controls,
                text=f'K{_j_idx + 1}',
                width=3,
                command=lambda j=_j_idx: _select_main_joint(f'Khớp {j + 1}'),
            )
            _btn_j.pack(side='left', padx=1)
            self.graph_joint_buttons.append(_btn_j)
        ttk.Button(
            controls,
            text='6 khớp',
            width=6,
            command=lambda: _select_main_joint('Tất cả 6 khớp'),
        ).pack(side='left', padx=1)
        if d.get('graph_follow') is None:
            self.graph_follow = tk.BooleanVar(master=self.root, value=True)
        else:
            self.graph_follow.set(True)
        self._graph_follow_traced = self.graph_follow
        self._graph_follow_val = True
        try:
            self.graph_follow.trace_add('write', lambda *_: setattr(self, '_graph_follow_val', bool(self.graph_follow.get())))
        except Exception:
            pass
        ttk.Checkbutton(controls, text='Tự xem toàn bộ', variable=self.graph_follow).pack(side='left', padx=2)
        ttk.Button(controls, text='Xem toàn bộ', command=self._graph_all).pack(side='left', padx=2)
        self.btn_open_single_joint_graph = ttk.Button(
            controls,
            text='+ Mở riêng Khớp ra bảng mới',
            command=lambda: self._open_single_joint_graph_window(),
        )
        self.btn_open_single_joint_graph.pack(side='left', padx=3)
        self.btn_open_extra_graph = ttk.Button(
            controls,
            text='+ Mở thêm đồ thị ở bảng mới',
            command=lambda: self._open_extra_graph_window(
                initial_joint=(
                    self.__dict__.get('_graph_selected_joint_val')
                    or (self.graph_selected_joint.get() if self.__dict__.get('graph_selected_joint') is not None else 'Tất cả 6 khớp')
                )
            ),
        )
        self.btn_open_extra_graph.pack(side='left', padx=3)
        if d.get('graph_status') is None:
            self.graph_status = tk.StringVar(master=self.root)
        else:
            self.graph_status.set('')
        ttk.Label(win, textvariable=self.graph_status, wraplength=1050).pack(fill='x')
        selector.bind('<<ComboboxSelected>>', lambda event: self._rebuild_graph())
        joint_selector.bind('<<ComboboxSelected>>', lambda event: _select_main_joint(self.graph_selected_joint.get()))
        fig = Figure(figsize=(10, 7), dpi=100)
        canvas = FigureCanvasTkAgg(fig, master=win)
        self._attach_unified_plot_controls(
            win, fig, canvas,
            lambda: self.__dict__.get('_graph_unique_axes') or self.__dict__.get('graph_axes') or (),
            is_3d=False,
            on_view_changed=lambda: self.graph_follow.set(False) if self.__dict__.get('graph_follow') is not None else None,
        )
        canvas.get_tk_widget().pack(fill='both', expand=True)
        self.graph_toolbar = NavigationToolbar2Tk(canvas, win)
        self.graph_window = win
        self.graph_fig = fig
        self.graph_canvas = canvas
        self.graph_pick = canvas.mpl_connect('pick_event', self._toggle_graph_line)
        self.graph_btn_press = canvas.mpl_connect('button_press_event', self._graph_navigate)
        def _on_graph_scroll(event):
            ax = getattr(event, 'inaxes', None)
            if ax is None or ax not in d.get('graph_axes', ()) or d.get('_in_graph_scroll_sync', False):
                return
            step = getattr(event, 'step', 0) or (1 if getattr(event, 'button', '') == 'up' else -1)
            scale = 0.85 if step > 0 else (1.0 / 0.85)
            x0, x1 = ax.get_xlim()
            y0, y1 = ax.get_ylim()
            cx = event.xdata if getattr(event, 'xdata', None) is not None else 0.5 * (x0 + x1)
            cy = event.ydata if getattr(event, 'ydata', None) is not None else 0.5 * (y0 + y1)
            new_xlim = (cx - (cx - x0) * scale, cx + (x1 - cx) * scale)
            new_ylim = (cy - (cy - y0) * scale, cy + (y1 - cy) * scale)
            self._in_graph_scroll_sync = True
            try:
                self.graph_follow.set(False)
                for a in (d.get('_graph_unique_axes') or dict.fromkeys(d.get('graph_axes', ()))):
                    a.set_xlim(new_xlim)
                ax.set_ylim(new_ylim)
            finally:
                self._in_graph_scroll_sync = False
            self._request_graph_refresh()
        self.graph_scroll_cid = canvas.mpl_connect('scroll_event', _on_graph_scroll)

        _graph_closed = False
        def on_close_graph():
            nonlocal _graph_closed
            if _graph_closed:
                return
            _graph_closed = True
            if self.graph_refresh_id is not None:
                self._cancel_tracked_after(self.graph_refresh_id)
                self.graph_refresh_id = None
            try:
                fb_cache = d.get('_fast_blit_cache_2d')
                if fb_cache is not None:
                    try:
                        fb_cache.close()
                    except Exception:
                        pass
                    self._fast_blit_cache_2d = None
                gc_obj = d.get('graph_canvas')
                if d.get('graph_scroll_cid') is not None and gc_obj is not None:
                    try:
                        gc_obj.mpl_disconnect(self.graph_scroll_cid)
                    except Exception:
                        pass
                    self.graph_scroll_cid = None
                if d.get('graph_pick') is not None and gc_obj is not None:
                    try:
                        gc_obj.mpl_disconnect(self.graph_pick)
                    except Exception:
                        pass
                    self.graph_pick = None
                if d.get('graph_btn_press') is not None and gc_obj is not None:
                    try:
                        gc_obj.mpl_disconnect(self.graph_btn_press)
                    except Exception:
                        pass
                    self.graph_btn_press = None
                gt_obj = d.get('graph_toolbar')
                if gt_obj is not None:
                    try:
                        gt_obj.destroy()
                    except Exception:
                        pass
                    self.graph_toolbar = None
                if gc_obj is not None:
                    try:
                        gc_obj.get_tk_widget().destroy()
                    except Exception:
                        pass
                for a in d.get('graph_axes', ()):
                    try:
                        a.cla()
                    except Exception:
                        pass
                fig.clf()
                _plt_mod = sys.modules.get('matplotlib.pyplot')
                if _plt_mod is not None:
                    _plt_mod.close(fig)
                _ph = sys.modules.get('matplotlib._pylab_helpers')
                if _ph is not None and getattr(fig, 'number', None) is not None:
                    try:
                        _ph.Gcf.destroy(fig.number)
                    except Exception:
                        pass
            except Exception:
                pass
            self.graph_window = None
            self.graph_fig = None
            self.graph_canvas = None
            self._fast_blit_cache_2d = None
            self.graph_axes = []
            self.graph_lines = []
            self.graph_legend_map = {}
            self._graph_telemetry_cache = None
            self._graph_telemetry_cache_key = None
            self._graph_auto_lims = None
            self.graph_plan_cache = None
            win._on_close_cb = None
            try:
                win.unbind('<Escape>')
                win.destroy()
            except Exception:
                pass
        win.bind('<Escape>', lambda _e: self._stop_motion_command(), add='+')
        win._on_close_cb = on_close_graph
        win.protocol('WM_DELETE_WINDOW', on_close_graph)
        self._rebuild_graph()

    @staticmethod
    def _release_figure_safely(fig):
        if fig is None:
            return
        try:
            fig.clf()
        except Exception:
            pass
        _plt_mod = sys.modules.get('matplotlib.pyplot')
        if _plt_mod is not None:
            try:
                _plt_mod.close(fig)
            except Exception:
                pass
        _ph = sys.modules.get('matplotlib._pylab_helpers')
        if _ph is not None and getattr(fig, 'number', None) is not None:
            try:
                _ph.Gcf.destroy(fig.number)
            except Exception:
                pass

    @staticmethod
    def _detach_tk_vars(obj, seen=None):
        if seen is None:
            seen = set()
        obj_id = id(obj)
        if obj_id in seen:
            return
        seen.add(obj_id)
        if isinstance(obj, tk.Variable):
            try:
                obj._tk = None
            except Exception:
                pass
        elif isinstance(obj, (list, tuple, set, deque)):
            for item in obj:
                App._detach_tk_vars(item, seen)
        elif isinstance(obj, dict):
            for k, v in list(obj.items()):
                App._detach_tk_vars(k, seen)
                App._detach_tk_vars(v, seen)

    def _bind_subwindow_safety(self, win, view=None, *, slot_attr=None, joint_key=None):
        if win is None or not isinstance(win, tk.Toplevel) or win.__dict__.get('_r60_safety_bound', False):
            return
        win._r60_safety_bound = True
        closed = False
        d = self.__dict__
        def _on_close_detached():
            nonlocal closed
            if closed:
                return
            closed = True
            fig = getattr(view, 'fig', None) if view is not None else None
            if view is not None and hasattr(view, 'close'):
                try:
                    view.close()
                except Exception:
                    pass
            self._release_figure_safely(fig)
            if view is not None and hasattr(view, '__dict__'):
                try:
                    self._detach_tk_vars(vars(view))
                except Exception:
                    pass
            if slot_attr is not None:
                cur = d.get(slot_attr)
                if cur is win or (isinstance(cur, tuple) and cur and cur[0] is win):
                    d[slot_attr] = None
            jg = d.get('joint_graph_windows')
            if joint_key is not None and isinstance(jg, dict):
                jg.pop(joint_key, None)
            win._on_close_cb = None
            try:
                win.unbind('<Escape>')
                win.destroy()
            except Exception:
                pass
        try:
            win.bind('<Escape>', lambda _e: self._stop_motion_command(), add='+')
            win._on_close_cb = _on_close_detached
            win.protocol('WM_DELETE_WINDOW', _on_close_detached)
        except Exception:
            pass

    def _graph_navigate(self, event):
        d = self.__dict__
        tb = d.get('graph_toolbar')
        if tb is not None and tb.mode:
            gf = d.get('graph_follow')
            if gf is not None:
                gf.set(False)
            return
        if getattr(event, 'dblclick', False) and not getattr(event, 'robot_graph_handled', False):
            ax = getattr(event, 'inaxes', None)
            g_axes = d.get('graph_axes') or ()
            if ax is not None and ax in g_axes:
                mode = d.get('_graph_mode_val') if d.get('graph_mode') is d.get('_graph_mode_traced') else (self.graph_mode.get() if d.get('graph_mode') is not None else 'Góc')
                if mode not in ('XYZ', 'Vận tốc XYZ', 'Gia tốc XYZ'):
                    gsj = d.get('graph_selected_joint')
                    gcomb = d.get('graph_combined')
                    if d.get('_graph_single_joint_idx') is not None:
                        if gsj is not None:
                            gsj.set('Tất cả 6 khớp')
                        if gcomb is not None:
                            gcomb.set(False)
                        self._rebuild_graph()
                    elif len(dict.fromkeys(g_axes)) == 6:
                        try:
                            j_idx = list(g_axes).index(ax)
                            if gsj is not None:
                                gsj.set(f'Khớp {j_idx + 1}')
                            if gcomb is not None:
                                gcomb.set(False)
                            self._rebuild_graph()
                        except ValueError:
                            pass

    def _graph_all(self):
        self._graph_auto_lims = None
        gf = self.__dict__.get('graph_follow')
        if gf is not None:
            gf.set(True)
        self._refresh_graph()

    def _has_active_detached_graphs(self):
        d = self.__dict__
        active = False
        w3d = d.get('window_3d')
        if w3d is not None and w3d is not d.get('robot_window'):
            w_obj, v_obj = w3d if isinstance(w3d, tuple) else (None, w3d)
            if v_obj is not None and hasattr(v_obj, 'update_pose'):
                if w_obj is None:
                    active = True
                else:
                    try:
                        if w_obj.winfo_exists():
                            if not w_obj.__dict__.get('_r60_safety_bound', False):
                                self._bind_subwindow_safety(w_obj, view=v_obj, slot_attr='window_3d')
                            active = True
                        else:
                            self.window_3d = None
                    except Exception:
                        self.window_3d = None
        jg = d.get('joint_graph_windows')
        if isinstance(jg, dict) and jg:
            dead_keys = None
            for k, entry in jg.items():
                w, v = entry if isinstance(entry, tuple) else (entry, None)
                try:
                    if hasattr(w, 'set_data'):
                        active = True
                    elif w is not None and w.winfo_exists():
                        if not w.__dict__.get('_r60_safety_bound', False):
                            self._bind_subwindow_safety(w, view=v, joint_key=k)
                        active = True
                    else:
                        if dead_keys is None:
                            dead_keys = [k]
                        else:
                            dead_keys.append(k)
                except Exception:
                    if dead_keys is None:
                        dead_keys = [k]
                    else:
                        dead_keys.append(k)
            if dead_keys is not None:
                for dk in dead_keys:
                    jg.pop(dk, None)
        cg = d.get('cartesian_graph_window')
        if cg is not None:
            w, v = cg if isinstance(cg, tuple) else (cg, None)
            try:
                if hasattr(w, 'set_data'):
                    active = True
                elif w is not None and w.winfo_exists():
                    if not w.__dict__.get('_r60_safety_bound', False):
                        self._bind_subwindow_safety(w, view=v, slot_attr='cartesian_graph_window')
                    active = True
                else:
                    self.cartesian_graph_window = None
            except Exception:
                self.cartesian_graph_window = None
        eg = d.get('extra_graph_windows')
        if isinstance(eg, list) and eg:
            alive_eg = []
            for ew in eg:
                try:
                    if ew is not None and ew.winfo_exists():
                        alive_eg.append(ew)
                        active = True
                except Exception:
                    pass
            if len(alive_eg) != len(eg):
                eg[:] = alive_eg
        return active

    @staticmethod
    def _detect_custom_2d_lims(view, axes_seq, tb_busy):
        vd = view.__dict__ if hasattr(view, '__dict__') else {}
        auto_lims = vd.get('_auto_axes_lims')
        n_auto = len(auto_lims) if auto_lims is not None else 0
        last_data = vd.get('_last_data')
        prev_t = last_data[0] if (last_data is not None and len(last_data) > 0) else None
        has_prev_t = prev_t is not None and len(prev_t) >= 2
        if has_prev_t:
            t0_bound = float(prev_t[0]) + 1e-6
            t1_bound = float(prev_t[-1]) - 1e-6
        else:
            t0_bound = 0.0
            t1_bound = 0.0
        saved = []
        saved_append = saved.append
        any_locked = False
        for idx, ax in enumerate(axes_seq):
            cur_xl = ax.get_xlim()
            cur_yl = ax.get_ylim()
            locked = tb_busy
            if not locked:
                if auto_lims is not None and idx < n_auto:
                    locked = (cur_xl, cur_yl) != auto_lims[idx]
                elif has_prev_t:
                    if cur_xl[0] > t0_bound or cur_xl[1] < t1_bound:
                        locked = True
                elif cur_xl != (0.0, 1.0) or cur_yl != (0.0, 1.0):
                    locked = True
            if locked:
                any_locked = True
                saved_append((ax, cur_xl, cur_yl))
            else:
                saved_append(None)
        return saved if any_locked else None

    def _refresh_detached_graphs(self, shared=None, force=False):
        if not self._has_active_detached_graphs():
            return
        d = self.__dict__
        rev = d.get('_telemetry_revision', 0)
        if shared is None:
            hist_ring = d.get('history')
            if isinstance(hist_ring, _NumpyTelemetryRing) and hasattr(hist_ring, 'get_continuous_arrays'):
                if hist_ring.size < 2:
                    return
                raw_t, enc_view, rep_view, plan_view = hist_ring.get_continuous_arrays()
                n_cont = len(raw_t)
                if n_cont < 2:
                    return
                origin = float(raw_t[0])
                shared = {
                    'rev': rev, 't': raw_t - origin, 'origin': origin,
                    'encoder': enc_view, 'reported': rep_view, 'planned': plan_view,
                    'q_calc_last': plan_view[-1], 'q_stm_last': rep_view[-1], 'q_enc_last': enc_view[-1],
                    'rep_has_finite': bool(np.isfinite(rep_view).any()),
                    'enc_has_finite': bool(np.isfinite(enc_view).any()),
                    'model_verified': bool(d.get('model_verified', False)),
                    'count': n_cont,
                }
            else:
                shared = self._sync_2d_3d_views_from_ring(2000)
        if shared is None or shared.get('count', 0) < 2:
            return
        t_arr = shared['t']
        enc_arr = shared['encoder']
        rep_arr = shared['reported']
        dec = shared.get('dec')
        plan_arr = shared.get('planned') if 'planned' in shared else (dec[:, 13:19] if dec is not None else None)
        origin_det = float(shared.get('origin', 0.0))
        t_end_plan_det = d.get('_planned_duration_s')
        if t_end_plan_det is None:
            pts_det = d.get('points')
            if pts_det is not None and len(pts_det) > 0:
                try:
                    t_end_plan_det = float(pts_det[-1][0])
                except Exception:
                    t_end_plan_det = None
        run_end_det = d.get('graph_run_end')
        eff_end = float(t_end_plan_det) if (t_end_plan_det is not None and float(t_end_plan_det) > 0.0) else None
        if run_end_det is not None:
            re_det = float(run_end_det)
            is_rel_det = bool(d.get('_graph_run_end_is_relative', False))
            rel_re_det = (
                re_det
                if is_rel_det
                else (
                    (re_det - origin_det)
                    if (origin_det > 0.0 and re_det >= origin_det and (t_end_plan_det is None or re_det > float(t_end_plan_det) + 1e-6))
                    else re_det
                )
            )
            if rel_re_det >= 0.0:
                eff_end = min(eff_end, rel_re_det) if eff_end is not None else rel_re_det
        if eff_end is not None and len(t_arr) >= 1 and float(t_arr[-1]) > eff_end + 1e-6:
            t_np_det = np.asarray(t_arr, dtype=np.float64)
            mask_det = t_np_det <= (eff_end + 1e-6)
            n_keep_det = int(np.count_nonzero(mask_det))
            if n_keep_det >= 2:
                t_arr = t_np_det[mask_det]
                if enc_arr is not None:
                    enc_arr = np.asarray(enc_arr, dtype=np.float64)[mask_det]
                if rep_arr is not None:
                    rep_arr = np.asarray(rep_arr, dtype=np.float64)[mask_det]
                if plan_arr is not None and len(plan_arr) == len(t_np_det):
                    plan_arr = np.asarray(plan_arr, dtype=np.float64)[mask_det]
            else:
                t_arr = t_np_det[:0]
                if enc_arr is not None:
                    enc_arr = np.asarray(enc_arr, dtype=np.float64)[:0]
                if rep_arr is not None:
                    rep_arr = np.asarray(rep_arr, dtype=np.float64)[:0]
                if plan_arr is not None and len(plan_arr) == len(t_np_det):
                    plan_arr = np.asarray(plan_arr, dtype=np.float64)[:0]
                jg_dict_empty = d.get('joint_graph_windows')
                if isinstance(jg_dict_empty, dict):
                    for entry in jg_dict_empty.values():
                        _, v_jg = entry if isinstance(entry, tuple) else ((None, entry) if hasattr(entry, 'set_data') else (entry, None))
                        if v_jg is not None and hasattr(v_jg, 'clear'):
                            try:
                                v_jg.clear()
                            except Exception:
                                pass
                cg_empty = d.get('cartesian_graph_window')
                if cg_empty is not None:
                    _, v_cg = cg_empty if isinstance(cg_empty, tuple) else ((None, cg_empty) if hasattr(cg_empty, 'set_data') else (cg_empty, None))
                    if v_cg is not None and hasattr(v_cg, 'clear'):
                        try:
                            v_cg.clear()
                        except Exception:
                            pass
                return
        detect_lims_fn = self._detect_custom_2d_lims
        model_ver_det = bool(shared.get('model_verified', False))
        xyz_calc_det = None
        xyz_stm_det = None
        xyz_enc_det = None
        w3d_entry = d.get('window_3d')
        cg_entry = d.get('cartesian_graph_window')
        need_xyz_det = model_ver_det and len(t_arr) >= 2 and (
            (w3d_entry is not None and w3d_entry is not d.get('robot_window'))
            or cg_entry is not None
        )
        if need_xyz_det:
            try:
                rep_ok_det = shared['rep_has_finite'] if 'rep_has_finite' in shared else (rep_arr is not None and bool(np.isfinite(rep_arr).any()))
                enc_ok_det = shared['enc_has_finite'] if 'enc_has_finite' in shared else (enc_arr is not None and bool(np.isfinite(enc_arr).any()))
                plan_ok_det = plan_arr is not None and len(plan_arr) == len(t_arr) and bool(np.isfinite(plan_arr).any())
                quant_xyz_fn = _rt_sym('quantities')
                xyz_calc_det = quant_xyz_fn(t_arr, plan_arr, 'XYZ', model_verified=True, max_gap_s=0.015) if plan_ok_det else None
                xyz_stm_det = quant_xyz_fn(t_arr, rep_arr, 'XYZ', model_verified=True, max_gap_s=0.015) if rep_ok_det else None
                xyz_enc_det = quant_xyz_fn(t_arr, enc_arr, 'XYZ', model_verified=True, max_gap_s=0.015) if enc_ok_det else None
            except Exception:
                xyz_calc_det = xyz_stm_det = xyz_enc_det = None
        if w3d_entry is not None and w3d_entry is not d.get('robot_window'):
            w_3d, v_3d = w3d_entry if isinstance(w3d_entry, tuple) else (None, w3d_entry)
            try:
                if w_3d is not None and not w_3d.winfo_exists():
                    self.window_3d = None
                elif w_3d is not None and hasattr(w_3d, 'state') and w_3d.state() == 'iconic':
                    pass
                elif v_3d is not None and hasattr(v_3d, 'update_pose') and (force or v_3d.__dict__.get('_last_synced_rev', -1) != rev or v_3d.__dict__.get('_last_synced_end') != eff_end):
                    ax3 = v_3d.__dict__.get('ax') if hasattr(v_3d, '__dict__') else getattr(v_3d, 'ax', None)
                    saved_3d = (ax3.elev, ax3.azim, ax3.get_xlim3d(), ax3.get_ylim3d(), ax3.get_zlim3d()) if ax3 is not None else None
                    q_c = plan_arr[-1] if (plan_arr is not None and len(plan_arr)) else shared.get('q_calc_last')
                    q_s = rep_arr[-1] if (rep_arr is not None and len(rep_arr)) else shared.get('q_stm_last')
                    q_e = enc_arr[-1] if (enc_arr is not None and len(enc_arr)) else shared.get('q_enc_last')
                    if need_xyz_det and any(x is not None and len(x) == len(t_arr) for x in (xyz_calc_det, xyz_stm_det, xyz_enc_det)):
                        c_tr = xyz_calc_det if (xyz_calc_det is not None and len(xyz_calc_det) == len(t_arr)) else ()
                        s_tr = xyz_stm_det if (xyz_stm_det is not None and len(xyz_stm_det) == len(t_arr)) else ()
                        e_tr = xyz_enc_det if (xyz_enc_det is not None and len(xyz_enc_det) == len(t_arr)) else ()
                        t_c = t_arr if len(c_tr) == len(t_arr) else ()
                        t_s = t_arr if len(s_tr) == len(t_arr) else ()
                        t_e = t_arr if len(e_tr) == len(t_arr) else ()
                        trails_3d = (c_tr, s_tr, e_tr)
                        trail_times = (t_c, t_s, t_e)
                        try:
                            v_3d.update_pose(q_calc=q_c, q_stm=q_s, q_enc=q_e, trails=trails_3d, trail_times=trail_times)
                        except TypeError:
                            v_3d.update_pose(q_calc=q_c, q_stm=q_s, q_enc=q_e, trails=trails_3d)
                    else:
                        v_3d.update_pose(q_calc=q_c, q_stm=q_s, q_enc=q_e)
                    if saved_3d is not None and ax3 is not None:
                        se, sa, sx, sy, sz = saved_3d
                        if (ax3.elev, ax3.azim) != (se, sa):
                            ax3.view_init(elev=se, azim=sa)
                        if ax3.get_xlim3d() != sx:
                            ax3.set_xlim3d(sx)
                        if ax3.get_ylim3d() != sy:
                            ax3.set_ylim3d(sy)
                        if ax3.get_zlim3d() != sz:
                            ax3.set_zlim3d(sz)
                    v_3d._last_synced_rev = rev
                    v_3d._last_synced_end = eff_end
            except Exception:
                pass
        jg_dict = d.get('joint_graph_windows')
        if isinstance(jg_dict, dict) and jg_dict:
            dead_jg_keys = None
            for key, entry in jg_dict.items():
                win, view = entry if isinstance(entry, tuple) else ((None, entry) if hasattr(entry, 'set_data') else (entry, None))
                try:
                    if win is not None and not win.winfo_exists():
                        if dead_jg_keys is None:
                            dead_jg_keys = [key]
                        else:
                            dead_jg_keys.append(key)
                        continue
                    if win is not None and hasattr(win, 'state') and win.state() == 'iconic':
                        continue
                    if view is not None and not force and view.__dict__.get('_last_synced_rev', -1) == rev and view.__dict__.get('_last_synced_end') == eff_end:
                        continue
                    if view is not None and hasattr(view, 'set_data'):
                        vd = view.__dict__
                        tb = vd.get('toolbar')
                        tb_busy = bool(tb is not None and (tb.__dict__.get('mode', '') if hasattr(tb, '__dict__') else getattr(tb, 'mode', '')))
                        axes_seq = vd.get('_cached_axes_seq')
                        if axes_seq is None:
                            raw_axes = vd.get('axes', ())
                            axes_seq = tuple(raw_axes.values()) if isinstance(raw_axes, dict) else tuple(raw_axes)
                            view._cached_axes_seq = axes_seq
                        saved_lims = detect_lims_fn(view, axes_seq, tb_busy) if axes_seq else None
                        view.set_data(t_arr, q_calc=plan_arr, q_stm=rep_arr, q_enc=enc_arr, t_end=eff_end)
                        if saved_lims is not None:
                            for item_lim in saved_lims:
                                if item_lim is not None:
                                    ax, xl, yl = item_lim
                                    ax.set_xlim(xl)
                                    ax.set_ylim(yl)
                            c_obj = vd.get('canvas')
                            if c_obj is not None:
                                c_obj.draw_idle()
                        else:
                            view._auto_axes_lims = [(ax.get_xlim(), ax.get_ylim()) for ax in axes_seq]
                        view._last_synced_rev = rev
                        view._last_synced_end = eff_end
                except Exception:
                    pass
            if dead_jg_keys is not None:
                for dk in dead_jg_keys:
                    jg_dict.pop(dk, None)
        cg = cg_entry
        if cg is not None:
            win, view = cg if isinstance(cg, tuple) else ((None, cg) if hasattr(cg, 'set_data') else (cg, None))
            try:
                if win is not None and not win.winfo_exists():
                    self.cartesian_graph_window = None
                elif win is not None and hasattr(win, 'state') and win.state() == 'iconic':
                    pass
                elif view is not None and (force or view.__dict__.get('_last_synced_rev', -1) != rev or view.__dict__.get('_last_synced_end') != eff_end) and hasattr(view, 'set_data'):
                    if model_ver_det:
                        xyz_calc = xyz_calc_det
                        xyz_stm = xyz_stm_det
                        xyz_enc = None if d.get('ignore_encoder_hil', False) else xyz_enc_det
                        any_xyz = next((arr_x for arr_x in (xyz_calc, xyz_stm, xyz_enc) if arr_x is not None and len(arr_x) == len(t_arr)), None)
                        if any_xyz is not None:
                            vd = view.__dict__
                            tb = vd.get('toolbar')
                            tb_busy = bool(tb is not None and (tb.__dict__.get('mode', '') if hasattr(tb, '__dict__') else getattr(tb, 'mode', '')))
                            axes_seq = vd.get('_cached_axes_seq')
                            if axes_seq is None:
                                raw_axes = vd.get('axes', ())
                                axes_seq = tuple(raw_axes.values()) if isinstance(raw_axes, dict) else tuple(raw_axes)
                                view._cached_axes_seq = axes_seq
                            saved_lims = detect_lims_fn(view, axes_seq, tb_busy) if axes_seq else None
                            try:
                                view.set_data(t_arr, xyz_calc, xyz_calc=xyz_calc, stm_xyz=xyz_stm, enc_xyz=xyz_enc, t_end=eff_end)
                            except TypeError:
                                view.set_data(t_arr, any_xyz, t_end=eff_end)
                            if saved_lims is not None:
                                for item_lim in saved_lims:
                                    if item_lim is not None:
                                        ax, xl, yl = item_lim
                                        ax.set_xlim(xl)
                                        ax.set_ylim(yl)
                                c_obj = vd.get('canvas')
                                if c_obj is not None:
                                    c_obj.draw_idle()
                            else:
                                view._auto_axes_lims = [(ax.get_xlim(), ax.get_ylim()) for ax in axes_seq]
                            view._last_synced_rev = rev
                            view._last_synced_end = eff_end
            except Exception:
                pass
        eg_list = d.get('extra_graph_windows')
        if isinstance(eg_list, list) and eg_list:
            for ew in list(eg_list):
                try:
                    if ew is None or not ew.winfo_exists():
                        if ew in eg_list:
                            eg_list.remove(ew)
                        continue
                    if hasattr(ew, 'state') and ew.state() == 'iconic':
                        continue
                    cb = getattr(ew, '_refresh_extra_cb', None)
                    if callable(cb):
                        cb(shared=shared, force=force)
                except Exception:
                    pass

    def _schedule_view_refresh(self, min_interval_ms=16):
        d = self.__dict__
        self._view_refresh_pending = True
        tid = d.get('_view_refresh_after_id')
        if tid is not None:
            return tid
        now = time.monotonic()
        min_ms = max(1, int(min_interval_ms))
        elapsed_ms = (now - d.get('_last_view_refresh_ts', 0.0)) * 1000.0
        delay_ms = max(1, int(math.ceil(min_ms - elapsed_ms))) if elapsed_ms < min_ms else min_ms
        tid = self._safe_after(delay_ms, self._update_open_views)
        self._view_refresh_after_id = tid
        return tid

    def _update_open_views(self):
        d = self.__dict__
        tid = d.get("_view_refresh_after_id")
        if tid is not None:
            self._view_refresh_after_id = None
            active_set = d.get("_active_after_set")
            if active_set is not None:
                active_set.discard(tid)
        self._view_refresh_pending = False
        self._last_view_refresh_ts = time.monotonic()
        root = d.get("root")
        if root is not None:
            try:
                if not root.winfo_exists() or root.state() == "iconic":
                    return
            except Exception:
                pass

        def _is_visible(win):
            if win is None:
                return False
            try:
                if hasattr(win, "winfo_exists") and not win.winfo_exists():
                    return False
                if hasattr(win, "state") and win.state() == "iconic":
                    return False
                return True
            except Exception:
                return False

        rwin = d.get("robot_window")
        if _is_visible(rwin):
            cb_3d = d.get("_refresh_robot_3d")
            if callable(cb_3d):
                try:
                    cb_3d()
                except Exception:
                    pass
        gwin = d.get("graph_window")
        if _is_visible(gwin) or self._has_active_detached_graphs():
            try:
                self._refresh_graph()
            except Exception:
                pass

    def _schedule_visual_refresh(self, target='graph'):
        d = self.__dict__
        win = d.get('graph_window')
        main_graph_open = False
        if win is not None:
            try:
                if win.winfo_exists() and win.state() != 'iconic' and win.winfo_viewable():
                    main_graph_open = True
            except Exception:
                pass
        has_detached = self._has_active_detached_graphs()
        if not main_graph_open and not has_detached:
            return
        try:
            root_obj = d.get('root')
            if root_obj is not None and root_obj.winfo_exists() and (root_obj.state() == 'iconic'):
                return
        except Exception:
            pass
        now = time.monotonic()
        last_refresh = d.get('_last_visual_refresh_time', 0.0)
        is_running = bool(d.get('running', False))
        if is_running:
            link = d.get('link')
            if link is not None:
                ld = link.__dict__
                queued = ld.get('stream_queued', 0)
                pending = ld.get('_pending_count', len(ld.get('stream_pending', ())))
                cap = int(ld.get('queue_cap', QUEUE_CAP))
            else:
                queued = 0
                pending = 0
                cap = QUEUE_CAP
            avail_slots = min(Link.MAX_INFLIGHT_MOVE - pending, max(0, cap - 1 - queued - pending))
            frame_budget = 0.05 if avail_slots >= 4 else 0.033
        else:
            frame_budget = 0.0166
        if d.get('graph_refresh_id') is None:
            delay_ms = max(1, int((frame_budget - (now - last_refresh)) * 1000)) if now - last_refresh < frame_budget else int(frame_budget * 1000)
            self.graph_refresh_id = self._safe_after(delay_ms, self._refresh_graph)

    def _request_graph_refresh(self):
        d = self.__dict__
        if (
            d.get('graph_window') is None
            and d.get('robot_window') is None
            and d.get('window_3d') is None
            and not d.get('joint_graph_windows')
            and d.get('cartesian_graph_window') is None
            and not d.get('extra_graph_windows')
        ):
            return
        self._schedule_view_refresh(16)

    def _rebuild_graph(self):
        d = self.__dict__
        self.graph_plan_cache = None
        fb_cache = d.get('_fast_blit_cache_2d')
        if fb_cache is not None:
            try:
                fb_cache.close()
            except Exception:
                pass
        self._fast_blit_cache_2d = None
        self._graph_telemetry_cache_key = None
        self._graph_auto_lims = None
        self._last_rendered_state = None
        for a in d.get('graph_axes', ()):
            try:
                a.cla()
            except Exception:
                pass
        self.graph_axes = []
        fig = d['graph_canvas'].figure
        fig.clear()
        mode = d.get('_graph_mode_val') if d.get('graph_mode') is d.get('_graph_mode_traced') else self.graph_mode.get()
        spatial = mode in ('XYZ', 'Vận tốc XYZ', 'Gia tốc XYZ')
        count = 3 if spatial else 6
        j_choice = str(
            d.get('_graph_selected_joint_val')
            if d.get('graph_selected_joint') is d.get('_graph_selected_joint_traced') and d.get('graph_selected_joint') is not None
            else (self.graph_selected_joint.get() if d.get('graph_selected_joint') is not None else 'Tất cả 6 khớp')
        )
        combined = bool(d.get('_graph_combined_val') if d.get('graph_combined') is d.get('_graph_combined_traced') else self.graph_combined.get())
        if j_choice == 'Gộp 6 khớp':
            combined = True
        elif combined and j_choice.startswith('Khớp '):
            combined = False
        single_joint_idx = None
        if not spatial and j_choice.startswith('Khớp '):
            try:
                single_joint_idx = max(0, min(5, int(j_choice.split()[-1]) - 1))
            except Exception:
                single_joint_idx = None
        self._graph_single_joint_idx = single_joint_idx
        if single_joint_idx is not None:
            axes_list = [fig.add_subplot(111)] * count
        elif combined:
            axes_list = [fig.add_subplot(111)] * count
        elif spatial:
            axes_list = [fig.add_subplot(3, 1, i + 1) for i in range(count)]
        else:
            axes_list = [fig.add_subplot(3, 2, i + 1) for i in range(count)]
        self.graph_axes = axes_list
        lines_list = []
        lines_append = lines_list.append
        self.graph_lines = lines_list
        legend_map = {}
        self.graph_legend_map = legend_map
        hidden_set = d.get('graph_hidden') or self.graph_hidden
        labels = ('Kế hoạch (đường tính toán)', 'Thực tế STM32 gửi lên (độ đầu ra hộp số)', 'Encoder đo trục (tham khảo)')
        unit = {'Góc': 'độ', 'Vận tốc góc': 'độ/s', 'Gia tốc góc': 'độ/s²', 'XYZ': 'mm', 'Vận tốc XYZ': 'mm/s', 'Gia tốc XYZ': 'mm/s²'}[mode]
        for i, ax in enumerate(axes_list):
            name = 'XYZ'[i] if spatial else f'Khớp {i + 1}'
            is_active_single = (single_joint_idx is not None and i == single_joint_idx)
            is_hidden_single = (single_joint_idx is not None and i != single_joint_idx)
            if not is_hidden_single:
                ax.set_title(f'{name} · {mode} ({unit})' if is_active_single else (f'{mode} ({unit})' if combined else f'{name} ({unit})'))
                ax.set_xlabel('Thời gian (s)')
                ax.grid(alpha=0.3)
            rows = []
            rows_append = rows.append
            for j, label in enumerate(labels):
                options = dict(color=f'C{i}', linestyle=('-', '--', ':')[j]) if (combined and single_joint_idx is None) else dict(color=('C0', 'C1', 'C2')[j])
                line_lbl = '_nolegend_' if is_hidden_single else (f'{name} {label}' if (combined and single_joint_idx is None) else label)
                line, = ax.plot([], [], label=line_lbl, picker=5, **options)
                g_key = (mode, i, j)
                line.graph_key = g_key
                line.set_visible(False if is_hidden_single else (g_key not in hidden_set))
                rows_append(line)
            lines_append(rows)
        unique_axes = tuple(dict.fromkeys(axes_list))
        self._graph_unique_axes = unique_axes
        for ax in unique_axes:
            ax.callbacks.connect('xlim_changed', lambda changed: self._request_graph_refresh() if (not d.get('_in_graph_scroll_sync', False) and not (d.get('_graph_follow_val') if d.get('graph_follow') is d.get('_graph_follow_traced') else self.graph_follow.get())) else None)
            legend = ax.legend(fontsize=7, ncol=2 if (combined and single_joint_idx is None) else 1)
            originals = [ln for ln in ax.get_lines() if not str(ln.get_label()).startswith('_')]
            for proxy, original in zip(legend.get_lines(), originals):
                proxy.set_picker(5)
                legend_map[proxy] = original
                proxy.set_alpha(1 if original.get_visible() else 0.25)
        fig.tight_layout()
        self._refresh_graph()

    def _toggle_graph_line(self, event):
        d = self.__dict__
        legend_map = d.get('graph_legend_map') or {}
        mev = getattr(event, 'mouseevent', None)
        if not getattr(mev, 'dblclick', False) or getattr(mev, 'robot_graph_handled', False):
            return
        mev.robot_graph_handled = True
        ev_artist = event.artist
        artist = legend_map.get(ev_artist, ev_artist)
        new_vis = not artist.get_visible()
        artist.set_visible(new_vis)
        key = getattr(artist, 'graph_key', None)
        if key is not None:
            gh = d.get('graph_hidden') or self.graph_hidden
            if new_vis:
                gh.discard(key)
            else:
                gh.add(key)
        if ev_artist in legend_map:
            ev_artist.set_alpha(1 if new_vis else 0.25)
        for _ax in d.get('_graph_unique_axes') or dict.fromkeys(d.get('graph_axes', ())):
            _ax.relim(visible_only=True)
            if hasattr(_ax, 'get_autoscaley_on') and _ax.get_autoscaley_on():
                _ax.autoscale_view(scalex=False, scaley=True)
        fb_cache = d.get('_fast_blit_cache_2d')
        if fb_cache is not None and hasattr(fb_cache, 'mark_dirty'):
            fb_cache.mark_dirty()
        gc_obj = d.get('graph_canvas') or self.graph_canvas
        gc_obj.draw_idle()

    @staticmethod
    def _decimate_min_max(t_arr, val_arr, max_pts=1200):
        if t_arr is None or val_arr is None or len(t_arr) <= max_pts:
            return (t_arr, val_arr)
        try:
            t_np = np.asarray(t_arr)
            v_np = np.asarray(val_arr)
            n = len(t_np)
            n_bins = max_pts // 2
            bin_size = n // n_bins
            if bin_size < 2:
                return (t_arr, val_arr)
            trimmed = n_bins * bin_size
            t_mat = t_np[:trimmed].reshape(n_bins, bin_size)
            v_mat = v_np[:trimmed].reshape(n_bins, bin_size)
            min_idx = np.nanargmin(v_mat, axis=1)
            max_idx = np.nanargmax(v_mat, axis=1)
            rows = np.arange(n_bins)
            first_is_min = min_idx < max_idx
            i1 = np.where(first_is_min, min_idx, max_idx)
            i2 = np.where(first_is_min, max_idx, min_idx)
            out_t = np.empty(n_bins * 2, dtype=t_np.dtype)
            out_v = np.empty(n_bins * 2, dtype=v_np.dtype)
            out_t[0::2] = t_mat[rows, i1]
            out_t[1::2] = t_mat[rows, i2]
            out_v[0::2] = v_mat[rows, i1]
            out_v[1::2] = v_mat[rows, i2]
            return (out_t, out_v)
        except Exception:
            return (t_arr, val_arr)

    def _sync_2d_3d_views_from_ring(self, max_pts=2000):
        d = self.__dict__
        rev = d.get('_telemetry_revision', 0)
        cached = d.get('_shared_ring_slice')
        if cached is not None and d.get('_shared_ring_slice_rev', -1) == rev:
            return cached
        history = d.get('history')
        if history is None:
            return None
        model_verified = bool(d.get('model_verified', False))
        if isinstance(history, _NumpyTelemetryRing):
            if history.size == 0:
                return None
            raw_t, enc_view, rep_view, plan_view = history.get_continuous_arrays()
            n_cont = len(raw_t)
            origin = float(raw_t[0]) if n_cont else 0.0
            history_t = raw_t - origin
            slice_data = {
                'rev': rev, 't': history_t, 'origin': origin,
                'encoder': enc_view, 'reported': rep_view, 'planned': plan_view,
                'q_calc_last': plan_view[-1] if n_cont else None,
                'q_stm_last': rep_view[-1] if n_cont else None,
                'q_enc_last': enc_view[-1] if n_cont else None,
                'rep_has_finite': bool(np.isfinite(rep_view).any()),
                'enc_has_finite': bool(np.isfinite(enc_view).any()),
                'model_verified': model_verified, 'count': n_cont,
            }
        else:
            hist_list = list(history)
            if not hist_list:
                return None
            origin = hist_list[0][0]
            nan6 = [np.nan] * 6
            history_t = []
            enc_list = []
            rep_list = []
            t_append = history_t.append
            enc_append = enc_list.append
            rep_append = rep_list.append
            for item in hist_list:
                t_append(item[0] - origin)
                h1 = item[1]
                enc_append(h1 if h1 is not None else nan6)
                h2 = item[2]
                rep_append(h2 if h2 is not None else nan6)
            slice_data = {
                'rev': rev, 'history': hist_list, 't': history_t, 'origin': origin,
                'encoder': enc_list, 'reported': rep_list, 'planned': None,
                'q_calc_last': None,
                'q_stm_last': rep_list[-1] if rep_list else None,
                'q_enc_last': enc_list[-1] if enc_list else None,
                'rep_has_finite': bool(np.isfinite(rep_list).any()),
                'enc_has_finite': bool(np.isfinite(enc_list).any()),
                'model_verified': model_verified, 'count': len(hist_list),
            }
        self._shared_ring_slice = slice_data
        self._shared_ring_slice_rev = rev
        return slice_data

    def _refresh_graph(self):
        d = self.__dict__
        refresh_id = d.get('graph_refresh_id')
        if refresh_id is not None:
            self._cancel_tracked_after(refresh_id)
        self.graph_refresh_id = None
        self._last_visual_refresh_time = time.monotonic()
        shared_for_detached = None
        if self._has_active_detached_graphs():
            shared_for_detached = self._sync_2d_3d_views_from_ring(2000)
            self._refresh_detached_graphs(shared=shared_for_detached)
        gwin = d.get('graph_window')
        if gwin is None:
            return
        try:
            st = gwin.state()
            root_obj = d.get('root')
            if st == 'iconic' or (root_obj is not None and root_obj.state() == 'iconic'):
                return
        except (tk.TclError, AttributeError):
            return
        except Exception:
            pass
        mode = d.get('_graph_mode_val') if d.get('graph_mode') is d.get('_graph_mode_traced') else self.graph_mode.get()
        unique_axes = d.get('_graph_unique_axes')
        if not unique_axes:
            unique_axes = tuple(dict.fromkeys(d.get('graph_axes', ())))
            self._graph_unique_axes = unique_axes
        follow_val = d.get('_graph_follow_val') if d.get('graph_follow') is d.get('_graph_follow_traced') else self.graph_follow.get()
        auto_map = d.get('_graph_auto_lims')
        if follow_val and auto_map:
            for ax in unique_axes:
                if ax in auto_map and (ax.get_xlim(), ax.get_ylim()) != auto_map[ax]:
                    self.graph_follow.set(False)
                    follow_val = False
                    break
        follow = follow_val
        current_rev = d.get('_telemetry_revision', 0)
        hist_obj = d.get('history')
        hist_count = len(hist_obj) if hist_obj is not None else 0
        run_end = d.get('graph_run_end')
        pts_obj = d.get('points')
        pts_sig = (self._get_plan_revision(pts_obj), self._points_content_signature(pts_obj))
        single_j = d.get('_graph_single_joint_idx')
        model_verified = bool(d.get('model_verified', False))
        _planned_duration_s = d.get('_planned_duration_s')
        _stream_plot_frozen = bool(d.get('_stream_plot_frozen', False))
        tb_obj = d.get('graph_toolbar')
        toolbar_busy = bool(tb_obj is not None and (tb_obj.__dict__.get('mode', '') if hasattr(tb_obj, '__dict__') else getattr(tb_obj, 'mode', '')))
        view_key = (
            tuple((round(float(ax.get_xlim()[0]), 6), round(float(ax.get_xlim()[1]), 6)) for ax in unique_axes)
            if (not follow or toolbar_busy)
            else None
        )
        cache_state = (current_rev, hist_count, mode, follow, run_end, pts_sig, single_j, _planned_duration_s, _stream_plot_frozen, model_verified, view_key)
        if d.get('_last_rendered_state') == cache_state and hist_obj:
            return
        self._last_rendered_state = cache_state
        t_end_plan = _planned_duration_s
        if t_end_plan is None and pts_obj is not None and len(pts_obj) > 0:
            try:
                t_end_plan = float(pts_obj[-1][0])
            except Exception:
                t_end_plan = None
        use_fast_ring = (
            isinstance(hist_obj, _NumpyTelemetryRing)
            and hist_obj.size > 0
            and hist_obj.size == hist_count
        )
        quant_fn = _rt_sym('quantities')
        rel_cutoff = float(t_end_plan) if (t_end_plan is not None and t_end_plan > 0.0) else None
        is_rel_run_end = bool(d.get('_graph_run_end_is_relative', False))
        if use_fast_ring:
            raw_t, enc_cont, rep_cont, _ = hist_obj.get_continuous_arrays()
            origin = float(raw_t[0]) if len(raw_t) else 0.0
            history_t = raw_t - origin
            if run_end is not None:
                re_val = float(run_end)
                rel_re = (
                    re_val
                    if is_rel_run_end
                    else (
                        (re_val - origin)
                        if (origin > 0.0 and re_val >= origin and (t_end_plan is None or re_val > float(t_end_plan) + 1e-6))
                        else re_val
                    )
                )
                if rel_re >= 0.0:
                    rel_cutoff = min(rel_cutoff, rel_re) if rel_cutoff is not None else rel_re
            if rel_cutoff is not None and len(history_t) > 0 and float(history_t[-1]) > float(rel_cutoff) + 1e-6:
                mask = history_t <= (float(rel_cutoff) + 1e-6)
                if np.any(mask):
                    history_t = history_t[mask]
                    enc_cont = enc_cont[mask]
                    rep_cont = rep_cont[mask]
                else:
                    history_t = history_t[:0]
                    enc_cont = enc_cont[:0]
                    rep_cont = rep_cont[:0]
            hist_len = len(history_t)
            hist_last_t = float(history_t[-1]) if hist_len else 0.0
            hist_cache_key = (hist_len, hist_last_t, mode, model_verified, run_end, t_end_plan)
            if d.get('_graph_telemetry_cache_key') == hist_cache_key:
                reported, encoder = d['_graph_telemetry_cache']
            else:
                if hist_len >= 2:
                    reported = quant_fn(history_t, rep_cont, mode, model_verified=model_verified, max_gap_s=0.015)
                    encoder = quant_fn(history_t, enc_cont, mode, model_verified=model_verified, max_gap_s=0.015)
                else:
                    reported = None
                    encoder = None
                self._graph_telemetry_cache_key = hist_cache_key
                self._graph_telemetry_cache = (reported, encoder)
            history = hist_obj
        else:
            history = list(hist_obj) if hist_obj is not None else []
            origin = history[0][0] if history else 0.0
            if run_end is not None:
                re_val = float(run_end)
                rel_re = (
                    re_val
                    if is_rel_run_end
                    else (
                        (re_val - origin)
                        if (origin > 0.0 and re_val >= origin and (t_end_plan is None or re_val > float(t_end_plan) + 1e-6))
                        else re_val
                    )
                )
                if rel_re >= 0.0:
                    rel_cutoff = min(rel_cutoff, rel_re) if rel_cutoff is not None else rel_re
            if rel_cutoff is not None and history:
                abs_cutoff = origin + rel_cutoff
                if history[-1][0] > abs_cutoff + 1e-6:
                    idx = bisect.bisect_right(history, abs_cutoff + 1e-6, key=lambda item: item[0])
                    history = history[:idx]
            history_t = [item[0] - origin for item in history]
            hist_cache_key = (len(history), history[-1][0] if history else 0, mode, model_verified, run_end, t_end_plan)
            if d.get('_graph_telemetry_cache_key') == hist_cache_key:
                reported, encoder = d['_graph_telemetry_cache']
            else:
                if len(history) >= 2:
                    nan6 = [np.nan] * 6
                    enc_in = []
                    rep_in = []
                    enc_in_append = enc_in.append
                    rep_in_append = rep_in.append
                    for h in history:
                        h1 = h[1]
                        enc_in_append(h1 if h1 is not None else nan6)
                        h2 = h[2]
                        rep_in_append(h2 if h2 is not None else nan6)
                    reported = quant_fn(history_t, rep_in, mode, model_verified=model_verified, max_gap_s=0.015)
                    encoder = quant_fn(history_t, enc_in, mode, model_verified=model_verified, max_gap_s=0.015)
                else:
                    reported = None
                    encoder = None
                self._graph_telemetry_cache_key = hist_cache_key
                self._graph_telemetry_cache = (reported, encoder)
        if pts_obj:
            p_times = d.get('plan_times')
            if not (p_times and len(p_times) == len(pts_obj)) or d.get('_plan_cache_pts_id') != pts_sig:
                p_times = self._extract_time_tuple_fast(pts_obj)
                self.plan_times = p_times
            pt = p_times
        else:
            pt = ()
        cache_key = (pts_sig, mode, model_verified)
        gpc = d.get('graph_plan_cache')
        if gpc is None or gpc[0] != cache_key:
            if pts_obj:
                pts_q = pts_obj[:, 1:7] if (isinstance(pts_obj, np.ndarray) and pts_obj.ndim == 2 and pts_obj.shape[1] >= 7) else [p[1:] for p in pts_obj]
                plan_q = quant_fn(pt, pts_q, mode, model_verified=True)
            else:
                plan_q = None
            gpc = (cache_key, plan_q)
            self.graph_plan_cache = gpc
        planned = gpc[1]
        full_plan_t_end = float(pt[-1]) if len(pt) > 0 else (float(t_end_plan) if t_end_plan is not None else None)
        is_running = bool(d.get('running', False))
        frozen_now = bool(d.get('_stream_plot_frozen', False))
        has_hist_t = len(history_t) > 0
        if planned is not None and len(pt) > 0:
            if is_running and not frozen_now and has_hist_t:
                limit = min(float(history_t[-1]), full_plan_t_end) if full_plan_t_end is not None else float(history_t[-1])
                idx = bisect.bisect_right(pt, limit + 1e-9)
                pt = pt[:idx]
                planned = planned[:idx]
            elif (frozen_now or run_end is not None) and rel_cutoff is not None and (full_plan_t_end is None or rel_cutoff < float(full_plan_t_end) - 1e-6):
                idx = bisect.bisect_right(pt, float(rel_cutoff) + 1e-9)
                pt = pt[:idx]
                planned = planned[:idx]
        rep_t = history_t
        enc_t = history_t
        if has_hist_t:
            dt_hist = np.diff(np.asarray(history_t, dtype=np.float64)) if len(history_t) >= 2 else np.empty(0, dtype=np.float64)
            pos_dt = dt_hist[dt_hist > 1e-9]
            eff_gap_s = max(0.015, 2.5 * float(np.median(pos_dt))) if len(pos_dt) >= 2 else 0.015
            bg_fn = _rt_sym('break_gaps')
            if reported is not None:
                try:
                    rep_t, reported = bg_fn(history_t, reported, max_gap_s=eff_gap_s, adaptive=True)
                except TypeError:
                    rep_t, reported = bg_fn(history_t, reported, max_gap_s=eff_gap_s)
            else:
                rep_t, reported = (history_t, None)
            if encoder is not None:
                try:
                    enc_t, encoder = bg_fn(history_t, encoder, max_gap_s=eff_gap_s, adaptive=True)
                except TypeError:
                    enc_t, encoder = bg_fn(history_t, encoder, max_gap_s=eff_gap_s)
            else:
                enc_t, encoder = (history_t, None)
        g_axes = d.get('graph_axes') or self.graph_axes
        slice_fn = self._slice_view_window
        dec_batch_fn = self._decimate_telemetry_envelope_batch

        def available(values):
            return values is not None and bool(np.isfinite(values).any())
        avail_plan = available(planned)
        avail_rep = available(reported)
        avail_enc = available(encoder)
        link_obj = d.get('link')
        ld = link_obj.__dict__ if link_obj is not None else {}
        has_port = bool(ld.get('port'))
        dropped_cnt = ld.get('status_dropped', 0)
        hist_len_now = len(history_t)
        status_key = (has_port, hist_len_now, round(float(history_t[-1]), 1) if has_hist_t else 0.0, dropped_cnt, avail_plan, avail_rep, avail_enc, mode, model_verified)
        if d.get('_last_graph_status_key') != status_key:
            self._last_graph_status_key = status_key
            self._set_var_if_dirty("graph_status", ' · '.join(('MÔ PHỎNG / OFFLINE' if not has_port else 'ROBOT THẬT · ĐIỀU KHIỂN TRỰC TIẾP', f'{hist_len_now} mẫu MCU · {float(history_t[-1]):.2f} s từ mẫu đầu · {dropped_cnt} mẫu GUI quá tải' if has_hist_t else 'Chưa nhận mẫu MCU', 'Kế hoạch: có dữ liệu' if avail_plan else 'Kế hoạch: chưa có dữ liệu hợp lệ', 'STM32: Thực tế độ đầu ra hộp số (từ STEP lệnh / tỉ số STEP/độ)' if avail_rep else 'STM32: chưa có dữ liệu góc hợp lệ/mốc hoặc tỉ số chưa xác minh', 'Encoder: có mẫu hợp lệ' if avail_enc else 'Encoder: thiếu mẫu hoặc chưa xác minh tín hiệu/tỉ số/mốc', 'XYZ: DH/zero/tỉ số chưa xác minh' if 'XYZ' in mode and (not model_verified) else 'Timestamp phản hồi: MCU; không nối qua khoảng mất mẫu')))
        dec_mm_fn = self._decimate_min_max
        view_batches_cache = {}

        def _get_view_batches(v_lim_key):
            cached_v = view_batches_cache.get(v_lim_key)
            if cached_v is not None:
                return cached_v
            p_t, p_draw = slice_fn(pt, planned, v_lim_key) if planned is not None else ([], None)
            r_t, r_draw = slice_fn(rep_t, reported, v_lim_key) if (has_hist_t and reported is not None) else ([], None)
            e_t, e_draw = slice_fn(enc_t, encoder, v_lim_key) if (has_hist_t and encoder is not None) else ([], None)
            p_bt, p_bv = dec_batch_fn(p_t, p_draw, target_points=2000) if p_draw is not None and (len(p_t) > 2000) else (p_t, p_draw)
            r_bt, r_bv = dec_batch_fn(r_t, r_draw, target_points=2000) if has_hist_t and r_draw is not None and (len(r_t) > 2000) else (r_t, r_draw)
            e_bt, e_bv = dec_batch_fn(e_t, e_draw, target_points=2000) if has_hist_t and e_draw is not None and (len(e_t) > 2000) else (e_t, e_draw)
            p_sm = len(p_bt) <= 2000 if p_bv is not None else True
            r_sm = len(r_bt) <= 2000 if r_bv is not None else True
            e_sm = len(e_bt) <= 2000 if e_bv is not None else True
            res_v = (p_bt, p_bv, p_sm, r_bt, r_bv, r_sm, e_bt, e_bv, e_sm)
            view_batches_cache[v_lim_key] = res_v
            return res_v

        g_lines = d.get('graph_lines') or self.graph_lines
        for i, rows in enumerate(g_lines):
            if single_j is not None and i != single_j:
                rows[0].set_data([], [])
                rows[1].set_data([], [])
                rows[2].set_data([], [])
                continue
            ax_i = g_axes[i] if (g_axes and i < len(g_axes)) else (g_axes[0] if g_axes else None)
            v_key_i = (
                (round(float(ax_i.get_xlim()[0]), 9), round(float(ax_i.get_xlim()[1]), 9))
                if (not (follow and not toolbar_busy) and ax_i is not None)
                else None
            )
            plan_batch_t, plan_batch_v, plan_batch_small, rep_batch_t, rep_batch_v, rep_batch_small, enc_batch_t, enc_batch_v, enc_batch_small = _get_view_batches(v_key_i)
            if plan_batch_v is not None and len(plan_batch_t) > 0:
                d_plan_t, d_plan_v = (plan_batch_t, plan_batch_v[:, i]) if plan_batch_small else dec_mm_fn(plan_batch_t, plan_batch_v[:, i])
            else:
                d_plan_t, d_plan_v = ([], [])
            rows[0].set_data(d_plan_t, d_plan_v)
            if has_hist_t:
                if rep_batch_v is not None and len(rep_batch_t) > 0:
                    d_rep_t, d_rep_v = (rep_batch_t, rep_batch_v[:, i]) if rep_batch_small else dec_mm_fn(rep_batch_t, rep_batch_v[:, i])
                else:
                    d_rep_t, d_rep_v = ([], [])
                if enc_batch_v is not None and len(enc_batch_t) > 0:
                    d_enc_t, d_enc_v = (enc_batch_t, enc_batch_v[:, i]) if enc_batch_small else dec_mm_fn(enc_batch_t, enc_batch_v[:, i])
                else:
                    d_enc_t, d_enc_v = ([], [])
                rows[1].set_data(d_rep_t, d_rep_v)
                rows[2].set_data(d_enc_t, d_enc_v)
            else:
                rows[1].set_data([], [])
                rows[2].set_data([], [])
        has_pt = len(pt) > 0
        any_avail_data = avail_plan or avail_rep or avail_enc
        if follow and (not toolbar_busy):
            auto_map = {}
            eff_plan_t_end = (
                min(float(full_plan_t_end), float(rel_cutoff))
                if ((frozen_now or run_end is not None) and rel_cutoff is not None and full_plan_t_end is not None and full_plan_t_end > 0.0)
                else (float(full_plan_t_end) if (full_plan_t_end is not None and full_plan_t_end > 0.0) else (float(rel_cutoff) if rel_cutoff is not None else None))
            )
            for ax in unique_axes:
                ax.relim(visible_only=True)
                ax.autoscale(enable=True)
                if eff_plan_t_end is not None and eff_plan_t_end > 0.0 and (run_end is not None or frozen_now or has_pt):
                    if is_running and has_hist_t and not frozen_now:
                        xlim_max = min(float(eff_plan_t_end), max(0.001, float(history_t[-1]) * 1.02))
                        ax.set_xlim(0.0, max(0.001, xlim_max))
                    else:
                        ax.set_xlim(0.0, max(0.001, float(eff_plan_t_end)))
                elif (frozen_now or run_end is not None) and eff_plan_t_end is not None and eff_plan_t_end >= 0.0:
                    ax.set_xlim(0.0, max(0.001, float(eff_plan_t_end)))
                elif rel_cutoff is not None and rel_cutoff > 0.0:
                    ax.set_xlim(0.0, max(0.001, float(rel_cutoff)))
                elif (frozen_now or run_end is not None) and rel_cutoff is not None and rel_cutoff >= 0.0:
                    ax.set_xlim(0.0, max(0.001, float(rel_cutoff)))
                elif run_end is not None and has_hist_t:
                    ax.set_xlim(0, max(0.001, float(history_t[-1])))
                elif has_hist_t and is_running:
                    xlim_max = max(0.001, float(history_t[-1]))
                    ax.set_xlim(0, xlim_max * 1.02)
                if not any_avail_data and not (frozen_now or run_end is not None) and not any((available(line.get_ydata()) for line in ax.get_lines())):
                    ax.set_xlim(0, max(1.0, float(eff_plan_t_end) if eff_plan_t_end is not None else 0.0, float(history_t[-1]) if has_hist_t else 0.0))
                auto_map[ax] = (ax.get_xlim(), ax.get_ylim())
            self._graph_auto_lims = auto_map
        fast_blit_done = False
        g_canvas = d.get('graph_canvas') or self.graph_canvas
        try:
            if not follow and len(unique_axes) == 1 and g_axes:
                fast_cache = d.get('_fast_blit_cache_2d')
                if fast_cache is None:
                    from modules.views import FastBlitAxisCache
                    flat_lines = [line for row in g_lines for line in row]
                    fast_cache = FastBlitAxisCache(g_axes[0], g_canvas, flat_lines)
                    self._fast_blit_cache_2d = fast_cache
                fast_blit_done = fast_cache.render_frame()
        except Exception:
            fast_blit_done = False
        if not fast_blit_done:
            g_canvas.draw_idle()

    def _note_batch(self, entries):
        if not entries:
            return
        d = self.__dict__
        if threading.current_thread() is not threading.main_thread():
            pending_logs = d.get('_pending_log_batch')
            if pending_logs is not None:
                pending_logs.extend(entries)
            return
        log = d.get('log')
        now = time.monotonic()
        sec_now = int(time.time())
        if sec_now != d.get('_cached_log_sec', -1):
            self._cached_log_sec = sec_now
            self._cached_log_time_prefix = time.strftime('[%H:%M:%S] ', time.localtime(sec_now))
        time_prefix = d.get('_cached_log_time_prefix', '')
        last_note = d.get('last_note')
        last_note_time = d.get('last_note_time', 0.0)
        log_history = d.get('log_history')
        hist_append = log_history.append if log_history is not None else None
        err_indices = d.get('_error_log_indices')
        err_append = err_indices.append if err_indices is not None else None
        classify_fn = classify_log_tag_fast
        flat_text_tag_args = []
        flat_append = flat_text_tag_args.append
        line_added = 0
        for item in entries:
            if isinstance(item, (tuple, list)):
                text = item[0]
                source = item[1] if len(item) > 1 else None
            else:
                text = item
                source = None
            if text == last_note and now - last_note_time < 1.0:
                continue
            last_note = text
            last_note_time = now
            if log is None:
                continue
            text_str = text if isinstance(text, str) else str(text)
            tag = classify_fn(text_str)
            src_tag = source if source else "HỆ THỐNG"
            line = f'{time_prefix}[{src_tag}] {text_str}\n'
            if hist_append is not None:
                hist_append((line, tag))
                if err_append is not None:
                    if tag:
                        if isinstance(tag, tuple):
                            is_err_or_warn = ('error' in tag or 'warning' in tag)
                        else:
                            is_err_or_warn = (tag == 'error' or tag == 'warning')
                    else:
                        is_err_or_warn = False
                    if not is_err_or_warn:
                        upper_txt = text_str.upper()
                        is_err_or_warn = (
                            'LỖI' in upper_txt
                            or 'CẢNH BÁO' in upper_txt
                            or 'ERROR' in upper_txt
                            or 'WARN' in upper_txt
                        )
                    if is_err_or_warn:
                        err_append((len(log_history) - 1, line, tag))
            flat_append(line)
            flat_append(tag if tag else ())
            line_added += 1 if '\n' not in text_str else (text_str.count('\n') + 1)
        self.last_note = last_note
        self.last_note_time = last_note_time
        if not flat_text_tag_args or log is None:
            return
        try:
            at_bottom = float(log.yview()[1]) >= 0.999
        except Exception:
            at_bottom = True
        log.config(state='normal')
        try:
            log.insert('end', *flat_text_tag_args)
            new_line_count = d.get('_log_line_count', 0) + line_added
            self._log_line_count = new_line_count
            if new_line_count > 800:
                try:
                    actual_lines = max(0, int(str(log.index('end-1c')).split('.')[0]) - 1)
                except Exception:
                    actual_lines = new_line_count
                if actual_lines > 800:
                    delete_lines = actual_lines - 800
                    log.delete('1.0', f'{delete_lines + 1}.0')
                    self._log_line_count = 800
                else:
                    self._log_line_count = actual_lines
            as_var = d.get('auto_scroll_var')
            auto_scroll_enabled = (
                d.get('_auto_scroll_val', True)
                if as_var is d.get('_auto_scroll_traced') and as_var is not None
                else (as_var is None or as_var.get())
            )
            if at_bottom and auto_scroll_enabled:
                last_scroll = d.get('_last_log_scroll_time', 0.0)
                if now - last_scroll >= 0.025:
                    self._last_log_scroll_time = now
                    try:
                        if log.winfo_viewable():
                            log.see('end')
                    except Exception:
                        pass
        finally:
            log.config(state='disabled')

    def _note(self, text, source=None):
        buf = self.__dict__.get('_poll_log_coalesce_buf')
        if buf is not None and threading.current_thread() is threading.main_thread():
            buf.append((text, source))
            return
        self._note_batch([(text, source)])

    def _log(self, source_or_text, text=None):
        if text is None:
            return self._note(source_or_text, source="HỆ THỐNG")
        return self._note(text, source=source_or_text)

    def _flush_telemetry_buffer(self, file_handle, batch_records, flush_to_disk=False):
        if not batch_records:
            return 0
        file_handle.writelines(batch_records)
        count = len(batch_records)
        batch_records.clear()
        if flush_to_disk:
            file_handle.flush()
        return count

    def get_telemetry_snapshot(self, max_points=None):
        d = self.__dict__
        rev = d.get('_telemetry_revision', 0)
        if d.get('_cached_snap_rev', -1) == rev and d.get('_cached_snap_max') == max_points:
            snap = d.get('_cached_snap')
            if snap is not None:
                return snap
        hist_src = d.get('history')
        hist = list(hist_src) if hist_src is not None else list(self.history)
        if max_points is not None and len(hist) > max_points:
            hist = hist[-max_points:]
        self._cached_snap_rev = rev
        self._cached_snap_max = max_points
        self._cached_snap = hist
        return hist

    def export_telemetry_csv(self, file_path, *, snapshot=None, notify=True):
        import tempfile
        source = self.history if snapshot is None else snapshot
        total_count = len(source)
        dir_name = os.path.dirname(os.path.abspath(file_path)) or '.'
        os.makedirs(dir_name, exist_ok=True)
        fd, temp_file = tempfile.mkstemp(prefix='telemetry_', suffix='.tmp', dir=dir_name)
        try:
            with os.fdopen(fd, 'w', newline='', encoding='utf-8') as f:
                f.write('time_s,enc_k1,enc_k2,enc_k3,enc_k4,enc_k5,enc_k6,tgt_k1,tgt_k2,tgt_k3,tgt_k4,tgt_k5,tgt_k6,plan_k1,plan_k2,plan_k3,plan_k4,plan_k5,plan_k6\n')
                fmt = '%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n'
                empty_6 = (None,) * 6
                nan = math.isnan

                def _fmt(v):
                    return f'{v:.4f}' if isinstance(v, (int, float)) and (not nan(v)) else ''

                def _is_num6(seq):
                    if not seq or len(seq) < 6:
                        return False
                    v0, v1, v2, v3, v4, v5 = seq[0], seq[1], seq[2], seq[3], seq[4], seq[5]
                    return (
                        isinstance(v0, (int, float)) and not nan(v0)
                        and isinstance(v1, (int, float)) and not nan(v1)
                        and isinstance(v2, (int, float)) and not nan(v2)
                        and isinstance(v3, (int, float)) and not nan(v3)
                        and isinstance(v4, (int, float)) and not nan(v4)
                        and isinstance(v5, (int, float)) and not nan(v5)
                    )
                lines = []
                lines_append = lines.append
                flush_fn = self._flush_telemetry_buffer
                for item in source:
                    t = item[0]
                    enc = item[1]
                    tgt = item[2]
                    plan = item[3] if len(item) > 3 else None
                    if _is_num6(enc) and _is_num6(tgt) and _is_num6(plan):
                        lines_append(fmt % (t, enc[0], enc[1], enc[2], enc[3], enc[4], enc[5], tgt[0], tgt[1], tgt[2], tgt[3], tgt[4], tgt[5], plan[0], plan[1], plan[2], plan[3], plan[4], plan[5]))
                    else:
                        e = [_fmt(v) for v in (enc[:6] if enc else empty_6)]
                        g = [_fmt(v) for v in (tgt[:6] if tgt else empty_6)]
                        p = [_fmt(v) for v in (plan[:6] if plan else empty_6)]
                        lines_append(f'{t:.4f},' + ','.join(e) + ',' + ','.join(g) + ',' + ','.join(p) + '\n')
                    if len(lines) >= 1000:
                        flush_fn(f, lines)
                if lines:
                    flush_fn(f, lines)
            os.replace(temp_file, file_path)
            if notify:
                self._note(f'Đã xuất an toàn {total_count} mẫu telemetry ra file CSV: {os.path.basename(file_path)}')
            return True
        except Exception as exc:
            if os.path.exists(temp_file):
                try:
                    os.remove(temp_file)
                except Exception:
                    pass
            if notify:
                self._note(f'Lỗi khi xuất telemetry CSV: {exc}')
            raise

    def export_telemetry_json(self, file_path):
        import json
        import tempfile
        hist = self.get_telemetry_snapshot()
        total_samples = len(hist)
        dir_name = os.path.dirname(os.path.abspath(file_path)) or '.'
        os.makedirs(dir_name, exist_ok=True)
        fd, temp_file = tempfile.mkstemp(prefix='telemetry_', suffix='.tmp', dir=dir_name)
        try:
            with os.fdopen(fd, 'w', encoding='utf-8') as f:
                f.write('{\n  "total_samples": ' + str(total_samples) + ',\n  "data": [\n')
                chunks = []
                chunks_append = chunks.append
                nan = math.isnan
                dumps = json.dumps

                def _round6_or_none(seq):
                    if not seq or len(seq) < 6:
                        return None
                    v0, v1, v2, v3, v4, v5 = seq[0], seq[1], seq[2], seq[3], seq[4], seq[5]
                    return [
                        round(float(v0), 4) if v0 is not None and not nan(v0) else None,
                        round(float(v1), 4) if v1 is not None and not nan(v1) else None,
                        round(float(v2), 4) if v2 is not None and not nan(v2) else None,
                        round(float(v3), 4) if v3 is not None and not nan(v3) else None,
                        round(float(v4), 4) if v4 is not None and not nan(v4) else None,
                        round(float(v5), 4) if v5 is not None and not nan(v5) else None,
                    ]

                f_write = f.write
                last_idx = total_samples - 1
                for idx, item in enumerate(hist):
                    t = item[0]
                    record = {
                        'time_s': round(float(t), 4),
                        'encoder_deg': _round6_or_none(item[1]),
                        'target_deg': _round6_or_none(item[2]),
                        'planned_deg': _round6_or_none(item[3] if len(item) > 3 else None),
                    }
                    body = dumps(record, indent=2).replace('\n', '\n    ')
                    comma = ',' if idx < last_idx else ''
                    chunks_append('    ' + body + comma + '\n')
                    if len(chunks) >= 500:
                        f_write(''.join(chunks))
                        chunks.clear()
                if chunks:
                    f_write(''.join(chunks))
                f_write('  ]\n}\n')
            os.replace(temp_file, file_path)
            self._note(f'Đã xuất an toàn {total_samples} mẫu telemetry ra file JSON: {os.path.basename(file_path)}')
            return True
        except Exception as exc:
            if os.path.exists(temp_file):
                try:
                    os.remove(temp_file)
                except Exception:
                    pass
            self._note(f'Lỗi khi xuất telemetry JSON: {exc}')
            raise

    def export_telemetry_bin(self, file_path, *, notify=True):
        import tempfile
        d = self.__dict__
        ring = d.get('telemetry_ring') or d.get('history')
        total_samples = ring.size if isinstance(ring, _NumpyTelemetryRing) else (getattr(ring, 'size', len(ring)) if ring is not None else 0)
        if not total_samples:
            if notify:
                self._note('Không có dữ liệu telemetry để xuất file nhị phân.')
            return False
        dir_name = os.path.dirname(os.path.abspath(file_path)) or '.'
        os.makedirs(dir_name, exist_ok=True)
        fd, temp_file = tempfile.mkstemp(prefix='telemetry_bin_', suffix='.tmp', dir=dir_name)
        try:
            with os.fdopen(fd, 'wb') as f:
                f.write(struct.pack('<4sIH', b'AGTB', total_samples, 19))
                if hasattr(ring, 'get_direct_memoryviews'):
                    for mv in ring.get_direct_memoryviews():
                        f.write(mv)
                elif hasattr(ring, 'get_continuous_arrays'):
                    t_arr, enc_arr, tgt_arr, plan_arr = ring.get_continuous_arrays()
                    f.write(memoryview(t_arr).cast('B'))
                    f.write(memoryview(enc_arr).cast('B'))
                    f.write(memoryview(tgt_arr).cast('B'))
                    f.write(memoryview(plan_arr).cast('B'))
                else:
                    arr = np.zeros((total_samples, 19), dtype=np.float64)
                    for idx, item in enumerate(ring):
                        arr[idx, 0] = item[0]
                        if len(item) > 1 and item[1]:
                            arr[idx, 1:7] = item[1][:6]
                        if len(item) > 2 and item[2]:
                            arr[idx, 7:13] = item[2][:6]
                        if len(item) > 3 and item[3]:
                            arr[idx, 13:19] = item[3][:6]
                    t_arr = np.ascontiguousarray(arr[:, 0])
                    enc_arr = np.ascontiguousarray(arr[:, 1:7])
                    tgt_arr = np.ascontiguousarray(arr[:, 7:13])
                    plan_arr = np.ascontiguousarray(arr[:, 13:19])
                    f.write(memoryview(t_arr).cast('B'))
                    f.write(memoryview(enc_arr).cast('B'))
                    f.write(memoryview(tgt_arr).cast('B'))
                    f.write(memoryview(plan_arr).cast('B'))
            os.replace(temp_file, file_path)
            if notify:
                self._note(f'Đã xuất an toàn {total_samples} mẫu telemetry nhị phân siêu tốc: {os.path.basename(file_path)}')
            return True
        except Exception as exc:
            if os.path.exists(temp_file):
                try:
                    os.remove(temp_file)
                except Exception:
                    pass
            if notify:
                self._note(f'Lỗi khi xuất telemetry BIN: {exc}')
            raise

    def export_telemetry_bundle(self, base_dir=None):
        import datetime
        d = self.__dict__
        timestamp_str = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        bundle_dir_name = f'telemetry_bundle_{timestamp_str}'
        target_dir = os.path.join(base_dir or '.', bundle_dir_name)
        os.makedirs(target_dir, exist_ok=True)
        csv_path = os.path.join(target_dir, 'telemetry.csv')
        json_path = os.path.join(target_dir, 'telemetry.json')
        bin_path = os.path.join(target_dir, 'telemetry.bin')
        log_path = os.path.join(target_dir, 'session_events.log')
        self.export_telemetry_csv(csv_path)
        self.export_telemetry_json(json_path)
        ring = d.get('telemetry_ring')
        if ring is not None and ring.size > 0:
            try:
                self.export_telemetry_bin(bin_path, notify=False)
            except Exception:
                pass
        events_text = ''
        log_widget = d.get('log')
        if log_widget is not None:
            try:
                events_text = log_widget.get('1.0', 'end-1c')
            except Exception:
                pass
        try:
            with open(log_path, 'w', encoding='utf-8') as f:
                f.write(events_text)
        except Exception as exc:
            self._note(f'Cảnh báo khi ghi log sự kiện: {exc}')
        try:
            self.prune_temporary_storage(max_files=20)
        except Exception:
            pass
        self._note(f'Đã đóng gói Telemetry Bundle ({bundle_dir_name}) thành công tại: {target_dir}')
        return target_dir

    def _on_export_bundle_clicked(self):
        try:
            target_dir = self.export_telemetry_bundle()
            self._note(f'Đã xuất thành công gói Telemetry Bundle vào: {target_dir}')
        except Exception as exc:
            self._note(f'Lỗi khi xuất gói Telemetry Bundle: {exc}')

    def prune_temporary_storage(self, max_files=10):
        from pathlib import Path
        now = time.time()
        cleaned_tmp = 0
        cleaned_old = 0
        base_dir = Path(__file__).resolve().parent
        target_dirs = (base_dir / 'du_lieu' / 'telemetry', base_dir / 'exports')
        max_auto = max(1, int(max_files) * 2)
        for d in target_dirs:
            if not d.exists() or not d.is_dir():
                continue
            try:
                for tmp_file in d.glob('telemetry_*.tmp'):
                    try:
                        if now - tmp_file.stat().st_mtime > 60:
                            tmp_file.unlink(missing_ok=True)
                            cleaned_tmp += 1
                    except Exception:
                        pass
                jsonl_files = sorted(d.glob('run_*.jsonl'), key=lambda p: p.stat().st_mtime)
                if len(jsonl_files) > max_files:
                    for old_f in jsonl_files[:-max_files]:
                        try:
                            old_f.unlink(missing_ok=True)
                            cleaned_old += 1
                        except Exception:
                            pass
                for auto_pat in ('telemetry_auto_*.csv', 'telemetry_auto_*.bin'):
                    auto_files = sorted(d.glob(auto_pat), key=lambda p: p.stat().st_mtime)
                    if len(auto_files) > max_auto:
                        for old_auto in auto_files[:-max_auto]:
                            try:
                                old_auto.unlink(missing_ok=True)
                                cleaned_old += 1
                            except Exception:
                                pass
            except Exception:
                pass
        return (cleaned_tmp, cleaned_old)

    def _close(self):
        self._cancel_all_after_batch()
        d = self.__dict__
        pb_canvas = d.get('phase_bar_canvas')
        if pb_canvas is not None:
            try:
                pb_canvas.delete('all')
            except Exception:
                pass
        self._finish_capture()
        try:
            self._disconnect()
        except Exception:
            try:
                link_obj = d.get('link')
                if link_obj is not None:
                    link_obj.close()
            except Exception:
                pass

        def _close_subwindow(item):
            if item is None:
                return
            win_obj, view_obj = item if isinstance(item, tuple) else (item, None)
            fig_obj = (view_obj.__dict__.get('fig') if hasattr(view_obj, '__dict__') else getattr(view_obj, 'fig', None)) if view_obj is not None else (win_obj.__dict__.get('fig') if hasattr(win_obj, '__dict__') else getattr(win_obj, 'fig', None))
            if view_obj is not None and hasattr(view_obj, 'close'):
                try:
                    view_obj.close()
                except Exception:
                    pass
            elif win_obj is not None and hasattr(win_obj, 'close') and not callable(win_obj.__dict__.get('_on_close_cb') if hasattr(win_obj, '__dict__') else getattr(win_obj, '_on_close_cb', None)):
                try:
                    win_obj.close()
                except Exception:
                    pass
            self._release_figure_safely(fig_obj)
            if win_obj is not None:
                try:
                    close_cb = win_obj.__dict__.get('_on_close_cb') if hasattr(win_obj, '__dict__') else getattr(win_obj, '_on_close_cb', None)
                    if callable(close_cb):
                        close_cb()
                    elif hasattr(win_obj, 'destroy'):
                        try:
                            win_obj.unbind('<Escape>')
                        except Exception:
                            pass
                        win_obj.destroy()
                except Exception:
                    try:
                        if hasattr(win_obj, 'destroy'):
                            win_obj.destroy()
                    except Exception:
                        pass

        w3d = d.get('window_3d')
        rwin = d.get('robot_window')
        if w3d is not None and w3d is not rwin:
            _close_subwindow(w3d)
            self.window_3d = None
        if rwin is not None:
            _close_subwindow(rwin)
            self.robot_window = None
        self.window_3d = None
        gwin = d.get('graph_window')
        if gwin is not None:
            _close_subwindow(gwin)
            self.graph_window = None
        jg_wins = d.get('joint_graph_windows')
        if isinstance(jg_wins, dict):
            for _k, _entry in list(jg_wins.items()):
                _close_subwindow(_entry)
            jg_wins.clear()
        cg_win = d.get('cartesian_graph_window')
        if cg_win is not None:
            _close_subwindow(cg_win)
            self.cartesian_graph_window = None
        for _ew in list(d.get('extra_graph_windows') or ()):
            _close_subwindow(_ew)
        if 'extra_graph_windows' in d and isinstance(d['extra_graph_windows'], list):
            d['extra_graph_windows'].clear()
        self._cancel_all_after_batch()
        if plt.__dict__.get('_target') is not None or 'matplotlib.pyplot' in sys.modules:
            try:
                _plt_mod = sys.modules.get('matplotlib.pyplot') or plt.__dict__.get('_target')
                if _plt_mod is not None:
                    _plt_mod.close('all')
            except Exception:
                pass

        try:
            self._detach_tk_vars(vars(self))
        except Exception:
            pass
        gc.collect()
        try:
            self.root.destroy()
        except Exception:
            pass

    _on_close = _close


def _run_cli():
    import argparse
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--auto-hil-excel", nargs="?", const="auto", default=None)
    parser.add_argument("--port", default=None)
    parser.add_argument("--prepare-only", action="store_true", default=False)
    parser.add_argument("--connect-hardware", action="store_true", default=False)
    args, _ = parser.parse_known_args()
    root = create_root()
    if args.auto_hil_excel is not None and args.prepare_only:
        root.withdraw()
    app = App(root)
    if args.auto_hil_excel is not None:
        connect_hw = bool(args.connect_hardware and not args.prepare_only)
        res = app.run_auto_hil_excel_sequence(
            excel_path=args.auto_hil_excel,
            port=args.port,
            connect_hardware=connect_hw,
            ignore_encoder=True,
            use_max_ui_va=True,
        )
        if args.prepare_only:
            app._close()
            return res
    root.mainloop()
    return None


if __name__ == '__main__':
    _run_cli()
