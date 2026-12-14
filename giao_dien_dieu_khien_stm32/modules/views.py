# v493
"""Offline and online views of robot kinematics and telemetry.
Provides MATLAB-standard interactive 3D robot visualizations and joint/Cartesian graphs.
"""
import gc
import importlib
import time
import tkinter as tk
from tkinter import ttk
class _LazyNumpy:
    def __getattr__(self, item):
        import numpy as _np
        globals()["np"] = _np
        return getattr(_np, item)
np = _LazyNumpy()
class _LazyMplAttr:
    def __init__(self, mod_name, attr_name):
        self._mod_name = mod_name
        self._attr_name = attr_name
        self._target = None
    def _resolve(self):
        if self._target is None:
            mod = importlib.import_module(self._mod_name)
            self._target = getattr(mod, self._attr_name)
        return self._target
    def __call__(self, *args, **kwargs):
        return self._resolve()(*args, **kwargs)
    def __getattr__(self, item):
        return getattr(self._resolve(), item)
Figure = _LazyMplAttr("matplotlib.figure", "Figure")
FigureCanvasTkAgg = _LazyMplAttr("matplotlib.backends.backend_tkagg", "FigureCanvasTkAgg")
NavigationToolbar2Tk = _LazyMplAttr("matplotlib.backends.backend_tkagg", "NavigationToolbar2Tk")
class _LazyPyplot:
    def __getattr__(self, item):
        import matplotlib.pyplot as _plt
        globals()['plt'] = _plt
        return getattr(_plt, item)
plt = _LazyPyplot()
_DH_EXPORTS = frozenset(("fk_all", "fk_all_joints_batch"))
_PLOT_DATA_EXPORTS = frozenset((
    "_close_mpl_figure", "_teardown_mpl_tk_widgets",
    "CuaSoRobot3D", "MoPhong3D", "DoThiKhop", "DoThiDescartes",
    "open_robot_3d_window", "open_joint_plot_window", "open_cartesian_plot_window",
    "quantities", "cartesian_quantities", "planned_kinematics", "plot_samples", "decimate_peaks",
    "smooth_quantized_derivatives", "_smooth_quantized_derivative", "_is_quantized_staircase",
    "decimate_min_max_pixels", "compute_trajectory_curvature", "lttb_downsampling",
    "align_series_to_time", "align_joint_series_to_time",
    "_sanitize_monotonic_time", "_safe_time_gradient",
    "get_cached_workspace_wireframe", "compute_link_proximity_segments_batch",
))
def __getattr__(name):
    if name in _PLOT_DATA_EXPORTS:
        from . import plot_data as _pd
        val = getattr(_pd, name)
        globals()[name] = val
        return val
    if name in _DH_EXPORTS:
        from . import dh_thuan as _dh
        val = getattr(_dh, name)
        globals()[name] = val
        return val
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
class FastBlitAxisCache:
    def __init__(self, ax, canvas, dynamic_artists=None):
        if hasattr(ax, 'copy_from_bbox') and not hasattr(canvas, 'copy_from_bbox'):
            ax, canvas = canvas, ax
        self.ax = ax
        self.canvas = canvas
        self.dynamic_artists = list(dynamic_artists or [])
        self.bg_cache = None
        self.last_view_sig = None
        self.is_dirty = True
        self._has_3d_zlim = hasattr(ax, 'get_zlim')
        self._supports_blit = hasattr(canvas, 'copy_from_bbox') and hasattr(canvas, 'restore_region')
        self._cids = []
        self._connect_events()
    def _get_view_sig(self):
        ax = self.ax
        try:
            bbox = ax.bbox
            return (
                ax.get_xlim(),
                ax.get_ylim(),
                ax.get_zlim() if self._has_3d_zlim else (0, 0),
                getattr(ax, 'elev', 0.0),
                getattr(ax, 'azim', 0.0),
                bbox.width,
                bbox.height,
            )
        except Exception:
            return None
    def _connect_events(self):
        try:
            canvas = self.canvas if self.canvas is not None else self.ax.figure.canvas
            if canvas is not None:
                for evt in ('button_press_event', 'button_release_event', 'scroll_event', 'resize_event'):
                    self._cids.append(canvas.mpl_connect(evt, self.mark_dirty))
        except Exception:
            pass
    def close(self):
        canvas = self.canvas
        if canvas is None and self.ax is not None and getattr(self.ax, 'figure', None) is not None:
            canvas = self.ax.figure.canvas
        if self._cids and canvas is not None:
            for cid in list(self._cids):
                try:
                    canvas.mpl_disconnect(cid)
                except Exception:
                    pass
            self._cids.clear()
        self.bg_cache = None
        self.dynamic_artists.clear()
    disconnect = close
    def mark_dirty(self, *args):
        self.is_dirty = True
        self.bg_cache = None
    def render_frame(self, artists=None):
        arts = artists if artists is not None else self.dynamic_artists
        sig = self._get_view_sig()
        if sig != self.last_view_sig:
            self.last_view_sig = sig
            self.is_dirty = True
        if not self._supports_blit:
            self.canvas.draw_idle()
            return False
        try:
            if self.is_dirty or self.bg_cache is None:
                vis_states = [bool(getattr(a, 'get_visible', lambda: True)()) for a in arts]
                for a in arts:
                    if hasattr(a, 'set_visible'):
                        a.set_visible(False)
                self.canvas.draw()
                self.bg_cache = self.canvas.copy_from_bbox(self.ax.bbox)
                for a, v in zip(arts, vis_states):
                    if hasattr(a, 'set_visible'):
                        a.set_visible(v)
                self.is_dirty = False
            self.canvas.restore_region(self.bg_cache)
            for a in arts:
                if getattr(a, 'get_visible', lambda: True)():
                    self.ax.draw_artist(a)
            self.canvas.blit(self.ax.bbox)
            return True
        except Exception:
            self.is_dirty = True
            self.canvas.draw_idle()
            return False
class FastCursorScrubber:
    def __init__(self, marker_artist, trail_artist=None, sample_indexes=None, path_points=None):
        self.marker_artist = marker_artist
        self.trail_artist = trail_artist
        self.sample_indexes = sample_indexes
        self.path_points = path_points
        self.last_reached_count = -1
        self._pt_x = np.zeros(1, dtype=np.float64)
        self._pt_y = np.zeros(1, dtype=np.float64)
        self._pt_z = np.zeros(1, dtype=np.float64)
        self._has_3d = hasattr(marker_artist, "set_data_3d")
        self._trail_has_3d = hasattr(trail_artist, "set_data_3d") if trail_artist is not None else False
    def update_point_fast(self, x, y, z=None):
        self._pt_x[0] = x
        self._pt_y[0] = y
        if z is not None and self._has_3d:
            self._pt_z[0] = z
            self.marker_artist.set_data_3d(self._pt_x, self._pt_y, self._pt_z)
        else:
            self.marker_artist.set_data(self._pt_x, self._pt_y)
    def scrub_to(self, index, current_pos=None):
        if current_pos is not None:
            if len(current_pos) >= 3:
                self.update_point_fast(current_pos[0], current_pos[1], current_pos[2])
            else:
                self.update_point_fast(current_pos[0], current_pos[1])
        if self.trail_artist is not None and self.sample_indexes is not None and self.path_points is not None:
            count = int(self.sample_indexes.searchsorted(index, side="right"))
            if count != self.last_reached_count:
                self.last_reached_count = count
                sub = self.path_points[:count]
                if self._trail_has_3d:
                    self.trail_artist.set_data_3d(sub[:, 0], sub[:, 1], sub[:, 2])
                else:
                    self.trail_artist.set_data(sub[:, 0], sub[:, 1])
def _normalize_trajectory_points_for_3d(points, min_points=2):
    from .dh_thuan import fk_all_joints_batch
    if isinstance(points, dict):
        if "csv_points" in points and points["csv_points"] is not None:
            return _normalize_trajectory_points_for_3d(points["csv_points"], min_points=min_points)
        if "points" in points and points["points"] is not None:
            return _normalize_trajectory_points_for_3d(points["points"], min_points=min_points)
        p_in = points.get("input_P") if "input_P" in points else points.get("P")
        rpy_in = points.get("input_RPY") if "input_RPY" in points else points.get("RPY")
        if p_in is not None:
            p_arr = np.asarray(p_in, dtype=float)
            if p_arr.ndim != 2 or p_arr.shape[1] < 3 or len(p_arr) < 2 or not np.isfinite(p_arr).all():
                raise ValueError(f"Cần ít nhất {min_points} điểm quỹ đạo hữu hạn")
            xyz = p_arr[:, :3].copy()
            if rpy_in is not None:
                rpy_arr = np.asarray(rpy_in, dtype=float)[:, :3]
            else:
                rpy_arr = np.tile(np.array([180.0, 0.0, 0.0], dtype=float), (len(xyz), 1))
            if len(xyz) < min_points:
                u_old = np.linspace(0.0, 1.0, len(xyz))
                u_new = np.linspace(0.0, 1.0, min_points)
                xyz = np.column_stack([np.interp(u_new, u_old, xyz[:, c]) for c in range(3)])
                rpy_arr = np.column_stack([np.interp(u_new, u_old, rpy_arr[:, c]) for c in range(3)])
            try:
                from . import dh_nghich as _ik_mod
                from .thong_so_robot import Q_HOME_RAD as _q_home_rad
                rs = _ik_mod.rpy_sang_R_nhieu(np.radians(rpy_arr))
                q_rad, loi, _ = _ik_mod.ik_lien_tuc(rs, xyz, _q_home_rad)
                if not loi and len(q_rad) == len(xyz):
                    q_deg = np.degrees(q_rad)
                else:
                    q_deg = np.tile(np.degrees(_q_home_rad), (len(xyz), 1))
            except Exception:
                q_deg = np.tile(np.array([0.0, 90.0, 0.0, 0.0, -90.0, 0.0], dtype=float), (len(xyz), 1))
            t = np.linspace(0.0, max(0.5, 0.05 * (len(xyz) - 1)), len(xyz))
            return t, q_deg, xyz
    if hasattr(points, "data") and isinstance(points.data, np.ndarray):
        points = points.data
    data = np.asarray(points, dtype=float)
    if data.ndim != 2 or len(data) < 2 or not np.isfinite(data).all():
        raise ValueError(f"Cần ít nhất {min_points} điểm quỹ đạo hữu hạn")
    cols = data.shape[1]
    if cols == 7:
        t = data[:, 0].copy()
        q_deg = data[:, 1:7].copy()
        if len(data) < min_points:
            raise ValueError(f"Cần ít nhất {min_points} điểm quỹ đạo hợp lệ")
        if not np.all(np.diff(t) > 0):
            if np.any(np.diff(t) < 0):
                raise ValueError("Quỹ đạo mô phỏng phải hữu hạn và thời gian phải tăng")
            t = np.linspace(0.0, max(0.5, 0.05 * (len(q_deg) - 1)), len(q_deg))
        xyz = fk_all_joints_batch(np.radians(q_deg))[:, -1, :]
        return t, q_deg, xyz
    if cols == 6:
        q_deg = data.copy()
        if len(q_deg) < min_points:
            u_old = np.linspace(0.0, 1.0, len(q_deg))
            u_new = np.linspace(0.0, 1.0, min_points)
            q_deg = np.column_stack([np.interp(u_new, u_old, q_deg[:, c]) for c in range(6)])
        t = np.linspace(0.0, max(0.5, 0.05 * (len(q_deg) - 1)), len(q_deg))
        xyz = fk_all_joints_batch(np.radians(q_deg))[:, -1, :]
        return t, q_deg, xyz
    if cols == 3:
        return _normalize_trajectory_points_for_3d({"input_P": data}, min_points=min_points)
    raise ValueError(f"Cần ít nhất {min_points} điểm quỹ đạo hợp lệ")

def attach_unified_view_controls(win, fig, axes_or_ax, canvas, *, is_3d=False, reset_cb=None, parent_frame=None, cids_out=None):
    if isinstance(axes_or_ax, dict):
        axes_list = list(axes_or_ax.values())
    elif isinstance(axes_or_ax, (list, tuple)):
        axes_list = list(axes_or_ax)
    else:
        axes_list = [axes_or_ax]
    ctrl_bar = parent_frame if parent_frame is not None else ttk.Frame(win, padding=(6, 2))
    if parent_frame is None:
        ctrl_bar.pack(fill="x", padx=4, pady=2)
    legend_var = tk.BooleanVar(master=win, value=True)
    def set_legend_visible(visible=True):
        vis = bool(visible)
        try:
            legend_var.set(vis)
        except Exception:
            pass
        for ax in axes_list:
            if ax is None:
                continue
            leg = ax.get_legend()
            if leg is None and vis:
                try:
                    leg = ax.legend(fontsize=8)
                except Exception:
                    leg = None
            if leg is not None:
                leg.set_visible(vis)
        if canvas is not None:
            canvas.draw_idle()
        return vis
    def get_legend_visible():
        try:
            return bool(legend_var.get())
        except Exception:
            return True
    def toggle_legend():
        return set_legend_visible(not get_legend_visible())
    def zoom_view(sx=0.85, sy=0.85, sz=0.85):
        if is_3d:
            for ax in axes_list:
                if ax is None:
                    continue
                for scale_val, getter, setter in (
                    (sx, ax.get_xlim3d, ax.set_xlim3d),
                    (sy, ax.get_ylim3d, ax.set_ylim3d),
                    (sz, ax.get_zlim3d, ax.set_zlim3d),
                ):
                    if scale_val != 1.0:
                        lo, hi = getter()
                        mid = 0.5 * (lo + hi)
                        half = max(5.0, 0.5 * (hi - lo) * float(scale_val))
                        setter(mid - half, mid + half)
        else:
            for ax in axes_list:
                if ax is None or not ax.get_visible():
                    continue
                if sx != 1.0:
                    x0, x1 = ax.get_xlim()
                    cx = 0.5 * (x0 + x1)
                    hw = max(1e-6, 0.5 * (x1 - x0) * float(sx))
                    ax.set_xlim(cx - hw, cx + hw)
                if sy != 1.0:
                    y0, y1 = ax.get_ylim()
                    cy = 0.5 * (y0 + y1)
                    hh = max(1e-6, 0.5 * (y1 - y0) * float(sy))
                    ax.set_ylim(cy - hh, cy + hh)
        if canvas is not None:
            canvas.draw_idle()
    def zoom_in():
        zoom_view(0.85, 0.85, 0.85)
    def zoom_out():
        inv = 1.0 / 0.85
        zoom_view(inv, inv, inv)
    def zoom_x_in():
        zoom_view(0.85, 1.0, 1.0)
    def zoom_x_out():
        zoom_view(1.0 / 0.85, 1.0, 1.0)
    def zoom_y_in():
        zoom_view(1.0, 0.85, 1.0)
    def zoom_y_out():
        zoom_view(1.0, 1.0 / 0.85, 1.0)
    def pan_view(dx_frac=0.0, dy_frac=0.0, dz_frac=0.0):
        if is_3d:
            for ax in axes_list:
                if ax is None:
                    continue
                for frac, getter, setter in (
                    (dx_frac, ax.get_xlim3d, ax.set_xlim3d),
                    (dy_frac, ax.get_ylim3d, ax.set_ylim3d),
                    (dz_frac, ax.get_zlim3d, ax.set_zlim3d),
                ):
                    if frac:
                        lo, hi = getter()
                        shift = (hi - lo) * float(frac)
                        setter(lo + shift, hi + shift)
        else:
            for ax in axes_list:
                if ax is None or not ax.get_visible():
                    continue
                if dx_frac:
                    x0, x1 = ax.get_xlim()
                    dx = (x1 - x0) * float(dx_frac)
                    ax.set_xlim(x0 + dx, x1 + dx)
                if dy_frac:
                    y0, y1 = ax.get_ylim()
                    dy = (y1 - y0) * float(dy_frac)
                    ax.set_ylim(y0 + dy, y1 + dy)
        if canvas is not None:
            canvas.draw_idle()
    def pan_left():
        pan_view(dx_frac=-0.12)
    def pan_right():
        pan_view(dx_frac=0.12)
    def pan_up():
        pan_view(dz_frac=0.12 if is_3d else 0.0, dy_frac=0.0 if is_3d else 0.12)
    def pan_down():
        pan_view(dz_frac=-0.12 if is_3d else 0.0, dy_frac=0.0 if is_3d else -0.12)
    def rotate_view(delev=0.0, dazim=0.0):
        if is_3d:
            for ax in axes_list:
                if ax is not None and hasattr(ax, "view_init"):
                    elev = float(getattr(ax, "elev", 25.0)) + float(delev)
                    azim = ((float(getattr(ax, "azim", -60.0)) + float(dazim) + 180.0) % 360.0) - 180.0
                    ax.view_init(elev=max(-90.0, min(90.0, elev)), azim=azim)
            if canvas is not None:
                canvas.draw_idle()
    def flip_view():
        if is_3d:
            for ax in axes_list:
                if ax is not None and hasattr(ax, "view_init"):
                    elev = -float(getattr(ax, "elev", 25.0))
                    azim = ((float(getattr(ax, "azim", -60.0)) + 180.0 + 180.0) % 360.0) - 180.0
                    ax.view_init(elev=elev, azim=azim)
        else:
            for ax in axes_list:
                if ax is not None and ax.get_visible():
                    y0, y1 = ax.get_ylim()
                    ax.set_ylim(y1, y0)
        if canvas is not None:
            canvas.draw_idle()
    def do_reset():
        if callable(reset_cb):
            reset_cb()
        elif canvas is not None:
            canvas.draw_idle()
    ttk.Checkbutton(
        ctrl_bar,
        text="Ẩn/Hiện chú thích (Legend)",
        variable=legend_var,
        command=lambda: set_legend_visible(legend_var.get()),
    ).pack(side="left", padx=4)
    ttk.Button(ctrl_bar, text="Zoom +", width=7, command=zoom_in).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="Zoom -", width=7, command=zoom_out).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="X+", width=4, command=zoom_x_in).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="X-", width=4, command=zoom_x_out).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="Y+", width=4, command=zoom_y_in).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="Y-", width=4, command=zoom_y_out).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="←", width=3, command=pan_left).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="→", width=3, command=pan_right).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="↑", width=3, command=pan_up).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="↓", width=3, command=pan_down).pack(side="left", padx=1)
    if is_3d:
        ttk.Button(ctrl_bar, text="Xoay ↻", width=7, command=lambda: rotate_view(0.0, 20.0)).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="Lật hướng", width=9, command=flip_view).pack(side="left", padx=1)
    if callable(reset_cb):
        ttk.Button(ctrl_bar, text="Reset View", width=10, command=do_reset).pack(side="left", padx=3)
    if cids_out is not None and canvas is not None:
        def _on_wheel(event):
            step = getattr(event, "step", 0) or (1 if getattr(event, "button", "") == "up" else -1)
            scale = 0.86 if step > 0 else (1.0 / 0.86)
            key = str(getattr(event, "key", "") or "").lower()
            sx = 1.0 if "shift" in key else scale
            sy = 1.0 if ("control" in key or "ctrl" in key) else scale
            zoom_view(sx, sy, scale)
        try:
            cids_out.append(canvas.mpl_connect("scroll_event", _on_wheel))
        except Exception:
            pass
    try:
        win.bind("<l>", lambda e: toggle_legend())
        win.bind("<L>", lambda e: toggle_legend())
        win.bind("<f>", lambda e: flip_view())
        win.bind("<F>", lambda e: flip_view())
        win.bind("<plus>", lambda e: zoom_in())
        win.bind("<equal>", lambda e: zoom_in())
        win.bind("<minus>", lambda e: zoom_out())
        win.bind("<Left>", lambda e: pan_left())
        win.bind("<Right>", lambda e: pan_right())
        win.bind("<Up>", lambda e: pan_up())
        win.bind("<Down>", lambda e: pan_down())
    except Exception:
        pass
    win.legend_var = legend_var
    win.set_legend_visible = set_legend_visible
    win.get_legend_visible = get_legend_visible
    win.toggle_legend = toggle_legend
    win.zoom_in = zoom_in
    win.zoom_out = zoom_out
    win.zoom_x_in = zoom_x_in
    win.zoom_x_out = zoom_x_out
    win.zoom_y_in = zoom_y_in
    win.zoom_y_out = zoom_y_out
    win.pan_view = pan_view
    win.pan_left = pan_left
    win.pan_right = pan_right
    win.pan_up = pan_up
    win.pan_down = pan_down
    win.rotate_view = rotate_view
    win.flip_view = flip_view
    return ctrl_bar

def show_path(root, points):
    from .plot_data import _close_mpl_figure, _teardown_mpl_tk_widgets
    _, _, xyz = _normalize_trajectory_points_for_3d(points, min_points=2)
    win = tk.Toplevel(root); win.title('OFFLINE · Đường quỹ đạo TCP theo thông số DH'); win.geometry('960x740')
    top_ctrl = ttk.Frame(win, padding=(6, 2))
    top_ctrl.pack(fill='x')
    fig = Figure(figsize=(9,6)); ax = fig.add_subplot(111,projection='3d')
    ax.plot(*xyz.T, label='Đường TCP kế hoạch')
    ax.scatter(*xyz.T,s=4, label='Điểm đã kiểm tra')
    ax.scatter(*xyz[[0,-1]].T,s=40,marker='x',label='Đầu và cuối')
    ax.set(xlabel='X (mm)',ylabel='Y (mm)',zlabel='Z (mm)')
    middle = (xyz.min(axis=0)+xyz.max(axis=0))/2
    radius = max(1, np.ptp(xyz,axis=0).max()/2)*1.05
    init_xlim = (middle[0]-radius,middle[0]+radius)
    init_ylim = (middle[1]-radius,middle[1]+radius)
    init_zlim = (middle[2]-radius,middle[2]+radius)
    ax.set(xlim=init_xlim,ylim=init_ylim,zlim=init_zlim)
    ax.set_box_aspect((1,1,1)); ax.legend()
    fig.suptitle('MÔ PHỎNG / OFFLINE · Đường quỹ đạo TCP 3D kế hoạch')
    canvas = FigureCanvasTkAgg(fig,master=win); canvas.get_tk_widget().pack(fill='both',expand=True)
    toolbar = NavigationToolbar2Tk(canvas,win)
    _cids_path = []
    def _reset_path_view():
        ax.set(xlim=init_xlim, ylim=init_ylim, zlim=init_zlim)
        ax.view_init(elev=30, azim=-60)
        canvas.draw_idle()
    try:
        ax.mouse_init()
    except Exception:
        pass
    attach_unified_view_controls(
        win, fig, ax, canvas, is_3d=True, reset_cb=_reset_path_view, parent_frame=top_ctrl, cids_out=_cids_path
    )
    win.reset_view = _reset_path_view
    win.ax = ax
    win.fig = fig
    win.canvas = canvas
    canvas.draw_idle()
    _closing_path = False
    def on_close_path():
        nonlocal _closing_path
        if _closing_path:
            return
        _closing_path = True
        _teardown_mpl_tk_widgets(canvas, toolbar, _cids_path, ax3d=ax)
        try:
            ax.cla()
        except Exception:
            pass
        _close_mpl_figure(fig)
        try:
            _orig_destroy_path()
        except Exception:
            pass
        gc.collect(0)
    _orig_destroy_path = win.destroy
    win.protocol("WM_DELETE_WINDOW", on_close_path)
    win.destroy = on_close_path
    return win
def show_simulation(root, points, on_complete=None):
    from .dh_thuan import fk_all
    from .plot_data import _close_mpl_figure, _teardown_mpl_tk_widgets
    t, q, tcp_all = _normalize_trajectory_points_for_3d(points, min_points=3)
    win = tk.Toplevel(root)
    win.title("MÔ PHỎNG / OFFLINE · Khung dây Robot 3D theo quỹ đạo kế hoạch")
    win.geometry("1040x760+20+20")
    top_ctrl = ttk.Frame(win, padding=(6, 2))
    top_ctrl.pack(fill="x")
    fig = Figure(figsize=(9, 6), dpi=100)
    ax = fig.add_subplot(111, projection="3d")
    ax.set(xlim=(-1100, 1100), ylim=(-1100, 1100), zlim=(-500, 1500),
           xlabel="X (mm)", ylabel="Y (mm)", zlabel="Z (mm)")
    ax.set_autoscale_on(False)
    ax.set_box_aspect((2200, 2200, 2000))
    sample_indexes = np.unique(np.linspace(0, len(t) - 1, min(500, len(t))).astype(int))
    tcp_path = tcp_all[sample_indexes]
    ax.plot(tcp_path[:, 0], tcp_path[:, 1], tcp_path[:, 2],
            color="#9ca3af", linewidth=1, linestyle="--", label="Quỹ đạo TCP dự kiến")
    robot_line, = ax.plot([], [], [], "o-", color="#2563eb", linewidth=3, label="Robot mô phỏng")
    trail_line, = ax.plot([], [], [], ".-", color="#ea580c", linewidth=2, markersize=3, label="Đường TCP đã mô phỏng")
    tcp_marker, = ax.plot([], [], [], "o", color="#dc2626", markersize=6)
    ax.legend(loc="upper left", fontsize=9)
    canvas = FigureCanvasTkAgg(fig, master=win)
    canvas.get_tk_widget().pack(fill="both", expand=True)
    _cids_sim = []
    def _reset_sim_view():
        ax.set(xlim=(-1100, 1100), ylim=(-1100, 1100), zlim=(-500, 1500))
        ax.view_init(elev=25, azim=-60)
        fast_cache.mark_dirty()
        canvas.draw_idle()
    try:
        ax.mouse_init()
    except Exception:
        pass
    attach_unified_view_controls(
        win, fig, ax, canvas, is_3d=True, reset_cb=_reset_sim_view, parent_frame=top_ctrl, cids_out=_cids_sim
    )
    win.reset_view = _reset_sim_view
    win.ax = ax
    win.fig = fig
    win.canvas = canvas
    status = ttk.Label(
        win, text="MÔ PHỎNG NGOẠI TUYẾN · không kết nối và không gửi lệnh tới STM32",
        foreground="#9a3412",
    )
    status.pack(fill="x", padx=8, pady=4)
    slider_value = tk.DoubleVar(value=0)
    slider = ttk.Scale(win, from_=0, to=len(t) - 1, variable=slider_value)
    slider.pack(fill="x", padx=8)
    state = {"playing": False, "started": 0.0, "offset": 0.0}
    _tick_id = None
    _closing = False
    import time
    fast_cache = FastBlitAxisCache(ax, canvas, [robot_line, trail_line, tcp_marker])
    scrubber = FastCursorScrubber(tcp_marker, trail_line, sample_indexes, tcp_path)
    def draw(*_):
        if _closing:
            return
        index = min(len(t) - 1, max(0, round(slider_value.get())))
        frames = fk_all(np.radians(q[index]))[:, :3, 3]
        robot_line.set_data_3d(frames[:, 0], frames[:, 1], frames[:, 2])
        scrubber.scrub_to(index, frames[-1])
        status.configure(
            text=f"MÔ PHỎNG NGOẠI TUYẾN · t={t[index]:.2f}/{t[-1]:.2f} s · chưa gửi lệnh tới STM32"
        )
        if not fast_cache.render_frame():
            canvas.draw_idle()
    slider.configure(command=draw)
    def tick():
        nonlocal _tick_id
        _tick_id = None
        if _closing or not state["playing"]:
            return
        try:
            if not win.winfo_exists():
                return
        except Exception:
            return
        elapsed = state["offset"] + time.monotonic() - state["started"]
        if elapsed >= t[-1]:
            slider_value.set(len(t) - 1)
            draw()
            state["playing"] = False
            button.configure(text="Phát lại mô phỏng")
            if on_complete is not None:
                on_complete()
            return
        slider_value.set(int(np.searchsorted(t, elapsed, side="right") - 1))
        draw()
        if not _closing and state["playing"]:
            try:
                if win.winfo_exists():
                    _tick_id = win.after(16, tick)
            except Exception:
                _tick_id = None
    def toggle_play():
        nonlocal _tick_id
        if state["playing"]:
            state["offset"] += time.monotonic() - state["started"]
            state["playing"] = False
            if _tick_id is not None:
                try:
                    win.after_cancel(_tick_id)
                except Exception:
                    pass
                _tick_id = None
            button.configure(text="Tiếp tục mô phỏng")
            return
        if _tick_id is not None:
            try:
                win.after_cancel(_tick_id)
            except Exception:
                pass
            _tick_id = None
        index = round(slider_value.get())
        if index >= len(t) - 1:
            slider_value.set(0)
            index = 0
            state["offset"] = 0.0
        else:
            state["offset"] = float(t[index])
        state["started"] = time.monotonic()
        state["playing"] = True
        button.configure(text="Tạm dừng")
        tick()
    button = ttk.Button(win, text="Phát mô phỏng", command=toggle_play)
    button.pack(pady=(4, 8))
    draw()
    def on_close_sim():
        nonlocal _closing, _tick_id
        if _closing:
            return
        _closing = True
        state["playing"] = False
        if _tick_id is not None:
            try:
                win.after_cancel(_tick_id)
            except Exception:
                pass
            _tick_id = None
        try:
            fast_cache.close()
        except Exception:
            pass
        _teardown_mpl_tk_widgets(canvas, None, _cids_sim, ax3d=ax)
        try:
            ax.cla()
        except Exception:
            pass
        _close_mpl_figure(fig)
        try:
            _orig_destroy_sim()
        except Exception:
            pass
        gc.collect(0)
    _orig_destroy_sim = win.destroy
    win.protocol("WM_DELETE_WINDOW", on_close_sim)
    win.destroy = on_close_sim
    return win
def show_3d_robot(root, get_telemetry_cb=None, title="Mô phỏng 3D Cánh tay Robot"):
    from .dh_thuan import fk_all, fk_all_joints_batch
    from .plot_data import (
        _close_mpl_figure,
        _ensure_geom_wire_constants,
        _teardown_mpl_tk_widgets,
        compute_link_proximity_segments_batch,
        compute_trajectory_curvature,
        decimate_peaks,
        get_cached_workspace_wireframe,
    )
    win = tk.Toplevel(root)
    win.title(title)
    win.geometry("1150x740+20+20")
    top_ctrl = ttk.Frame(win, padding=4)
    top_ctrl.pack(fill="x")
    show_calc = tk.BooleanVar(value=True)
    show_stm = tk.BooleanVar(value=True)
    show_enc = tk.BooleanVar(value=True)
    show_tcp = tk.BooleanVar(value=True)
    def _on_toggle_visibility():
        update_view()
    ttk.Checkbutton(top_ctrl, text="[■ Xanh dương] Robot Tính toán", variable=show_calc, command=_on_toggle_visibility).pack(side="left", padx=5)
    ttk.Checkbutton(top_ctrl, text="[■ Xanh lá] Robot Xung STM32", variable=show_stm, command=_on_toggle_visibility).pack(side="left", padx=5)
    ttk.Checkbutton(top_ctrl, text="[■ Cam] Robot Encoder", variable=show_enc, command=_on_toggle_visibility).pack(side="left", padx=5)
    ttk.Checkbutton(top_ctrl, text="Đường quỹ đạo TCP", variable=show_tcp, command=_on_toggle_visibility).pack(side="left", padx=5)
    show_envelope = tk.BooleanVar(value=False)
    ttk.Checkbutton(top_ctrl, text="Vùng bao không gian", variable=show_envelope, command=_on_toggle_visibility).pack(side="left", padx=5)
    show_ghost = tk.BooleanVar(value=False)
    ttk.Checkbutton(top_ctrl, text="Bóng mờ quỹ đạo (Ghost)", variable=show_ghost, command=_on_toggle_visibility).pack(side="left", padx=5)
    show_velocity = tk.BooleanVar(value=False)
    show_vel_gradient = tk.BooleanVar(value=True)
    ttk.Checkbutton(top_ctrl, text="Vector vận tốc TCP", variable=show_velocity, command=_on_toggle_visibility).pack(side="left", padx=5)
    show_ellipsoid = tk.BooleanVar(value=False)
    ttk.Checkbutton(top_ctrl, text="Elip linh hoạt (Manipulability)", variable=show_ellipsoid, command=_on_toggle_visibility).pack(side="left", padx=5)
    show_curvature = tk.BooleanVar(value=False)
    ttk.Checkbutton(top_ctrl, text="Độ cong quỹ đạo (Curvature Heatmap)", variable=show_curvature, command=_on_toggle_visibility).pack(side="left", padx=5)
    show_error_hud = tk.BooleanVar(value=True)
    ttk.Checkbutton(top_ctrl, text="Bảng sai lệch Euclid (HUD)", variable=show_error_hud, command=_on_toggle_visibility).pack(side="left", padx=5)
    _ellip_t_arr = np.linspace(0.0, 2.0 * 3.141592653589793, 36)
    _ellip_cos_t = np.cos(_ellip_t_arr)
    _ellip_sin_t = np.sin(_ellip_t_arr)
    _ellip_nan_pt = np.full((1, 3), np.nan)
    view_ctrl = ttk.LabelFrame(top_ctrl, text="Góc nhìn MATLAB", padding=2)
    view_ctrl.pack(side="left", padx=6)
    def set_preset_view(elev, azim):
        ax.view_init(elev=elev, azim=azim)
        canvas.draw_idle()
    def reset_view():
        ax.set(xlim=(-1100, 1100), ylim=(-1100, 1100), zlim=(-500, 1500))
        ax.set_autoscale_on(False)
        set_preset_view(25, -60)
    ttk.Button(view_ctrl, text="3D ISO", width=7, command=lambda: set_preset_view(25, -60)).pack(side="left", padx=2)
    ttk.Button(view_ctrl, text="Top (XY)", width=8, command=lambda: set_preset_view(90, -90)).pack(side="left", padx=2)
    ttk.Button(view_ctrl, text="Front (XZ)", width=9, command=lambda: set_preset_view(0, -90)).pack(side="left", padx=2)
    ttk.Button(view_ctrl, text="Side (YZ)", width=8, command=lambda: set_preset_view(0, 0)).pack(side="left", padx=2)
    ttk.Button(view_ctrl, text="Reset View", width=10, command=reset_view).pack(side="left", padx=2)
    def on_clear_trails():
        for tag in ("calc", "stm", "enc"):
            _saved_trails[tag].clear()
            _trail_timestamps[tag].clear()
        trail_calc.set_data_3d([], [], [])
        trail_stm.set_data_3d([], [], [])
        trail_enc.set_data_3d([], [], [])
        ghost_calc.set_data_3d([], [], [])
        ghost_stm.set_data_3d([], [], [])
        ghost_enc.set_data_3d([], [], [])
        vel_calc.set_data_3d([], [], [])
        vel_stm.set_data_3d([], [], [])
        vel_enc.set_data_3d([], [], [])
        ellipsoid_artist.set_data_3d([], [], [])
        curvature_collection.set_segments([])
        curvature_collection.set_visible(False)
        if not show_error_hud.get():
            hud_artist.set_text("")
        nonlocal _last_hud_key_win
        _last_hud_key_win = None
        canvas.draw_idle()
    ttk.Button(top_ctrl, text="Xóa vết TCP", command=on_clear_trails).pack(side="left", padx=5)
    try:
        win.bind("<Key-1>", lambda e: set_preset_view(25, -60))
        win.bind("<Key-2>", lambda e: set_preset_view(90, -90))
        win.bind("<Key-3>", lambda e: set_preset_view(0, -90))
        win.bind("<Key-4>", lambda e: set_preset_view(0, 0))
        win.bind("<c>", lambda e: on_clear_trails())
        win.bind("<C>", lambda e: on_clear_trails())
        win.bind("<r>", lambda e: reset_view())
        win.bind("<R>", lambda e: reset_view())
    except Exception:
        pass
    main_frame = ttk.Frame(win)
    main_frame.pack(fill="both", expand=True)
    fig = Figure(figsize=(8.5, 6), dpi=100)
    ax = fig.add_subplot(111, projection="3d")
    ax.set_title("Mô hình 3D Cánh tay Robot & Quỹ đạo TCP", fontsize=11, fontweight="bold")
    ax.set(xlim=(-1100, 1100), ylim=(-1100, 1100), zlim=(-500, 1500),
           xlabel="X (mm)", ylabel="Y (mm)", zlabel="Z (mm)")
    ax.set_autoscale_on(False)
    ax.set_box_aspect((2200, 2200, 2000))
    ax.view_init(elev=25, azim=-60)
    ax.grid(True, linestyle=":", alpha=0.6)
    robot_calc, = ax.plot([], [], [], "o-", lw=3.0, color="#2563eb", label="Robot Tính toán")
    robot_stm, = ax.plot([], [], [], "o-", lw=2.5, color="#16a34a", label="Robot STM32")
    robot_enc, = ax.plot([], [], [], "o-", lw=2.0, color="#ea580c", label="Robot Encoder")
    trail_calc, = ax.plot([], [], [], ":", lw=1.5, color="#3b82f6", label="TCP Tính toán")
    trail_stm, = ax.plot([], [], [], ".-", lw=1.5, markersize=3, color="#22c55e", label="TCP STM32")
    trail_enc, = ax.plot([], [], [], ".-", lw=1.5, markersize=3, color="#f97316", label="TCP Encoder")
    ghost_calc, = ax.plot([], [], [], "-", lw=3.5, color="#3b82f6", alpha=0.35, label="Ghost Tính toán")
    ghost_stm, = ax.plot([], [], [], "-", lw=3.5, color="#22c55e", alpha=0.35, label="Ghost STM32")
    ghost_enc, = ax.plot([], [], [], "-", lw=3.5, color="#f97316", alpha=0.35, label="Ghost Encoder")
    ghost_calc.set_visible(False)
    ghost_stm.set_visible(False)
    ghost_enc.set_visible(False)
    vel_calc, = ax.plot([], [], [], "-", lw=2.5, color="#ec4899", label="Vận tốc TCP Tính toán")
    vel_stm, = ax.plot([], [], [], "-", lw=2.0, color="#10b981", label="Vận tốc TCP STM32")
    vel_enc, = ax.plot([], [], [], "-", lw=2.0, color="#f59e0b", label="Vận tốc TCP Encoder")
    vel_calc.set_visible(False)
    vel_stm.set_visible(False)
    vel_enc.set_visible(False)
    ellipsoid_artist, = ax.plot([], [], [], ":", color="#a855f7", lw=1.2, alpha=0.7, label="Elip Linh Hoạt")
    ellipsoid_artist.set_visible(False)
    from mpl_toolkits.mplot3d.art3d import Line3DCollection
    import matplotlib.colors as mcolors
    curv_cmap = mcolors.LinearSegmentedColormap.from_list("curv_rgb", ["#22c55e", "#eab308", "#ef4444"])
    vel_cmap = mcolors.LinearSegmentedColormap.from_list("vel_grad", ["#06b6d4", "#eab308", "#e11d48"])
    curvature_collection = Line3DCollection([], cmap=curv_cmap, lw=2.5, alpha=0.9)
    try:
        ax.add_collection3d(curvature_collection, autolim=False)
    except TypeError:
        ax.add_collection3d(curvature_collection)
    curvature_collection.set_visible(False)
    envelope_artist, = ax.plot([], [], [], ":", lw=1.2, color="#64748b", alpha=0.7, label="Vùng bao không gian")
    hud_artist = ax.text2D(
        0.98, 0.96, "",
        transform=ax.transAxes,
        horizontalalignment="right",
        verticalalignment="top",
        fontsize=8,
        family="monospace",
        bbox=dict(boxstyle="round,pad=0.5", facecolor="#0f172a", edgecolor="#475569", alpha=0.85),
        color="#f8fafc",
        zorder=100
    )
    ax.legend(loc="upper left", fontsize=8)
    table_frame = ttk.LabelFrame(main_frame, text="Bảng góc khớp trực tiếp (°)", padding=6)
    table_frame.pack(side="right", fill="y", padx=6, pady=4)
    for col, h in enumerate(("Khớp", "Tính toán", "STM32", "Encoder")):
        ttk.Label(table_frame, text=h, font=("Segoe UI", 9, "bold")).grid(row=0, column=col, padx=4, pady=3)
    joint_labels = []
    for axis in range(6):
        ttk.Label(table_frame, text=f"θ{axis+1}").grid(row=axis+1, column=0, padx=4, pady=2)
        l_calc = ttk.Label(table_frame, text="0.000°", foreground="#2563eb")
        l_calc.grid(row=axis+1, column=1, padx=4, pady=2)
        l_stm = ttk.Label(table_frame, text="0.000°", foreground="#16a34a")
        l_stm.grid(row=axis+1, column=2, padx=4, pady=2)
        l_enc = ttk.Label(table_frame, text="0.000°", foreground="#ea580c")
        l_enc.grid(row=axis+1, column=3, padx=4, pady=2)
        joint_labels.append((l_calc, l_stm, l_enc))
    canvas = FigureCanvasTkAgg(fig, master=main_frame)
    canvas.get_tk_widget().pack(side="left", fill="both", expand=True)
    toolbar = NavigationToolbar2Tk(canvas, win)
    toolbar.update()
    _cb_cids = []
    def _on_scroll_3d_win(event):
        step = getattr(event, "step", 0) or (1 if getattr(event, "button", "") == "up" else -1)
        scale = 0.88 if step > 0 else (1.0 / 0.88)
        for getter, setter in ((ax.get_xlim3d, ax.set_xlim3d),
                               (ax.get_ylim3d, ax.set_ylim3d),
                               (ax.get_zlim3d, ax.set_zlim3d)):
            lo, hi = getter()
            mid = 0.5 * (lo + hi)
            half = max(10.0, 0.5 * (hi - lo) * scale)
            setter(mid - half, mid + half)
        canvas.draw_idle()
    try:
        ax.mouse_init()
        _cb_cids.append(canvas.mpl_connect("scroll_event", _on_scroll_3d_win))
    except Exception:
        pass
    nav_ctrl = ttk.Frame(win, padding=(6, 2))
    nav_ctrl.pack(fill="x", before=main_frame)
    attach_unified_view_controls(
        win, fig, ax, canvas, is_3d=True, reset_cb=reset_view, parent_frame=nav_ctrl
    )
    status = ttk.Label(win, text="Đồ họa 3D Robot 6-DOF · 3 Mô hình: Tính toán / Xung STM32 / Encoder")
    status.pack(side="bottom", anchor="w", padx=6, pady=2)
    _last_angles = {"calc": None, "stm": None, "enc": None}
    _saved_trails = {"calc": [], "stm": [], "enc": []}
    _trail_timestamps = {"calc": [], "stm": [], "enc": []}
    _last_label_texts = [["0.000°", "0.000°", "0.000°"] for _ in range(6)]
    _last_hud_key_win = None
    _closing = False
    def _extract_tag_timestamps(trail_times_arg, tag, idx_tag, n_new):
        if trail_times_arg is None or n_new <= 0:
            return None
        t_src = None
        if isinstance(trail_times_arg, dict):
            t_src = trail_times_arg.get(tag)
            if t_src is None and tag == "calc":
                t_src = trail_times_arg.get("cmd")
        elif isinstance(trail_times_arg, (tuple, list)):
            if len(trail_times_arg) == 3 and all(
                item is None or hasattr(item, "__len__") or isinstance(item, np.ndarray)
                for item in trail_times_arg
            ) and not all(isinstance(item, (int, float, np.number)) for item in trail_times_arg):
                t_src = trail_times_arg[idx_tag]
            else:
                t_src = trail_times_arg
        elif hasattr(trail_times_arg, "__len__"):
            t_src = trail_times_arg
        if t_src is None:
            return None
        try:
            t_arr = np.asarray(t_src, dtype=np.float64).ravel()
        except Exception:
            return None
        if len(t_arr) >= n_new:
            return t_arr[-n_new:].tolist()
        return None
    def update_view(q_calc=None, q_stm=None, q_enc=None, trails=None, trail_times=None):
        if _closing:
            return
        try:
            if not win.winfo_exists():
                return
        except Exception:
            return
        saved_cam = (ax.elev, ax.azim, ax.get_xlim3d(), ax.get_ylim3d(), ax.get_zlim3d())
        if q_calc is not None: _last_angles["calc"] = q_calc
        if q_stm is not None: _last_angles["stm"] = q_stm
        if q_enc is not None: _last_angles["enc"] = q_enc
        eff_calc = _last_angles["calc"]
        eff_stm = _last_angles["stm"]
        eff_enc = _last_angles["enc"]
        for axis in range(6):
            raw_c = float(eff_calc[axis]) if eff_calc is not None and len(eff_calc) > axis else 0.0
            raw_s = float(eff_stm[axis]) if eff_stm is not None and len(eff_stm) > axis else 0.0
            raw_e = float(eff_enc[axis]) if eff_enc is not None and len(eff_enc) > axis else 0.0
            c_val = raw_c if raw_c == raw_c and abs(raw_c) != float("inf") else 0.0
            s_val = raw_s if raw_s == raw_s and abs(raw_s) != float("inf") else 0.0
            e_val = raw_e if raw_e == raw_e and abs(raw_e) != float("inf") else 0.0
            tc, ts, te = f"{c_val:+.3f}°", f"{s_val:+.3f}°", f"{e_val:+.3f}°"
            prev_row = _last_label_texts[axis]
            if prev_row[0] != tc:
                prev_row[0] = tc
                joint_labels[axis][0].config(text=tc)
            if prev_row[1] != ts:
                prev_row[1] = ts
                joint_labels[axis][1].config(text=ts)
            if prev_row[2] != te:
                prev_row[2] = te
                joint_labels[axis][2].config(text=te)
        active_models = []
        for tag, flag_var, eff_q, artist in (
            ("calc", show_calc, eff_calc, robot_calc),
            ("stm", show_stm, eff_stm, robot_stm),
            ("enc", show_enc, eff_enc, robot_enc),
        ):
            is_vis = bool(flag_var.get())
            artist.set_visible(is_vis)
            if is_vis and eff_q is not None and len(eff_q) >= 6:
                active_models.append((tag, np.asarray(eff_q[:6], dtype=np.float64), artist))
            else:
                artist.set_data_3d([], [], [])
        if len(active_models) > 1:
            q_batch_rad = np.radians(np.stack([m[1] for m in active_models], axis=0))
            pts_batch = fk_all_joints_batch(q_batch_rad)
            for idx, (tag, q_vec, artist) in enumerate(active_models):
                xyz = pts_batch[idx]
                artist.set_data_3d(xyz[:, 0], xyz[:, 1], xyz[:, 2])
                _cached_tcp_views[tag] = (tuple(q_vec.tolist()), xyz[-1])
        elif len(active_models) == 1:
            tag, q_vec, artist = active_models[0]
            xyz = fk_all(np.radians(q_vec))[:, :3, 3]
            artist.set_data_3d(xyz[:, 0], xyz[:, 1], xyz[:, 2])
            _cached_tcp_views[tag] = (tuple(q_vec.tolist()), xyz[-1])
        if trails is not None:
            now_mono = time.monotonic()
            c_tr, s_tr, e_tr = trails
            dt_default = 0.04
            batch_lens = [len(src) for src in (c_tr, s_tr, e_tr) if src is not None and len(src) > 0]
            max_batch_n = max(batch_lens) if batch_lens else 0
            t_origin = now_mono - max(0, max_batch_n - 1) * dt_default
            for idx_tag, (tag, src_tr) in enumerate((("calc", c_tr), ("stm", s_tr), ("enc", e_tr))):
                new_list = list(src_tr) if (src_tr is not None and len(src_tr)) else []
                prev_ts = _trail_timestamps[tag]
                n_new = len(new_list)
                n_old = len(prev_ts)
                ts_override = _extract_tag_timestamps(trail_times, tag, idx_tag, n_new)
                if n_new == 0:
                    prev_ts.clear()
                elif ts_override is not None:
                    _trail_timestamps[tag] = ts_override
                elif n_new == n_old + 1 and n_old > 0:
                    prev_ts.append(now_mono)
                elif n_new != n_old:
                    _trail_timestamps[tag] = [t_origin + idx * dt_default for idx in range(n_new)]
                elif n_new >= 2 and len(_saved_trails[tag]) == n_new:
                    p_last_old = _saved_trails[tag][-1]
                    p_last_new = new_list[-1]
                    if (float(p_last_new[0]) != float(p_last_old[0]) or float(p_last_new[1]) != float(p_last_old[1]) or float(p_last_new[2]) != float(p_last_old[2])):
                        prev_ts[:-1] = prev_ts[1:]
                        prev_ts[-1] = now_mono
                _saved_trails[tag] = new_list
        tcp_vis = bool(show_tcp.get())
        if tcp_vis:
            for tag, flag_var, t_art in (
                ("calc", show_calc, trail_calc),
                ("stm", show_stm, trail_stm),
                ("enc", show_enc, trail_enc),
            ):
                tr_pts = _saved_trails.get(tag, [])
                m_vis = bool(flag_var.get())
                t_art.set_visible(m_vis)
                if m_vis and len(tr_pts):
                    p = tr_pts if (isinstance(tr_pts, np.ndarray) and tr_pts.dtype == np.float64) else np.asarray(tr_pts, dtype=np.float64)
                    if p.size > 0 and not (float(np.sum(p)) * 0.0 == 0.0):
                        p = p[np.all(np.isfinite(p), axis=1)]
                    if len(p) > 300:
                        t_dummy = np.arange(len(p), dtype=np.float64)
                        _, p = decimate_peaks(t_dummy, p, max_points=300)
                    t_art.set_data_3d(p[:, 0], p[:, 1], p[:, 2])
                else:
                    t_art.set_data_3d([], [], [])
        else:
            for t_art in (trail_calc, trail_stm, trail_enc):
                t_art.set_visible(False)
                t_art.set_data_3d([], [], [])
        if show_envelope.get():
            c_tr = _saved_trails.get("calc", [])
            if len(c_tr) > 0:
                pts = np.asarray(c_tr, dtype=float)
                min_xyz = np.min(pts, axis=0) - 15.0
                max_xyz = np.max(pts, axis=0) + 15.0
                x0, x1 = min_xyz[0], max_xyz[0]
                y0, y1 = min_xyz[1], max_xyz[1]
                z0, z1 = min_xyz[2], max_xyz[2]
            else:
                x0, x1, y0, y1, z0, z1 = -700.0, 700.0, -700.0, 700.0, -200.0, 1000.0
            wire = get_cached_workspace_wireframe(bounds=(x0, x1, y0, y1, z0, z1), include_cylinder=False)
            envelope_artist.set_data_3d(wire[:, 0], wire[:, 1], wire[:, 2])
        else:
            envelope_artist.set_data_3d([], [], [])
        if show_ghost.get():
            for tag, art, show_flag in (("calc", ghost_calc, show_calc), ("stm", ghost_stm, show_stm), ("enc", ghost_enc, show_enc)):
                tr = _saved_trails.get(tag, [])
                if show_flag.get() and len(tr) > 0:
                    art.set_visible(True)
                    p = tr if (isinstance(tr, np.ndarray) and tr.dtype == np.float64) else np.asarray(tr, dtype=np.float64)
                    if len(p) > 300:
                        t_dummy = np.arange(len(p), dtype=np.float64)
                        _, p = decimate_peaks(t_dummy, p, max_points=300)
                    art.set_data_3d(p[:, 0], p[:, 1], p[:, 2])
                else:
                    art.set_visible(False)
                    art.set_data_3d([], [], [])
        else:
            ghost_calc.set_visible(False)
            ghost_stm.set_visible(False)
            ghost_enc.set_visible(False)
            ghost_calc.set_data_3d([], [], [])
            ghost_stm.set_data_3d([], [], [])
            ghost_enc.set_data_3d([], [], [])
        if show_velocity.get():
            for tag, art, show_flag in (("calc", vel_calc, show_calc), ("stm", vel_stm, show_stm), ("enc", vel_enc, show_enc)):
                tr = _saved_trails.get(tag, [])
                if show_flag.get() and len(tr) >= 2:
                    art.set_visible(True)
                    p0 = tr[-1]
                    p_prev = tr[-2]
                    ts_list = _trail_timestamps.get(tag, [])
                    dt_raw = (float(ts_list[-1]) - float(ts_list[-2])) if len(ts_list) >= 2 else 0.04
                    if dt_raw <= 1e-6:
                        vx, vy, vz, speed = 0.0, 0.0, 0.0, 0.0
                    else:
                        inv_dt = 1.0 / dt_raw
                        vx = (float(p0[0]) - float(p_prev[0])) * inv_dt
                        vy = (float(p0[1]) - float(p_prev[1])) * inv_dt
                        vz = (float(p0[2]) - float(p_prev[2])) * inv_dt
                        speed = (vx * vx + vy * vy + vz * vz) ** 0.5
                    scale_v = float(getattr(win, "tcp_velocity_scale", 1.0))
                    p0x, p0y, p0z = float(p0[0]), float(p0[1]), float(p0[2])
                    art.set_data_3d([p0x, p0x + vx * scale_v], [p0y, p0y + vy * scale_v], [p0z, p0z + vz * scale_v])
                    if show_vel_gradient.get():
                        norm_speed = min(max(speed / 300.0, 0.0), 1.0)
                        art.set_color(vel_cmap(norm_speed))
                else:
                    art.set_visible(False)
                    art.set_data_3d([], [], [])
        else:
            vel_calc.set_visible(False)
            vel_stm.set_visible(False)
            vel_enc.set_visible(False)
            vel_calc.set_data_3d([], [], [])
            vel_stm.set_data_3d([], [], [])
            vel_enc.set_data_3d([], [], [])
        if show_ellipsoid.get():
            try:
                from .trajectory_legacy import tinh_jacobian
                qc = _last_angles.get("calc")
                if qc is not None and len(qc) >= 6:
                    q_arr = np.asarray(qc, dtype=float)
                    J = tinh_jacobian(np.radians(q_arr))
                    Jv = J[:3, :]
                    U, S, _ = np.linalg.svd(Jv)
                    p_tcp = fk_all(np.radians(q_arr))[-1, :3, 3]
                    from .plot_data import _ensure_geom_wire_constants
                    wire = (_ensure_geom_wire_constants() @ (U * (0.1 * S)).T) + p_tcp
                    ellipsoid_artist.set_visible(True)
                    ellipsoid_artist.set_data_3d(wire[:, 0], wire[:, 1], wire[:, 2])
                else:
                    ellipsoid_artist.set_visible(False)
                    ellipsoid_artist.set_data_3d([], [], [])
            except Exception:
                ellipsoid_artist.set_visible(False)
                ellipsoid_artist.set_data_3d([], [], [])
        else:
            ellipsoid_artist.set_visible(False)
            ellipsoid_artist.set_data_3d([], [], [])
        if show_curvature.get():
            tr = _saved_trails.get("calc", [])
            if len(tr) >= 3:
                pts = np.asarray(tr, dtype=float)
                if len(pts) > 300:
                    t_dummy = np.arange(len(pts))
                    _, pts = decimate_peaks(t_dummy, pts, max_points=300)
                kappa = compute_trajectory_curvature(pts)
                segments = np.stack([pts[:-1], pts[1:]], axis=1)
                vmax = max(0.005, float(np.percentile(kappa, 95)) if len(kappa) > 0 else 0.01)
                colors = curv_cmap(np.clip(kappa / vmax, 0.0, 1.0))
                curvature_collection.set_segments(segments)
                curvature_collection.set_color(colors)
                curvature_collection.set_visible(True)
            else:
                curvature_collection.set_segments([])
                curvature_collection.set_visible(False)
        else:
            curvature_collection.set_segments([])
            curvature_collection.set_visible(False)
        if show_error_hud.get():
            try:
                tcps = get_tcp_positions()
                p_c = tcps["calc"]
                p_s = tcps["stm"]
                p_e = tcps["enc"]
                dx_cs, dy_cs, dz_cs = float(p_c[0]) - float(p_s[0]), float(p_c[1]) - float(p_s[1]), float(p_c[2]) - float(p_s[2])
                dx_ce, dy_ce, dz_ce = float(p_c[0]) - float(p_e[0]), float(p_c[1]) - float(p_e[1]), float(p_c[2]) - float(p_e[2])
                dx_se, dy_se, dz_se = float(p_s[0]) - float(p_e[0]), float(p_s[1]) - float(p_e[1]), float(p_s[2]) - float(p_e[2])
                d_cs = (dx_cs * dx_cs + dy_cs * dy_cs + dz_cs * dz_cs) ** 0.5
                d_ce = (dx_ce * dx_ce + dy_ce * dy_ce + dz_ce * dz_ce) ** 0.5
                d_se = (dx_se * dx_se + dy_se * dy_se + dz_se * dz_se) ** 0.5
                nonlocal _last_hud_key_win
                hud_key = (int(d_cs * 1000.0), int(d_ce * 1000.0), int(d_se * 1000.0))
                if hud_key != _last_hud_key_win:
                    _last_hud_key_win = hud_key
                    hud_artist.set_text(
                        "ĐỘ LỆCH EUCLID TCP (mm)\n"
                        f"Lý thuyết - STM32:   {d_cs:6.3f}\n"
                        f"Lý thuyết - Encoder: {d_ce:6.3f}\n"
                        f"STM32 - Encoder:     {d_se:6.3f}"
                    )
                hud_artist.set_visible(True)
            except Exception:
                _last_hud_key_win = None
                hud_artist.set_text("")
                hud_artist.set_visible(False)
        else:
            if _last_hud_key_win is not None:
                _last_hud_key_win = None
                hud_artist.set_text("")
                hud_artist.set_visible(False)
        if ax.elev != saved_cam[0] or ax.azim != saved_cam[1]:
            ax.view_init(elev=saved_cam[0], azim=saved_cam[1])
        if ax.get_xlim3d() != saved_cam[2]:
            ax.set_xlim3d(saved_cam[2])
        if ax.get_ylim3d() != saved_cam[3]:
            ax.set_ylim3d(saved_cam[3])
        if ax.get_zlim3d() != saved_cam[4]:
            ax.set_zlim3d(saved_cam[4])
        canvas.draw_idle()
    _poll_id = None
    _last_telemetry_sig = None
    def poll():
        nonlocal _poll_id, _last_telemetry_sig
        _poll_id = None
        if _closing:
            return
        try:
            if not win.winfo_exists():
                return
        except Exception:
            return
        if get_telemetry_cb is not None:
            try:
                data = get_telemetry_cb()
                if data is not None:
                    def _q_sig(q_item):
                        if q_item is None or not hasattr(q_item, "__len__"):
                            return None
                        return tuple(round(float(v), 4) for v in q_item[:6])
                    def _tr_sig(tr_group):
                        if tr_group is None or not hasattr(tr_group, "__len__"):
                            return None
                        out_s = []
                        for tr_item in tr_group[:3]:
                            if tr_item is None or not hasattr(tr_item, "__len__") or len(tr_item) == 0:
                                out_s.append((0, None))
                            else:
                                last_pt = tr_item[-1]
                                out_s.append((len(tr_item), tuple(round(float(c), 3) for c in last_pt[:3])))
                        return tuple(out_s)
                    d_len = len(data) if hasattr(data, "__len__") else 0
                    sig = (
                        d_len,
                        _q_sig(data[0]) if d_len > 0 else None,
                        _q_sig(data[1]) if d_len > 1 else None,
                        _q_sig(data[2]) if d_len > 2 else None,
                        _tr_sig(data[3]) if d_len > 3 else None,
                        (
                            bool(show_envelope.get()),
                            bool(show_ghost.get()),
                            bool(show_velocity.get()),
                            bool(show_ellipsoid.get()),
                            bool(show_curvature.get()),
                            bool(show_error_hud.get()),
                        ),
                    )
                    if sig != _last_telemetry_sig:
                        _last_telemetry_sig = sig
                        update_view(*data)
            except Exception:
                pass
        if not _closing:
            try:
                if win.winfo_exists():
                    _poll_id = win.after(40, poll)
            except Exception:
                _poll_id = None
    _cached_tcp_views = {}
    def on_close_robot():
        nonlocal _closing, _poll_id
        if _closing:
            return
        _closing = True
        if _poll_id is not None:
            try:
                win.after_cancel(_poll_id)
            except Exception:
                pass
            _poll_id = None
        _cached_tcp_views.clear()
        _saved_trails.clear()
        _last_angles.clear()
        try:
            curvature_collection.set_segments([])
            for _art in (robot_calc, robot_stm, robot_enc, trail_calc, trail_stm, trail_enc, ghost_calc, ghost_stm, ghost_enc, vel_calc, vel_stm, vel_enc, ellipsoid_artist):
                _art.set_data_3d([], [], [])
        except Exception:
            pass
        _teardown_mpl_tk_widgets(canvas, toolbar, _cb_cids, ax3d=ax)
        try:
            ax.cla()
        except Exception:
            pass
        _close_mpl_figure(fig)
        try:
            _orig_destroy_robot()
        except Exception:
            pass
        gc.collect(0)
    _orig_destroy_robot = win.destroy
    win.protocol("WM_DELETE_WINDOW", on_close_robot)
    win.destroy = on_close_robot
    if get_telemetry_cb is not None:
        poll()
    else:
        canvas.draw_idle()
    def get_tcp_positions():
        res = {}
        for tag in ("calc", "stm", "enc"):
            q_val = _last_angles.get(tag)
            if q_val is not None:
                q_key = tuple(q_val)
                cached = _cached_tcp_views.get(tag)
                if cached is not None and cached[0] == q_key:
                    tcp = cached[1]
                else:
                    tcp = fk_all(np.radians(q_val))[-1, :3, 3]
                    _cached_tcp_views[tag] = (q_key, tcp)
                res[tag] = tuple(np.round(tcp, 4).tolist())
            else:
                res[tag] = (0.0, 0.0, 0.0)
        return res
    def export_tcp_trail_csv(robot_type, filepath):
        pts = np.asarray(_saved_trails.get(robot_type, []), dtype=float)
        if len(pts) < 1:
            return False
        import csv
        try:
            with open(filepath, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(["x_mm", "y_mm", "z_mm"])
                writer.writerows(pts[:, :3])
            return True
        except (OSError, ValueError):
            return False
    def get_workspace_envelope(robot_type="calc"):
        pts = np.asarray(_saved_trails.get(robot_type, []), dtype=float)
        if len(pts) == 0:
            return None
        if pts.ndim == 2:
            pts = pts[np.isfinite(pts).all(axis=1)]
            if len(pts) == 0:
                return None
        min_xyz = np.min(pts, axis=0)
        max_xyz = np.max(pts, axis=0)
        return (float(min_xyz[0]), float(max_xyz[0]),
                float(min_xyz[1]), float(max_xyz[1]),
                float(min_xyz[2]), float(max_xyz[2]))
    def export_all_models_csv(filepath):
        max_len = max(len(_saved_trails["calc"]), len(_saved_trails["stm"]), len(_saved_trails["enc"]))
        if max_len == 0:
            return False
        import csv
        try:
            with open(filepath, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(["step", "x_calc", "y_calc", "z_calc", "x_stm", "y_stm", "z_stm", "x_enc", "y_enc", "z_enc"])
                for idx in range(max_len):
                    row = [idx]
                    for tag in ("calc", "stm", "enc"):
                        tr = _saved_trails[tag]
                        if idx < len(tr):
                            row.extend(tr[idx][:3])
                        else:
                            row.extend([np.nan, np.nan, np.nan])
                    writer.writerow(row)
            return True
        except (OSError, ValueError):
            return False
    def get_ghost_deviation_stats():
        c_tr = np.asarray(_saved_trails.get("calc", []), dtype=float)
        s_tr = np.asarray(_saved_trails.get("stm", []), dtype=float)
        e_tr = np.asarray(_saved_trails.get("enc", []), dtype=float)
        c_ts = np.asarray(_trail_timestamps.get("calc", []), dtype=float).ravel()
        s_ts = np.asarray(_trail_timestamps.get("stm", []), dtype=float).ravel()
        e_ts = np.asarray(_trail_timestamps.get("enc", []), dtype=float).ravel()
        res = {
            "calc_vs_stm": {"points": 0, "current_dev_mm": 0.0, "max_dev_mm": 0.0, "mean_dev_mm": 0.0, "rms_dev_mm": 0.0},
            "calc_vs_enc": {"points": 0, "current_dev_mm": 0.0, "max_dev_mm": 0.0, "mean_dev_mm": 0.0, "rms_dev_mm": 0.0},
            "stm_vs_calc": {"points": 0, "current_dev_mm": 0.0, "max_dev_mm": 0.0, "mean_dev_mm": 0.0, "rms_dev_mm": 0.0},
            "enc_vs_calc": {"points": 0, "current_dev_mm": 0.0, "max_dev_mm": 0.0, "mean_dev_mm": 0.0, "rms_dev_mm": 0.0},
        }
        def _clean_time_series(pts_arr, t_arr):
            if len(pts_arr) < 2 or len(t_arr) != len(pts_arr):
                return None, None
            fin_mask = np.isfinite(t_arr) & np.all(np.isfinite(pts_arr), axis=1)
            if int(np.sum(fin_mask)) < 2:
                return None, None
            t_f = t_arr[fin_mask]
            p_f = pts_arr[fin_mask]
            run_max = np.maximum.accumulate(t_f)
            keep = np.concatenate(([True], t_f[1:] > run_max[:-1] + 1e-9))
            t_c = t_f[keep]
            p_c = p_f[keep]
            if len(t_c) < 2 or float(t_c[-1] - t_c[0]) <= 1e-9:
                return None, None
            return t_c, p_c

        def _calc_pair_stats(ref_pts, ref_t, cmp_pts, cmp_t):
            n_min = min(len(ref_pts), len(cmp_pts))
            if n_min == 0:
                return None
            ref_u, ref_pts_u = _clean_time_series(ref_pts, ref_t)
            cmp_u, cmp_pts_u = _clean_time_series(cmp_pts, cmp_t)
            if ref_u is not None and cmp_u is not None:
                t_lo = max(float(ref_u[0]), float(cmp_u[0]))
                t_hi = min(float(ref_u[-1]), float(cmp_u[-1]))
                if t_hi > t_lo + 1e-9:
                    mask_t = (cmp_u >= t_lo - 1e-12) & (cmp_u <= t_hi + 1e-12)
                    t_eval = cmp_u[mask_t]
                    cmp_sub = cmp_pts_u[mask_t]
                    if len(t_eval) >= 1:
                        ref_interp = np.column_stack([
                            np.interp(t_eval, ref_u, ref_pts_u[:, col])
                            for col in range(min(3, ref_pts_u.shape[1]))
                        ])
                        diffs = np.linalg.norm(ref_interp - cmp_sub[:, :ref_interp.shape[1]], axis=1)
                        return {
                            "points": int(len(diffs)),
                            "current_dev_mm": float(diffs[-1]),
                            "max_dev_mm": float(np.max(diffs)),
                            "mean_dev_mm": float(np.mean(diffs)),
                            "rms_dev_mm": float(np.sqrt(np.mean(diffs ** 2))),
                        }
            return {
                "points": 0,
                "current_dev_mm": 0.0,
                "max_dev_mm": 0.0,
                "mean_dev_mm": 0.0,
                "rms_dev_mm": 0.0,
            }
        st_s = _calc_pair_stats(c_tr, c_ts, s_tr, s_ts)
        if st_s is not None:
            res["calc_vs_stm"] = st_s
            res["stm_vs_calc"] = dict(st_s)
        st_e = _calc_pair_stats(c_tr, c_ts, e_tr, e_ts)
        if st_e is not None:
            res["calc_vs_enc"] = st_e
            res["enc_vs_calc"] = dict(st_e)
        return res
    def get_tcp_velocity_vector(robot_type="calc", dt_s=None):
        tr = _saved_trails.get(robot_type, [])
        if len(tr) < 2:
            return {"vx_mm_s": 0.0, "vy_mm_s": 0.0, "vz_mm_s": 0.0, "speed_mm_s": 0.0, "vector": (0.0, 0.0, 0.0)}
        p0 = np.asarray(tr[-1], dtype=float)
        p_prev = np.asarray(tr[-2], dtype=float)
        if dt_s is None:
            ts_list = _trail_timestamps.get(robot_type, [])
            dt_eff = (float(ts_list[-1]) - float(ts_list[-2])) if len(ts_list) >= 2 else 0.04
        else:
            dt_eff = float(dt_s)
        if dt_eff <= 1e-6:
            return {"vx_mm_s": 0.0, "vy_mm_s": 0.0, "vz_mm_s": 0.0, "speed_mm_s": 0.0, "vector": (0.0, 0.0, 0.0)}
        v = (p0 - p_prev) / dt_eff
        speed = float(np.linalg.norm(v))
        return {
            "vx_mm_s": float(v[0]),
            "vy_mm_s": float(v[1]),
            "vz_mm_s": float(v[2]),
            "speed_mm_s": speed,
            "vector": (float(v[0]), float(v[1]), float(v[2])),
        }
    def get_manipulability_axes(robot_type="calc"):
        from .trajectory_legacy import tinh_jacobian
        qc = _last_angles.get(robot_type)
        if qc is None or len(qc) < 6:
            return {"sigma": (0.0, 0.0, 0.0), "axes_lengths": (0.0, 0.0, 0.0), "yoshikawa_index": 0.0, "condition_number": 1.0}
        q_arr = np.asarray(qc, dtype=float)
        J = tinh_jacobian(np.radians(q_arr))
        Jv = J[:3, :]
        U, S, _ = np.linalg.svd(Jv)
        w = float(np.prod(S))
        cond = float(S[0] / max(1e-9, S[2]))
        return {
            "sigma": (float(S[0]), float(S[1]), float(S[2])),
            "axes_lengths": (float(S[0]), float(S[1]), float(S[2])),
            "yoshikawa_index": w,
            "condition_number": cond,
        }
    def get_curvature_values(robot_type="calc"):
        tr = _saved_trails.get(robot_type, [])
        if len(tr) < 3:
            return {"points_count": len(tr), "max_curvature": 0.0, "mean_curvature": 0.0, "curvature_array": []}
        pts = np.asarray(tr, dtype=float)
        kappa = compute_trajectory_curvature(pts)
        return {
            "points_count": len(pts),
            "max_curvature": float(np.max(kappa)) if len(kappa) > 0 else 0.0,
            "mean_curvature": float(np.mean(kappa)) if len(kappa) > 0 else 0.0,
            "curvature_array": kappa.tolist(),
        }
    def get_joint_angle_columns():
        def _finite_6(seq):
            res = []
            for i in range(6):
                v = float(seq[i]) if seq is not None and len(seq) > i else 0.0
                res.append(v if v == v and abs(v) != float("inf") else 0.0)
            return tuple(res)
        return {
            "calc": _finite_6(_last_angles.get("calc")),
            "stm": _finite_6(_last_angles.get("stm")),
            "enc": _finite_6(_last_angles.get("enc")),
        }
    def get_joint_angles_table():
        cols = get_joint_angle_columns()
        return [
            {
                "joint": i + 1,
                "label": f"θ{i + 1}",
                "calc_deg": cols["calc"][i],
                "stm_deg": cols["stm"][i],
                "enc_deg": cols["enc"][i],
            }
            for i in range(6)
        ]
    def set_model_visibility(robot_type, visible):
        key = str(robot_type).lower()
        vis = bool(visible)
        if key in ("calc", "ly_thuyet", "theory", "tinh_toan", "1"):
            show_calc.set(vis)
        elif key in ("stm", "xung_stm32", "stm32", "pulse", "2"):
            show_stm.set(vis)
        elif key in ("enc", "encoder", "3"):
            show_enc.set(vis)
        else:
            raise ValueError(f"Loại robot không hợp lệ: {robot_type}")
        update_view()
    def get_model_visible(robot_type):
        key = str(robot_type).lower()
        if key in ("calc", "ly_thuyet", "theory", "tinh_toan", "1"):
            return bool(show_calc.get())
        if key in ("stm", "xung_stm32", "stm32", "pulse", "2"):
            return bool(show_stm.get())
        if key in ("enc", "encoder", "3"):
            return bool(show_enc.get())
        raise ValueError(f"Loại robot không hợp lệ: {robot_type}")
    def get_active_visibility():
        return {
            "calc": bool(show_calc.get()),
            "stm": bool(show_stm.get()),
            "enc": bool(show_enc.get()),
        }
    win.ax = ax
    win.robot_artists = {"calc": robot_calc, "stm": robot_stm, "enc": robot_enc}
    win.trail_artists = {"calc": trail_calc, "stm": trail_stm, "enc": trail_enc}
    win.update_view = update_view
    win.update_pose = update_view
    win.set_poses = update_view
    win.set_model_visibility = set_model_visibility
    win.set_model_visible = set_model_visibility
    win.set_visibility = set_model_visibility
    win.get_model_visible = get_model_visible
    win.get_active_visibility = get_active_visibility
    win.set_preset_view = set_preset_view
    win.reset_view = reset_view
    win.reset_camera_view = reset_view
    win.get_matlab_view = lambda: (ax.elev, ax.azim)
    win.clear_trails = on_clear_trails
    win.get_tcp_positions = get_tcp_positions
    win.get_joint_angle_columns = get_joint_angle_columns
    win.get_joint_angles_table = get_joint_angles_table
    win.joint_labels = joint_labels
    win.export_tcp_trail_csv = export_tcp_trail_csv
    win.get_workspace_envelope = get_workspace_envelope
    win.export_all_models_csv = export_all_models_csv
    win.set_show_envelope = lambda val: (show_envelope.set(bool(val)), update_view())
    win.get_show_envelope = lambda: show_envelope.get()
    win.set_show_ghost = lambda val: (show_ghost.set(bool(val)), update_view())
    win.get_show_ghost = lambda: show_ghost.get()
    win.get_ghost_deviation_stats = get_ghost_deviation_stats
    win.set_show_tcp_velocity = lambda val: (show_velocity.set(bool(val)), update_view())
    win.get_show_tcp_velocity = lambda: show_velocity.get()
    win.get_tcp_velocity_vector = get_tcp_velocity_vector
    win.set_velocity_gradient_mode = lambda val: (show_vel_gradient.set(bool(val)), update_view())
    win.get_velocity_gradient_mode = lambda: show_vel_gradient.get()
    win.set_show_manipulability_ellipsoid = lambda val: (show_ellipsoid.set(bool(val)), update_view())
    win.get_show_manipulability_ellipsoid = lambda: show_ellipsoid.get()
    win.get_manipulability_axes = get_manipulability_axes
    win.set_show_curvature_heatmap = lambda val: (show_curvature.set(bool(val)), update_view())
    win.get_show_curvature_heatmap = lambda: show_curvature.get()
    win.get_curvature_values = get_curvature_values
    def set_trajectory(calc_pts=None, stm_pts=None, enc_pts=None, dt_s=0.04, trail_times=None, *, calc_trail=None, stm_trail=None, enc_trail=None):
        if calc_pts is None and calc_trail is not None:
            calc_pts = calc_trail
        if stm_pts is None and stm_trail is not None:
            stm_pts = stm_trail
        if enc_pts is None and enc_trail is not None:
            enc_pts = enc_trail
        now_mono = time.monotonic()
        dt_step = float(dt_s)
        batch_lens = [len(p_in) for p_in in (calc_pts, stm_pts, enc_pts) if p_in is not None and len(p_in) > 0]
        max_n = max(batch_lens) if batch_lens else 0
        t_origin = now_mono - max(0, max_n - 1) * max(0.0, dt_step)
        for idx_tag, (tag, pts_in) in enumerate((("calc", calc_pts), ("stm", stm_pts), ("enc", enc_pts))):
            if pts_in is not None:
                pts_list = np.asarray(pts_in, dtype=float).reshape((-1, 3)).tolist()
                _saved_trails[tag] = pts_list
                n_pts = len(pts_list)
                ts_override = _extract_tag_timestamps(trail_times, tag, idx_tag, n_pts)
                if ts_override is not None:
                    _trail_timestamps[tag] = ts_override
                else:
                    _trail_timestamps[tag] = [t_origin + idx * dt_step for idx in range(n_pts)]
        update_view()
    def _compute_hud_errors():
        tcps = get_tcp_positions()
        p_c = np.asarray(tcps["calc"], dtype=float)
        p_s = np.asarray(tcps["stm"], dtype=float)
        p_e = np.asarray(tcps["enc"], dtype=float)
        return {
            "calc_stm_mm": float(np.linalg.norm(p_c - p_s)),
            "calc_enc_mm": float(np.linalg.norm(p_c - p_e)),
            "stm_enc_mm": float(np.linalg.norm(p_s - p_e)),
        }
    win.set_trajectory = set_trajectory
    win.set_trails = set_trajectory
    win.set_show_error_hud = lambda val: (show_error_hud.set(bool(val)), update_view())
    win.get_show_error_hud = lambda: show_error_hud.get()
    win.get_hud_errors = _compute_hud_errors
    return win
def show_joint_graph(root, che_do="vi_tri", get_data_cb=None, initial_joint=None):
    from .plot_data import DoThiKhop, lttb_downsampling
    mode_map = {
        "Góc": "vi_tri", "vi_tri": "vi_tri", "Vị trí": "vi_tri",
        "Vận tốc góc": "van_toc", "van_toc": "van_toc", "Vận tốc": "van_toc",
        "Gia tốc góc": "gia_toc", "gia_toc": "gia_toc", "Gia tốc": "gia_toc"
    }
    mode_key = mode_map.get(che_do, "vi_tri")
    title_map = {
        "vi_tri": "ĐỒ THỊ VỊ TRÍ GÓC KHỚP (ĐỘ)",
        "van_toc": "ĐỒ THỊ VẬN TỐC GÓC KHỚP (ĐỘ/S)",
        "gia_toc": "ĐỒ THỊ GIA TỐC GÓC KHỚP (ĐỘ/S²)"
    }
    win = tk.Toplevel(root)
    win.title(title_map.get(mode_key, "ĐỒ THỊ KHÔNG GIAN KHỚP"))
    win.geometry("1100x780+40+40")
    top_ctrl = ttk.Frame(win, padding=4)
    top_ctrl.pack(fill="x")
    dothi = DoThiKhop(che_do=mode_key, master=win)
    mode_ctrl = ttk.LabelFrame(top_ctrl, text="Đại lượng hiển thị", padding=2)
    mode_ctrl.pack(side="left", padx=4)
    mode_var = tk.StringVar(value=mode_key)
    def on_change_mode():
        m = mode_var.get()
        dothi.set_che_do(m)
        win.title(title_map.get(m, "ĐỒ THỊ KHÔNG GIAN KHỚP"))
    ttk.Radiobutton(mode_ctrl, text="Vị trí (°)", variable=mode_var, value="vi_tri", command=on_change_mode).pack(side="left", padx=2)
    ttk.Radiobutton(mode_ctrl, text="Vận tốc (°/s)", variable=mode_var, value="van_toc", command=on_change_mode).pack(side="left", padx=2)
    ttk.Radiobutton(mode_ctrl, text="Gia tốc (°/s²)", variable=mode_var, value="gia_toc", command=on_change_mode).pack(side="left", padx=2)
    line_ctrl = ttk.LabelFrame(top_ctrl, text="Ẩn/Hiện đường tín hiệu", padding=2)
    line_ctrl.pack(side="left", padx=4)
    v_calc = tk.BooleanVar(value=True)
    v_stm = tk.BooleanVar(value=True)
    v_enc = tk.BooleanVar(value=True)
    def on_toggle_line(tag, var):
        dothi.set_line_visibility(tag, var.get())
    ttk.Checkbutton(line_ctrl, text="[■ Xanh dương] Lý thuyết", variable=v_calc,
                    command=lambda: on_toggle_line("calc", v_calc)).pack(side="left", padx=4)
    ttk.Checkbutton(line_ctrl, text="[■ Xanh lá] STM32", variable=v_stm,
                    command=lambda: on_toggle_line("stm", v_stm)).pack(side="left", padx=4)
    ttk.Checkbutton(line_ctrl, text="[■ Cam] Encoder", variable=v_enc,
                    command=lambda: on_toggle_line("enc", v_enc)).pack(side="left", padx=4)
    joint_ctrl = ttk.LabelFrame(top_ctrl, text="Xem riêng khớp / Lưới 6 khớp", padding=2)
    joint_ctrl.pack(side="left", padx=4)
    joint_vars = [tk.BooleanVar(value=True) for _ in range(6)]
    sel_joint_var = tk.StringVar(value="all")
    def _apply_joint_select(val):
        sel_joint_var.set(str(val))
        dothi.set_selected_joint(val)
        for j_i in range(6):
            joint_vars[j_i].set(dothi.get_subplot_visible(j_i))
    ttk.Button(joint_ctrl, text="Tất cả 6 khớp", command=lambda: _apply_joint_select("all")).pack(side="left", padx=2)
    ttk.Button(joint_ctrl, text="Gộp 6 khớp", command=lambda: _apply_joint_select("combined")).pack(side="left", padx=2)
    for j in range(6):
        ttk.Button(joint_ctrl, text=f"Khớp {j+1}", command=lambda idx=j: _apply_joint_select(idx)).pack(side="left", padx=1)
        def make_cb(idx, var):
            return lambda: dothi.set_subplot_visibility(idx, var.get())
        ttk.Checkbutton(joint_ctrl, text=f"K{j+1}", variable=joint_vars[j],
                        command=make_cb(j, joint_vars[j])).pack(side="left", padx=1)
    if initial_joint is not None:
        _apply_joint_select(initial_joint)
    def _open_detached_single_joint():
        cur_s = getattr(dothi, "selected_joint", "all")
        j_idx = cur_s if isinstance(cur_s, int) and 0 <= cur_s <= 5 else 0
        sub_w = show_joint_graph(root, che_do=mode_var.get(), get_data_cb=get_data_cb, initial_joint=j_idx)
        if getattr(dothi, "_last_data", None) is not None:
            t_s, t_e = getattr(dothi, "_last_time_axes", (None, None))
            t_lim = getattr(dothi, "t_end_limit", None)
            sub_w.dothi.set_data(*dothi._last_data, t_stm=t_s, t_enc=t_e, t_end=t_lim)
        return sub_w
    ttk.Button(top_ctrl, text="+ Mở riêng khớp", command=_open_detached_single_joint).pack(side="left", padx=3)
    ttk.Button(top_ctrl, text="Reset View", command=dothi.reset_time_window).pack(side="left", padx=4)
    nav_ctrl_joint = ttk.Frame(win, padding=(6, 2))
    nav_ctrl_joint.pack(fill="x", before=dothi.canvas.get_tk_widget() if dothi.canvas is not None else None)
    attach_unified_view_controls(
        win, dothi.fig, dothi.axes, dothi.canvas, is_3d=False, reset_cb=dothi.reset_time_window, parent_frame=nav_ctrl_joint
    )
    try:
        win.bind("<r>", lambda e: dothi.reset_time_window())
        win.bind("<R>", lambda e: dothi.reset_time_window())
    except Exception:
        pass
    _poll_id = None
    _closing = False
    _last_joint_sig = None
    def _res_content_sig(res_tuple, t_len, t_last):
        parts = [t_len, round(float(t_last), 6)]
        for item in res_tuple[1:7]:
            if item is None:
                parts.append(None)
            elif isinstance(item, (int, float)):
                parts.append(round(float(item), 6))
            elif not hasattr(item, "__len__") or len(item) == 0:
                parts.append(None)
            else:
                arr = np.asarray(item, dtype=np.float64)
                r = np.ravel(arr)
                parts.append((arr.shape, round(float(r[0]), 4), round(float(r[len(r) >> 1]), 4), round(float(r[-1]), 4), round(float(np.sum(r)), 3)))
        return tuple(parts)
    def poll_joint():
        nonlocal _poll_id, _last_joint_sig
        if _closing:
            return
        try:
            if not win.winfo_exists():
                return
        except Exception:
            return
        if get_data_cb is not None:
            try:
                res = get_data_cb()
                if res is not None:
                    t = res[0]
                    t_len = len(t) if hasattr(t, '__len__') else 0
                    try:
                        t_tail = t[-1]
                        t_last = float(t_tail) if isinstance(t_tail, (int, float)) else float(np.ravel(t_tail)[-1]) if t_len > 0 else 0.0
                    except (TypeError, ValueError, IndexError):
                        t_last = 0.0
                    sig = _res_content_sig(res, t_len, t_last)
                    if sig != _last_joint_sig:
                        _last_joint_sig = sig
                        transfer_decimated_telemetry_to_joint(dothi, res)
            except Exception:
                pass
        try:
            if not _closing and win.winfo_exists():
                _poll_id = win.after(500, poll_joint)
        except Exception:
            pass
    _orig_destroy_joint = win.destroy
    def on_close_joint():
        nonlocal _closing, _poll_id
        if _closing:
            return
        _closing = True
        try:
            if _poll_id is not None:
                win.after_cancel(_poll_id)
                _poll_id = None
        except Exception:
            pass
        try:
            dothi.close()
        except Exception:
            pass
        try:
            _orig_destroy_joint()
        except Exception:
            pass
    win.protocol("WM_DELETE_WINDOW", on_close_joint)
    win.destroy = on_close_joint
    if get_data_cb is not None:
        poll_joint()
    win.dothi = dothi
    win.axes = dothi.axes
    win.lines = dothi.lines
    win.export_csv = dothi.export_csv
    win.set_time_window = dothi.set_time_window
    win.reset_time_window = dothi.reset_time_window
    win.reset_view = dothi.reset_time_window
    win.set_line_visibility = dothi.set_line_visibility
    win.set_line_visible = dothi.set_line_visibility
    win.get_line_visible = dothi.get_line_visible
    win.set_subplot_visibility = dothi.set_subplot_visibility
    win.set_subplot_visible = dothi.set_subplot_visibility
    win.get_subplot_visible = dothi.get_subplot_visible
    win.set_single_line_visibility = dothi.set_single_line_visibility
    win.set_single_line_visible = dothi.set_single_line_visibility
    win.get_single_line_visible = dothi.get_single_line_visible
    win.set_selected_joint = dothi.set_selected_joint
    win.set_joint_filter = dothi.set_selected_joint
    win.open_single_joint_window = lambda idx=0: (dothi.set_selected_joint(idx), _open_detached_single_joint())[1]
    win.downsample_signal = lambda t, y, max_pts=1000: lttb_downsampling(t, y, n_bins=max_pts)
    return win
def show_cartesian_graph(root, mode="vi_tri", get_data_cb=None):
    from .plot_data import DoThiDescartes, lttb_downsampling
    win = tk.Toplevel(root)
    win.title("ĐỒ THỊ KHÔNG GIAN DESCARTES (TCP)")
    win.geometry("1100x820+50+50")
    top_ctrl = ttk.Frame(win, padding=4)
    top_ctrl.pack(fill="x")
    dothi = DoThiDescartes(master=win)
    line_ctrl = ttk.LabelFrame(top_ctrl, text="Ẩn/Hiện đường tín hiệu (4 đường)", padding=2)
    line_ctrl.pack(side="left", padx=4)
    vars_comp = {
        "x": tk.BooleanVar(value=True),
        "y": tk.BooleanVar(value=True),
        "z": tk.BooleanVar(value=True),
        "tangential": tk.BooleanVar(value=True)
    }
    labels_comp = {"x": "[■ Đỏ] X / vx / ax", "y": "[■ Xanh lá] Y / vy / ay",
                   "z": "[■ Xanh dương] Z / vz / az", "tangential": "[■ Tím] Tiếp tuyến quỹ đạo"}
    for k in ("x", "y", "z", "tangential"):
        def make_line_cb(key, var):
            return lambda: dothi.set_line_visibility(key, var.get())
        ttk.Checkbutton(line_ctrl, text=labels_comp[k], variable=vars_comp[k],
                        command=make_line_cb(k, vars_comp[k])).pack(side="left", padx=4)
    table_ctrl = ttk.LabelFrame(top_ctrl, text="Ẩn/Hiện bảng thành phần", padding=2)
    table_ctrl.pack(side="left", padx=4)
    tbl_vars = {"vi_tri": tk.BooleanVar(value=True), "van_toc": tk.BooleanVar(value=True), "gia_toc": tk.BooleanVar(value=True)}
    tbl_names = {"vi_tri": "Vị trí", "van_toc": "Vận tốc", "gia_toc": "Gia tốc"}
    for t_key in ("vi_tri", "van_toc", "gia_toc"):
        def make_tbl_cb(k, var):
            return lambda: dothi.set_subplot_visibility(k, var.get())
        ttk.Checkbutton(table_ctrl, text=tbl_names[t_key], variable=tbl_vars[t_key],
                        command=make_tbl_cb(t_key, tbl_vars[t_key])).pack(side="left", padx=3)
    mode_norm_map = {
        "van_toc": "van_toc", "vận tốc": "van_toc", "v_tcp": "van_toc",
        "gia_toc": "gia_toc", "gia tốc": "gia_toc", "a_tcp": "gia_toc",
        "vi_tri": "vi_tri", "vị trí": "vi_tri", "xyz": "vi_tri", "tcp": "vi_tri",
    }
    mode_norm = mode_norm_map.get(str(mode or "vi_tri").strip().lower(), "vi_tri")
    win.active_mode = mode_norm
    if mode_norm in ("van_toc", "gia_toc"):
        for t_key in ("vi_tri", "van_toc", "gia_toc"):
            is_act = (t_key == mode_norm)
            tbl_vars[t_key].set(is_act)
            dothi.set_subplot_visibility(t_key, is_act)
    ttk.Button(top_ctrl, text="Reset View", command=dothi.reset_time_window).pack(side="left", padx=4)
    nav_ctrl_joint = ttk.Frame(win, padding=(6, 2))
    nav_ctrl_joint.pack(fill="x", before=dothi.canvas.get_tk_widget() if dothi.canvas is not None else None)
    attach_unified_view_controls(
        win, dothi.fig, dothi.axes, dothi.canvas, is_3d=False, reset_cb=dothi.reset_time_window, parent_frame=nav_ctrl_joint
    )
    try:
        win.bind("<r>", lambda e: dothi.reset_time_window())
        win.bind("<R>", lambda e: dothi.reset_time_window())
    except Exception:
        pass
    _poll_id = None
    _closing = False
    _last_cart_sig = None
    def _cart_content_sig(res_tuple, t_len, t_last):
        parts = [t_len, round(float(t_last), 6)]
        for item in res_tuple[1:8]:
            if item is None:
                parts.append(None)
            elif isinstance(item, (int, float)):
                parts.append(round(float(item), 6))
            elif not hasattr(item, "__len__") or len(item) == 0:
                parts.append(None)
            else:
                arr = np.asarray(item, dtype=np.float64)
                r = np.ravel(arr)
                parts.append((arr.shape, round(float(r[0]), 4), round(float(r[len(r) >> 1]), 4), round(float(r[-1]), 4), round(float(np.sum(r)), 3)))
        return tuple(parts)
    def poll():
        nonlocal _poll_id, _last_cart_sig
        if _closing:
            return
        try:
            if not win.winfo_exists():
                return
        except Exception:
            return
        if get_data_cb is not None:
            try:
                res = get_data_cb()
                if res is not None:
                    t = res[0]
                    t_len = len(t) if hasattr(t, '__len__') else 0
                    try:
                        t_tail = t[-1]
                        t_last = float(t_tail) if isinstance(t_tail, (int, float)) else float(np.ravel(t_tail)[-1]) if t_len > 0 else 0.0
                    except (TypeError, ValueError, IndexError):
                        t_last = 0.0
                    sig = _cart_content_sig(res, t_len, t_last)
                    if sig != _last_cart_sig:
                        _last_cart_sig = sig
                        transfer_decimated_telemetry_to_cartesian(dothi, res)
            except Exception:
                pass
        try:
            if not _closing and win.winfo_exists():
                _poll_id = win.after(500, poll)
        except Exception:
            pass
    _orig_destroy_cart = win.destroy
    def on_close_cart():
        nonlocal _closing, _poll_id
        if _closing:
            return
        _closing = True
        try:
            if _poll_id is not None:
                win.after_cancel(_poll_id)
                _poll_id = None
        except Exception:
            pass
        try:
            dothi.close()
        except Exception:
            pass
        try:
            _orig_destroy_cart()
        except Exception:
            pass
    win.protocol("WM_DELETE_WINDOW", on_close_cart)
    win.destroy = on_close_cart
    if get_data_cb is not None:
        poll()
    win.dothi = dothi
    win.axes = dothi.axes
    win.lines = dothi.lines
    win.export_csv = dothi.export_csv
    win.set_time_window = dothi.set_time_window
    win.reset_time_window = dothi.reset_time_window
    win.reset_view = dothi.reset_time_window
    win.set_line_visibility = dothi.set_line_visibility
    win.set_line_visible = dothi.set_line_visibility
    win.get_line_visible = dothi.get_line_visible
    win.set_subplot_visibility = dothi.set_subplot_visibility
    win.set_subplot_visible = dothi.set_subplot_visibility
    win.get_subplot_visible = dothi.get_subplot_visible
    win.set_single_line_visibility = dothi.set_single_line_visibility
    win.set_single_line_visible = dothi.set_single_line_visibility
    win.get_single_line_visible = dothi.get_single_line_visible
    win.downsample_signal = lambda t, y, max_pts=1000: lttb_downsampling(t, y, n_bins=max_pts)
    return win
def downsample_signal(times, values, max_points=1000):
    from .plot_data import lttb_downsampling
    return lttb_downsampling(times, values, n_bins=max_points)
def open_joint_kinematics(root, points_or_t=None, q_calc=None, *, che_do="vi_tri", dt_or_t=None, get_data_cb=None):
    from .plot_data import planned_kinematics
    win = show_joint_graph(root, che_do=che_do, get_data_cb=get_data_cb)
    if points_or_t is not None:
        if q_calc is not None:
            kin = planned_kinematics(q_calc, dt_or_t=points_or_t)
        else:
            kin = planned_kinematics(points_or_t, dt_or_t=dt_or_t)
        win.dothi.set_data(kin["t"], kin["q_deg"])
        win.kinematics = kin
    return win
def open_cartesian_kinematics(root, points_or_t=None, q_or_xyz=None, *, mode="vi_tri", dt_or_t=None, get_data_cb=None):
    from .plot_data import planned_kinematics
    win = show_cartesian_graph(root, mode=mode, get_data_cb=get_data_cb)
    if points_or_t is not None:
        if q_or_xyz is not None:
            arr = np.asarray(q_or_xyz, dtype=np.float64)
            if arr.ndim == 2 and arr.shape[1] == 3:
                t_arr = np.asarray(points_or_t, dtype=np.float64).ravel()
                win.dothi.set_data(t_arr, arr)
                return win
            kin = planned_kinematics(arr, dt_or_t=points_or_t)
        else:
            kin = planned_kinematics(points_or_t, dt_or_t=dt_or_t)
        win.dothi.set_data(kin["t"], kin["xyz_mm"])
        win.kinematics = kin
    return win
def open_custom_graph(root, points_or_t=None, values=None, *, graph_type="joint", che_do="vi_tri", dt_or_t=None, get_data_cb=None):
    gt = str(graph_type or "joint").strip().lower()
    if gt in ("cartesian", "descartes", "tcp", "xyz", "v_tcp", "a_tcp"):
        return open_cartesian_kinematics(
            root, points_or_t=points_or_t, q_or_xyz=values, mode=che_do, dt_or_t=dt_or_t, get_data_cb=get_data_cb
        )
    return open_joint_kinematics(
        root, points_or_t=points_or_t, q_calc=values, che_do=che_do, dt_or_t=dt_or_t, get_data_cb=get_data_cb
    )
def transfer_decimated_telemetry_to_joint(dothi, telemetry_data, *, preserve_view=False):
    if dothi is None or telemetry_data is None:
        return
    kw = {"preserve_view": True} if preserve_view else {}
    if isinstance(telemetry_data, (tuple, list)):
        n = len(telemetry_data)
        if n == 2:
            dothi.set_data(telemetry_data[0], telemetry_data[1], **kw)
        elif n == 3:
            dothi.set_data(telemetry_data[0], telemetry_data[1], telemetry_data[2], **kw)
        elif n == 4:
            dothi.set_data(telemetry_data[0], telemetry_data[1], telemetry_data[2], telemetry_data[3], **kw)
        elif n >= 7:
            if telemetry_data[6] is not None:
                kw["t_end"] = telemetry_data[6]
            dothi.set_data(
                telemetry_data[0], telemetry_data[1], telemetry_data[2], telemetry_data[3],
                t_stm=telemetry_data[4], t_enc=telemetry_data[5], **kw,
            )
        elif n == 6:
            dothi.set_data(
                telemetry_data[0], telemetry_data[1], telemetry_data[2], telemetry_data[3],
                t_stm=telemetry_data[4], t_enc=telemetry_data[5], **kw,
            )
        elif n == 5:
            dothi.set_data(
                telemetry_data[0], telemetry_data[1], telemetry_data[2], telemetry_data[3],
                t_stm=telemetry_data[4], **kw,
            )
    elif isinstance(telemetry_data, dict):
        if telemetry_data.get("preserve_view"):
            kw["preserve_view"] = True
        if telemetry_data.get("t_end") is not None:
            kw["t_end"] = telemetry_data.get("t_end")
        t_stm = telemetry_data.get("t_stm")
        t_enc = telemetry_data.get("t_enc")
        if t_stm is not None or t_enc is not None:
            dothi.set_data(
                telemetry_data.get("times"),
                telemetry_data.get("q_calc"),
                telemetry_data.get("q_stm"),
                telemetry_data.get("q_enc"),
                t_stm=t_stm,
                t_enc=t_enc,
                **kw,
            )
        else:
            dothi.set_data(
                telemetry_data.get("times"),
                telemetry_data.get("q_calc"),
                telemetry_data.get("q_stm"),
                telemetry_data.get("q_enc"),
                **kw,
            )
def transfer_decimated_telemetry_to_cartesian(dothi, telemetry_data, *, preserve_view=False):
    if dothi is None or telemetry_data is None:
        return
    kw = {"preserve_view": True} if preserve_view else {}
    if isinstance(telemetry_data, (tuple, list)):
        n = len(telemetry_data)
        if n == 2:
            dothi.set_data(telemetry_data[0], telemetry_data[1], **kw)
        elif n == 3:
            dothi.set_data(telemetry_data[0], telemetry_data[1], t_xyz=telemetry_data[2], **kw)
        elif n == 4:
            dothi.set_data(
                telemetry_data[0], telemetry_data[1],
                xyz_calc=telemetry_data[1], stm_xyz=telemetry_data[2], enc_xyz=telemetry_data[3], **kw,
            )
        elif n == 5:
            if telemetry_data[4] is not None and not hasattr(telemetry_data[4], "__len__"):
                kw["t_end"] = telemetry_data[4]
            dothi.set_data(
                telemetry_data[0], telemetry_data[1],
                xyz_calc=telemetry_data[1], stm_xyz=telemetry_data[2], enc_xyz=telemetry_data[3], **kw,
            )
        elif n >= 6:
            if n >= 7 and telemetry_data[6] is not None:
                kw["t_end"] = telemetry_data[6]
            dothi.set_data(
                telemetry_data[0], telemetry_data[1],
                xyz_calc=telemetry_data[1], stm_xyz=telemetry_data[2], enc_xyz=telemetry_data[3],
                stm_times=telemetry_data[4], enc_times=telemetry_data[5], **kw,
            )
    elif isinstance(telemetry_data, dict):
        if telemetry_data.get("preserve_view"):
            kw["preserve_view"] = True
        if telemetry_data.get("t_end") is not None:
            kw["t_end"] = telemetry_data.get("t_end")
        for opt_k in ("t_xyz", "xyz_calc", "calc_xyz", "stm_xyz", "xyz_stm", "enc_xyz", "xyz_enc", "stm_times", "t_stm", "enc_times", "t_enc", "calc_times", "t_calc"):
            if opt_k in telemetry_data and telemetry_data.get(opt_k) is not None:
                kw[opt_k] = telemetry_data.get(opt_k)
            elif opt_k in ("xyz_calc", "calc_xyz") and opt_k in telemetry_data:
                kw[opt_k] = telemetry_data.get(opt_k)
        pts = telemetry_data.get("xyz_points")
        if pts is None and "xyz_calc" in telemetry_data:
            pts = telemetry_data.get("xyz_calc")
        dothi.set_data(telemetry_data.get("times"), pts, **kw)
def slice_viewport_window(times, *signal_arrays, t_min=None, t_max=None):
    if times is None or len(times) == 0:
        return (times,) + signal_arrays
    t_arr = np.asarray(times)
    n = len(t_arr)
    if n == 0:
        return (times,) + signal_arrays
    i_start = 0
    i_end = n
    if t_min is not None:
        i_start = int(np.searchsorted(t_arr, t_min, side="left"))
        if i_start > 0:
            i_start -= 1
    if t_max is not None:
        i_end = int(np.searchsorted(t_arr, t_max, side="right"))
        if i_end < n:
            i_end += 1
    if i_start >= i_end:
        i_start = max(0, min(i_start, n - 1))
        i_end = min(n, i_start + 1)
    t_slice = t_arr[i_start:i_end]
    res_signals = []
    for sig in signal_arrays:
        if sig is None:
            res_signals.append(None)
        else:
            s_arr = np.asarray(sig)
            if len(s_arr) == n:
                res_signals.append(s_arr[i_start:i_end])
            else:
                res_signals.append(sig)
    return (t_slice, *res_signals)
def decimate_minmax_envelope_batch(times, values, target_points=2000):
    t = times if (isinstance(times, np.ndarray) and times.dtype == np.float64 and times.ndim == 1) else np.asarray(times, dtype=np.float64).ravel()
    y = values if (isinstance(values, np.ndarray) and values.dtype == np.float64) else np.asarray(values, dtype=np.float64)
    n = len(t)
    target_pts = max(16, int(target_points))
    if n <= target_pts or n <= 4:
        return t, y
    is_1d = (y.ndim == 1)
    y_2d = y[:, None] if is_1d else y
    cols = y_2d.shape[1]
    s_chk = float(np.sum(y_2d))
    all_fin = bool(np.isfinite(s_chk) or np.all(np.isfinite(y_2d)))
    fin_mask = None if all_fin else np.isfinite(y_2d)
    y_min_work = y_2d if all_fin else np.where(fin_mask, y_2d, np.inf)
    y_max_work = y_2d if all_fin else np.where(fin_mask, y_2d, -np.inf)
    nonfin_parts = []
    if not all_fin:
        nonfin_idx = np.flatnonzero(~np.all(fin_mask, axis=1))
        if len(nonfin_idx) > 0:
            nonfin_parts.append(nonfin_idx)
            prev_idx = nonfin_idx[nonfin_idx > 0] - 1
            next_idx = nonfin_idx[nonfin_idx < (n - 1)] + 1
            if len(prev_idx) > 0:
                nonfin_parts.append(prev_idx)
            if len(next_idx) > 0:
                nonfin_parts.append(next_idx)
    nonfin_unique = np.unique(np.concatenate(nonfin_parts)) if nonfin_parts else np.empty(0, dtype=np.intp)
    budget = max(2, target_pts - 2 - len(nonfin_unique))
    n_bins = max(1, min(n // 2, budget // 2 if cols == 1 else max(budget // max(2, 2 * cols), budget // 4)))
    keep_idx = None
    for _ in range(2):
        bin_sz = max(1, n // n_bins)
        nb = max(1, min(n_bins, n // bin_sz))
        usable = nb * bin_sz
        base_off = (np.arange(nb, dtype=np.intp) * bin_sz)[:, None]
        idx_min = (base_off + np.argmin(y_min_work[:usable].reshape(nb, bin_sz, cols), axis=1)).ravel()
        idx_max = (base_off + np.argmax(y_max_work[:usable].reshape(nb, bin_sz, cols), axis=1)).ravel()
        parts = [np.array([0, n - 1], dtype=np.intp), idx_min, idx_max]
        if usable < n:
            parts.append(usable + np.argmin(y_min_work[usable:], axis=0).ravel())
            parts.append(usable + np.argmax(y_max_work[usable:], axis=0).ravel())
        if len(nonfin_unique) > 0:
            parts.append(nonfin_unique)
        keep_idx = np.unique(np.concatenate(parts))
        cur_len = len(keep_idx)
        min_want = int(np.ceil(0.75 * target_pts))
        if min_want <= cur_len <= target_pts:
            break
        ext_cnt = max(1, cur_len - 2 - len(nonfin_unique))
        target_ext = max(2, int(0.88 * budget))
        new_bins = max(1, min(n // 2, int(round(nb * target_ext / ext_cnt))))
        if new_bins == nb:
            break
        n_bins = new_bins
    min_floor = min(n, int(np.ceil(0.70 * target_pts)))
    if len(keep_idx) < min_floor:
        grid_idx = np.linspace(0, n - 1, target_pts, dtype=np.intp)
        keep_idx = np.unique(np.concatenate((keep_idx, grid_idx)))
    if len(keep_idx) > target_pts:
        g_ext = np.unique(np.concatenate((
            np.array([0, n - 1], dtype=np.intp),
            np.argmin(y_min_work, axis=0).ravel(),
            np.argmax(y_max_work, axis=0).ravel(),
        )))
        if len(nonfin_unique) > 0:
            rem_nf = max(0, target_pts - len(g_ext))
            nf_pick = nonfin_unique[:rem_nf]
            mand = np.unique(np.concatenate((g_ext, nf_pick)))
        else:
            mand = g_ext
        if len(mand) >= target_pts:
            keep_idx = mand[:target_pts]
        else:
            rem_mask = ~np.isin(keep_idx, mand)
            rem_cand = keep_idx[rem_mask]
            need = target_pts - len(mand)
            if len(rem_cand) > need:
                if all_fin:
                    col_med = np.median(y_2d, axis=0)
                    scores = np.max(np.abs(y_2d[rem_cand] - col_med), axis=1)
                else:
                    col_med = np.nanmedian(y_2d, axis=0)
                    col_med = np.where(np.isfinite(col_med), col_med, 0.0)
                    scores = np.nanmax(np.abs(y_2d[rem_cand] - col_med), axis=1)
                    scores = np.where(np.isfinite(scores), scores, -1.0)
                n_top = need // 2
                if n_top > 0:
                    top_pos = np.argpartition(scores, -n_top)[-n_top:]
                    top_sub = rem_cand[top_pos]
                    rem_after = np.delete(rem_cand, top_pos)
                    n_even = need - len(top_sub)
                    even_sub = rem_after[np.linspace(0, len(rem_after) - 1, n_even, dtype=np.intp)] if (n_even > 0 and len(rem_after) > 0) else np.empty(0, dtype=np.intp)
                    picked = np.concatenate((top_sub, even_sub))
                else:
                    picked = rem_cand[np.linspace(0, len(rem_cand) - 1, need, dtype=np.intp)]
                keep_idx = np.unique(np.concatenate((mand, picked)))
    return t[keep_idx], (y_2d[keep_idx, 0] if is_1d else y_2d[keep_idx])
