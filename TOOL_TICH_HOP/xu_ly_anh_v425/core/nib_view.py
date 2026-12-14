"""Ngòi bút: what the robot file makes the brush tip do (robot base frame, exactly the rows of the Excel).

One picture: 3D path of the nib tip with the pen axis drawn along it, top view (pen lean = short segments from the
tip toward the holder), side view X-Z, and time plots of x, y, z, rx, ry, rz, tilt from vertical, press depth and
tip speed. Pen down (z below the paper) in dark, pen up in light blue.
"""
from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, Optional

import numpy as np


def _axes_from_rpy(rpy_deg: np.ndarray) -> np.ndarray:
    """Tool z axis (pen direction, holder -> tip) for each row; R = Rz*Ry*Rx like v2_1."""
    rx, ry, rz = np.radians(rpy_deg).T
    cx, sx, cy, sy, cz, sz = np.cos(rx), np.sin(rx), np.cos(ry), np.sin(ry), np.cos(rz), np.sin(rz)
    return np.c_[cz * sy * cx + sz * sx, sz * sy * cx - cz * sx, cy * cx]


def render_nib(data: np.ndarray, path: Path, paper_z: float = 0.0, title: str = "", sheet: Optional[Dict[str, Any]] = None,
               axis_len_mm: float = 25.0, curve: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection

    reference = np.asarray(data, float)
    from .d1_preview import curve_data
    actual = curve_data(curve)
    if actual is not None:
        data = actual
        title += " · TCP FK/LSPB offline (PROVISIONAL)" + (" · FALLBACK" if curve.get("status", "").startswith("FALLBACK") else "")
    else:
        title += " · ĐƯỜNG EXCEL — chưa kiểm chứng d1"
    breaks=set(int(i) for i in (curve or {}).get("break_indices",[]))
    X, Y, Z = data[:, 0], data[:, 1], data[:, 2]
    rpy = data[:, 3:6]
    t = data[:, 6]
    ax_dir = _axes_from_rpy(rpy)                       # points to the tip (down when vertical)
    down = Z < paper_z - 1e-6                           # tip below the paper surface = bristles pressed
    press = np.where(down, paper_z - Z, 0.0)
    tilt = np.degrees(np.arccos(np.clip(-ax_dir[:, 2], -1, 1)))
    sp = np.r_[0.0, np.linalg.norm(np.diff(data[:, :3], axis=0), axis=1) / np.maximum(np.diff(t), 1e-6)]
    if breaks:sp[list(breaks)]=np.nan
    holder = data[:, :3] - ax_dir * axis_len_mm        # a point up the pen axis

    fig = plt.figure(figsize=(16, 10), dpi=100)
    gs = fig.add_gridspec(4, 3, height_ratios=[1.6, 1, 1, 1], hspace=0.45, wspace=0.25)
    fig.suptitle(f"Ngòi bút robot — {title}".strip(" —"), fontsize=14, fontweight="bold")

    # 3D
    a3 = fig.add_subplot(gs[0, 0], projection="3d")
    seg_on = [(data[i - 1, :3], data[i, :3]) for i in range(1, len(data)) if down[i] and down[i - 1] and i not in breaks]
    seg_off = [(data[i - 1, :3], data[i, :3]) for i in range(1, len(data)) if not (down[i] and down[i - 1]) and i not in breaks]
    from mpl_toolkits.mplot3d.art3d import Line3DCollection
    if seg_off:
        a3.add_collection3d(Line3DCollection(seg_off, colors="#7fb3e6", linewidths=0.8))
    if seg_on:
        a3.add_collection3d(Line3DCollection(seg_on, colors="#111111", linewidths=1.6))
    idx = np.flatnonzero(down)[:: max(int(down.sum() / 60), 1)]
    a3.add_collection3d(Line3DCollection([(data[i, :3], holder[i]) for i in idx], colors="#d0662a", linewidths=0.9))
    if actual is not None:
        a3.plot(reference[:,0],reference[:,1],reference[:,2],color="#888",ls="--",lw=.5,alpha=.5)
        bad = np.asarray((curve or {}).get("deviation_mm",np.zeros(len(data)))) > .3
        if len(bad)==len(data) and bad.any():
            a3.scatter(X[bad],Y[bad],Z[bad],c="red",s=3)
    a3.set_xlabel("X (mm)")
    a3.set_ylabel("Y (mm)")
    a3.set_zlabel("Z (mm)")
    lo, hi = data[down, :3].min(0) if down.any() else data[:, :3].min(0), data[down, :3].max(0) if down.any() else data[:, :3].max(0)
    c, r = (lo + hi) / 2, max((hi[:2] - lo[:2]).max() / 2 + 10, 15)
    a3.set_xlim(c[0] - r, c[0] + r)
    a3.set_ylim(c[1] - r, c[1] + r)
    zlo, zhi = min(paper_z - 15, float(Z.min()) - 5), max(paper_z + 35, float(Z.max()) + 5)
    a3.set_zlim(zlo, zhi)
    a3.set_box_aspect((1, 1, (zhi - zlo) / (2 * r)))
    a3.set_title("3D: đường ngòi (đen = trên giấy) + trục bút (cam)", fontsize=10)
    a3.view_init(elev=28, azim=-60)

    # top view (as seen from above: robot +X up, +Y left -> plot -Y on x axis so the text reads left->right)
    at = fig.add_subplot(gs[0, 1])
    pts = np.c_[-Y, X]
    for on, col, lw in ((False, "#7fb3e6", 0.7), (True, "#111111", 1.6)):
        segs = [(pts[i - 1], pts[i]) for i in range(1, len(pts)) if (down[i] and down[i - 1]) == on and i not in breaks]
        if segs:
            at.add_collection(LineCollection(segs, colors=col, linewidths=lw))
    hp = np.c_[-holder[:, 1], holder[:, 0]]
    at.add_collection(LineCollection([(pts[i], pts[i] + (hp[i] - pts[i]) * 0.6) for i in idx], colors="#d0662a", linewidths=0.9))
    starts = np.flatnonzero(down & ~np.r_[False, down[:-1]])
    at.scatter(pts[starts, 0], pts[starts, 1], s=18, c="#2ca02c", zorder=3, label="đặt bút")
    if sheet and sheet.get("size_mm") and sheet.get("centre_robot_mm"):
        W, H = sheet["size_mm"]
        cx, cy = sheet["centre_robot_mm"]
        at.add_patch(plt.Rectangle((-cy - W / 2, cx - H / 2), W, H, fill=False, ec="#999", lw=1))
    if actual is not None:
        at.plot(-reference[:,1],reference[:,0],color="#888",ls="--",lw=.5,alpha=.5)
        if curve and "knots" in curve:
            kp=np.asarray(curve["knots"]["P"])
            at.scatter(-kp[:,1],kp[:,0],s=3,c="#e08b22",label="nút d1")
        bad=np.asarray((curve or {}).get("deviation_mm",np.zeros(len(data))))>.3
        if len(bad)==len(data) and bad.any():at.scatter(-Y[bad],X[bad],s=3,c="red",label="lệch >0,3 mm")
    at.set_aspect("equal")
    on_pts = pts[down] if down.any() else pts
    lo2, hi2 = on_pts.min(0) - 12, on_pts.max(0) + 12
    at.set_xlim(lo2[0], hi2[0])
    at.set_ylim(lo2[1], hi2[1])
    at.set_xlabel("−Y robot (mm)  (trái → phải)")
    at.set_ylabel("X robot (mm)")
    at.set_title("Nhìn từ trên: đường ngòi + hướng nghiêng của bút (cam)", fontsize=10)
    at.legend(loc="upper right", fontsize=8)

    # side view X-Z (press depth visible)
    asd = fig.add_subplot(gs[0, 2])
    asd.plot(t, Z, color="#7fb3e6", lw=0.8)
    asd.plot(np.where(down, t, np.nan), np.where(down, Z, np.nan), color="#111", lw=1.4)
    asd.axhline(paper_z, color="#c33", lw=1, ls="--")
    asd.text(t[0], paper_z + 0.5, "mặt giấy", color="#c33", fontsize=8)
    asd.set_xlabel("t (s)")
    asd.set_ylabel("Z ngòi (mm)")
    asd.set_title("Z theo thời gian: dưới mặt giấy = độ nhấn", fontsize=10)

    def ts(ax, ys, labels, ylabel, colors):
        for y, lb, cl in zip(ys, labels, colors):
            y=np.asarray(y,float).copy()
            if breaks:y[list(breaks)]=np.nan
            ax.plot(t, y, lw=1, label=lb, color=cl)
        ax.set_ylabel(ylabel, fontsize=9)
        ax.legend(fontsize=8, loc="upper right", ncol=len(ys))
        ax.grid(alpha=0.3)
        ax.tick_params(labelsize=8)

    ts(fig.add_subplot(gs[1, :]), [X, Y], ["x", "y"], "x, y (mm)", ["#1f77b4", "#ff7f0e"])
    ts(fig.add_subplot(gs[2, :]), [rpy[:, 0], rpy[:, 1], rpy[:, 2]], ["rx", "ry", "rz"], "góc (độ)", ["#9467bd", "#8c564b", "#17becf"])
    a4 = fig.add_subplot(gs[3, :])
    ts(a4, [tilt, press, np.minimum(sp, 100)], ["nghiêng so với thẳng đứng (°)", "độ nhấn (mm)", "tốc độ ngòi (mm/s, ≤100)"],
       "", ["#d0662a", "#111111", "#2ca02c"])
    a4.set_xlabel("t (s)")
    fig.savefig(str(path), bbox_inches="tight")
    plt.close(fig)
    return dict(curve_source="FK_V21_LSPB_OFFLINE" if actual is not None else "EXCEL_REFERENCE_UNVERIFIED_D1", rows=int(len(data)), pen_downs=int(len(starts)), duration_s=round(float(t[-1] - t[0]), 2),
                x_range=[round(float(X.min()), 1), round(float(X.max()), 1)], y_range=[round(float(Y.min()), 1), round(float(Y.max()), 1)],
                z_range=[round(float(Z.min()), 2), round(float(Z.max()), 2)],
                press_max_mm=round(float(press.max()), 2), tilt_max_deg=round(float(tilt[down].max()), 1) if down.any() else 0.0,
                rx_range=[round(float(rpy[:, 0].min()), 1), round(float(rpy[:, 0].max()), 1)],
                ry_range=[round(float(rpy[:, 1].min()), 1), round(float(rpy[:, 1].max()), 1)],
                rz_range=[round(float(rpy[:, 2].min()), 1), round(float(rpy[:, 2].max()), 1)])
