"""BƯỚC 7 — Xuất Excel: STT, X, Y, Z (mm, gốc ở tâm chữ), Roll, Pitch, Yaw (độ, R = Rz·Ry·Rx), trạng thái bút,
thời gian t (s) và tốc độ đầu bút v (mm/s)."""
from pathlib import Path
import numpy as np
from openpyxl import Workbook
from scipy.spatial.transform import Rotation as Ro


def sang_rpy(T: np.ndarray) -> np.ndarray:
    """Trục bút hướng xuống, nghiêng theo (tan_x, tan_y), không xoắn quanh thân bút."""
    truc = np.column_stack([-T, -np.ones(len(T))]); truc /= np.linalg.norm(truc, axis=1)[:, None]
    R = []
    for a in truc:
        v = np.cross([0, 0, -1.0], a); s = np.linalg.norm(v)
        q = Ro.from_rotvec(v / s * np.arctan2(s, -a[2])) if s > 1e-12 else Ro.identity()
        R.append((q * Ro.from_euler("x", 180, degrees=True)).as_euler("xyz", degrees=True))
    return np.unwrap(np.array(R), axis=0, period=360)


def xuat(p: Path, chu: str, D: np.ndarray) -> Path:
    wb = Workbook(); ws = wb.active; ws.title = "quy_dao"
    ws.append(["STT", "X (mm)", "Y (mm)", "Z (mm)", "Roll (do)", "Pitch (do)", "Yaw (do)", "But", "t (s)", "v (mm/s)"])
    for i, (d, r) in enumerate(zip(D, sang_rpy(D[:, 3:5])), 1):
        ws.append([i, *np.round(d[:3], 3).tolist(), *np.round(r, 3).tolist(), "viet" if d[5] or d[2] < 0 else "nhac", round(float(d[6]), 4), round(float(d[7]), 2)])
    ws.freeze_panes = "A2"
    p.parent.mkdir(parents=True, exist_ok=True); wb.save(p)
    return p
