"""Dataclass QuyDao - hop dong du lieu quy dao chung cho TOOL_TICH_HOP.

Don vi quy uoc theo HOP_DONG_DU_LIEU.md muc 1:
- t_s: (N,) float64, thoi gian tang nghiem ngat (s)
- xyz_mm: (N, 3) float64, toa do dau but trong he robot (mm)
- rpy_deg: (N, 3) float64, goc roll/pitch/yaw (do), R = Rz(rz)*Ry(ry)*Rx(rx), KHONG giam goc
- but_xuong: (N,) bool, True khi but cham giay
- q_deg: (N, 6) float64 hoac None, goc khop tu IK cua giao_dien_dieu_khien_stm32/modules/dh_nghich.py (do)
- meta: dict chua chuoi, co chu, vi tri giay, phien ban xu_ly_anh, cfg, sha1, thong tin IK & chia phan
"""
from __future__ import annotations

from dataclasses import dataclass, field
import importlib.util
import json
from pathlib import Path
import sys
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

EXCEL_HEADER: List[str] = [
    "x (mm)",
    "y (mm)",
    "z (mm)",
    "rx (độ)",
    "ry (độ)",
    "rz (độ)",
    "t (s)",
]

_REPO_ROOT = Path(__file__).resolve().parents[3]
from .duong_dan import NGUON_V461  # noqa: E402

_THONG_SO_PATH = NGUON_V461 / "python" / "modules" / "thong_so_robot.py"  # C33: v461 (robot that)
if not _THONG_SO_PATH.is_file():
    _THONG_SO_PATH = Path(__file__).resolve().parent / "nguon_mo" / "thong_so_robot.py"      # repo tải về: cùng giới hạn khớp
_JOINT_LIMITS_CACHE: Optional[Tuple[np.ndarray, np.ndarray]] = None


def _get_joint_limits_deg() -> Tuple[np.ndarray, np.ndarray]:
    """Doc gioi han khop [Q_MIN_DO, Q_MAX_DO] tu thong_so_robot.py cua giao_dien."""
    global _JOINT_LIMITS_CACHE
    if _JOINT_LIMITS_CACHE is not None:
        return _JOINT_LIMITS_CACHE
    if _THONG_SO_PATH.is_file():
        old_dwb = sys.dont_write_bytecode
        sys.dont_write_bytecode = True
        try:
            spec = importlib.util.spec_from_file_location("_gd_thong_so_robot", str(_THONG_SO_PATH))
            if spec is not None and spec.loader is not None:
                mod = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(mod)
                q_min = np.asarray(mod.Q_MIN_DO, dtype=np.float64)
                q_max = np.asarray(mod.Q_MAX_DO, dtype=np.float64)
                _JOINT_LIMITS_CACHE = (q_min, q_max)
                return _JOINT_LIMITS_CACHE
        finally:
            sys.dont_write_bytecode = old_dwb
    # Du phong dung bang thong so robot chuan neu khong tim thay file
    q_min = np.array([-170.0, 30.0, -60.0, -180.0, -120.0, -360.0], dtype=np.float64)
    q_max = np.array([170.0, 130.0, 90.0, 180.0, 120.0, 360.0], dtype=np.float64)
    _JOINT_LIMITS_CACHE = (q_min, q_max)
    return _JOINT_LIMITS_CACHE


def _json_default(obj: Any) -> Any:
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, (np.floating,)):
        return float(obj)
    if isinstance(obj, (np.integer,)):
        return int(obj)
    if isinstance(obj, (np.bool_,)):
        return bool(obj)
    if isinstance(obj, Path):
        return str(obj)
    return str(obj)


@dataclass
class QuyDao:
    """Quy dao dau but va goc khop trong bo nho (SI-mm-do)."""

    t_s: np.ndarray
    xyz_mm: np.ndarray
    rpy_deg: np.ndarray
    but_xuong: np.ndarray
    q_deg: Optional[np.ndarray] = None
    meta: Dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.t_s = np.ascontiguousarray(self.t_s, dtype=np.float64)
        self.xyz_mm = np.ascontiguousarray(self.xyz_mm, dtype=np.float64)
        self.rpy_deg = np.ascontiguousarray(self.rpy_deg, dtype=np.float64)
        self.but_xuong = np.ascontiguousarray(self.but_xuong, dtype=bool)
        if self.q_deg is not None:
            self.q_deg = np.ascontiguousarray(self.q_deg, dtype=np.float64)
        if self.meta is None:
            self.meta = {}
        elif not isinstance(self.meta, dict):
            self.meta = dict(self.meta)

    def __len__(self) -> int:
        return int(self.t_s.shape[0])

    def validate(
        self,
        *,
        check_consecutive_xyz: bool = False,
        check_joint_limits: bool = True,
    ) -> None:
        """Kiem tra toan ven hinh dang, kieu du lieu, thoi gian tang nghiem ngat va gioi han khop."""
        if self.t_s.ndim != 1:
            raise ValueError(f"t_s phai la mang 1 chieu (N,), nhan shape {self.t_s.shape}")
        n = int(self.t_s.shape[0])
        if n < 2:
            raise ValueError(f"QuyDao can it nhat 2 diem, nhan {n}")
        if not np.all(np.isfinite(self.t_s)):
            raise ValueError("t_s chua gia tri NaN hoac Inf")
        dt = np.diff(self.t_s)
        bad_dt = np.flatnonzero(dt <= 0.0)
        if len(bad_dt):
            i0 = int(bad_dt[0])
            raise ValueError(
                f"t_s khong tang nghiem ngat tai chi so {i0}->{i0 + 1}: "
                f"{self.t_s[i0]:.6f} -> {self.t_s[i0 + 1]:.6f}"
            )

        if self.xyz_mm.shape != (n, 3):
            raise ValueError(f"xyz_mm phai co shape ({n}, 3), nhan {self.xyz_mm.shape}")
        if not np.all(np.isfinite(self.xyz_mm)):
            raise ValueError("xyz_mm chua gia tri NaN hoac Inf")

        if self.rpy_deg.shape != (n, 3):
            raise ValueError(f"rpy_deg phai co shape ({n}, 3), nhan {self.rpy_deg.shape}")
        if not np.all(np.isfinite(self.rpy_deg)):
            raise ValueError("rpy_deg chua gia tri NaN hoac Inf")

        if self.but_xuong.shape != (n,):
            raise ValueError(f"but_xuong phai co shape ({n},), nhan {self.but_xuong.shape}")
        if self.but_xuong.dtype != np.bool_:
            raise ValueError(f"but_xuong phai co dtype bool, nhan {self.but_xuong.dtype}")

        if check_consecutive_xyz:
            step_norms = np.linalg.norm(np.diff(self.xyz_mm, axis=0), axis=1)
            bad_step = np.flatnonzero(step_norms <= 1e-9)
            if len(bad_step):
                i0 = int(bad_step[0])
                raise ValueError(
                    f"Hai diem lien tiep trung toa do XYZ tai chi so {i0}->{i0 + 1} "
                    f"(buoc {step_norms[i0]:.3e} mm)"
                )

        if self.q_deg is not None:
            if self.q_deg.shape != (n, 6):
                raise ValueError(f"q_deg phai co shape ({n}, 6), nhan {self.q_deg.shape}")
            if not np.all(np.isfinite(self.q_deg)):
                raise ValueError("q_deg chua gia tri NaN hoac Inf")
            if check_joint_limits:
                q_min, q_max = _get_joint_limits_deg()
                tol = 1e-6
                lo_viol = self.q_deg < (q_min[None, :] - tol)
                hi_viol = self.q_deg > (q_max[None, :] + tol)
                if np.any(lo_viol) or np.any(hi_viol):
                    bad = np.argwhere(lo_viol | hi_viol)[0]
                    r_i, j_i = int(bad[0]), int(bad[1])
                    raise ValueError(
                        f"q_deg[{r_i}, J{j_i + 1}] = {self.q_deg[r_i, j_i]:.4f} do "
                        f"vuot gioi han [{q_min[j_i]:.1f}, {q_max[j_i]:.1f}] do"
                    )

        if not isinstance(self.meta, dict):
            raise ValueError("meta phai la dict")

    def to_array_7col(self) -> np.ndarray:
        """Tra mang (N, 7) float64: [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg, t_s]."""
        return np.column_stack([self.xyz_mm, self.rpy_deg, self.t_s]).astype(np.float64, copy=False)

    def to_excel_rows(self, include_header: bool = False) -> List[List[Any]]:
        """Tra danh sach dong [x, y, z, rx, ry, rz, t] de doi chieu voi Excel cu (KHONG dung dieu khien)."""
        rows: List[List[Any]] = [
            [
                float(x),
                float(y),
                float(z),
                float(rx),
                float(ry),
                float(rz),
                float(t),
            ]
            for (x, y, z), (rx, ry, rz), t in zip(self.xyz_mm, self.rpy_deg, self.t_s)
        ]
        if include_header:
            return [list(EXCEL_HEADER), *rows]
        return rows

    def to_raw_d2(self) -> Dict[str, Any]:
        """Chuyen thanh dict raw_data de nap thang vao modules/trajectory.py:excel_cycle."""
        n_pts = int(len(self.t_s))
        total_len = (
            float(np.sum(np.linalg.norm(np.diff(self.xyz_mm, axis=0), axis=1)))
            if n_pts >= 2
            else 0.0
        )
        return {
            "input_P": self.xyz_mm.copy(),
            "input_RPY": self.rpy_deg.copy(),
            "input_rows": list(range(1, n_pts + 1)),
            "worksheet": "RAM_QUY_DAO",
            "xyz_columns": (0, 1, 2),
            "removed_duplicate_rows": [],
            "so_diem": n_pts,
            "chieu_dai_mm": total_len,
        }

    def tach_cac_phan(self) -> List[np.ndarray]:
        """Tai dung danh sach mang (Nk, 7) cua tung phan giong 1-1 cac file Excel cua tool cu."""
        parts_meta = self.meta.get("parts")
        if not parts_meta:
            return [self.to_array_7col()]
        full = self.to_array_7col()
        out: List[np.ndarray] = []
        for pm in parts_meta:
            i0 = int(pm["start_idx"])
            i1 = int(pm["end_idx"])
            t_off = float(pm.get("t_offset_s", 0.0))
            chunk = full[i0:i1].copy()
            if bool(pm.get("handoff_dedup", False)) and i0 > 0:
                handoff = full[i0 - 1 : i0].copy()
                chunk = np.vstack([handoff, chunk])
            chunk[:, 6] -= t_off
            out.append(chunk)
        return out

    def save_npz(self, path: str | Path) -> Path:
        """Luu QuyDao ra tep .npz nen (khong dung pickle)."""
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        q_arr = self.q_deg if self.q_deg is not None else np.zeros((0, 6), dtype=np.float64)
        meta_json = json.dumps(self.meta, ensure_ascii=False, default=_json_default)
        np.savez_compressed(
            p,
            t_s=self.t_s,
            xyz_mm=self.xyz_mm,
            rpy_deg=self.rpy_deg,
            but_xuong=self.but_xuong,
            has_q_deg=np.array(self.q_deg is not None, dtype=np.bool_),
            q_deg=q_arr,
            meta_json=np.array(meta_json),
        )
        return p

    luu_npz = save_npz

    @classmethod
    def load_npz(cls, path: str | Path) -> "QuyDao":
        """Doc QuyDao tu tep .npz da luu bang save_npz."""
        p = Path(path)
        with np.load(p, allow_pickle=False) as z:
            has_q = bool(np.asarray(z["has_q_deg"]).item())
            q_deg = np.asarray(z["q_deg"], dtype=np.float64) if has_q else None
            meta_raw = str(np.asarray(z["meta_json"]).item())
            meta = json.loads(meta_raw) if meta_raw else {}
            return cls(
                t_s=np.asarray(z["t_s"], dtype=np.float64),
                xyz_mm=np.asarray(z["xyz_mm"], dtype=np.float64),
                rpy_deg=np.asarray(z["rpy_deg"], dtype=np.float64),
                but_xuong=np.asarray(z["but_xuong"], dtype=bool),
                q_deg=q_deg,
                meta=meta,
            )

    @classmethod
    def doc_npz(cls, path: str | Path) -> "QuyDao":
        return cls.load_npz(path)


__all__ = ["EXCEL_HEADER", "QuyDao"]
