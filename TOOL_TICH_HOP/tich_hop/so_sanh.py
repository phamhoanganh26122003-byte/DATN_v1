"""Bộ chỉ số & đối chứng thống nhất cho TOOL_TICH_HOP (A3).

Dùng CHUNG một bộ chỉ số và quy trình phân tích cho cả:
1. Mô phỏng tuyến tính (`tich_hop.lqg.mo_phong.mo_phong_3_che_do`)
2. Telemetry thực nghiệm / giả lập (`run_*.jsonl`: type 21 schema 1/2, type 20 cũ)

Nguyên tắc:
- CHỈ dùng encoder + tín hiệu điều khiển (`q_ref`, `v_ref`, `q_enc`, `v_enc`, `u`, `xung_bu`).
- KHÔNG dùng IMU (bỏ qua hoàn toàn mọi trường `imu_*`, `acc_*`, `gyro_*` nếu gặp schema 1 cũ).
- "Rung ước lượng từ encoder" = phổ mật độ công suất PSD của sai lệch vận tốc khớp `e_v`
  trong dải tần 1–100 Hz (đỉnh tần số Hz và band RMS rad/s theo từng khớp).
- Kết quả mô phỏng luôn ghi rõ: "Mô hình tuyến tính, tham số k_nom/khối lượng giả định".
"""
from __future__ import annotations

import csv
import importlib.util
import json
from pathlib import Path
import sys
import threading
import types
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import welch

try:
    import pandas as pd  # type: ignore
except ImportError:  # pragma: no cover - fallback khi venv thieu pandas
    pd = None

from .lqg.gains import doc_he_so
from .lqg.mo_hinh import tcp_batch as _mo_hinh_tcp_batch_m
from .stm32_link import CHE_DO, decode_telem20, decode_telem21

REPO_ROOT = Path(__file__).resolve().parents[2]
TOOL_ROOT = Path(__file__).resolve().parents[1]
GIAO_DIEN_MOD_DIR = REPO_ROOT / "giao_dien_dieu_khien_stm32" / "modules"

GHI_CHU_MO_HINH = "Mô hình tuyến tính, tham số k_nom/khối lượng giả định"
NHAN_RUNG_ENCODER = "rung ước lượng từ encoder"
CAM_BIEN_CHUAN = "chi_encoder_khong_IMU"
TEN_KHOP: Tuple[str, ...] = ("J1", "J2", "J3", "J4", "J5", "J6")
TEN_CHE_DO_MO_HINH: Dict[int, str] = {0: "KHONG", 1: "LQR", 2: "LQG"}

_DH_LOCK = threading.RLock()
_DH_THUAN_MOD: Any = None


def _load_dh_thuan() -> Any:
    """Nạp chỉ-đọc module dh_thuan từ giao_dien_dieu_khien_stm32 không ghi __pycache__."""
    global _DH_THUAN_MOD
    if _DH_THUAN_MOD is not None:
        return _DH_THUAN_MOD
    with _DH_LOCK:
        if _DH_THUAN_MOD is not None:
            return _DH_THUAN_MOD
        if not GIAO_DIEN_MOD_DIR.is_dir():
            raise FileNotFoundError(f"Không tìm thấy thư mục modules: {GIAO_DIEN_MOD_DIR}")
        old_dwb = sys.dont_write_bytecode
        sys.dont_write_bytecode = True
        try:
            pkg_name = "_ag_gd_so_sanh"
            if pkg_name not in sys.modules:
                pkg = types.ModuleType(pkg_name)
                pkg.__path__ = [str(GIAO_DIEN_MOD_DIR)]
                sys.modules[pkg_name] = pkg
            for mod_name in ("thong_so_robot", "dh_thuan"):
                full_name = f"{pkg_name}.{mod_name}"
                if full_name not in sys.modules:
                    spec = importlib.util.spec_from_file_location(
                        full_name, str(GIAO_DIEN_MOD_DIR / f"{mod_name}.py")
                    )
                    if spec is None or spec.loader is None:
                        raise ImportError(f"Không nạp được {mod_name}.py")
                    mod = importlib.util.module_from_spec(spec)
                    sys.modules[full_name] = mod
                    spec.loader.exec_module(mod)
            _DH_THUAN_MOD = sys.modules[f"{pkg_name}.dh_thuan"]
            return _DH_THUAN_MOD
        finally:
            sys.dont_write_bytecode = old_dwb


def _fk_enc_mm(q_rad: np.ndarray, chunk: int = 16384) -> np.ndarray:
    """Tính tọa độ TCP (mm) từ góc khớp bằng đúng động học thuận giao_dien theo khối tiết kiệm RAM."""
    arr = np.asarray(q_rad, dtype=np.float64)
    if arr.ndim != 2 or arr.shape[1] != 6:
        raise ValueError(f"q_rad phải có dạng (N, 6), nhận {arr.shape}")
    n = len(arr)
    out = np.empty((n, 3), dtype=np.float64)
    dh_thuan = _load_dh_thuan()
    for start in range(0, n, chunk):
        end = min(n, start + chunk)
        out[start:end] = dh_thuan.fk_batch(arr[start:end])
    return out


def _fk_load_mm(q_rad: np.ndarray, chunk: int = 16384) -> np.ndarray:
    """Tính tọa độ TCP (mm) theo mô hình CAD physics_M2026 (dùng cho q_load mô phỏng)."""
    arr = np.asarray(q_rad, dtype=np.float64)
    if arr.ndim != 2 or arr.shape[1] != 6:
        raise ValueError(f"q_rad phải có dạng (N, 6), nhận {arr.shape}")
    n = len(arr)
    out = np.empty((n, 3), dtype=np.float64)
    for start in range(0, n, chunk):
        end = min(n, start + chunk)
        out[start:end] = 1000.0 * _mo_hinh_tcp_batch_m(arr[start:end])
    return out


def _norm_tcp_err_mm(fk_fn: Any, q_actual: np.ndarray, q_ref: np.ndarray, mask: np.ndarray, chunk: int = 16384) -> np.ndarray:
    """Tính chuẩn sai số TCP ||FK(q_actual) - FK(q_ref)||_2 (mm) trên các chỉ số mask theo từng khối."""
    idx = np.flatnonzero(mask)
    if len(idx) == 0:
        return np.zeros((0,), dtype=np.float64)
    out = np.empty(len(idx), dtype=np.float64)
    for start in range(0, len(idx), chunk):
        sl = idx[start : start + chunk]
        diff = fk_fn(q_actual[sl], chunk=chunk) - fk_fn(q_ref[sl], chunk=chunk)
        out[start : start + len(sl)] = np.linalg.norm(diff, axis=1)
    return out


def tinh_psd_ev_1_100hz(e_v: np.ndarray, fs: float) -> Tuple[List[float], List[float], np.ndarray, np.ndarray]:
    """Tính PSD của sai lệch vận tốc encoder `e_v` trong dải 1–100 Hz ("rung ước lượng từ encoder").

    Trả về `(peak_hz[6], band_rms[6], freqs_band, pxx_band[M, 6])`.
    """
    arr = np.asarray(e_v, dtype=np.float64)
    if arr.ndim != 2 or arr.shape[1] != 6 or len(arr) < 16 or not np.isfinite(fs) or fs <= 2.0:
        return [0.0] * 6, [0.0] * 6, np.zeros((0,), dtype=np.float64), np.zeros((0, 6), dtype=np.float64)

    nperseg = min(512, len(arr))
    peaks = np.zeros(6, dtype=np.float64)
    band_rms = np.zeros(6, dtype=np.float64)
    f_hi = min(100.0, 0.49 * float(fs))
    freqs_band = np.zeros((0,), dtype=np.float64)
    pxx_band = None

    for j in range(6):
        freqs, pxx = welch(arr[:, j], fs=float(fs), nperseg=nperseg, detrend="constant")
        mask = (freqs >= 1.0) & (freqs <= f_hi)
        if np.any(mask):
            fm = freqs[mask]
            pm = pxx[mask]
            if pxx_band is None:
                freqs_band = fm
                pxx_band = np.zeros((len(fm), 6), dtype=np.float64)
            pxx_band[:, j] = pm
            peaks[j] = float(fm[int(np.argmax(pm))])
            df = float(freqs[1] - freqs[0]) if len(freqs) > 1 else 1.0
            band_rms[j] = float(np.sqrt(np.sum(pm) * df))

    if pxx_band is None:
        pxx_band = np.zeros((0, 6), dtype=np.float64)
    return peaks.tolist(), band_rms.tolist(), freqs_band, pxx_band


def _safe_gradient(arr: np.ndarray, t_s: np.ndarray) -> np.ndarray:
    """Tính đạo hàm theo thời gian an toàn ngay cả khi có mẫu trùng thời gian nhẹ."""
    n = len(t_s)
    if n < 2:
        return np.zeros_like(arr, dtype=np.float64)
    dt = np.diff(t_s)
    if np.all(dt > 1e-9):
        return np.gradient(arr, t_s, axis=0)
    t_mono = t_s.astype(np.float64).copy()
    eps = 1e-6
    for i in range(1, n):
        if t_mono[i] <= t_mono[i - 1]:
            t_mono[i] = t_mono[i - 1] + eps
    return np.gradient(arr, t_mono, axis=0)


def _san_loc_khong_imu(meta: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    """Loại bỏ mọi khóa liên quan đến IMU khỏi metadata."""
    if not isinstance(meta, dict):
        return {}
    cam_tu_khoa = ("imu", "acc", "gyro")
    sach: Dict[str, Any] = {}
    for k, v in meta.items():
        kl = str(k).lower()
        if any(tu in kl for tu in cam_tu_khoa):
            continue
        sach[str(k)] = _san_loc_khong_imu(v) if isinstance(v, dict) else v
    return sach


def tinh_chi_so(
    t_s: np.ndarray,
    q_ref: np.ndarray,
    q_enc: np.ndarray,
    v_enc: np.ndarray,
    u: np.ndarray,
    xung_bu: np.ndarray,
    *,
    v_ref: Optional[np.ndarray] = None,
    but_xuong: Optional[np.ndarray] = None,
    q_load_sim: Optional[np.ndarray] = None,
    q_plan: Optional[np.ndarray] = None,
    v_plan: Optional[np.ndarray] = None,
) -> Dict[str, Any]:
    """Tính trọn bộ chỉ số thống nhất cho cả mô phỏng và log thật (chỉ dùng encoder, KHÔNG IMU).

    - Sai số khớp `e_q`, `e_v`: RMS và max trên miền bút xuống (`pd`) cho từng khớp J1..J6.
    - Sai số TCP từ encoder (`TCP_enc_RMS_mm`, `TCP_enc_max_mm`): FK từ `q_enc` so với `q_ref` lúc bút xuống.
    - Sai số TCP tải (`TCP_load_RMS_mm`, `TCP_load_max_mm`): có khi mô phỏng cung cấp `q_load_sim`, None nếu là log thật.
    - Tín hiệu điều khiển `u`: RMS và max trên toàn hành trình (rad).
    - `xung_bu_per_s`: tốc độ chuyển bước bù trung bình (STEP/s) trên toàn hành trình cho từng khớp.
    - Rung ước lượng từ encoder: PSD của `e_v[pd]` trong băng 1–100 Hz (đỉnh Hz và band RMS rad/s).
    """
    tt = np.asarray(t_s, dtype=np.float64)
    qr = np.asarray(q_ref, dtype=np.float64)
    qe = np.asarray(q_enc, dtype=np.float64)
    ve = np.asarray(v_enc, dtype=np.float64)
    uu = np.asarray(u, dtype=np.float64)
    xb = np.asarray(xung_bu, dtype=np.float64)

    n = len(tt)
    if n < 2:
        raise ValueError(f"Cần ít nhất 2 mẫu để tính chỉ số, nhận {n}")
    for name, arr in (("q_ref", qr), ("q_enc", qe), ("v_enc", ve), ("u", uu), ("xung_bu", xb)):
        if arr.shape != (n, 6):
            raise ValueError(f"{name} phải có shape ({n}, 6), nhận {arr.shape}")

    if v_ref is None:
        vr = _safe_gradient(qr, tt)
    else:
        vr = np.asarray(v_ref, dtype=np.float64)
        if vr.shape != (n, 6):
            raise ValueError(f"v_ref phải có shape ({n}, 6), nhận {vr.shape}")
        if not np.all(np.isfinite(vr)):
            vr = _safe_gradient(qr, tt)

    q_target = np.asarray(q_plan, dtype=np.float64) if q_plan is not None else qr
    v_target = np.asarray(v_plan, dtype=np.float64) if v_plan is not None else vr

    e_q = q_target - qe
    e_v = v_target - ve

    but_xuong_suy_dien = False
    if but_xuong is None:
        pd_mask = np.ones(n, dtype=bool)
        but_xuong_suy_dien = True
    else:
        pd_mask = np.asarray(but_xuong, dtype=bool).reshape(-1)
        if len(pd_mask) != n:
            raise ValueError(f"but_xuong phải dài {n}, nhận {len(pd_mask)}")
        if not np.any(pd_mask):
            pd_mask = np.ones(n, dtype=bool)
            but_xuong_suy_dien = True

    eq_pd = e_q[pd_mask]
    ev_pd = e_v[pd_mask]
    eq_rms = np.sqrt(np.mean(eq_pd**2, axis=0))
    eq_max = np.max(np.abs(eq_pd), axis=0)
    ev_rms = np.sqrt(np.mean(ev_pd**2, axis=0))
    ev_max = np.max(np.abs(ev_pd), axis=0)

    tcp_enc_err = _norm_tcp_err_mm(_fk_enc_mm, qe, qr, pd_mask)
    tcp_enc_rms = float(np.sqrt(np.mean(tcp_enc_err**2))) if len(tcp_enc_err) else 0.0
    tcp_enc_max = float(np.max(tcp_enc_err)) if len(tcp_enc_err) else 0.0

    tcp_load_rms: Optional[float] = None
    tcp_load_max: Optional[float] = None
    if q_load_sim is not None:
        ql = np.asarray(q_load_sim, dtype=np.float64)
        if ql.shape != (n, 6):
            raise ValueError(f"q_load_sim phải có shape ({n}, 6), nhận {ql.shape}")
        tcp_load_err = _norm_tcp_err_mm(_fk_load_mm, ql, qr, pd_mask)
        tcp_load_rms = float(np.sqrt(np.mean(tcp_load_err**2))) if len(tcp_load_err) else 0.0
        tcp_load_max = float(np.max(tcp_load_err)) if len(tcp_load_err) else 0.0

    dt_pos = np.diff(tt)
    dt_pos = dt_pos[dt_pos > 1e-9]
    fs_hz = 1.0 / float(np.median(dt_pos)) if len(dt_pos) else 100.0
    psd_peak_hz, psd_band_rms, _, _ = tinh_psd_ev_1_100hz(ev_pd, fs=fs_hz)

    dur_s = max(1e-6, float(tt[-1] - tt[0]))
    u_rms = np.sqrt(np.mean(uu**2, axis=0))
    u_max = np.max(np.abs(uu), axis=0)
    xung_bu_per_s = np.sum(np.abs(np.diff(xb, axis=0)), axis=0) / dur_s

    return {
        "TCP_enc_RMS_mm": tcp_enc_rms,
        "TCP_enc_max_mm": tcp_enc_max,
        "TCP_load_RMS_mm": tcp_load_rms,
        "TCP_load_max_mm": tcp_load_max,
        "e_q_RMS_rad": eq_rms.tolist(),
        "e_q_max_rad": eq_max.tolist(),
        "e_v_RMS_rad_s": ev_rms.tolist(),
        "e_v_max_rad_s": ev_max.tolist(),
        "u_RMS_rad": u_rms.tolist(),
        "u_max_rad": u_max.tolist(),
        "xung_bu_per_s": xung_bu_per_s.tolist(),
        "xung_bu_per_s_tong": float(np.sum(xung_bu_per_s)),
        "e_v_psd_peak_hz": psd_peak_hz,
        "e_v_psd_band_rms": psd_band_rms,
        "so_mau": int(n),
        "so_mau_but_xuong": int(np.sum(pd_mask)),
        "but_xuong_suy_dien": bool(but_xuong_suy_dien),
        "thoi_luong_s": dur_s,
        "fs_hz": float(fs_hz),
        "cam_bien": CAM_BIEN_CHUAN,
        "nhan_rung": NHAN_RUNG_ENCODER,
    }


def _suy_dien_but_xuong_tu_tcp(tcp_ref_mm: np.ndarray, z_nguong_mm: Optional[float] = None) -> np.ndarray:
    """Suy diễn mặt nạ bút xuống từ độ cao Z của `tcp_ref_mm` khi log không ghi sẵn trường `but_xuong`."""
    z = np.asarray(tcp_ref_mm[:, 2], dtype=np.float64)
    if z_nguong_mm is not None:
        return z <= float(z_nguong_mm)
    z_min = float(np.min(z))
    z_max = float(np.max(z))
    if z_max - z_min > 2.0:
        return z <= (0.5 * (z_min + z_max))
    return np.ones(len(z), dtype=bool)


def _parse_jsonl_row(row: Dict[str, Any], gains: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    """Chuẩn hóa một dòng telemetry type 20 / type 21 schema 1/2 (KHÔNG đọc dữ liệu IMU)."""
    if "metadata" in row or row.get("end") is True:
        return None
    rtype = row.get("type", row.get("kind"))
    if rtype == 21:
        if int(row.get("page", 0)) != 0:
            return None
        if "q_ref" in row and "q_enc" in row:
            return row
    if rtype == 20 and "yq" in row and "xq" in row:
        return row
    raw_hex = row.get("raw_payload_hex") or row.get("payload_hex") or row.get("payload")
    if isinstance(raw_hex, str) and rtype in (20, 21, "TELEM_CTRL", "TELEM"):
        raw_bytes = bytes.fromhex(raw_hex)
        if rtype == 20:
            return decode_telem20(raw_bytes)
        decoded = decode_telem21(raw_bytes, gains=gains)
        if int(decoded.get("page", 0)) != 0:
            return None
        return decoded
    return None


def doc_log_jsonl(
    path: str | Path,
    *,
    nhan: Optional[str] = None,
    bai: str = "",
    gains: Optional[Dict[str, Any]] = None,
    but_xuong: Optional[np.ndarray] = None,
    z_nguong_mm: Optional[float] = None,
) -> Dict[str, Any]:
    """Đọc file log `run_*.jsonl` (type 21 schema 1/2, type 20 cũ), bỏ qua hoàn toàn IMU và tính đủ bộ chỉ số."""
    file_path = Path(path)
    if not file_path.is_file():
        raise FileNotFoundError(f"Không tìm thấy file log: {file_path}")

    g = gains or doc_he_so()
    metadata: Dict[str, Any] = {}
    records: List[Dict[str, Any]] = []
    dong_loi = 0

    with file_path.open("r", encoding="utf-8", errors="replace") as fh:
        for raw_line in fh:
            s = raw_line.strip()
            if not s:
                continue
            try:
                row = json.loads(s)
            except (json.JSONDecodeError, ValueError):
                dong_loi += 1
                continue
            if not isinstance(row, dict):
                dong_loi += 1
                continue
            if "metadata" in row and not metadata:
                md = row.get("metadata")
                if isinstance(md, dict):
                    metadata = _san_loc_khong_imu(md)
                continue
            try:
                parsed = _parse_jsonl_row(row, g)
            except Exception:
                dong_loi += 1
                continue
            if parsed is not None:
                records.append(parsed)

    if not records:
        raise ValueError(f"File log {file_path.name} không có bản ghi telemetry type 20/21 page 0 hợp lệ")

    t_list: List[float] = []
    q_ref_list: List[List[float]] = []
    v_ref_list: List[List[float]] = []
    q_enc_list: List[List[float]] = []
    v_enc_list: List[List[float]] = []
    u_list: List[List[float]] = []
    xb_list: List[List[int]] = []
    bx_list: List[Optional[bool]] = []
    modes: List[int] = []
    ap_dungs: List[int] = []
    schemas: List[int] = []

    for rec in records:
        rtype = int(rec.get("type", 21))
        if rtype == 21:
            t_list.append(float(rec["t_us"]) * 1e-6)
            q_ref_list.append([float(x) for x in rec["q_ref"]])
            q_enc_list.append([float(x) for x in rec["q_enc"]])
            v_enc_list.append([float(x) for x in rec["v_enc"]])
            if "v_ref" in rec and rec["v_ref"] is not None:
                v_ref_list.append([float(x) for x in rec["v_ref"]])
            else:
                v_ref_list.append([float("nan")] * 6)
            u_list.append([float(x) for x in rec["u"]])
            xb_list.append([int(x) for x in rec["xung_bu"]])
            bx_list.append(bool(rec["but_xuong"]) if "but_xuong" in rec else None)
            modes.append(int(rec.get("mode", 0)))
            ap_dungs.append(int(rec.get("ap_dung", 0)))
            schemas.append(int(rec.get("schema", 1)))
        elif rtype == 20:
            t_list.append(float(rec["t_ms"]) * 1e-3)
            q_ref_list.append([float(x) for x in rec["xq"]])
            q_enc_list.append([float(x) for x in rec["yq"]])
            v_enc_list.append([float(x) for x in rec["yw"]])
            v_ref_list.append([float("nan")] * 6)
            u_list.append([float(x) for x in rec["u"]])
            xb_list.append([int(x) for x in rec["xung_bu"]])
            bx_list.append(bool(rec["but_xuong"]) if "but_xuong" in rec else None)
            lm = int(rec.get("legacy_mode", 0))
            modes.append(lm)
            ap_dungs.append(1 if lm else 0)
            schemas.append(0)

    t_s = np.asarray(t_list, dtype=np.float64)
    order = np.argsort(t_s, kind="mergesort")
    t_s = t_s[order]
    q_ref = np.asarray(q_ref_list, dtype=np.float64)[order]
    v_ref = np.asarray(v_ref_list, dtype=np.float64)[order]
    q_enc = np.asarray(q_enc_list, dtype=np.float64)[order]
    v_enc = np.asarray(v_enc_list, dtype=np.float64)[order]
    u_arr = np.asarray(u_list, dtype=np.float64)[order]
    xb_arr = np.asarray(xb_list, dtype=np.int64)[order]

    if not np.all(np.isfinite(v_ref)):
        v_ref = _safe_gradient(q_ref, t_s)

    if but_xuong is not None:
        pd_mask = np.asarray(but_xuong, dtype=bool).reshape(-1)
    elif all(x is not None for x in bx_list):
        pd_mask = np.asarray([bool(bx_list[i]) for i in order], dtype=bool)
    else:
        tcp_ref_mm = _fk_enc_mm(q_ref)
        pd_mask = _suy_dien_but_xuong_tu_tcp(tcp_ref_mm, z_nguong_mm=z_nguong_mm)

    chi_so = tinh_chi_so(
        t_s,
        q_ref,
        q_enc,
        v_enc,
        u_arr,
        xb_arr,
        v_ref=v_ref,
        but_xuong=pd_mask,
    )

    mode_val = int(np.median(modes)) if modes else int(metadata.get("ctrl_mode", 0))
    ad_val = int(np.median(ap_dungs)) if ap_dungs else int(metadata.get("ap_dung", 0))
    schema_val = int(np.median(schemas)) if schemas else int(metadata.get("schema", 2))
    bu_truoc_val = bool(metadata.get("bu_truoc", False))
    che_do_name = CHE_DO.get(mode_val, f"MODE_{mode_val}")

    e_q = q_ref - q_enc
    e_v = v_ref - v_enc

    return {
        "nhan": nhan or f"{file_path.stem} ({che_do_name})",
        "bai": bai or str(metadata.get("bai", "")),
        "nguon": "log_that",
        "duong_dan": str(file_path),
        "che_do": che_do_name,
        "mode": mode_val,
        "ap_dung": ad_val,
        "bu_truoc": bu_truoc_val,
        "schema": schema_val,
        "chi_so": chi_so,
        "du_lieu": {
            "t_s": t_s,
            "q_ref": q_ref,
            "v_ref": v_ref,
            "q_enc": q_enc,
            "v_enc": v_enc,
            "e_q": e_q,
            "e_v": e_v,
            "u": u_arr,
            "xung_bu": xb_arr,
            "but_xuong": pd_mask,
        },
        "dong_loi": int(dong_loi),
        "metadata": metadata,
        "ghi_chu": f"Log telemetry {CAM_BIEN_CHUAN} (schema={schema_val})",
    }


def tu_mo_phong(
    ket_qua_che_do: Dict[str, Any],
    *,
    nhan: str,
    bai: str = "",
    che_do: Optional[str] = None,
    bu_truoc: Optional[bool] = None,
    ghi_chu: str = GHI_CHU_MO_HINH,
) -> Dict[str, Any]:
    """Chuyển 1 mục kết quả từ `mo_phong_3_che_do` về cùng cấu trúc `LanChay` như log thật."""
    entry = ket_qua_che_do
    meta = _san_loc_khong_imu(entry.get("meta", {}))
    mode_val = int(entry.get("mode", 0))
    ad_val = int(entry.get("ap_dung", int(bool(mode_val))))
    bt_val = bool(meta.get("bu_truoc", False)) if bu_truoc is None else bool(bu_truoc)
    cd_name = che_do or TEN_CHE_DO_MO_HINH.get(mode_val, f"MODE_{mode_val}")

    du_lieu: Optional[Dict[str, np.ndarray]] = None
    if "t_s" in entry and "q_enc" in entry and "q_ref" in entry:
        t_s = np.asarray(entry["t_s"], dtype=np.float64)
        q_ref = np.asarray(entry["q_ref"], dtype=np.float64)
        v_ref = np.asarray(entry["v_ref"], dtype=np.float64) if "v_ref" in entry else None
        q_plan = np.asarray(entry["q_plan"], dtype=np.float64) if "q_plan" in entry else None
        v_plan = np.asarray(entry["v_plan"], dtype=np.float64) if "v_plan" in entry else None
        q_enc = np.asarray(entry["q_enc"], dtype=np.float64)
        v_enc = np.asarray(entry["v_enc"], dtype=np.float64)
        u_arr = np.asarray(entry["u"], dtype=np.float64)
        xb_arr = np.asarray(entry["xung_bu"], dtype=np.int64)
        pd_mask = np.asarray(entry["but_xuong"], dtype=bool) if "but_xuong" in entry else None
        q_load = np.asarray(entry["q_load_sim"], dtype=np.float64) if "q_load_sim" in entry else None
        chi_so = tinh_chi_so(
            t_s,
            q_ref,
            q_enc,
            v_enc,
            u_arr,
            xb_arr,
            v_ref=v_ref,
            but_xuong=pd_mask,
            q_load_sim=q_load,
            q_plan=q_plan,
            v_plan=v_plan,
        )
        du_lieu = {
            "t_s": t_s,
            "q_ref": q_ref,
            "v_ref": v_ref if v_ref is not None else _safe_gradient(q_ref, t_s),
            "q_enc": q_enc,
            "v_enc": v_enc,
            "e_q": np.asarray(entry.get("e_q", (q_plan if q_plan is not None else q_ref) - q_enc), dtype=np.float64),
            "e_v": np.asarray(entry.get("e_v", (v_plan if v_plan is not None else _safe_gradient(q_ref, t_s)) - v_enc), dtype=np.float64),
            "u": u_arr,
            "xung_bu": xb_arr,
            "but_xuong": pd_mask if pd_mask is not None else np.ones(len(t_s), dtype=bool),
        }
        if q_load is not None:
            du_lieu["q_load_sim"] = q_load
    else:
        # Fallback khi mo_phong_3_che_do chạy với luu_lich_su=False
        m = entry["metrics"]
        zeros6 = [0.0] * 6
        xung_bu_s = [float(x) for x in (m.get("extra_STEP_per_s") or zeros6)]
        u_rms = [float(x) for x in (m.get("u_RMS_rad") or zeros6)]
        u_max = [float(x) for x in (m.get("u_max_rad") or u_rms)]
        chi_so = {
            "TCP_enc_RMS_mm": float(m["TCP_enc_RMS_mm"]) if m.get("TCP_enc_RMS_mm") is not None else None,
            "TCP_enc_max_mm": float(m["TCP_enc_max_mm"]) if m.get("TCP_enc_max_mm") is not None else None,
            "TCP_load_RMS_mm": float(m["TCP_RMS_mm"]) if m.get("TCP_RMS_mm") is not None else None,
            "TCP_load_max_mm": float(m["TCP_max_mm"]) if m.get("TCP_max_mm") is not None else None,
            "e_q_RMS_rad": [float(x) for x in (m.get("e_q_RMS_rad") or zeros6)],
            "e_q_max_rad": [float(x) for x in (m.get("e_q_max_rad") or zeros6)],
            "e_v_RMS_rad_s": [float(x) for x in (m.get("e_v_RMS_rad_s") or zeros6)],
            "e_v_max_rad_s": [float(x) for x in (m.get("e_v_max_rad_s") or zeros6)],
            "u_RMS_rad": u_rms,
            "u_max_rad": u_max,
            "xung_bu_per_s": xung_bu_s,
            "xung_bu_per_s_tong": float(sum(xung_bu_s)),
            "e_v_psd_peak_hz": [float(x) for x in (m.get("e_v_psd_peak_hz") or zeros6)],
            "e_v_psd_band_rms": [float(x) for x in (m.get("e_v_psd_band_rms") or zeros6)],
            "so_mau": int(m.get("so_mau", 0) or 0),
            "so_mau_but_xuong": int(m.get("so_mau_but_xuong", 0) or 0),
            "but_xuong_suy_dien": False,
            "thoi_luong_s": float(m.get("thoi_luong_s", 0.0) or 0.0),
            "fs_hz": float(m.get("fs_hz", 1000.0) or 1000.0),
            "cam_bien": CAM_BIEN_CHUAN,
            "nhan_rung": NHAN_RUNG_ENCODER,
        }

    return {
        "nhan": nhan,
        "bai": bai,
        "nguon": "mo_phong",
        "duong_dan": "",
        "che_do": cd_name,
        "mode": mode_val,
        "ap_dung": ad_val,
        "bu_truoc": bt_val,
        "schema": None,
        "chi_so": chi_so,
        "du_lieu": du_lieu,
        "dong_loi": 0,
        "metadata": meta,
        "ghi_chu": ghi_chu,
    }


def _chuan_hoa_lan_chay(item: str | Path | Dict[str, Any]) -> Dict[str, Any]:
    if isinstance(item, (str, Path)):
        return doc_log_jsonl(item)
    if isinstance(item, dict) and "chi_so" in item:
        return item
    if isinstance(item, dict) and "metrics" in item and "mode" in item:
        mode_val = int(item.get("mode", 0))
        return tu_mo_phong(item, nhan=TEN_CHE_DO_MO_HINH.get(mode_val, f"MODE_{mode_val}"))
    raise TypeError(f"Không nhận diện được định dạng lần chạy: {type(item).__name__}")


def _tao_dong_bang(lc: Dict[str, Any]) -> Dict[str, Any]:
    cs = lc["chi_so"]
    eq_rms = np.asarray(cs["e_q_RMS_rad"], dtype=np.float64) * 1000.0
    eq_max = np.asarray(cs["e_q_max_rad"], dtype=np.float64) * 1000.0
    ev_rms = np.asarray(cs["e_v_RMS_rad_s"], dtype=np.float64)
    ev_max = np.asarray(cs["e_v_max_rad_s"], dtype=np.float64)
    u_rms = np.asarray(cs["u_RMS_rad"], dtype=np.float64) * 1000.0
    u_max = np.asarray(cs["u_max_rad"], dtype=np.float64) * 1000.0
    xb_s = np.asarray(cs["xung_bu_per_s"], dtype=np.float64)
    psd_pk = np.asarray(cs["e_v_psd_peak_hz"], dtype=np.float64)
    psd_rms = np.asarray(cs["e_v_psd_band_rms"], dtype=np.float64)

    row: Dict[str, Any] = {
        "nhan": lc["nhan"],
        "bai": lc.get("bai", ""),
        "nguon": lc.get("nguon", ""),
        "che_do": lc.get("che_do", ""),
        "mode": int(lc.get("mode", 0)),
        "ap_dung": int(lc.get("ap_dung", 0)),
        "bu_truoc": int(bool(lc.get("bu_truoc", False))),
        "schema": lc.get("schema", ""),
        "so_mau": int(cs.get("so_mau", 0)),
        "so_mau_but_xuong": int(cs.get("so_mau_but_xuong", 0)),
        "thoi_luong_s": round(float(cs.get("thoi_luong_s", 0.0)), 4),
        "fs_hz": round(float(cs.get("fs_hz", 0.0)), 2),
        "TCP_enc_RMS_mm": round(float(cs["TCP_enc_RMS_mm"]), 6) if cs.get("TCP_enc_RMS_mm") is not None else np.nan,
        "TCP_enc_max_mm": round(float(cs["TCP_enc_max_mm"]), 6) if cs.get("TCP_enc_max_mm") is not None else np.nan,
        "TCP_load_RMS_mm": round(float(cs["TCP_load_RMS_mm"]), 6) if cs.get("TCP_load_RMS_mm") is not None else np.nan,
        "TCP_load_max_mm": round(float(cs["TCP_load_max_mm"]), 6) if cs.get("TCP_load_max_mm") is not None else np.nan,
        "e_q_RMS_max_mrad": round(float(np.max(eq_rms)), 5),
        "e_q_max_mrad": round(float(np.max(eq_max)), 5),
        "e_v_RMS_max_rad_s": round(float(np.max(ev_rms)), 5),
        "e_v_max_rad_s": round(float(np.max(ev_max)), 5),
        "u_RMS_max_mrad": round(float(np.max(u_rms)), 5),
        "u_max_mrad": round(float(np.max(u_max)), 5),
        "xung_bu_per_s_tong": round(float(cs.get("xung_bu_per_s_tong", float(np.sum(xb_s)))), 3),
        "rung_enc_psd_peak_hz_J2": round(float(psd_pk[1]), 2),
        "rung_enc_psd_peak_hz_max": round(float(np.max(psd_pk)), 2),
        "rung_enc_psd_rms_max": round(float(np.max(psd_rms)), 6),
    }
    for idx, khop in enumerate(TEN_KHOP):
        row[f"e_q_RMS_{khop}_mrad"] = round(float(eq_rms[idx]), 5)
        row[f"e_q_max_{khop}_mrad"] = round(float(eq_max[idx]), 5)
        row[f"e_v_RMS_{khop}_rad_s"] = round(float(ev_rms[idx]), 5)
        row[f"e_v_max_{khop}_rad_s"] = round(float(ev_max[idx]), 5)
        row[f"u_RMS_{khop}_mrad"] = round(float(u_rms[idx]), 5)
        row[f"u_max_{khop}_mrad"] = round(float(u_max[idx]), 5)
        row[f"xung_bu_s_{khop}"] = round(float(xb_s[idx]), 3)
        row[f"rung_enc_peak_hz_{khop}"] = round(float(psd_pk[idx]), 2)
        row[f"rung_enc_band_rms_{khop}"] = round(float(psd_rms[idx]), 6)

    row["nhan_rung"] = cs.get("nhan_rung", NHAN_RUNG_ENCODER)
    row["cam_bien"] = cs.get("cam_bien", CAM_BIEN_CHUAN)
    row["ghi_chu"] = lc.get("ghi_chu", "")
    return row


def bang_so_sanh(
    cac_lan_chay: Iterable[str | Path | Dict[str, Any]],
    *,
    xuat_csv: Optional[str | Path] = None,
) -> Any:
    """Tạo bảng đối chứng thống nhất (DataFrame và tùy chọn xuất CSV) từ mô phỏng & log thật."""
    rows = [_tao_dong_bang(_chuan_hoa_lan_chay(item)) for item in cac_lan_chay]

    if xuat_csv is not None:
        csv_path = Path(xuat_csv)
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        if pd is not None:
            df_out = pd.DataFrame(rows)
            df_out.to_csv(csv_path, index=False, encoding="utf-8-sig")
            return df_out
        if rows:
            with csv_path.open("w", newline="", encoding="utf-8-sig") as fh:
                writer = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
                writer.writeheader()
                writer.writerows(rows)
        return rows

    if pd is not None:
        return pd.DataFrame(rows)
    return rows


def _lay_chi_so_giam_mau(n: int, max_diem: int) -> np.ndarray:
    if n <= max_diem or max_diem <= 0:
        return np.arange(n, dtype=np.int64)
    return np.unique(np.linspace(0, n - 1, max_diem, dtype=np.int64))


def ve_vao_ra_theo_khop(
    cac_lan_chay: Sequence[str | Path | Dict[str, Any]],
    out_path: str | Path,
    *,
    tieu_de: Optional[str] = None,
    max_diem: int = 5000,
    chi_but_xuong: bool = False,
) -> Path:
    """Vẽ hình tín hiệu vào/ra theo từng khớp J1..J6 (chỉ encoder, KHÔNG IMU):

    - Cột 1: Góc đặt `q_ref` vs góc đo encoder `q_enc` [độ]
    - Cột 2: Sai lệch khớp `e_q` [mrad] và lệnh bù `u` [mrad]
    - Cột 3: PSD sai lệch vận tốc `e_v` trong 1–100 Hz ("rung ước lượng từ encoder")
    """
    runs = [_chuan_hoa_lan_chay(item) for item in cac_lan_chay]
    runs_plot = [r for r in runs if isinstance(r.get("du_lieu"), dict)]
    if not runs_plot:
        raise ValueError("Không có lần chạy nào chứa chuỗi thời gian `du_lieu` để vẽ hình vào/ra theo khớp")

    save_path = Path(out_path)
    save_path.parent.mkdir(parents=True, exist_ok=True)

    fig, axes = plt.subplots(6, 3, figsize=(16.5, 19.5), dpi=150)
    colors = plt.rcParams["axes.prop_cycle"].by_key()["color"]

    ref_run = runs_plot[0]
    ref_dl = ref_run["du_lieu"]
    ref_t = np.asarray(ref_dl["t_s"], dtype=np.float64)
    ref_pd = np.asarray(ref_dl["but_xuong"], dtype=bool)
    if chi_but_xuong and np.any(ref_pd):
        idx_ref = np.flatnonzero(ref_pd)
    else:
        idx_ref = np.arange(len(ref_t), dtype=np.int64)
    sub_ref = idx_ref[_lay_chi_so_giam_mau(len(idx_ref), max_diem)]

    for j in range(6):
        ax_q, ax_eu, ax_psd = axes[j, 0], axes[j, 1], axes[j, 2]
        ax_q.plot(
            ref_t[sub_ref] - ref_t[sub_ref[0]],
            np.rad2deg(ref_dl["q_ref"][sub_ref, j]),
            "k--",
            lw=1.3,
            alpha=0.85,
            label="q_ref (đặt)" if j == 0 else None,
        )

        for r_idx, run in enumerate(runs_plot):
            dl = run["du_lieu"]
            t_arr = np.asarray(dl["t_s"], dtype=np.float64)
            pd_m = np.asarray(dl["but_xuong"], dtype=bool)
            idx_m = np.flatnonzero(pd_m) if (chi_but_xuong and np.any(pd_m)) else np.arange(len(t_arr), dtype=np.int64)
            sub = idx_m[_lay_chi_so_giam_mau(len(idx_m), max_diem)]
            t_rel = t_arr[sub] - t_arr[sub[0]]
            col = colors[r_idx % len(colors)]
            lbl = run["nhan"] if j == 0 else None

            ax_q.plot(t_rel, np.rad2deg(dl["q_enc"][sub, j]), color=col, lw=1.0, alpha=0.85, label=lbl)
            ax_eu.plot(t_rel, dl["e_q"][sub, j] * 1000.0, color=col, lw=1.0, alpha=0.88, label=f"{run['nhan']} e_q" if j == 0 else None)
            if np.any(np.abs(dl["u"][sub, j]) > 1e-12):
                ax_eu.plot(
                    t_rel,
                    dl["u"][sub, j] * 1000.0,
                    color=col,
                    lw=0.8,
                    ls=":",
                    alpha=0.8,
                    label=f"{run['nhan']} u" if j == 0 else None,
                )

            ev_use = dl["e_v"][pd_m] if np.any(pd_m) else dl["e_v"]
            dt_pos = np.diff(t_arr)
            dt_pos = dt_pos[dt_pos > 1e-9]
            fs_hz = 1.0 / float(np.median(dt_pos)) if len(dt_pos) else 100.0
            _, _, fb, pxx = tinh_psd_ev_1_100hz(ev_use, fs=fs_hz)
            if len(fb) > 0:
                ax_psd.semilogy(fb, np.maximum(pxx[:, j], 1e-16), color=col, lw=1.0, alpha=0.9, label=lbl)

        ax_q.set_ylabel(f"{TEN_KHOP[j]} [độ]")
        ax_eu.set_ylabel(f"{TEN_KHOP[j]} [mrad]")
        ax_psd.set_ylabel("PSD [(rad/s)²/Hz]")
        for ax in (ax_q, ax_eu, ax_psd):
            ax.grid(True, alpha=0.28)
        if j == 0:
            ax_q.set_title("Đầu vào q_ref vs Đầu ra encoder q_enc")
            ax_eu.set_title("Sai lệch e_q & lệnh điều khiển u (encoder)")
            ax_psd.set_title(f"PSD e_v 1–100 Hz ({NHAN_RUNG_ENCODER})")
            ax_q.legend(fontsize=7.5, loc="best")
            ax_eu.legend(fontsize=6.5, loc="best", ncol=2)
            ax_psd.legend(fontsize=7.5, loc="best")
        if j == 5:
            ax_q.set_xlabel("Thời gian [s]")
            ax_eu.set_xlabel("Thời gian [s]")
            ax_psd.set_xlabel("Tần số [Hz]")

    title_str = tieu_de or f"Đối chứng tín hiệu vào/ra theo từng khớp J1..J6 (chỉ encoder, không IMU)"
    fig.suptitle(title_str, fontsize=13, fontweight="bold", y=0.995)
    fig.text(
        0.5,
        0.004,
        f"Lưu ý: Chỉ sử dụng encoder ({NHAN_RUNG_ENCODER}). Kết quả mô phỏng dựa trên: {GHI_CHU_MO_HINH}.",
        ha="center",
        fontsize=9,
        color="#333333",
    )
    fig.tight_layout(rect=(0.0, 0.015, 1.0, 0.985))
    fig.savefig(save_path, dpi=150)
    plt.close(fig)
    return save_path


def ve_so_sanh_12_bai(
    rows_wide: Sequence[Dict[str, Any]] | Any,
    out_path: str | Path,
    *,
    tieu_de: Optional[str] = None,
) -> Path:
    """Vẽ biểu đồ tổng hợp 12 bài × 6 cấu hình (KHONG / LQR v2 / LQG_v2_fw × Không/Có bù trước)."""
    if pd is not None and isinstance(rows_wide, pd.DataFrame):
        rows = rows_wide.to_dict(orient="records")
    else:
        rows = list(rows_wide)
    if not rows:
        raise ValueError("Không có dữ liệu để vẽ biểu đồ 12 bài")

    save_path = Path(out_path)
    save_path.parent.mkdir(parents=True, exist_ok=True)

    labels = [f"{r['id']}\n({r['co_chu_mm']:.0f}mm)" for r in rows]
    x = np.arange(len(rows), dtype=np.float64)

    series = [
        ("KHONG_TCP_RMS_mm", "KHONG", "#7f8c8d"),
        ("LQR_v2_TCP_RMS_mm", "LQR v2", "#2980b9"),
        ("LQG_v2_fw_TCP_RMS_mm", "LQG_v2_fw(tau=0)", "#8e44ad"),
        ("KHONG_BT_TCP_RMS_mm", "KHONG + BT", "#27ae60"),
        ("LQR_v2_BT_TCP_RMS_mm", "LQR v2 + BT", "#16a085"),
        ("LQG_v2_fw_BT_TCP_RMS_mm", "LQG_v2_fw(tau=0) + BT", "#d35400"),
    ]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(16.0, 9.5), dpi=150, gridspec_kw={"height_ratios": [2.2, 1.0]})
    width = 0.13
    offsets = (np.arange(len(series)) - 0.5 * (len(series) - 1)) * width
    for off, (col_name, disp, color) in zip(offsets, series):
        vals = [float(r[col_name]) for r in rows]
        ax1.bar(x + off, vals, width=width * 0.94, label=disp, color=color, alpha=0.92)

    ax1.set_xticks(x)
    ax1.set_xticklabels(labels, fontsize=8.5)
    ax1.set_ylabel("TCP load RMS [mm]")
    ax1.set_title("Sai số TCP tải lúc bút xuống trên 12 bài chuẩn sau lập lịch giao_dien (6 cấu hình)")
    ax1.grid(True, axis="y", alpha=0.3)
    ax1.legend(ncol=3, fontsize=8.5, loc="upper right")

    giam_pct = [float(r.get("giam_BT_pct", 0.0)) for r in rows]
    enc_bt = [float(r.get("LQG_v2_fw_BT_TCP_enc_RMS_mm", 0.0)) for r in rows]
    ax2_twin = ax2.twinx()
    ax2.bar(x - 0.18, giam_pct, width=0.34, color="#2ecc71", alpha=0.85, label="Giảm TCP load nhờ Bù trước (%)")
    ax2_twin.plot(x + 0.18, enc_bt, "o-", color="#c0392b", lw=1.6, label="TCP_enc RMS (LQG_v2_fw+BT) [mm]")
    ax2.set_xticks(x)
    ax2.set_xticklabels([r["id"] for r in rows], fontsize=9)
    ax2.set_ylabel("Mức giảm do Bù trước [%]")
    ax2_twin.set_ylabel("TCP_enc RMS [mm]", color="#c0392b")
    ax2.grid(True, axis="y", alpha=0.3)
    h1, l1 = ax2.get_legend_handles_labels()
    h2, l2 = ax2_twin.get_legend_handles_labels()
    ax2.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=8.5)

    fig.suptitle(
        tieu_de or "Đối chứng 12 bài chuẩn V42.4 (Sau lập lịch thực tế giao_dien, không IMU)",
        fontsize=13,
        fontweight="bold",
        y=0.985,
    )
    fig.text(
        0.5,
        0.008,
        f"Lưu ý quan trọng: {GHI_CHU_MO_HINH}. Đánh giá rung bằng PSD e_v 1–100 Hz ({NHAN_RUNG_ENCODER}).",
        ha="center",
        fontsize=9.5,
        color="#222222",
    )
    fig.tight_layout(rect=(0.0, 0.025, 1.0, 0.96))
    fig.savefig(save_path, dpi=150)
    plt.close(fig)
    return save_path
