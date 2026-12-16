"""Khảo sát chế độ 'Viết nhanh nhất' (TOPP + S-curve theo giới hạn thật STM32, bỏ trần 29 000) — LENH_ANTIGRAVITY_10.

Quét 15 bài (A, HOA, HOA QUẢ, B1..B12) trên V42.5 (ti_le_chu_viet=True):
- Đánh giá dt=10ms / 20ms, S-curve T_J = 0.1/0.2/0.5s, trần bút trên giấy 20/40/60 mm/s và không trần;
- Kiểm MOVE Python 2a + C oracle (`move_oracle.dll`), cung s (|dZ|<=0.02, |dXY|<=0.05), B1 Z, IK, tilt <= 45°;
- Kiểm băng thông UART 460 800 baud 8N1 & mô phỏng hàng đợi 16 ô (QUEUE_CAP=16);
- Mô phỏng rung C-fast (không/có bù trước) cho A, HOA, HOA QUẢ (tất cả ứng viên) và 12 bài (chính + êm hơn + gốc).

Xuất: TOOL_TICH_HOP/results/A2_viet_nhanh_nhat.csv
"""
from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
import sys

sys.dont_write_bytecode = True

import argparse
import csv
import ctypes
import gc
import math
from pathlib import Path
import subprocess
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

TOOL_ROOT = Path(__file__).resolve().parents[1]
RESULTS_DIR = TOOL_ROOT / "results"
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from scripts.chay_so_sanh_12_bai import _BoTichLuyChiSo, _chia_khoi_theo_thoi_gian  # noqa: E402
from scripts.kiem_lenh09c_cung_s_va_b1 import CASES  # noqa: E402
from tich_hop.dieu_khien import (  # noqa: E402
    CAP_AMAX_RPS2,
    CAP_VMAX_RPS,
    DEFAULT_AMAX_RPS2,
    DEFAULT_BAUDRATE,
    DEFAULT_VMAX_RPS,
    PEN_DOWN_S_DXY_MAX_MM,
    PEN_DOWN_S_DZ_MAX_MM,
    SCALES_STEP_PER_DEG,
    _lap_lich_fit_timing_da_phan,
    _load_giao_dien_modules,
    _normalize_axis_limits,
    kiem_tra_quy_dao,
    tao_quy_dao_kem_hien_thi,
)
from tich_hop.kiem_move_firmware import kiem_tra_points_firmware  # noqa: E402
from tich_hop.lap_lich_khong_deu import do_sai_so_but_xuong_theo_s, lap_ke_hoach_khong_deu  # noqa: E402
from tich_hop.lqg.gains import DEFAULT_LQG_V2_HEADER, DEFAULT_LQR_HEADER, doc_he_so, doc_he_so_lqr  # noqa: E402
from tich_hop.lqg.mo_phong import mo_phong_3_che_do  # noqa: E402

ORACLE_DLL_PATH = RESULTS_DIR / "codex_tang_toc_20261215" / "move_oracle.dll"

# Tham số khung dây UART thực tế (đo từ protocol.py, main.c, telemetry21.h):
# SOF(2) + kind(1) + seq(1) + len(2) + payload(N) + CRC16(2) = 8 + N byte; 8N1 = 10 bit/byte
UART_WIRE_BYTES_PER_S: float = DEFAULT_BAUDRATE / 10.0  # 46 080 B/s
MOVE_FRAME_BYTES: int = 8 + 28  # 36 B
ACK_FRAME_BYTES: int = 8  # 8 B
TELEM21_FRAME_BYTES: int = 8 + 116  # 124 B (200 Hz page0 + 50 Hz page1 ở mode=2)
STATUS_FRAME_BYTES: int = 8 + 57  # 65 B (~20 Hz)

CANDIDATES_CORE: List[Tuple[str, float, Optional[float], Optional[float]]] = [
    ("TOPP_dt10_max", 0.01, None, None),
    ("TOPP_dt20_max", 0.02, None, None),
    ("TOPP_SC01_dt20", 0.02, 0.1, None),
    ("TOPP_SC02_dt20", 0.02, 0.2, None),
    ("TOPP_SC05_dt20", 0.02, 0.5, None),
    ("TOPP_v60_dt20", 0.02, None, 60.0),
    ("TOPP_v40_dt20", 0.02, None, 40.0),
    ("TOPP_v20_dt20", 0.02, None, 20.0),
]

CANDIDATES_B12: List[Tuple[str, float, Optional[float], Optional[float]]] = [
    ("TOPP_dt10_max", 0.01, None, None),
    ("TOPP_dt20_max", 0.02, None, None),
    ("TOPP_SC01_dt20", 0.02, 0.1, None),
    ("TOPP_SC02_dt20", 0.02, 0.2, None),
    ("TOPP_v40_dt20", 0.02, None, 40.0),
]

VIB_B_KEYS = {"fit_timing_50_10", "TOPP_dt10_max", "TOPP_SC01_dt20"}


class _OracleC:
    def __init__(self, dll_path: Path = ORACLE_DLL_PATH) -> None:
        self.dll = ctypes.CDLL(str(dll_path))
        ptr = ctypes.POINTER(ctypes.c_int32)
        self.dll.move_oracle.argtypes = [ctypes.c_uint32, ptr, ptr, ptr, ctypes.c_int, ptr]
        self.dll.move_oracle.restype = ctypes.c_int
        self._ptr = ptr

    def count_errors(self, kh: Any) -> int:
        base = np.rint(kh.points[0, 1:7] * np.asarray(SCALES_STEP_PER_DEG)).astype(np.int32)
        rates = np.zeros(6, dtype=np.int32)
        out = np.zeros(6, dtype=np.int32)
        errs = 0
        for idx, (us, tgt) in enumerate(kh.segments):
            t_arr = np.asarray(tgt, dtype=np.int32)
            r = self.dll.move_oracle(
                int(us),
                base.ctypes.data_as(self._ptr),
                rates.ctypes.data_as(self._ptr),
                t_arr.ctypes.data_as(self._ptr),
                1 if idx > 0 else 0,
                out.ctypes.data_as(self._ptr),
            )
            if r != 0:
                errs += 1
            base = t_arr
            rates = out.copy()
        return errs

    def count_errors_points(self, points: np.ndarray, chunk: int = 50_000) -> int:
        if len(points) < 2:
            return 0
        scales = np.asarray(SCALES_STEP_PER_DEG, dtype=np.float64)
        base = np.rint(points[0, 1:7] * scales).astype(np.int32)
        rates = np.zeros(6, dtype=np.int32)
        out = np.zeros(6, dtype=np.int32)
        errs = 0
        has_prev = 0
        for s0 in range(0, len(points) - 1, chunk):
            s1 = min(len(points) - 1, s0 + chunk)
            dts = np.rint(np.diff(points[s0 : s1 + 1, 0]) * 1_000_000.0).astype(np.int64)
            tgts = np.rint(points[s0 + 1 : s1 + 1, 1:7] * scales).astype(np.int32)
            for idx_local in range(len(dts)):
                t_arr = tgts[idx_local]
                r = self.dll.move_oracle(
                    int(dts[idx_local]),
                    base.ctypes.data_as(self._ptr),
                    rates.ctypes.data_as(self._ptr),
                    t_arr.ctypes.data_as(self._ptr),
                    has_prev,
                    out.ctypes.data_as(self._ptr),
                )
                if r != 0:
                    errs += 1
                base = t_arr
                rates[:] = out
                has_prev = 1
        return errs


def _kiem_bang_thong_tu_tong(n_seg: int, min_dt_us: int, mods: Dict[str, Any]) -> Dict[str, Any]:
    proto = mods["protocol"]
    if n_seg == 0 or min_dt_us <= 0:
        return {
            "move_rate_max_hz": 0.0,
            "tx_bps_peak": 0.0,
            "tx_util_pct": 0.0,
            "rx_bps_mode2_peak": 0.0,
            "rx_util_pct_mode2": 0.0,
            "q16_underrun": 0,
            "q16_overflow": 0,
            "ok": False,
        }
    max_move_hz = 1_000_000.0 / float(max(1, min_dt_us))
    tx_bps = max_move_hz * float(MOVE_FRAME_BYTES)
    rx_bps_mode2 = (
        max_move_hz * float(ACK_FRAME_BYTES)
        + 250.0 * float(TELEM21_FRAME_BYTES)
        + 20.0 * float(STATUS_FRAME_BYTES)
    )
    tx_pct = 100.0 * tx_bps / UART_WIRE_BYTES_PER_S
    rx_pct = 100.0 * rx_bps_mode2 / UART_WIRE_BYTES_PER_S

    q_mcu = 0
    sent = 0
    underrun = 0
    overflow = 0
    b0 = proto.compute_lookahead_queue_pacing_batch(q_mcu, 0, n_seg - sent, queue_cap=proto.QUEUE_CAP)
    q_mcu += b0
    sent += b0
    while sent < n_seg:
        q_mcu -= 1
        if q_mcu <= 0 and sent < n_seg:
            underrun += 1
        nb = proto.compute_lookahead_queue_pacing_batch(q_mcu, 0, n_seg - sent, queue_cap=proto.QUEUE_CAP)
        if nb > 0:
            q_mcu += nb
            sent += nb
        if q_mcu > proto.QUEUE_CAP:
            overflow += 1
    ok = (tx_pct <= 90.0) and (rx_pct <= 90.0) and (underrun == 0) and (overflow == 0)
    return {
        "move_rate_max_hz": round(max_move_hz, 2),
        "tx_bps_peak": round(tx_bps, 1),
        "tx_util_pct": round(tx_pct, 2),
        "rx_bps_mode2_peak": round(rx_bps_mode2, 1),
        "rx_util_pct_mode2": round(rx_pct, 2),
        "q16_underrun": int(underrun),
        "q16_overflow": int(overflow),
        "ok": bool(ok),
    }


def _kiem_bang_thong_va_hang_doi(segments: Sequence[Tuple[int, Sequence[int]]], mods: Dict[str, Any]) -> Dict[str, Any]:
    if not segments:
        return _kiem_bang_thong_tu_tong(0, 0, mods)
    min_dt_us = min(int(us) for us, _ in segments)
    return _kiem_bang_thong_tu_tong(len(segments), min_dt_us, mods)


def _tilt_max_deg(kh: Any, mods: Dict[str, Any]) -> float:
    adv = (kh.info or {}).get("an_toan_nang_cao")
    if isinstance(adv, dict) and adv.get("tilt_max_deg") is not None:
        return float(adv["tilt_max_deg"])
    dh = mods["dh_thuan"]
    q_rad = np.radians(kh.points[:, 1:7])
    step = max(1, len(q_rad) // 2000)
    T = dh.fk_batch(np.ascontiguousarray(q_rad[::step], dtype=np.float64), return_full=True)
    nz = np.clip(-T[:, 2, 2], -1.0, 1.0)
    return float(np.max(np.degrees(np.arccos(nz)))) if len(nz) else 0.0


def _mo_phong_rung_tu_arrays(
    t_arr: np.ndarray,
    q_rad: np.ndarray,
    pd_arr: np.ndarray,
    g2: Dict[str, Any],
    lqr2: Dict[str, Any],
    *,
    bu_truoc: bool,
    chunk_s: float = 15.0,
) -> Dict[str, float]:
    keep = np.concatenate([[True], np.diff(t_arr) > 1e-9])
    if not np.all(keep):
        t_arr = np.ascontiguousarray(t_arr[keep], dtype=np.float64)
        q_rad = np.ascontiguousarray(q_rad[keep], dtype=np.float64)
        pd_arr = np.ascontiguousarray(pd_arr[keep], dtype=bool)
    dur = float(t_arr[-1] - t_arr[0])
    if dur <= chunk_s + 1e-6:
        gc.collect()
        res = mo_phong_3_che_do(
            q_rad, t_arr, gains=g2, lqr_gains=lqr2, but_xuong=pd_arr,
            bu_truoc=bu_truoc, use_tau_lqg=False, quantize=True,
            delay_s=0.00048, luu_lich_su=False, use_c_fast=True,
        )
        return {
            "khong_rms": float(res["KHONG"]["metrics"]["TCP_RMS_mm"]),
            "khong_psd": float(max(res["KHONG"]["metrics"]["e_v_psd_band_rms"])),
            "lqg_rms": float(res["LQG"]["metrics"]["TCP_RMS_mm"]),
            "lqg_psd": float(max(res["LQG"]["metrics"]["e_v_psd_band_rms"])),
        }

    ranges = _chia_khoi_theo_thoi_gian(t_arr, pd_arr, max_chunk_s=chunk_s)
    k_sq, g_sq, n_pd_tot = 0.0, 0.0, 0
    k_psd, g_psd = 0.0, 0.0
    for _ci, (a, b) in enumerate(ranges):
        if int(b) - int(a) + 1 < 3:
            continue
        tc = np.ascontiguousarray(t_arr[a : b + 1] - float(t_arr[a]), dtype=np.float64)
        pdc = np.ascontiguousarray(pd_arr[a : b + 1], dtype=bool)
        qc = np.ascontiguousarray(q_rad[a : b + 1], dtype=np.float64)
        n_pd_c = max(1, int(round(float(tc[-1]) * 1000.0 * max(0.05, float(np.mean(pdc))))))
        gc.collect()
        res = mo_phong_3_che_do(
            qc, tc, gains=g2, lqr_gains=lqr2,
            but_xuong=pdc, bu_truoc=bu_truoc, use_tau_lqg=False,
            quantize=True, delay_s=0.00048, luu_lich_su=False, use_c_fast=True,
        )
        mk = res["KHONG"]["metrics"]
        mg = res["LQG"]["metrics"]
        if mk["TCP_RMS_mm"] is not None:
            k_sq += (float(mk["TCP_RMS_mm"]) ** 2) * n_pd_c
            g_sq += (float(mg["TCP_RMS_mm"]) ** 2) * n_pd_c
            k_psd = max(k_psd, float(max(mk["e_v_psd_band_rms"])))
            g_psd = max(g_psd, float(max(mg["e_v_psd_band_rms"])))
            n_pd_tot += n_pd_c
        del res, tc, pdc, qc
        gc.collect()
    return {
        "khong_rms": float(math.sqrt(k_sq / max(1, n_pd_tot))),
        "khong_psd": float(k_psd),
        "lqg_rms": float(math.sqrt(g_sq / max(1, n_pd_tot))),
        "lqg_psd": float(g_psd),
    }


def _tach_du_lieu_d2(
    points_goc: np.ndarray,
    but_xuong_planned: np.ndarray,
    phase_points: Tuple[int, int, int],
    *,
    max_vib_s: Optional[float] = None,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    n1, n2, _ = phase_points
    i0 = max(0, int(n1) - 1) if n2 > 0 else 0
    i1 = min(len(points_goc), i0 + int(n2)) if n2 > 0 else len(points_goc)
    pts = points_goc[i0:i1]
    pd_arr = np.asarray(but_xuong_planned[i0:i1], dtype=bool)
    t_arr = np.asarray(pts[:, 0] - float(pts[0, 0]), dtype=np.float64)
    if max_vib_s is not None and float(t_arr[-1] - t_arr[0]) > float(max_vib_s) + 1e-6:
        pd_hits = np.flatnonzero(pd_arr)
        s0_w = max(0, int(pd_hits[0]) - 10) if len(pd_hits) else 0
        t0_w = float(t_arr[s0_w])
        s1_w = int(np.searchsorted(t_arr, t0_w + float(max_vib_s), side="right"))
        s1_w = max(min(len(t_arr), s1_w), min(len(t_arr), s0_w + 50))
        pts = pts[s0_w:s1_w]
        pd_arr = pd_arr[s0_w:s1_w]
        t_arr = t_arr[s0_w:s1_w] - float(t_arr[s0_w])
    return (
        np.ascontiguousarray(t_arr, dtype=np.float64),
        np.ascontiguousarray(np.radians(pts[:, 1:7]), dtype=np.float64),
        np.ascontiguousarray(pd_arr, dtype=bool),
    )


def _mo_phong_rung_chunked(
    kh: Any,
    g2: Dict[str, Any],
    lqr2: Dict[str, Any],
    *,
    bu_truoc: bool,
    chunk_s: float = 15.0,
    max_vib_s: Optional[float] = None,
) -> Dict[str, float]:
    t_arr, q_rad, pd_arr = _tach_du_lieu_d2(
        kh.points_goc, kh.but_xuong_planned, kh.phase_points, max_vib_s=max_vib_s
    )
    return _mo_phong_rung_tu_arrays(
        t_arr, q_rad, pd_arr, g2, lqr2, bu_truoc=bu_truoc, chunk_s=chunk_s
    )


def _v_giay_stats_points(points_goc: np.ndarray, but_xuong_planned: np.ndarray, phase_points: Tuple[int, int, int], dh: Any) -> Tuple[float, float]:
    n1, n2, _ = phase_points
    i0 = max(0, int(n1) - 1) if n2 > 0 else 0
    i1 = min(len(points_goc), i0 + int(n2)) if n2 > 0 else len(points_goc)
    pts = points_goc[i0:i1]
    pd = np.asarray(but_xuong_planned[i0:i1], dtype=bool)
    if len(pts) < 2:
        return 0.0, 0.0
    v_chunks: List[np.ndarray] = []
    chunk = 40_000
    for s0 in range(0, len(pts) - 1, chunk):
        s1 = min(len(pts), s0 + chunk + 1)
        p_sub = pts[s0:s1]
        pd_sub = pd[s0:s1]
        xyz = np.asarray(dh.fk_batch(np.ascontiguousarray(np.radians(p_sub[:, 1:7]), dtype=np.float64), return_full=False), dtype=np.float64)
        dt = np.diff(p_sub[:, 0])
        dxyz = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
        mask = pd_sub[:-1] & pd_sub[1:]
        if np.any(mask):
            v_chunks.append(dxyz[mask] / np.maximum(dt[mask], 1e-9))
    if not v_chunks:
        return 0.0, 0.0
    v_all = np.concatenate(v_chunks)
    return float(np.percentile(v_all, 95.0)), float(np.max(v_all))


def _v_giay_stats(kh: Any, dh: Any) -> Tuple[float, float]:
    return _v_giay_stats_points(kh.points_goc, kh.but_xuong_planned, kh.phase_points, dh)


def main() -> int:
    ap = argparse.ArgumentParser(description="Khảo sát Viết nhanh nhất 15 bài")
    ap.add_argument("--only-case", type=str, default=None, help="Chỉ chạy 1 bài và append vào CSV")
    args = ap.parse_args()

    out_csv = RESULTS_DIR / "A2_viet_nhanh_nhat.csv"
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    fields = [
        "bai_id", "chuoi", "u_mm", "ung_vien", "che_do", "dt_us", "so_phan", "so_move",
        "d2_s", "tong_s", "he_so_nhanh_d2", "he_so_nhanh_tong",
        "v_giay_p95_mm_s", "v_giay_max_mm_s",
        "fw_py_loi", "fw_oracle_c_loi",
        "max_dz_s_mm", "max_dxy_s_mm", "dat_cung_s",
        "b1_z_mm", "ik_loi", "tilt_max_deg",
        "tx_util_pct", "rx_util_pct_mode2", "q16_underrun", "q16_overflow", "bang_thong_ok",
        "khong_noBT_rms_mm", "khong_noBT_psd", "lqg_noBT_rms_mm", "lqg_noBT_psd",
        "khong_BT_rms_mm", "khong_BT_psd", "lqg_BT_rms_mm", "lqg_BT_psd",
        "rms_BT_tang_pct_vs_fit", "psd_BT_tang_pct_vs_fit",
        "dat_tat_ca_cong", "ghi_chu_mo_phong",
    ]

    def _load_existing() -> Tuple[List[Dict[str, Any]], Dict[Tuple[str, float], List[Dict[str, Any]]], set[str]]:
        r_list: List[Dict[str, Any]] = []
        c_map: Dict[Tuple[str, float], List[Dict[str, Any]]] = {}
        d_ids: set[str] = set()
        if out_csv.is_file():
            with out_csv.open("r", encoding="utf-8-sig", newline="") as fh:
                prev_rows = list(csv.DictReader(fh))
            by_bid: Dict[str, List[Dict[str, Any]]] = {}
            for r0 in prev_rows:
                by_bid.setdefault(str(r0["bai_id"]), []).append(r0)
            for bid_c, txt_c, u_c in CASES:
                exp_n = 1 + len(CANDIDATES_CORE if bid_c in ("A", "HOA", "HOA_QUA") else CANDIDATES_B12)
                got = by_bid.get(bid_c, [])
                if len(got) == exp_n:
                    r_list.extend(got)
                    d_ids.add(bid_c)
                    c_map[(str(txt_c), float(u_c))] = got
        return r_list, c_map, d_ids

    def _flush_csv(r_all: List[Dict[str, Any]]) -> None:
        with out_csv.open("w", encoding="utf-8-sig", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=fields)
            w.writeheader()
            w.writerows(r_all)

    # Chế độ điều phối cha: chạy mỗi bài chưa xong trong 1 subprocess độc lập để giải phóng 100% RAM OS
    if args.only_case is None:
        t_all = time.perf_counter()
        rows, cache_by_key, done_ids = _load_existing()
        if done_ids:
            print(f"RESUME: giữ {len(rows)} dòng của {sorted(done_ids)} từ {out_csv.name}", flush=True)
        for bid, text, u in CASES:
            if bid in done_ids:
                continue
            key_case = (str(text), float(u))
            if bid not in ("A", "HOA", "HOA_QUA") and key_case in cache_by_key:
                cached_rows = cache_by_key[key_case]
                allowed_names = {"fit_timing_50_10"} | {c[0] for c in CANDIDATES_B12}
                copied_rows: List[Dict[str, Any]] = []
                for r_src in cached_rows:
                    if r_src["ung_vien"] not in allowed_names:
                        continue
                    r_dup = dict(r_src)
                    r_dup["bai_id"] = bid
                    src_tag = r_src.get("ghi_chu_mo_phong", "full")
                    r_dup["ghi_chu_mo_phong"] = f"{src_tag};reuse:{r_src['bai_id']}"
                    copied_rows.append(r_dup)
                rows.extend(copied_rows)
                _flush_csv(rows)
                print(f"[{bid}] tái sử dụng {len(copied_rows)} dòng từ {cached_rows[0]['bai_id']}", flush=True)
                continue
            subprocess.run([sys.executable, str(Path(__file__).resolve()), "--only-case", bid], check=True)
            rows, cache_by_key, done_ids = _load_existing()
        print(f"DONE {len(rows)} rows -> {out_csv} in {time.perf_counter() - t_all:.1f}s")
        return 0

    mods = _load_giao_dien_modules()
    dh = mods["dh_thuan"]
    oracle = _OracleC()
    g2 = doc_he_so(DEFAULT_LQG_V2_HEADER)
    lqr2 = doc_he_so_lqr(DEFAULT_LQR_HEADER)
    rows, cache_by_key, done_ids = _load_existing()
    t_all = time.perf_counter()

    for bid, text, u in CASES:
        if bid != args.only_case:
            continue
        if bid in done_ids:
            return 0
        key_case = (str(text), float(u))
        if bid not in ("A", "HOA", "HOA_QUA") and key_case in cache_by_key:
            cached_rows = cache_by_key[key_case]
            allowed_names = {"fit_timing_50_10"} | {c[0] for c in CANDIDATES_B12}
            copied_rows: List[Dict[str, Any]] = []
            for r_src in cached_rows:
                if r_src["ung_vien"] not in allowed_names:
                    continue
                r_dup = dict(r_src)
                r_dup["bai_id"] = bid
                src_tag = r_src.get("ghi_chu_mo_phong", "full")
                r_dup["ghi_chu_mo_phong"] = f"{src_tag};reuse:{r_src['bai_id']}"
                copied_rows.append(r_dup)
            rows.extend(copied_rows)
            _flush_csv()
            print(f"[{bid}] tái sử dụng {len(copied_rows)} dòng từ {cached_rows[0]['bai_id']} (cùng '{text}', u={u})", flush=True)
            continue

        t0_c = time.perf_counter()
        case_rows: List[Dict[str, Any]] = []
        qd, ht = tao_quy_dao_kem_hien_thi(text, co_chu_mm=u, cfg={"phien_ban_xu_ly_anh": "V42.5", "ti_le_chu_viet": True})
        b1_info = ht.get("b1") or {}
        b1_z_val = float((b1_info.get("z_mm") or {}).get("max", -1.0)) if b1_info.get("z_mm") else float((qd.meta.get("compose_summary") or {}).get("b1_z_max_mm", -1.0))
        ik_loi = int(((qd.meta or {}).get("ik") or {}).get("n_failed", 0) or 0)

        # Baseline fit_timing 50/10 tiết kiệm RAM (gọi _lap_lich_fit_timing_da_phan và giải phóng mảng lớn trước khi C-fast)
        traj_m = mods["trajectory"]
        r_fit_raw, a_fit_raw = traj_m.motor_limits_to_steps(DEFAULT_VMAX_RPS, DEFAULT_AMAX_RPS2)
        rates_fit = _normalize_axis_limits(r_fit_raw, "V max STEP/s")
        accels_fit = _normalize_axis_limits(a_fit_raw, "A max STEP/s²")
        checked_raw, dur_fit_tup, pts_fit_tup, bt_fit_arr, split_fit, _ = _lap_lich_fit_timing_da_phan(
            mods=mods, qd_use=qd, rates=rates_fit, accels=accels_fit, dt_us_cfg=20000
        )
        fit_d2 = float(dur_fit_tup[1])
        fit_tot = float(checked_raw[-1, 0])
        cac_dt_fit = split_fit.get("cac_dt_us") or [20000]
        fit_dt_us = int(max(int(x) for x in cac_dt_fit))
        fit_min_dt_us = int(min(int(x) for x in cac_dt_fit))
        fit_so_phan = int(split_fit.get("so_phan", 1) or 1)
        fit_so_move = int(len(checked_raw) - 1)
        fit_dz_s = float(split_fit.get("max_dz_s_mm", 0.0))
        fit_dxy_s = float(split_fit.get("max_dxy_s_mm", 0.0))
        fit_dat_cs = bool(fit_dz_s <= PEN_DOWN_S_DZ_MAX_MM and fit_dxy_s <= PEN_DOWN_S_DXY_MAX_MM)
        c_err_fit = oracle.count_errors_points(checked_raw)
        # Kiểm Python 2a theo lát 50 000 điểm để tránh cấp phát > 25 MB lúc commit thấp
        py_err_fit = 0
        for s0_p in range(0, len(checked_raw) - 1, 50_000):
            s1_p = min(len(checked_raw), s0_p + 50_001)
            fw_chunk = kiem_tra_points_firmware(
                checked_raw[s0_p:s1_p], SCALES_STEP_PER_DEG,
                step_limit_hz=rates_fit, accel_limit_hz_s=accels_fit,
                kiem_tra_dung_cuoi=(s1_p == len(checked_raw)),
            )
            py_err_fit += int(fw_chunk.so_loi)
        bt_fit = _kiem_bang_thong_tu_tong(fit_so_move, fit_min_dt_us, mods)
        q_step_tilt = max(1, len(checked_raw) // 2000)
        T_fit = mods["dh_thuan"].fk_batch(np.ascontiguousarray(np.radians(checked_raw[::q_step_tilt, 1:7]), dtype=np.float64), return_full=True)
        tilt_fit = float(np.max(np.degrees(np.arccos(np.clip(-T_fit[:, 2, 2], -1.0, 1.0)))))
        del T_fit
        vg95_fit, vgmax_fit = _v_giay_stats_points(checked_raw, bt_fit_arr, pts_fit_tup, dh)
        fit_vib_win = 120.0 if fit_d2 > 2800.0 else None
        t_fit_v, q_fit_v, pd_fit_v = _tach_du_lieu_d2(
            checked_raw, bt_fit_arr, pts_fit_tup, max_vib_s=fit_vib_win
        )
        del checked_raw, bt_fit_arr
        gc.collect()
        vib_fit_no = _mo_phong_rung_tu_arrays(t_fit_v, q_fit_v, pd_fit_v, g2, lqr2, bu_truoc=False, chunk_s=30.0)
        vib_fit_bt = _mo_phong_rung_tu_arrays(t_fit_v, q_fit_v, pd_fit_v, g2, lqr2, bu_truoc=True, chunk_s=30.0)
        fit_bt_rms_ref = vib_fit_bt["lqg_rms"]
        fit_bt_psd_ref = vib_fit_bt["lqg_psd"]
        del t_fit_v, q_fit_v, pd_fit_v
        gc.collect()

        row_fit = {
            "bai_id": bid, "chuoi": text, "u_mm": u, "ung_vien": "fit_timing_50_10", "che_do": "fit_timing",
            "dt_us": fit_dt_us, "so_phan": fit_so_phan, "so_move": fit_so_move,
            "d2_s": round(fit_d2, 2), "tong_s": round(fit_tot, 2), "he_so_nhanh_d2": 1.0, "he_so_nhanh_tong": 1.0,
            "v_giay_p95_mm_s": round(vg95_fit, 2), "v_giay_max_mm_s": round(vgmax_fit, 2),
            "fw_py_loi": py_err_fit, "fw_oracle_c_loi": int(c_err_fit),
            "max_dz_s_mm": round(fit_dz_s, 5), "max_dxy_s_mm": round(fit_dxy_s, 5),
            "dat_cung_s": fit_dat_cs,
            "b1_z_mm": round(b1_z_val, 4), "ik_loi": ik_loi, "tilt_max_deg": round(tilt_fit, 2),
            "tx_util_pct": bt_fit["tx_util_pct"], "rx_util_pct_mode2": bt_fit["rx_util_pct_mode2"],
            "q16_underrun": bt_fit["q16_underrun"], "q16_overflow": bt_fit["q16_overflow"], "bang_thong_ok": bt_fit["ok"],
            "khong_noBT_rms_mm": round(vib_fit_no["khong_rms"], 5), "khong_noBT_psd": round(vib_fit_no["khong_psd"], 5),
            "lqg_noBT_rms_mm": round(vib_fit_no["lqg_rms"], 5), "lqg_noBT_psd": round(vib_fit_no["lqg_psd"], 5),
            "khong_BT_rms_mm": round(vib_fit_bt["khong_rms"], 5), "khong_BT_psd": round(vib_fit_bt["khong_psd"], 5),
            "lqg_BT_rms_mm": round(vib_fit_bt["lqg_rms"], 5), "lqg_BT_psd": round(vib_fit_bt["lqg_psd"], 5),
            "rms_BT_tang_pct_vs_fit": 0.0, "psd_BT_tang_pct_vs_fit": 0.0,
            "dat_tat_ca_cong": bool(py_err_fit == 0 and c_err_fit == 0 and fit_dat_cs and bt_fit["ok"] and ik_loi == 0 and tilt_fit <= 45.0),
            "ghi_chu_mo_phong": "fit_vib_window_120s" if fit_vib_win is not None else "full",
        }
        case_rows.append(row_fit)
        print(f"[{bid}] fit_timing_50_10 ({row_fit['ghi_chu_mo_phong']}): d2={fit_d2:.2f}s tot={fit_tot:.2f}s move={fit_so_move} c_err={c_err_fit} bt_rms={fit_bt_rms_ref:.4f} psd={fit_bt_psd_ref:.4f}", flush=True)

        cands = CANDIDATES_CORE if bid in ("A", "HOA", "HOA_QUA") else CANDIDATES_B12
        for cname, dt_s, tj, vpap in cands:
            kh = lap_ke_hoach_khong_deu(
                qd, bat_co=True, dt_s=dt_s, v_max_rps=CAP_VMAX_RPS, a_max_rps2=CAP_AMAX_RPS2,
                auto_nang_dt=False, max_segments_file=0, t_giat_s=tj, v_giay_max_mm_s=vpap, bu_truoc=False,
            )
            n_seg_cand = int(kh.n_segments)
            cand_ok = bool(kh.ok)
            c_err = oracle.count_errors(kh) if n_seg_cand > 0 else -1
            fw_py = kiem_tra_points_firmware(kh.points, SCALES_STEP_PER_DEG, step_limit_hz=kh.max_rate, accel_limit_hz_s=kh.max_accel) if kh.n_points > 1 else None
            py_loi = int(fw_py.so_loi) if fw_py is not None else -1
            nu = (kh.info or {}).get("non_uniform", {})
            dz_s = float(nu.get("max_dz_but_xuong_mm", 99.0))
            dxy_s = float(nu.get("max_dxy_but_xuong_mm", 99.0))
            dat_cs = bool(dz_s <= PEN_DOWN_S_DZ_MAX_MM and dxy_s <= PEN_DOWN_S_DXY_MAX_MM)
            bt_info = _kiem_bang_thong_va_hang_doi(kh.segments, mods)
            tilt_deg = _tilt_max_deg(kh, mods) if kh.n_points > 1 else 99.0
            vg95, vgmax = _v_giay_stats(kh, dh) if kh.n_points > 1 else (0.0, 0.0)
            d2_s = float(kh.phase_durations_s[1])
            tot_s = float(kh.duration_s)
            dt_us_cand = int(kh.dt_us_thuc_te)

            run_vib = (bid in ("A", "HOA", "HOA_QUA")) or (cname in VIB_B_KEYS)
            kh.segments.clear()
            kh.prepacked_payloads.clear()
            gc.collect()
            if run_vib and cand_ok:
                vno = _mo_phong_rung_chunked(kh, g2, lqr2, bu_truoc=False, chunk_s=30.0, max_vib_s=None)
                vbt = _mo_phong_rung_chunked(kh, g2, lqr2, bu_truoc=True, chunk_s=30.0, max_vib_s=None)
                rms_tang = 100.0 * (vbt["lqg_rms"] / fit_bt_rms_ref - 1.0) if fit_bt_rms_ref > 0 else 0.0
                psd_tang = 100.0 * (vbt["lqg_psd"] / fit_bt_psd_ref - 1.0) if fit_bt_psd_ref > 0 else 0.0
                note_vib = "full"
            else:
                vno = {"khong_rms": math.nan, "khong_psd": math.nan, "lqg_rms": math.nan, "lqg_psd": math.nan}
                vbt = {"khong_rms": math.nan, "khong_psd": math.nan, "lqg_rms": math.nan, "lqg_psd": math.nan}
                rms_tang, psd_tang = math.nan, math.nan
                note_vib = "no_vib"

            dat_all = bool(cand_ok and py_loi == 0 and c_err == 0 and dat_cs and bt_info["ok"] and ik_loi == 0 and tilt_deg <= 45.0)
            case_rows.append({
                "bai_id": bid, "chuoi": text, "u_mm": u, "ung_vien": cname, "che_do": "lap_lich_khong_deu",
                "dt_us": dt_us_cand, "so_phan": 1, "so_move": n_seg_cand,
                "d2_s": round(d2_s, 2), "tong_s": round(tot_s, 2),
                "he_so_nhanh_d2": round(fit_d2 / max(d2_s, 1e-6), 2),
                "he_so_nhanh_tong": round(fit_tot / max(tot_s, 1e-6), 2),
                "v_giay_p95_mm_s": round(vg95, 2), "v_giay_max_mm_s": round(vgmax, 2),
                "fw_py_loi": py_loi, "fw_oracle_c_loi": int(c_err),
                "max_dz_s_mm": round(dz_s, 5), "max_dxy_s_mm": round(dxy_s, 5), "dat_cung_s": dat_cs,
                "b1_z_mm": round(b1_z_val, 4), "ik_loi": ik_loi, "tilt_max_deg": round(tilt_deg, 2),
                "tx_util_pct": bt_info["tx_util_pct"], "rx_util_pct_mode2": bt_info["rx_util_pct_mode2"],
                "q16_underrun": bt_info["q16_underrun"], "q16_overflow": bt_info["q16_overflow"], "bang_thong_ok": bt_info["ok"],
                "khong_noBT_rms_mm": "" if math.isnan(vno["khong_rms"]) else round(vno["khong_rms"], 5),
                "khong_noBT_psd": "" if math.isnan(vno["khong_psd"]) else round(vno["khong_psd"], 5),
                "lqg_noBT_rms_mm": "" if math.isnan(vno["lqg_rms"]) else round(vno["lqg_rms"], 5),
                "lqg_noBT_psd": "" if math.isnan(vno["lqg_psd"]) else round(vno["lqg_psd"], 5),
                "khong_BT_rms_mm": "" if math.isnan(vbt["khong_rms"]) else round(vbt["khong_rms"], 5),
                "khong_BT_psd": "" if math.isnan(vbt["khong_psd"]) else round(vbt["khong_psd"], 5),
                "lqg_BT_rms_mm": "" if math.isnan(vbt["lqg_rms"]) else round(vbt["lqg_rms"], 5),
                "lqg_BT_psd": "" if math.isnan(vbt["lqg_psd"]) else round(vbt["lqg_psd"], 5),
                "rms_BT_tang_pct_vs_fit": "" if math.isnan(rms_tang) else round(rms_tang, 2),
                "psd_BT_tang_pct_vs_fit": "" if math.isnan(psd_tang) else round(psd_tang, 2),
                "dat_tat_ca_cong": dat_all,
                "ghi_chu_mo_phong": note_vib,
            })
            print(
                f"  {cname:16s}: ok={dat_all} seg={n_seg_cand:5d} dt={dt_us_cand//1000:2d}ms "
                f"d2={d2_s:6.2f}s ({fit_d2/max(d2_s,1e-6):4.1f}x) c_err={c_err} dZ={dz_s:.4f} dXY={dxy_s:.4f}",
                flush=True,
            )
            del kh
            gc.collect()
        rows.extend(case_rows)
        _flush_csv(rows)
        print(f"  -> Xong {bid} trong {time.perf_counter() - t0_c:.1f}s (checkpoint {len(rows)} dòng)", flush=True)

    _flush_csv(rows)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
