"""Chạy đối chứng 12 bài chuẩn V42.4 (A3):
12 bài chuẩn -> QuyDao (ghep_chu) -> Lập lịch giao_dien (fit_timing, đúng robot chạy)
-> Mô phỏng 3 chế độ KHONG / LQR v2 / LQG_v2_fw(tau=0) × (Không / Có bù trước)
-> Xuất results/A3_so_sanh_12_bai.csv, A3_so_sanh_12_bai_chi_tiet.csv, A3_meta.json, hình PNG.

Lưu ý: Kết quả mô phỏng dựa trên "Mô hình tuyến tính, tham số k_nom/khối lượng giả định".
Cảm biến đánh giá: chỉ dùng encoder (KHÔNG IMU); rung ước lượng từ PSD(e_v) 1-100 Hz.
"""
from __future__ import annotations

import argparse
import csv
import gc
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
sys.dont_write_bytecode = True

import numpy as np

SCRIPT_PATH = Path(__file__).resolve()
TOOL_ROOT = SCRIPT_PATH.parents[1]
RESULTS_DIR = TOOL_ROOT / "results"
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from scripts.kiem_12_bai_a1 import BAI_CHUAN_12  # noqa: E402
from tich_hop.lqg.gains import DEFAULT_LQG_V2_HEADER, DEFAULT_LQR_HEADER, doc_he_so, doc_he_so_lqr  # noqa: E402
from tich_hop.lqg.mo_phong import mo_phong_3_che_do  # noqa: E402
from tich_hop.so_sanh import (  # noqa: E402
    CAM_BIEN_CHUAN,
    GHI_CHU_MO_HINH,
    NHAN_RUNG_ENCODER,
    bang_so_sanh,
    tinh_chi_so,
    tu_mo_phong,
    ve_so_sanh_12_bai,
    ve_vao_ra_theo_khop,
)

# 6 cấu hình bắt buộc của A3 (lưu ý firmware nhận tau=NULL nên LQG chạy chế độ use_tau_lqg=False)
CAU_HINH_6: Tuple[Tuple[str, str, bool, int], ...] = (
    ("KHONG", "KHONG", False, 0),
    ("LQR_v2", "LQR", False, 1),
    ("LQG_v2_fw", "LQG", False, 2),
    ("KHONG_BT", "KHONG", True, 0),
    ("LQR_v2_BT", "LQR", True, 1),
    ("LQG_v2_fw_BT", "LQG", True, 2),
)


def _lap_lich_bai(qd: Any, *, v_rps: float = 50.0, a_rps2: float = 50.0) -> Tuple[Any, int]:
    """Lập lịch đúng theo giao_dien (fit_timing); tự nâng dt_s nếu bài rất dài chạm ngưỡng 100k mẫu."""
    from tich_hop.dieu_khien import kiem_tra_quy_dao

    for dt_s in (0.03, 0.04, 0.05, 0.06):
        kh = kiem_tra_quy_dao(
            qd,
            v_max_rps=float(v_rps),
            a_max_rps2=float(a_rps2),
            dt_s=float(dt_s),
            che_do_lap_lich="fit_timing",
            bu_truoc=False,
        )
        if kh.ok:
            return kh, int(round(dt_s * 1_000_000))
    raise RuntimeError(f"Lập lịch thất bại trên cả 4 mức dt_s: {kh.issues}")


def _chuan_bi_mot_bai_ra_file(
    bid: str,
    phien_ban_yc: str,
    v_rps: float,
    a_rps2: float,
    out_npz: Path,
) -> None:
    """Chạy ghép chữ + lập lịch cho 1 bài rồi xuất .npz/.json (dùng trong subprocess để trả RAM cho HĐH)."""
    from tich_hop.ghep_chu import tao_quy_dao

    by_id = {b[0]: b for b in BAI_CHUAN_12}
    if bid not in by_id:
        raise KeyError(f"Không tìm thấy bài {bid}")
    _, chuoi, co = by_id[bid]
    cfg_xla = {"phien_ban_xu_ly_anh": phien_ban_yc} if phien_ban_yc else None
    qd = tao_quy_dao(chuoi, co_chu_mm=co, cfg=cfg_xla)
    ver_that = str(qd.meta.get("phien_ban_xu_ly_anh", "")) if isinstance(qd.meta, dict) else ""
    sha1_xla = qd.meta.get("sha1_xu_ly_anh") if isinstance(qd.meta, dict) else None
    if phien_ban_yc and ver_that and ver_that != phien_ban_yc:
        raise RuntimeError(f"Phiên bản thực tế từ qd.meta ({ver_that}) không khớp yêu cầu ({phien_ban_yc}) ở bài {bid}")

    so_phan = len(qd.tach_cac_phan())
    so_diem_goc = len(qd.t_s)
    kh, dt_us_sched = _lap_lich_bai(qd, v_rps=v_rps, a_rps2=a_rps2)

    n1, n2, _ = kh.phase_points
    i_d2_start = max(0, int(n1) - 1) if n2 > 0 else 0
    i_d2_end = min(len(kh.points), i_d2_start + int(n2)) if n2 > 0 else len(kh.points)
    t_sched = np.ascontiguousarray(kh.points[i_d2_start:i_d2_end, 0] - float(kh.points[i_d2_start, 0]), dtype=np.float64)
    q_sched_rad = np.ascontiguousarray(np.radians(kh.points[i_d2_start:i_d2_end, 1:7]), dtype=np.float64)
    pd_sched = np.ascontiguousarray(kh.but_xuong_planned[i_d2_start:i_d2_end], dtype=bool)

    out_npz.parent.mkdir(parents=True, exist_ok=True)
    np.savez(out_npz, t_sched=t_sched, q_sched_rad=q_sched_rad, pd_sched=pd_sched)
    meta_out = {
        "id": bid,
        "chuoi": chuoi,
        "co_chu_mm": float(co),
        "so_phan": int(so_phan),
        "so_diem_goc": int(so_diem_goc),
        "n_points": int(kh.n_points),
        "duration_s": float(kh.duration_s),
        "n_segments": int(kh.n_segments),
        "ok": bool(kh.ok),
        "dt_us_sched": int(dt_us_sched),
        "ver_that": ver_that,
        "sha1_xu_ly_anh": sha1_xla,
    }
    out_npz.with_suffix(".json").write_text(json.dumps(meta_out, ensure_ascii=False), encoding="utf-8")


def _chia_khoi_theo_thoi_gian(
    t_sched: np.ndarray,
    pd_sched: np.ndarray,
    max_chunk_s: float = 25.0,
) -> List[Tuple[int, int]]:
    """Chia chỉ số lưới lập lịch thành các khối <= max_chunk_s, ưu tiên cắt tại điểm bút nhấc (~pd)."""
    n = len(t_sched)
    if n <= 2 or float(t_sched[-1] - t_sched[0]) <= max_chunk_s:
        return [(0, n - 1)]

    ranges: List[Tuple[int, int]] = []
    i0 = 0
    while i0 < n - 1:
        t_limit = float(t_sched[i0]) + max_chunk_s
        if t_limit >= float(t_sched[-1]) - 1e-6:
            ranges.append((i0, n - 1))
            break
        i_max = int(np.searchsorted(t_sched, t_limit, side="right")) - 1
        i_max = max(i0 + 2, min(n - 2, i_max))
        # Tìm điểm bút nhấc trong cửa sổ 5 giây cuối của khối để tránh cắt giữa nét viết
        t_soft = max(float(t_sched[i0]) + 5.0, float(t_sched[i_max]) - 5.0)
        i_soft = max(i0 + 2, int(np.searchsorted(t_sched, t_soft, side="left")))
        pen_up_cand = [idx for idx in range(i_max, i_soft - 1, -1) if not bool(pd_sched[idx])]
        i1 = pen_up_cand[0] if pen_up_cand else i_max
        ranges.append((i0, i1))
        i0 = i1
    return ranges


class _BoTichLuyChiSo:
    """Tổng hợp chính xác thống kê trên nhiều khối mô phỏng về đúng chuẩn `chi_so` của `so_sanh.py`."""

    def __init__(self, key_prefix: str, sim_key: str, bu_truoc: bool, mode: int) -> None:
        self.key_prefix = key_prefix
        self.sim_key = sim_key
        self.bu_truoc = bool(bu_truoc)
        self.mode = int(mode)
        self.ap_dung = int(bool(mode))
        self.n_total = 0
        self.n_pd = 0
        self.dur_s = 0.0
        self.fs_hz = 1000.0
        self.tcp_enc_sq_sum = 0.0
        self.tcp_enc_max = 0.0
        self.tcp_load_sq_sum = 0.0
        self.tcp_load_max = 0.0
        self.eq_sq_sum = np.zeros(6, dtype=np.float64)
        self.eq_max = np.zeros(6, dtype=np.float64)
        self.ev_sq_sum = np.zeros(6, dtype=np.float64)
        self.ev_max = np.zeros(6, dtype=np.float64)
        self.u_sq_sum = np.zeros(6, dtype=np.float64)
        self.u_max = np.zeros(6, dtype=np.float64)
        self.xung_bu_sum = np.zeros(6, dtype=np.float64)
        self.psd_sq_sum = np.zeros(6, dtype=np.float64)
        self.psd_peak_hz = np.zeros(6, dtype=np.float64)
        self.psd_peak_score = np.full(6, -1.0, dtype=np.float64)
        self.psd_n_pd = 0
        self.c_fast_used = True

    def cong_them(self, entry: Dict[str, Any], t_core_rel: float, skip_first_sample: bool) -> None:
        t_s = np.asarray(entry["t_s"], dtype=np.float64)
        tol = 1e-9
        mask_core = (t_s > t_core_rel + tol) if skip_first_sample else (t_s >= t_core_rel - tol)
        idx = np.flatnonzero(mask_core)
        if len(idx) < 2:
            return

        t_c = t_s[idx]
        q_ref_c = entry["q_ref"][idx]
        v_ref_c = entry["v_ref"][idx]
        q_plan_c = entry["q_plan"][idx] if "q_plan" in entry else None
        v_plan_c = entry["v_plan"][idx] if "v_plan" in entry else None
        q_enc_c = entry["q_enc"][idx]
        v_enc_c = entry["v_enc"][idx]
        u_c = entry["u"][idx]
        xb_c = entry["xung_bu"][idx]
        pd_c = entry["but_xuong"][idx]
        q_load_c = entry["q_load_sim"][idx]

        if "meta" in entry and isinstance(entry["meta"], dict):
            self.c_fast_used = self.c_fast_used and bool(entry["meta"].get("c_fast_used", False))

        n_c = len(t_c)
        dur_c = max(1e-6, float(t_c[-1] - t_c[0]))

        cs: Optional[Dict[str, Any]] = None
        for lan in range(7):
            try:
                cs = tinh_chi_so(
                    t_c,
                    q_ref_c,
                    q_enc_c,
                    v_enc_c,
                    u_c,
                    xb_c,
                    v_ref=v_ref_c,
                    but_xuong=pd_c,
                    q_load_sim=q_load_c,
                    q_plan=q_plan_c,
                    v_plan=v_plan_c,
                )
                break
            except MemoryError:
                gc.collect()
                if lan >= 6:
                    raise
                time.sleep(5.0)
        assert cs is not None

        self.n_total += n_c
        self.dur_s += dur_c
        self.fs_hz = float(cs["fs_hz"])
        self.u_sq_sum += n_c * (np.asarray(cs["u_RMS_rad"], dtype=np.float64) ** 2)
        self.u_max = np.maximum(self.u_max, np.asarray(cs["u_max_rad"], dtype=np.float64))
        self.xung_bu_sum += np.asarray(cs["xung_bu_per_s"], dtype=np.float64) * dur_c

        if not cs["but_xuong_suy_dien"] and int(cs["so_mau_but_xuong"]) > 0:
            n_pd_c = int(cs["so_mau_but_xuong"])
            self.n_pd += n_pd_c
            self.tcp_enc_sq_sum += n_pd_c * (float(cs["TCP_enc_RMS_mm"]) ** 2)
            self.tcp_enc_max = max(self.tcp_enc_max, float(cs["TCP_enc_max_mm"]))
            self.tcp_load_sq_sum += n_pd_c * (float(cs["TCP_load_RMS_mm"]) ** 2)
            self.tcp_load_max = max(self.tcp_load_max, float(cs["TCP_load_max_mm"]))
            self.eq_sq_sum += n_pd_c * (np.asarray(cs["e_q_RMS_rad"], dtype=np.float64) ** 2)
            self.eq_max = np.maximum(self.eq_max, np.asarray(cs["e_q_max_rad"], dtype=np.float64))
            self.ev_sq_sum += n_pd_c * (np.asarray(cs["e_v_RMS_rad_s"], dtype=np.float64) ** 2)
            self.ev_max = np.maximum(self.ev_max, np.asarray(cs["e_v_max_rad_s"], dtype=np.float64))
            if n_pd_c >= 16:
                brms = np.asarray(cs["e_v_psd_band_rms"], dtype=np.float64)
                pkhz = np.asarray(cs["e_v_psd_peak_hz"], dtype=np.float64)
                self.psd_sq_sum += n_pd_c * (brms**2)
                self.psd_n_pd += n_pd_c
                for j in range(6):
                    if brms[j] > self.psd_peak_score[j]:
                        self.psd_peak_score[j] = float(brms[j])
                        self.psd_peak_hz[j] = float(pkhz[j])

    def ket_xuat_lan_chay(self, bai_id: str) -> Dict[str, Any]:
        n_pd_eff = max(1, self.n_pd)
        n_tot_eff = max(1, self.n_total)
        dur_eff = max(1e-6, self.dur_s)
        psd_n_eff = max(1, self.psd_n_pd)
        xb_s = (self.xung_bu_sum / dur_eff).tolist()
        chi_so = {
            "TCP_enc_RMS_mm": float(np.sqrt(self.tcp_enc_sq_sum / n_pd_eff)),
            "TCP_enc_max_mm": float(self.tcp_enc_max),
            "TCP_load_RMS_mm": float(np.sqrt(self.tcp_load_sq_sum / n_pd_eff)),
            "TCP_load_max_mm": float(self.tcp_load_max),
            "e_q_RMS_rad": np.sqrt(self.eq_sq_sum / n_pd_eff).tolist(),
            "e_q_max_rad": self.eq_max.tolist(),
            "e_v_RMS_rad_s": np.sqrt(self.ev_sq_sum / n_pd_eff).tolist(),
            "e_v_max_rad_s": self.ev_max.tolist(),
            "u_RMS_rad": np.sqrt(self.u_sq_sum / n_tot_eff).tolist(),
            "u_max_rad": self.u_max.tolist(),
            "xung_bu_per_s": xb_s,
            "xung_bu_per_s_tong": float(sum(xb_s)),
            "e_v_psd_peak_hz": self.psd_peak_hz.tolist(),
            "e_v_psd_band_rms": np.sqrt(self.psd_sq_sum / psd_n_eff).tolist(),
            "so_mau": int(self.n_total),
            "so_mau_but_xuong": int(self.n_pd),
            "but_xuong_suy_dien": False,
            "thoi_luong_s": float(self.dur_s),
            "fs_hz": float(self.fs_hz),
            "cam_bien": CAM_BIEN_CHUAN,
            "nhan_rung": NHAN_RUNG_ENCODER,
        }
        nhan_hien = f"{bai_id} | {self.key_prefix}"
        return {
            "nhan": nhan_hien,
            "bai": bai_id,
            "nguon": "mo_phong",
            "duong_dan": "",
            "che_do": self.sim_key,
            "mode": self.mode,
            "ap_dung": self.ap_dung,
            "bu_truoc": self.bu_truoc,
            "schema": None,
            "chi_so": chi_so,
            "du_lieu": None,
            "dong_loi": 0,
            "metadata": {"c_fast_used": self.c_fast_used, "tau_lqg_fw": 0},
            "ghi_chu": GHI_CHU_MO_HINH,
        }


def _mo_phong_co_thu_lai(*args: Any, max_retry: int = 6, **kwargs: Any) -> Dict[str, Any]:
    """Gọi `mo_phong_3_che_do` có chờ thu hồi bộ nhớ ảo Windows khi gặp `MemoryError` tạm thời."""
    for lan in range(max_retry + 1):
        try:
            return mo_phong_3_che_do(*args, **kwargs)
        except MemoryError:
            gc.collect()
            if lan >= max_retry:
                raise
            time.sleep(5.0)
    raise RuntimeError("Không thể hoàn tất mô phỏng sau khi thử lại MemoryError")


def _don_mang_khong_dung(res_dict: Dict[str, Any]) -> None:
    """Giải phóng các mảng lịch sử lớn không dùng (~70 MB/khối) trước khi tính `tinh_chi_so`."""
    for entry in res_dict.values():
        if isinstance(entry, dict):
            for k in ("x_hat", "sai_lech", "tcp_mm", "tcp_ref_mm", "tcp_error_mm"):
                entry.pop(k, None)
    gc.collect()


def _mo_phong_theo_khoi(
    bai_id: str,
    q_sched_rad: np.ndarray,
    t_sched: np.ndarray,
    pd_sched: np.ndarray,
    g_v2: Dict[str, Any],
    lqr_v2: Dict[str, Any],
    *,
    max_chunk_s: float = 25.0,
    pad_s: float = 1.0,
    luu_doan_b12: bool = False,
) -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]]]:
    """Mô phỏng 6 cấu hình theo từng khối <=25 s (tránh OOM Windows), dùng `so_sanh.tinh_chi_so`."""
    chunks = _chia_khoi_theo_thoi_gian(t_sched, pd_sched, max_chunk_s=max_chunk_s)
    acc: Dict[str, _BoTichLuyChiSo] = {
        key_p: _BoTichLuyChiSo(key_p, sim_k, bt_f, mode_i) for key_p, sim_k, bt_f, mode_i in CAU_HINH_6
    }

    b12_runs: List[Dict[str, Any]] = []
    b12_saved = False

    for c_idx, (i0, i1) in enumerate(chunks):
        t_start_core = float(t_sched[i0])
        if c_idx == 0:
            i_pad = i0
        else:
            t_pad_tgt = max(float(t_sched[0]), t_start_core - pad_s)
            i_pad = max(0, int(np.searchsorted(t_sched, t_pad_tgt, side="left")))

        t_local = t_sched[i_pad : i1 + 1] - float(t_sched[i_pad])
        q_local = q_sched_rad[i_pad : i1 + 1]
        pd_local = pd_sched[i_pad : i1 + 1].copy()
        if i0 > i_pad:
            pd_local[: (i0 - i_pad)] = False
        t_core_rel = t_start_core - float(t_sched[i_pad])

        need_b12_here = bool(luu_doan_b12 and not b12_saved and np.any(pd_local))
        r_no_bt = _mo_phong_co_thu_lai(
            q_local,
            t_local,
            gains=g_v2,
            lqr_gains=lqr_v2,
            but_xuong=pd_local,
            bu_truoc=False,
            use_tau_lqg=False,
            quantize=True,
            luu_lich_su=True,
            use_c_fast=True,
        )
        _don_mang_khong_dung(r_no_bt)
        if need_b12_here:
            b12_runs.append(tu_mo_phong(r_no_bt["KHONG"], nhan="KHONG", bai=bai_id, bu_truoc=False))
        for key_p, sim_k, bt_f, _ in CAU_HINH_6:
            if not bt_f:
                entry = r_no_bt.pop(sim_k)
                acc[key_p].cong_them(entry, t_core_rel=t_core_rel, skip_first_sample=(c_idx > 0))
                del entry
        del r_no_bt
        gc.collect()

        r_bt = _mo_phong_co_thu_lai(
            q_local,
            t_local,
            gains=g_v2,
            lqr_gains=lqr_v2,
            but_xuong=pd_local,
            bu_truoc=True,
            use_tau_lqg=False,
            quantize=True,
            luu_lich_su=True,
            use_c_fast=True,
        )
        _don_mang_khong_dung(r_bt)
        if need_b12_here:
            b12_runs.extend([
                tu_mo_phong(r_bt["KHONG"], nhan="KHONG + Bù trước", bai=bai_id, bu_truoc=True),
                tu_mo_phong(r_bt["LQR"], nhan="LQR v2 + Bù trước", bai=bai_id, bu_truoc=True),
                tu_mo_phong(r_bt["LQG"], nhan="LQG_v2_fw(tau=0) + Bù trước", bai=bai_id, bu_truoc=True),
            ])
            b12_saved = True
        for key_p, sim_k, bt_f, _ in CAU_HINH_6:
            if bt_f:
                entry = r_bt.pop(sim_k)
                acc[key_p].cong_them(entry, t_core_rel=t_core_rel, skip_first_sample=(c_idx > 0))
                del entry

        del r_bt
        gc.collect()

    runs_out = [acc[key_p].ket_xuat_lan_chay(bai_id) for key_p, _, _, _ in CAU_HINH_6]
    return runs_out, b12_runs


def _kiem_chung_chia_khoi(g_v2: Dict[str, Any], lqr_v2: Dict[str, Any]) -> Dict[str, Any]:
    """So sánh kết quả chạy nguyên khối vs chia khối 24 s trên đoạn thử 48 s chu kỳ 12 s."""
    t = np.linspace(0.0, 48.0, 1601)
    w = 2.0 * np.pi / 12.0
    q_ref = np.column_stack([
        0.03 * np.sin(w * t),
        -0.15 + 0.03 * np.sin(w * t),
        0.20 + 0.025 * np.sin(2.0 * w * t),
        0.02 * np.sin(w * t),
        -0.08 + 0.02 * np.sin(2.0 * w * t),
        0.015 * np.sin(w * t),
    ])
    pd = np.ones(len(t), dtype=bool)
    pd[0] = False
    pd[-1] = False
    r_full = mo_phong_3_che_do(
        q_ref,
        t,
        gains=g_v2,
        lqr_gains=lqr_v2,
        but_xuong=pd,
        bu_truoc=True,
        use_tau_lqg=False,
        quantize=True,
        luu_lich_su=True,
        use_c_fast=True,
    )
    lc_full = tu_mo_phong(r_full["LQG"], nhan="full", bai="check", bu_truoc=True)
    full_load_rms = float(lc_full["chi_so"]["TCP_load_RMS_mm"])
    full_enc_rms = float(lc_full["chi_so"]["TCP_enc_RMS_mm"])
    del r_full, lc_full
    gc.collect()

    runs_chunked, _ = _mo_phong_theo_khoi(
        "check", q_ref, t, pd, g_v2, lqr_v2, max_chunk_s=24.0, pad_s=1.0, luu_doan_b12=False
    )
    lc_chunk = [r for r in runs_chunked if r["nhan"].endswith("LQG_v2_fw_BT")][0]
    chunk_load_rms = float(lc_chunk["chi_so"]["TCP_load_RMS_mm"])
    chunk_enc_rms = float(lc_chunk["chi_so"]["TCP_enc_RMS_mm"])
    diff_load = abs(full_load_rms - chunk_load_rms)
    diff_enc = abs(full_enc_rms - chunk_enc_rms)
    del runs_chunked, lc_chunk
    gc.collect()
    return {
        "full_TCP_load_RMS_mm": round(full_load_rms, 6),
        "chunked_TCP_load_RMS_mm": round(chunk_load_rms, 6),
        "abs_diff_load_mm": round(diff_load, 6),
        "abs_diff_enc_mm": round(diff_enc, 6),
    }


def _build_wide_row(
    bid: str,
    chuoi: str,
    co_chu_mm: float,
    so_phan: int,
    so_diem_goc: int,
    kh: Any,
    dt_us_sched: int,
    runs_6: List[Dict[str, Any]],
) -> Dict[str, Any]:
    by_key = {r["nhan"].split(" | ", 1)[1]: r for r in runs_6}
    row: Dict[str, Any] = {
        "id": bid,
        "chuoi": chuoi,
        "co_chu_mm": float(co_chu_mm),
        "so_phan": int(so_phan),
        "so_diem_goc": int(so_diem_goc),
        "n_diem_lap_lich": int(kh.n_points),
        "dt_us_lap_lich": int(dt_us_sched),
        "t_lap_lich_s": round(float(kh.duration_s), 2),
        "so_doan_move": int(kh.n_segments),
        "preflight_ok": bool(kh.ok),
    }
    for key_p, _, _, _ in CAU_HINH_6:
        cs = by_key[key_p]["chi_so"]
        row[f"{key_p}_TCP_RMS_mm"] = round(float(cs["TCP_load_RMS_mm"]), 5)
        row[f"{key_p}_TCP_max_mm"] = round(float(cs["TCP_load_max_mm"]), 5)
        row[f"{key_p}_TCP_enc_RMS_mm"] = round(float(cs["TCP_enc_RMS_mm"]), 5)
        row[f"{key_p}_rung_enc_psd_rms_max"] = round(float(max(cs["e_v_psd_band_rms"])), 6)

    v_no = row["KHONG_TCP_RMS_mm"]
    v_bt = row["KHONG_BT_TCP_RMS_mm"]
    row["giam_BT_pct"] = round(100.0 * (v_no - v_bt) / v_no, 2) if v_no > 0 else 0.0
    row["ghi_chu"] = "mô hình tuyến tính, tham số k_nom/khối lượng giả định"
    return row


def _chuan_hoa_phien_ban_arg(raw: str) -> str:
    val = raw.strip().upper()
    if not val:
        return ""
    if val in ("V42.4", "V42_4", "42.4", "V424"):
        return "V42.4"
    if val in ("V42.5", "V42_5", "42.5", "V425"):
        return "V42.5"
    raise ValueError(f"--phien-ban không hợp lệ: {raw!r} (chỉ hỗ trợ 'V42.4' hoặc 'V42.5')")


def _chuan_hoa_hau_to(raw: str) -> str:
    clean = raw.strip().lstrip("_")
    return f"_{clean}" if clean else ""


def _tao_ham_log(log_file: Optional[Path]):
    if log_file is not None:
        log_file.parent.mkdir(parents=True, exist_ok=True)

    def _log(msg: str) -> None:
        print(msg, flush=True)
        if log_file is not None:
            with log_file.open("a", encoding="utf-8") as fh:
                fh.write(msg + "\n")

    return _log


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="A3: Đối chứng 12 bài chuẩn sau lập lịch giao_dien")
    parser.add_argument("--only", type=str, default="", help="Chỉ chạy một số bài, ví dụ B1,B12")
    parser.add_argument("--v-rps", type=float, default=50.0, help="V max động cơ (vòng/s)")
    parser.add_argument("--a-rps2", type=float, default=50.0, help="A max động cơ (vòng/s²)")
    parser.add_argument("--chunk-s", type=float, default=60.0, help="Độ dài tối đa mỗi khối mô phỏng (s)")
    parser.add_argument("--skip-existing", action="store_true", help="Giữ lại bài đã có trong checkpoint")
    parser.add_argument("--hau-to", type=str, default="", help="Hậu tố tên file kết quả (ví dụ V425)")
    parser.add_argument("--phien-ban", type=str, default="", help="Phiên bản xử lý ảnh truyền vào tao_quy_dao (V42.4 hoặc V42.5)")
    parser.add_argument("--log-file", type=str, default="", help="Đường dẫn file log ghi kèm đầu ra")
    parser.add_argument("--chuan-bi-bai", type=str, default="", help="Nội bộ: ghép chữ + lập lịch 1 bài trong subprocess")
    parser.add_argument("--ra-npz", type=str, default="", help="Nội bộ: đường dẫn file .npz đầu ra khi dùng --chuan-bi-bai")
    parser.add_argument("--tu-npz", type=str, default="", help="Nội bộ: đọc sẵn file .npz/.json thay vì ghép chữ lại")
    args = parser.parse_args(argv)

    phien_ban_yc = _chuan_hoa_phien_ban_arg(args.phien_ban)
    if args.chuan_bi_bai.strip():
        if not args.ra_npz.strip():
            raise ValueError("Thiếu --ra-npz khi gọi --chuan-bi-bai")
        _chuan_bi_mot_bai_ra_file(
            args.chuan_bi_bai.strip().upper(),
            phien_ban_yc,
            float(args.v_rps),
            float(args.a_rps2),
            Path(args.ra_npz),
        )
        return 0

    suf = _chuan_hoa_hau_to(args.hau_to)
    if phien_ban_yc == "V42.5" and not suf:
        raise ValueError("Phải truyền --hau-to (ví dụ --hau-to V425) khi chạy --phien-ban V42.5 để không ghi đè kết quả A3 V42.4!")

    log_path = Path(args.log_file) if args.log_file.strip() else None
    _log = _tao_ham_log(log_path)

    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    ckpt_path = RESULTS_DIR / f"A3_checkpoint{suf}.json"
    ckpt: Dict[str, Any] = {}
    if args.skip_existing and ckpt_path.is_file():
        ckpt = json.loads(ckpt_path.read_text(encoding="utf-8"))

    only_set = {x.strip().upper() for x in args.only.split(",") if x.strip()}
    targets = [item for item in BAI_CHUAN_12 if not only_set or item[0] in only_set]

    g_v2 = doc_he_so(DEFAULT_LQG_V2_HEADER)
    lqr_v2 = doc_he_so_lqr(DEFAULT_LQR_HEADER)

    ver_hdr = phien_ban_yc or "mặc định"
    _log(f"[A3{suf}] Bắt đầu đối chứng {len(targets)} bài chuẩn {ver_hdr} (V={args.v_rps} rps, A={args.a_rps2} rps2)...")
    if args.skip_existing and isinstance(ckpt.get("_chunk_check"), dict):
        chunk_check = ckpt["_chunk_check"]
        _log(f"[A3{suf}] Dùng lại kiểm chứng chia khối từ checkpoint: {chunk_check}")
    elif args.skip_existing and (RESULTS_DIR / f"A3_meta{suf}.json").is_file():
        prev_meta = json.loads((RESULTS_DIR / f"A3_meta{suf}.json").read_text(encoding="utf-8"))
        if isinstance(prev_meta.get("kiem_chung_chia_khoi"), dict):
            chunk_check = prev_meta["kiem_chung_chia_khoi"]
            ckpt["_chunk_check"] = chunk_check
            _log(f"[A3{suf}] Dùng lại kiểm chứng chia khối từ A3_meta{suf}.json: {chunk_check}")
        else:
            chunk_check = _kiem_chung_chia_khoi(g_v2, lqr_v2)
            ckpt["_chunk_check"] = chunk_check
            _log(f"[A3{suf}] Kiểm chứng chia khối: {chunk_check}")
    else:
        chunk_check = _kiem_chung_chia_khoi(g_v2, lqr_v2)
        ckpt["_chunk_check"] = chunk_check
        _log(f"[A3{suf}] Kiểm chứng chia khối: {chunk_check}")

    b12_plot_runs: List[Dict[str, Any]] = []
    t_all_0 = time.perf_counter()

    for bid, chuoi, co in targets:
        if args.skip_existing and bid in ckpt and bid != "B12":
            _log(f"[A3{suf}] {bid}: dùng lại từ checkpoint.")
            continue

        t0 = time.perf_counter()
        if args.tu_npz.strip() and len(targets) == 1:
            ext_npz = Path(args.tu_npz)
            prep_meta = json.loads(ext_npz.with_suffix(".json").read_text(encoding="utf-8"))
            with np.load(ext_npz) as data_npz:
                t_sched = np.ascontiguousarray(data_npz["t_sched"], dtype=np.float64)
                q_sched_rad = np.ascontiguousarray(data_npz["q_sched_rad"], dtype=np.float64)
                pd_sched = np.ascontiguousarray(data_npz["pd_sched"], dtype=bool)
        else:
            with tempfile.TemporaryDirectory() as tmp_prep:
                npz_path = Path(tmp_prep) / f"{bid}.npz"
                cmd = [
                    sys.executable,
                    str(SCRIPT_PATH),
                    "--chuan-bi-bai",
                    bid,
                    "--ra-npz",
                    str(npz_path),
                    "--v-rps",
                    str(args.v_rps),
                    "--a-rps2",
                    str(args.a_rps2),
                ]
                if phien_ban_yc:
                    cmd.extend(["--phien-ban", phien_ban_yc])
                subprocess.run(cmd, check=True)
                prep_meta = json.loads(npz_path.with_suffix(".json").read_text(encoding="utf-8"))
                with np.load(npz_path) as data_npz:
                    t_sched = np.ascontiguousarray(data_npz["t_sched"], dtype=np.float64)
                    q_sched_rad = np.ascontiguousarray(data_npz["q_sched_rad"], dtype=np.float64)
                    pd_sched = np.ascontiguousarray(data_npz["pd_sched"], dtype=bool)

        ver_that = str(prep_meta.get("ver_that", ""))
        sha1_xla = prep_meta.get("sha1_xu_ly_anh")
        so_phan = int(prep_meta["so_phan"])
        so_diem_goc = int(prep_meta["so_diem_goc"])
        dt_us_sched = int(prep_meta["dt_us_sched"])
        kh_meta = type("_KhMeta", (), {
            "n_points": int(prep_meta["n_points"]),
            "duration_s": float(prep_meta["duration_s"]),
            "n_segments": int(prep_meta["n_segments"]),
            "ok": bool(prep_meta["ok"]),
        })()

        runs_6, b12_runs = _mo_phong_theo_khoi(
            bid,
            q_sched_rad,
            t_sched,
            pd_sched,
            g_v2,
            lqr_v2,
            max_chunk_s=float(args.chunk_s),
            pad_s=1.0,
            luu_doan_b12=(bid == "B12"),
        )
        if b12_runs:
            b12_plot_runs = b12_runs

        wide_row = _build_wide_row(bid, chuoi, co, so_phan, so_diem_goc, kh_meta, dt_us_sched, runs_6)
        wide_row["ghi_chu"] = f"mô hình tuyến tính, tham số k_nom/khối lượng giả định; chunk_s={float(args.chunk_s):.1f}s"
        ckpt[bid] = {
            "wide": wide_row,
            "runs_6": runs_6,
            "phien_ban_that": ver_that,
            "sha1_xu_ly_anh": sha1_xla,
            "chunk_s": float(args.chunk_s),
        }
        ckpt_path.write_text(json.dumps(ckpt, ensure_ascii=False, indent=2), encoding="utf-8")

        dt_wall = time.perf_counter() - t0
        _log(
            f"[A3{suf}] {bid:3s} ({ver_that or '?'}) | T={kh_meta.duration_s:7.1f}s ({dt_us_sched//1000}ms) | "
            f"KHONG={wide_row['KHONG_TCP_RMS_mm']:.4f} -> BT={wide_row['KHONG_BT_TCP_RMS_mm']:.4f} | "
            f"LQR+BT={wide_row['LQR_v2_BT_TCP_RMS_mm']:.4f} | LQG_fw+BT={wide_row['LQG_v2_fw_BT_TCP_RMS_mm']:.4f} mm "
            f"(-{wide_row['giam_BT_pct']:.1f}%) | wall={dt_wall:.1f}s"
        )
        del t_sched, q_sched_rad, pd_sched
        gc.collect()

    ordered_ids = [b[0] for b in BAI_CHUAN_12 if b[0] in ckpt]
    wide_rows: List[Dict[str, Any]] = []
    all_runs_72: List[Dict[str, Any]] = []
    phien_ban_theo_bai: Dict[str, str] = {}
    chunk_s_theo_bai: Dict[str, float] = {}
    sha1_mau: Any = None
    for bid in ordered_ids:
        cs_bai = float(ckpt[bid].get("chunk_s", args.chunk_s))
        chunk_s_theo_bai[bid] = cs_bai
        w_copy = dict(ckpt[bid]["wide"])
        if "chunk_s=" not in str(w_copy.get("ghi_chu", "")):
            w_copy["ghi_chu"] = f"{w_copy.get('ghi_chu', 'mô hình tuyến tính, tham số k_nom/khối lượng giả định')}; chunk_s={cs_bai:.1f}s"
        wide_rows.append(w_copy)
        all_runs_72.extend(ckpt[bid]["runs_6"])
        if ckpt[bid].get("phien_ban_that"):
            phien_ban_theo_bai[bid] = str(ckpt[bid]["phien_ban_that"])
        if sha1_mau is None and ckpt[bid].get("sha1_xu_ly_anh") is not None:
            sha1_mau = ckpt[bid]["sha1_xu_ly_anh"]

    ver_unique = sorted(set(phien_ban_theo_bai.values()))
    ver_that_tong = ver_unique[0] if len(ver_unique) == 1 else (",".join(ver_unique) or phien_ban_yc or "V42.4")
    dong_nhat_chunk_s = len(set(chunk_s_theo_bai.values())) <= 1

    csv_wide_path = RESULTS_DIR / f"A3_so_sanh_12_bai{suf}.csv"
    if wide_rows:
        with csv_wide_path.open("w", newline="", encoding="utf-8-sig") as fh:
            writer = csv.DictWriter(fh, fieldnames=list(wide_rows[0].keys()))
            writer.writeheader()
            writer.writerows(wide_rows)

    csv_detail_path = RESULTS_DIR / f"A3_so_sanh_12_bai_chi_tiet{suf}.csv"
    bang_so_sanh(all_runs_72, xuat_csv=csv_detail_path)

    if len(wide_rows) >= 2:
        ve_so_sanh_12_bai(
            wide_rows,
            RESULTS_DIR / f"A3_so_sanh_12_bai{suf}.png",
            tieu_de=f"Đối chứng 12 bài chuẩn {ver_that_tong} (Sau lập lịch thực tế giao_dien, không IMU)",
        )
    if b12_plot_runs:
        ve_vao_ra_theo_khop(
            b12_plot_runs,
            RESULTS_DIR / f"A3_vao_ra_B12{suf}.png",
            tieu_de=f"Bài B12 (HOA QUẢ) — {ver_that_tong} — Đối chứng vào/ra J1..J6 (đoạn có bút xuống, chỉ encoder)",
        )

    summary = {}
    if wide_rows:
        for col in (
            "KHONG_TCP_RMS_mm",
            "LQR_v2_TCP_RMS_mm",
            "LQG_v2_fw_TCP_RMS_mm",
            "KHONG_BT_TCP_RMS_mm",
            "LQR_v2_BT_TCP_RMS_mm",
            "LQG_v2_fw_BT_TCP_RMS_mm",
            "giam_BT_pct",
        ):
            vals = [float(r[col]) for r in wide_rows]
            summary[col] = {"mean": round(float(np.mean(vals)), 5), "max": round(float(np.max(vals)), 5)}

    meta = {
        "script": "TOOL_TICH_HOP/scripts/chay_so_sanh_12_bai.py",
        "hau_to": suf,
        "phien_ban_xu_ly_anh_yeu_cau": phien_ban_yc or "mặc định",
        "phien_ban_xu_ly_anh_thuc_te": ver_that_tong,
        "phien_ban_theo_bai": phien_ban_theo_bai,
        "sha1_xu_ly_anh": sha1_mau,
        "ghi_chu": "Mô hình tuyến tính, tham số k_nom/khối lượng giả định",
        "cam_bien": CAM_BIEN_CHUAN,
        "nhan_rung": NHAN_RUNG_ENCODER,
        "lap_lich": {
            "bo_lap_lich": "giao_dien_dieu_khien_stm32/modules/trajectory.py:fit_timing",
            "v_rps": float(args.v_rps),
            "a_rps2": float(args.a_rps2),
            "chunk_s": float(args.chunk_s),
        },
        "chunk_s_theo_bai": chunk_s_theo_bai,
        "dong_nhat_chunk_s": dong_nhat_chunk_s,
        "gains_sha256": {
            "lqg_v2": g_v2.get("sha256"),
            "lqr_v2": lqr_v2.get("sha256"),
        },
        "kiem_chung_chia_khoi": chunk_check,
        "so_bai_da_chay": len(wide_rows),
        "tong_thoi_gian_chay_s": round(time.perf_counter() - t_all_0, 2),
        "tom_tat": summary,
    }
    (RESULTS_DIR / f"A3_meta{suf}.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")

    _log(f"[A3{suf}] Hoàn tất {len(wide_rows)} bài ({ver_that_tong}) trong {meta['tong_thoi_gian_chay_s']} s -> {csv_wide_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
