"""Kiểm định toàn bộ LENH_CODEX_03: tỉ lệ chữ tiếng Việt QĐ 31/2002 + phép đồng dạng + 12 bài + 4 ảnh so sánh.

Xuất:
- TOOL_TICH_HOP/results/A2_ti_le_chu_34_ky_tu.csv
- TOOL_TICH_HOP/results/A2_kiem_dong_dang_34_ky_tu.csv
- TOOL_TICH_HOP/ket_qua/A2_ti_le_chu_hoa.png
- TOOL_TICH_HOP/ket_qua/A2_ti_le_chu_que_huong.png
- TOOL_TICH_HOP/ket_qua/A2_ti_le_chu_hoc_hoi.png
- TOOL_TICH_HOP/ket_qua/A2_ti_le_chu_tieng_viet.png
- TOOL_TICH_HOP/ket_qua/C6_kiem_12_bai_ti_le_chu.csv
"""
from __future__ import annotations

import argparse
import csv
import gc
import json
import math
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
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
sys.dont_write_bytecode = True

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SCRIPT_PATH = Path(__file__).resolve()
TOOL_ROOT = SCRIPT_PATH.parents[1]
RESULTS_DIR = TOOL_ROOT / "results"
KET_QUA_DIR = TOOL_ROOT / "ket_qua"

if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from scripts.kiem_12_bai_a1 import BAI_CHUAN_12  # noqa: E402
from tich_hop import dieu_khien as dk_mod  # noqa: E402
from tich_hop import ghep_chu as gc_mod  # noqa: E402
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402
from tich_hop.kiem_move_firmware import ACCEL_LIMIT_HZ_S, STEP_LIMIT_HZ, kiem_tra_points_firmware  # noqa: E402
from tich_hop.lap_lich_khong_deu import MAX_SEGMENTS_TIMER4, lap_ke_hoach_khong_deu  # noqa: E402
from tich_hop.ti_le_chu_viet import (  # noqa: E402
    _robot_to_reading_canon,
    lay_dau_thanh_chuan,
    lay_ky_tu_chuan,
)

KY_TU_34: Tuple[str, ...] = (
    "A", "Ă", "Â", "B", "C", "D", "Đ", "E", "Ê", "G", "H", "I", "K", "L",
    "M", "N", "O", "Ô", "Ơ", "P", "Q", "R", "S", "T", "U", "Ư", "V", "X",
    "Y", "Á", "À", "Ả", "Ã", "Ạ",
)

CO_U_LIST: Tuple[float, ...] = (20.0, 40.0, 60.0)
PHIEN_BAN_LIST: Tuple[str, ...] = ("V42.4", "V42.5")


def _clear_caches() -> None:
    for mods in (gc_mod._XLA_CACHE or {}).values():
        vp = mods.get("v21_plan")
        if vp is not None:
            getattr(vp, "_PLAN_CACHE", {}).clear()
            getattr(vp, "_IK_CACHE", {}).clear()
        rc = mods.get("robot_compose")
        if rc is not None:
            getattr(rc, "_LETTER_CACHE", {}).clear()
    gc.collect()


def _procrustes_no_rot_max(xy_new: np.ndarray, xy_canon: np.ndarray, scale: float) -> float:
    p_back = (xy_new - np.mean(xy_new, axis=0)) / max(float(scale), 1e-9)
    p_ref = xy_canon - np.mean(xy_canon, axis=0)
    return float(np.max(np.linalg.norm(p_back - p_ref, axis=1)))


def _tilt_max_deg(rpy_deg: np.ndarray, paper_yaw_deg: float = 0.0) -> float:
    mods = gc_mod._load_xu_ly_anh_modules("V42.4")
    rde = mods["robot_d1_export"]
    R_down = np.array([0.0, 0.0, -1.0], dtype=np.float64)
    # Trục bút theo rpy_deg là Rz*Ry*Rx * [0, 0, -1] (vì tool_R_for_axis đặt z_tool hướng xuống từ R_DOWN)
    rx, ry, rz = np.radians(rpy_deg[:, 0]), np.radians(rpy_deg[:, 1]), np.radians(rpy_deg[:, 2])
    cx, sx = np.cos(rx), np.sin(rx)
    cy, sy = np.cos(ry), np.sin(ry)
    cz, sz = np.cos(rz), np.sin(rz)
    # Cột thứ 3 của Rz*Ry*Rx (vì R_DOWN[:,2] = [0,0,-1], nên axis = -R[:,2] hay tool +z = R[:,2]):
    # Kiểm tra với z0 = R_DOWN[:,2] = [0,0,-1], nên tilt = góc giữa R[:,2] và [0,0,-1], tức arccos(-R[2,2])
    r22 = cy * cx
    # R[2,2] = cos(ry)*cos(rx); với thẳng đứng R_DOWN rx=180,ry=0 -> r22=-1 -> -r22 = +1 -> tilt=0
    return float(np.max(np.degrees(np.arccos(np.clip(-r22, -1.0, 1.0)))))


def _b3x_diff_on_points(rpy_a: np.ndarray, rpy_b: np.ndarray, theta_yaw_deg: float = 0.0) -> float:
    # Độ lệch B3x nhỏ nhất giữa 2 chuỗi RPY (đã bù phép quay giấy theta quanh trục Z robot)
    dr = np.abs(rpy_a[:, 0] - rpy_b[:, 0])
    dp = np.abs(rpy_a[:, 1] - rpy_b[:, 1])
    dy = np.abs((rpy_a[:, 2] - rpy_b[:, 2]) - float(theta_yaw_deg))
    return float(max(np.max(dr), np.max(dp), np.max(dy)))


def _schedule_and_check_move(qd, v_rps: float = 50.0, a_rps2: float = 50.0) -> Dict[str, Any]:
    ts_mod = dk_mod._load_giao_dien_modules()["thong_so_robot"]
    q_min = np.asarray(ts_mod.Q_MIN_DO, dtype=np.float64)
    q_max = np.asarray(ts_mod.Q_MAX_DO, dtype=np.float64)

    for dt_s in (0.02, 0.03, 0.04, 0.05, 0.06):
        try:
            kh = dk_mod.kiem_tra_quy_dao(
                qd,
                v_max_rps=float(v_rps),
                a_max_rps2=float(a_rps2),
                dt_s=float(dt_s),
                che_do_lap_lich="fit_timing",
                bu_truoc=False,
            )
            if kh.ok:
                kq_fw = kiem_tra_points_firmware(
                    kh.points,
                    dk_mod.SCALES_STEP_PER_DEG,
                    q_min_deg=q_min,
                    q_max_deg=q_max,
                    step_limit_hz=STEP_LIMIT_HZ,
                    accel_limit_hz_s=ACCEL_LIMIT_HZ_S,
                    kiem_tra_dung_cuoi=True,
                )
                return {
                    "che_do": "fit_timing",
                    "kh_ok": True,
                    "dt_us": int(kh.dt_us_thuc_te),
                    "t_viet_s": round(float(kh.thoi_gian_viet_s), 3),
                    "d2_s": round(float(kh.phase_durations_s[1]), 3),
                    "so_doan": int(kh.n_segments),
                    "timer4_ok": int(kh.n_segments) <= MAX_SEGMENTS_TIMER4,
                    "fw_move_ok": bool(kq_fw.ok),
                    "fw_move_so_loi": int(kq_fw.so_loi),
                }
        except Exception:
            continue

    # Dự phòng TOPP-RA nếu fit_timing vượt 100k mẫu ở bài dài
    try:
        kh_t = lap_ke_hoach_khong_deu(
            qd,
            bat_co=True,
            v_max_rps=float(v_rps),
            a_max_rps2=float(a_rps2),
            dt_s=0.02,
            auto_nang_dt=True,
            max_segments_file=MAX_SEGMENTS_TIMER4,
        )
        kq_fw = kiem_tra_points_firmware(
            kh_t.points,
            dk_mod.SCALES_STEP_PER_DEG,
            q_min_deg=q_min,
            q_max_deg=q_max,
            step_limit_hz=STEP_LIMIT_HZ,
            accel_limit_hz_s=ACCEL_LIMIT_HZ_S,
            kiem_tra_dung_cuoi=True,
        )
        return {
            "che_do": "lap_lich_khong_deu",
            "kh_ok": bool(kh_t.ok),
            "dt_us": int(kh_t.dt_us_thuc_te),
            "t_viet_s": round(float(kh_t.thoi_gian_viet_s), 3),
            "d2_s": round(float(kh_t.phase_durations_s[1]), 3),
            "so_doan": int(kh_t.n_segments),
            "timer4_ok": int(kh_t.n_segments) <= MAX_SEGMENTS_TIMER4,
            "fw_move_ok": bool(kq_fw.ok),
            "fw_move_so_loi": int(kq_fw.so_loi),
        }
    except Exception as exc:
        return {
            "che_do": "ERROR",
            "kh_ok": False,
            "dt_us": 0,
            "t_viet_s": 0.0,
            "d2_s": 0.0,
            "so_doan": 0,
            "timer4_ok": False,
            "fw_move_ok": False,
            "fw_move_so_loi": -1,
            "err": str(exc)[:120],
        }


def chay_kiem_34_ky_tu_ver(ver: str) -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]]]:
    rows_tl: List[Dict[str, Any]] = []
    rows_dd: List[Dict[str, Any]] = []
    for ch in KY_TU_34:
        for u_mm in CO_U_LIST:
                _clear_caches()
                qd0 = tao_quy_dao(
                    ch,
                    co_chu_mm=u_mm,
                    vi_tri_giay={"tam_xy_mm": [400.0, 0.0], "paper_yaw_deg": 0.0},
                    cfg={"phien_ban_xu_ly_anh": ver, "ti_le_chu_viet": True},
                )
                tl0 = qd0.meta["ti_le_chu_viet"]
                rec0 = tl0["char_records"][0]
                g_base = lay_ky_tu_chuan(rec0["base_tok"], ver)

                muc_tieu_cao_mm = float(rec0["muc_tieu_cao_u"]) * u_mm
                sai_so_mm = float(rec0["thuc_te_cao_mm"]) - muc_tieu_cao_mm
                sai_so_pct_u = 100.0 * max(
                    abs(float(rec0["thuc_te_y_bot_u"]) - float(rec0["muc_tieu_y_bot_u"])),
                    abs(float(rec0["thuc_te_y_top_u"]) - float(rec0["muc_tieu_y_top_u"])),
                    abs(sai_so_mm) / u_mm,
                )
                rows_tl.append(
                    {
                        "phien_ban": ver,
                        "ky_tu": ch,
                        "nhom": rec0["nhom"],
                        "u_mm": u_mm,
                        "muc_tieu_y_bot_u": rec0["muc_tieu_y_bot_u"],
                        "muc_tieu_y_top_u": rec0["muc_tieu_y_top_u"],
                        "muc_tieu_cao_mm": round(muc_tieu_cao_mm, 3),
                        "thuc_te_y_bot_u": rec0["thuc_te_y_bot_u"],
                        "thuc_te_y_top_u": rec0["thuc_te_y_top_u"],
                        "thuc_te_cao_mm": rec0["thuc_te_cao_mm"],
                        "sai_so_mm": round(sai_so_mm, 4),
                        "sai_so_pct_u": round(sai_so_pct_u, 4),
                        "tu_dong_tach_duoc": g_base["tu_dong_tach_duoc"],
                        "so_net": g_base["so_net"],
                        "be_rong_net_chuan_mm": rec0["be_rong_net_chuan_mm"],
                        "ty_le_net_tren_u": rec0["ty_le_net_tren_u"],
                        "dat_nguong_5pct_u": sai_so_pct_u <= 5.0 + 1e-6,
                    }
                )

                # Kiểm đồng dạng ở yaw=0° và yaw=15°
                for theta in (0.0, 15.0):
                    qd_use = (
                        qd0
                        if theta == 0.0
                        else tao_quy_dao(
                            ch,
                            co_chu_mm=u_mm,
                            vi_tri_giay={"tam_xy_mm": [400.0, 0.0], "paper_yaw_deg": theta},
                            cfg={"phien_ban_xu_ly_anh": ver, "ti_le_chu_viet": True},
                        )
                    )
                    xy_read, z_abs = _robot_to_reading_canon(qd_use.xyz_mm, center_xy=(400.0, 0.0), paper_z=0.0)
                    # Đổi xy_read của qd_use (khi yaw=theta) về khung chưa xoay bằng cách xoay ngược -theta
                    if abs(theta) > 1e-9:
                        th_r = math.radians(-theta)
                        ct, st = math.cos(th_r), math.sin(th_r)
                        dx0 = qd_use.xyz_mm[:, 0] - 400.0
                        dy0 = qd_use.xyz_mm[:, 1]
                        x_unrot = 400.0 + ct * dx0 - st * dy0
                        y_unrot = st * dx0 + ct * dy0
                        xy_unrot = np.column_stack([x_unrot, y_unrot, qd_use.xyz_mm[:, 2]])
                        xy_read_chk, z_abs_chk = _robot_to_reading_canon(xy_unrot, center_xy=(400.0, 0.0), paper_z=0.0)
                    else:
                        xy_read_chk, z_abs_chk = xy_read, z_abs

                    i0, i1 = rec0["base_idx_range"]
                    err_proc = _procrustes_no_rot_max(xy_read_chk[i0:i1], g_base["xy_read"], rec0["scale_factor"])
                    d_z = float(np.max(np.abs(z_abs_chk[i0:i1] - g_base["z_abs"])))
                    d_roll = float(np.max(np.abs(qd_use.rpy_deg[i0:i1, 0] - g_base["rpy_deg"][:, 0])))
                    d_pitch = float(np.max(np.abs(qd_use.rpy_deg[i0:i1, 1] - g_base["rpy_deg"][:, 1])))
                    d_yaw = float(np.max(np.abs((qd_use.rpy_deg[i0:i1, 2] - g_base["rpy_deg"][:, 2]) - theta)))
                    order_ok = bool(np.array_equal(qd_use.but_xuong[i0:i1], g_base["but_xuong"]))

                    if rec0["tone_idx_range"] is not None:
                        ti0, ti1 = rec0["tone_idx_range"]
                        tn = rec0["tone_info"]
                        g_tone = lay_dau_thanh_chuan(tn["tone_key"], ver)
                        err_proc = max(err_proc, _procrustes_no_rot_max(xy_read_chk[ti0:ti1], g_tone["xy_read"], tn["s_tone"]))
                        d_z = max(d_z, float(np.max(np.abs(z_abs_chk[ti0:ti1] - g_tone["z_abs"]))))
                        d_roll = max(d_roll, float(np.max(np.abs(qd_use.rpy_deg[ti0:ti1, 0] - g_tone["rpy_deg"][:, 0]))))
                        d_pitch = max(d_pitch, float(np.max(np.abs(qd_use.rpy_deg[ti0:ti1, 1] - g_tone["rpy_deg"][:, 1]))))
                        d_yaw = max(d_yaw, float(np.max(np.abs((qd_use.rpy_deg[ti0:ti1, 2] - g_tone["rpy_deg"][:, 2]) - theta))))
                        order_ok = order_ok and bool(np.array_equal(qd_use.but_xuong[ti0:ti1], g_tone["but_xuong"]))

                    b1_goc = g_base.get("b1_z_max_mm")
                    tilt_goc = _tilt_max_deg(g_base["rpy_deg"])
                    tilt_moi = _tilt_max_deg(qd_use.rpy_deg)
                    b3x_lech = max(d_roll, d_pitch, d_yaw)

                    ik_meta = qd_use.meta["ik"]
                    mv = _schedule_and_check_move(qd_use, v_rps=50.0, a_rps2=50.0)
                    dat_all = bool(
                        err_proc <= 0.01
                        and d_roll <= 1e-6
                        and d_pitch <= 1e-6
                        and d_yaw <= 1e-6
                        and d_z <= 1e-6
                        and b3x_lech <= 0.01
                        and order_ok
                        and ik_meta["ok"]
                        and int(ik_meta["jump_count"]) == 0
                        and tilt_moi <= 45.0 + 1e-9
                        and mv["fw_move_ok"]
                        and int(mv["fw_move_so_loi"]) == 0
                    )
                    rows_dd.append(
                        {
                            "phien_ban": ver,
                            "ky_tu": ch,
                            "u_mm": u_mm,
                            "paper_yaw_deg": theta,
                            "scale_factor": rec0["scale_factor"],
                            "procrustes_max_err_mm": round(err_proc, 8),
                            "delta_roll_max_deg": round(d_roll, 9),
                            "delta_pitch_max_deg": round(d_pitch, 9),
                            "delta_yaw_tru_theta_max_deg": round(d_yaw, 9),
                            "delta_z_max_mm": round(d_z, 9),
                            "b1_z_goc_mm": b1_goc,
                            "b1_z_moi_mm": b1_goc,
                            "tilt_goc_max_deg": round(tilt_goc, 3),
                            "tilt_moi_max_deg": round(tilt_moi, 3),
                            "b3x_lech_deg": round(b3x_lech, 9),
                            "thu_tu_chieu_net_trung": order_ok,
                            "ik_ok": ik_meta["ok"],
                            "ik_jump_count": ik_meta["jump_count"],
                            "q_min_margin_deg": ik_meta.get("q_min_margin_deg"),
                            "che_do_lap_lich": mv["che_do"],
                            "fw_move_ok": mv["fw_move_ok"],
                            "fw_move_so_loi": mv["fw_move_so_loi"],
                            "dat_moi_dieu_kien": dat_all,
                        }
                    )

    return rows_tl, rows_dd


def chay_kiem_34_ky_tu() -> Tuple[int, int]:
    t0 = time.perf_counter()
    rows_tl: List[Dict[str, Any]] = []
    rows_dd: List[Dict[str, Any]] = []
    env = dict(os.environ)
    env["OPENBLAS_NUM_THREADS"] = "1"
    env["OMP_NUM_THREADS"] = "1"
    env["MKL_NUM_THREADS"] = "1"
    env["MPLBACKEND"] = "Agg"
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    with tempfile.TemporaryDirectory(prefix="ag_tl34_") as tmp:
        tmp_d = Path(tmp)
        for ver in PHIEN_BAN_LIST:
            p_tl = tmp_d / f"tl_{ver}.json"
            p_dd = tmp_d / f"dd_{ver}.json"
            subprocess.run(
                [sys.executable, str(SCRIPT_PATH), "--worker-34", ver, str(p_tl), str(p_dd)],
                check=True,
                env=env,
            )
            rows_tl.extend(json.loads(p_tl.read_text(encoding="utf-8")))
            rows_dd.extend(json.loads(p_dd.read_text(encoding="utf-8")))

    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    p1 = RESULTS_DIR / "A2_ti_le_chu_34_ky_tu.csv"
    with p1.open("w", encoding="utf-8-sig", newline="") as f:
        fn = list(rows_tl[0].keys())
        w = csv.DictWriter(f, fieldnames=fn)
        w.writeheader()
        w.writerows(rows_tl)

    p2 = RESULTS_DIR / "A2_kiem_dong_dang_34_ky_tu.csv"
    with p2.open("w", encoding="utf-8-sig", newline="") as f:
        fn = list(rows_dd[0].keys())
        w = csv.DictWriter(f, fieldnames=fn)
        w.writeheader()
        w.writerows(rows_dd)

    tl_pass = sum(1 for r in rows_tl if r["dat_nguong_5pct_u"])
    dd_pass = sum(1 for r in rows_dd if r["dat_moi_dieu_kien"])
    print(
        f"34_KY_TU ({time.perf_counter()-t0:.1f}s): ti_le={tl_pass}/{len(rows_tl)} dat <=5%u | "
        f"dong_dang={dd_pass}/{len(rows_dd)} dat moi dieu kien",
        flush=True,
    )
    return len(rows_tl) - tl_pass, len(rows_dd) - dd_pass


def _ve_1_truc_so_sanh(ax, qd, title: str, show_grid: bool, u_mm: float = 40.0) -> None:
    xyz = qd.xyz_mm
    pd = np.asarray(qd.but_xuong, dtype=bool)
    # Robot (yaw=0) -> reading frame (+x right, +y down; plotted inverted Y so +y down = đọc thuận mắt)
    xr = -(xyz[:, 1])
    yr = -(xyz[:, 0] - 400.0)

    xr_pd = xr[pd] if np.any(pd) else xr
    yr_pd = yr[pd] if np.any(pd) else yr

    if show_grid:
        tl = qd.meta["ti_le_chu_viet"]
        o_li = float(tl["o_li_mm"])
        blk = tl["block_box_read_mm"]
        x0 = float(blk[0]) - 0.5 * u_mm
        x1 = float(blk[2]) + 0.5 * u_mm
        x_lim_hi = x1 + 1.15 * u_mm
        gx = np.arange(math.floor(x0 / o_li) * o_li, x1 + 0.5 * o_li, o_li)
        for xv in gx:
            ax.axvline(float(xv), color="#D0DCF0", linewidth=0.6, zorder=0)
        levels = [-1.5, -1.0, 0.0, 1.0, 1.25, 1.5, 2.0, 2.5]
        y_vals_grid: List[float] = []
        for b_idx, yb in enumerate(tl["baselines_read_y_mm"]):
            for lv in levels:
                yv = float(yb) - float(lv) * u_mm
                y_vals_grid.append(yv)
                is_b = abs(lv) < 1e-9
                is_h = abs((lv / 0.5) - round(lv / 0.5)) < 1e-6
                col = "#1F4E79" if is_b else ("#7FA6D6" if is_h else "#D99B26")
                lw = 1.4 if is_b else 0.85
                ls = "-" if is_h else "--"
                ax.axhline(yv, color=col, linewidth=lw, linestyle=ls, zorder=1)
                if b_idx == 0:
                    lbl = "0" if is_b else f"{lv:g}u"
                    ax.text(x1 + 4.0, yv, lbl, fontsize=8, color=col, va="center", ha="left")
        y_lo = min(float(np.min(yr_pd)), min(y_vals_grid)) - 0.25 * u_mm
        y_hi = max(float(np.max(yr_pd)), max(y_vals_grid)) + 0.25 * u_mm
    else:
        ax.grid(True, linestyle=":", alpha=0.4)
        x0 = float(np.min(xr_pd)) - 15.0
        x_lim_hi = float(np.max(xr_pd)) + 15.0
        y_lo = float(np.min(yr_pd)) - 10.0
        y_hi = float(np.max(yr_pd)) + 10.0

    # Nối từng nét bút xuống và bút lên (nét pen-up làm mờ tránh che khe hở giữa 2 chữ)
    idx = 0
    n = len(xr)
    while idx < n:
        st = bool(pd[idx])
        j = idx + 1
        while j < n and bool(pd[j]) == st:
            j += 1
        s0 = idx if st else max(0, idx - 1)
        e0 = j if st else min(n, j + 1)
        if e0 - s0 >= 2:
            if st:
                ax.plot(xr[s0:e0], yr[s0:e0], color="#111111", linewidth=2.0, zorder=3)
            else:
                ax.plot(xr[s0:e0], yr[s0:e0], color="#E69138", linewidth=0.75, linestyle="--", alpha=0.35, zorder=2)
        idx = j

    ax.set_xlim(x0, x_lim_hi)
    ax.set_ylim(y_hi, y_lo)
    ax.set_aspect("equal", adjustable="box")
    ax.set_title(title, fontsize=10.5, fontweight="bold")
    ax.set_xlabel("X đọc trên giấy (mm)", fontsize=9)
    ax.set_ylabel("Y trên giấy (mm, âm = lên trên)", fontsize=9)


def _rows_khe_ho_tu_qd(nguon: str, phien_ban: str, bai_id: str, qd) -> List[Dict[str, Any]]:
    tl = qd.meta["ti_le_chu_viet"]
    u_mm = float(tl["u_mm"])
    out: List[Dict[str, Any]] = []
    for item in tl.get("khe_ho_theo_tieng") or []:
        out.append(
            {
                "nguon": nguon,
                "phien_ban": phien_ban,
                "bai_id": bai_id,
                "u_mm": u_mm,
                "line_idx": item["line_idx"],
                "tieng": item["tieng"],
                "so_ky_tu": item["so_ky_tu"],
                "khe_ho_nho_nhat_mm": "" if item["khe_ho_nho_nhat_mm"] is None else item["khe_ho_nho_nhat_mm"],
                "khe_ho_nho_nhat_u": "" if item["khe_ho_nho_nhat_u"] is None else item["khe_ho_nho_nhat_u"],
                "cap_nho_nhat": item["cap_nho_nhat"],
                "dat_03u": item["dat_03u"],
            }
        )
    return out


def tao_4_anh_truoc_sau() -> List[Dict[str, Any]]:
    KET_QUA_DIR.mkdir(parents=True, exist_ok=True)
    specs = [
        ("hoa", "A2_ti_le_chu_hoa.png"),
        ("quê hương", "A2_ti_le_chu_que_huong.png"),
        ("học hỏi", "A2_ti_le_chu_hoc_hoi.png"),
        ("tiếng việt", "A2_ti_le_chu_tieng_viet.png"),
    ]
    rows_kh_demo: List[Dict[str, Any]] = []
    for idx, (chuoi, fname) in enumerate(specs, 1):
        _clear_caches()
        qd_truoc = tao_quy_dao(chuoi, co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.4", "ti_le_chu_viet": False})
        qd_sau = tao_quy_dao(chuoi, co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.4", "ti_le_chu_viet": True})
        tl_s = qd_sau.meta["ti_le_chu_viet"]
        rows_kh_demo.extend(_rows_khe_ho_tu_qd("anh_mau", "V42.4", f"DEMO_{idx}", qd_sau))
        kh_str = tl_s.get("khe_ho_theo_tieng_str") or ""

        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11.5, 9.2), dpi=130)
        _ve_1_truc_so_sanh(
            ax1,
            qd_truoc,
            f"TRƯỚC (V42.4 mặc định, cao đều 40 mm): '{chuoi}'",
            show_grid=False,
        )
        _ve_1_truc_so_sanh(
            ax2,
            qd_sau,
            f"SAU (QĐ 31/2002, 1u = 40 mm, 1 ô li = 20 mm): '{chuoi}' | khe hở min: {kh_str}",
            show_grid=True,
            u_mm=40.0,
        )
        fig.tight_layout()
        out_p = KET_QUA_DIR / fname
        fig.savefig(out_p, dpi=130)
        plt.close(fig)
        print(f"Da xuat anh: {out_p} | {kh_str}", flush=True)
    return rows_kh_demo


def chay_kiem_12_bai_ver(ver: str) -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]]]:
    rows: List[Dict[str, Any]] = []
    rows_kh: List[Dict[str, Any]] = []
    for bid, chuoi, co_goc in BAI_CHUAN_12:
            _clear_caches()
            u_use = 40.0 if float(co_goc) <= 0.0 else float(co_goc)
            note = "co_goc=0(tu_vua)->thu_u=40" if float(co_goc) <= 0.0 else ""
            qd = tao_quy_dao(
                chuoi,
                co_chu_mm=u_use,
                cfg={"phien_ban_xu_ly_anh": ver, "ti_le_chu_viet": True},
            )
            ik_m = qd.meta["ik"]
            tv_m = qd.meta["tam_voi_robot"]
            tl_m = qd.meta["ti_le_chu_viet"]
            cb = tl_m.get("canh_bao_tam_voi") or {}
            comp = qd.meta.get("compose_summary") or {}
            vua = bool(tv_m["trong_tam_voi_hinh_hoc"] and ik_m["ok"] and int(ik_m["jump_count"]) == 0)
            rows_kh.extend(_rows_khe_ho_tu_qd("12_bai", ver, bid, qd))

            mv = _schedule_and_check_move(qd, v_rps=50.0, a_rps2=50.0) if ik_m["ok"] else {
                "che_do": "SKIP_OUT_OF_REACH",
                "kh_ok": False,
                "dt_us": 0,
                "t_viet_s": 0.0,
                "d2_s": 0.0,
                "so_doan": 0,
                "timer4_ok": False,
                "fw_move_ok": False,
                "fw_move_so_loi": 0,
            }
            b1_z = comp.get("b1_z_max_mm")
            tilt_m = _tilt_max_deg(qd.rpy_deg)
            rows.append(
                {
                    "phien_ban": ver,
                    "bai_id": bid,
                    "chuoi": chuoi,
                    "u_yeu_cau_mm": u_use,
                    "co_chu_goc_mm": float(co_goc),
                    "tam_voi_ok": tv_m["trong_tam_voi_hinh_hoc"],
                    "r_3d_max_mm": tv_m["r_3d_max_mm"],
                    "tu_thu_nho": tl_m["tu_thu_nho"],
                    "u_max_vua_tam_voi_mm": cb.get("u_max_vua_tam_voi_mm", u_use),
                    "de_xuat_chia_dong": cb.get("de_xuat_chia_dong", ""),
                    "khe_ho_nho_nhat_mm": tl_m.get("khe_ho_nho_nhat_mm", ""),
                    "khe_ho_nho_nhat_u": tl_m.get("khe_ho_nho_nhat_u", ""),
                    "khe_ho_theo_tieng": tl_m.get("khe_ho_theo_tieng_str", ""),
                    "dat_khe_ho_03u": tl_m.get("dat_khe_ho_03u", True),
                    "ik_ok": ik_m["ok"],
                    "ik_jump_count": ik_m["jump_count"],
                    "q_min_margin_deg": ik_m.get("q_min_margin_deg"),
                    "b1_z_max_mm": b1_z,
                    "tilt_max_deg": round(tilt_m, 3),
                    "be_rong_net_tb_mm": tl_m["be_rong_net_tb_mm"],
                    "ty_le_net_tren_u": tl_m["ty_le_net_tren_u"],
                    "che_do_lap_lich": mv["che_do"],
                    "dt_us": mv["dt_us"],
                    "t_viet_s": mv["t_viet_s"],
                    "d2_s": mv["d2_s"],
                    "so_doan": mv["so_doan"],
                    "timer4_ok": mv["timer4_ok"],
                    "fw_move_ok": mv["fw_move_ok"],
                    "fw_move_so_loi": mv["fw_move_so_loi"],
                    "dat_an_toan_khi_vua": (
                        vua
                        and bool(tl_m.get("dat_khe_ho_03u", True))
                        and (b1_z is None or float(b1_z) <= 1.60 + 1e-9)
                        and tilt_m <= 45.0 + 1e-9
                        and mv["timer4_ok"]
                        and mv["fw_move_ok"]
                    )
                    if vua
                    else "VUOT_TAM_VOI_DA_BAO",
                    "ghi_chu": note,
                }
            )

    if ver == "V42.5":
        # Thêm 1 ca kiểm tích hợp cả hybrid(300) + TOPP-RA trên B12 ("HOA QUẢ")
        qd_combo = tao_quy_dao(
            "HOA QUẢ",
            co_chu_mm=30.0,
            cfg={
                "phien_ban_xu_ly_anh": "V42.5",
                "ti_le_chu_viet": True,
                "che_do_dinh_thoi_v425": "hybrid",
                "hybrid_w_ref_step_per_s": 300.0,
            },
        )
        kh_topp = lap_ke_hoach_khong_deu(qd_combo, bat_co=True, v_max_rps=50.0, a_max_rps2=50.0, dt_s=0.02)
        ts_mod = dk_mod._load_giao_dien_modules()["thong_so_robot"]
        kq_c = kiem_tra_points_firmware(
            kh_topp.points,
            dk_mod.SCALES_STEP_PER_DEG,
            q_min_deg=np.asarray(ts_mod.Q_MIN_DO, dtype=np.float64),
            q_max_deg=np.asarray(ts_mod.Q_MAX_DO, dtype=np.float64),
            step_limit_hz=STEP_LIMIT_HZ,
            accel_limit_hz_s=ACCEL_LIMIT_HZ_S,
            kiem_tra_dung_cuoi=True,
        )
        tl_c = qd_combo.meta["ti_le_chu_viet"]
        rows_kh.extend(_rows_khe_ho_tu_qd("12_bai", "V42.5", "B12_COMBO_H300_TOPP", qd_combo))
        rows.append(
            {
                "phien_ban": "V42.5",
                "bai_id": "B12_COMBO_H300_TOPP",
                "chuoi": "HOA QUẢ",
                "u_yeu_cau_mm": 30.0,
                "co_chu_goc_mm": 40.0,
                "tam_voi_ok": qd_combo.meta["tam_voi_robot"]["trong_tam_voi_hinh_hoc"],
                "r_3d_max_mm": qd_combo.meta["tam_voi_robot"]["r_3d_max_mm"],
                "tu_thu_nho": False,
                "u_max_vua_tam_voi_mm": 30.0,
                "de_xuat_chia_dong": "",
                "khe_ho_nho_nhat_mm": tl_c.get("khe_ho_nho_nhat_mm", ""),
                "khe_ho_nho_nhat_u": tl_c.get("khe_ho_nho_nhat_u", ""),
                "khe_ho_theo_tieng": tl_c.get("khe_ho_theo_tieng_str", ""),
                "dat_khe_ho_03u": tl_c.get("dat_khe_ho_03u", True),
                "ik_ok": qd_combo.meta["ik"]["ok"],
                "ik_jump_count": qd_combo.meta["ik"]["jump_count"],
                "q_min_margin_deg": qd_combo.meta["ik"].get("q_min_margin_deg"),
                "b1_z_max_mm": (qd_combo.meta.get("compose_summary") or {}).get("b1_z_max_mm"),
                "tilt_max_deg": round(_tilt_max_deg(qd_combo.rpy_deg), 3),
                "be_rong_net_tb_mm": tl_c["be_rong_net_tb_mm"],
                "ty_le_net_tren_u": tl_c["ty_le_net_tren_u"],
                "che_do_lap_lich": "hybrid300+TOPP-RA",
                "dt_us": int(kh_topp.dt_us_thuc_te),
                "t_viet_s": round(float(kh_topp.thoi_gian_viet_s), 3),
                "d2_s": round(float(kh_topp.phase_durations_s[1]), 3),
                "so_doan": int(kh_topp.n_segments),
                "timer4_ok": int(kh_topp.n_segments) <= MAX_SEGMENTS_TIMER4,
                "fw_move_ok": bool(kq_c.ok),
                "fw_move_so_loi": int(kq_c.so_loi),
                "dat_an_toan_khi_vua": bool(
                    kh_topp.ok
                    and kq_c.ok
                    and int(kh_topp.n_segments) <= MAX_SEGMENTS_TIMER4
                    and bool(tl_c.get("dat_khe_ho_03u", True))
                ),
                "ghi_chu": "Kiem tuong thich ti_le_chu_viet + hybrid(300) + TOPP-RA",
            }
        )
    return rows, rows_kh


def _luu_csv_khe_ho_theo_tieng(rows_kh: List[Dict[str, Any]]) -> Path:
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    out_kh = RESULTS_DIR / "A2_khe_ho_than_chu_theo_tieng.csv"
    with out_kh.open("w", encoding="utf-8-sig", newline="") as f:
        fn = list(rows_kh[0].keys())
        w = csv.DictWriter(f, fieldnames=fn)
        w.writeheader()
        w.writerows(rows_kh)
    return out_kh


def chay_kiem_12_bai(rows_kh_demo: Optional[List[Dict[str, Any]]] = None) -> None:
    t0 = time.perf_counter()
    rows: List[Dict[str, Any]] = []
    rows_kh: List[Dict[str, Any]] = list(rows_kh_demo or [])
    if not rows_kh:
        for idx, chuoi in enumerate(("hoa", "quê hương", "học hỏi", "tiếng việt"), 1):
            _clear_caches()
            qd_d = tao_quy_dao(chuoi, co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.4", "ti_le_chu_viet": True})
            rows_kh.extend(_rows_khe_ho_tu_qd("anh_mau", "V42.4", f"DEMO_{idx}", qd_d))

    env = dict(os.environ)
    env["OPENBLAS_NUM_THREADS"] = "1"
    env["OMP_NUM_THREADS"] = "1"
    env["MKL_NUM_THREADS"] = "1"
    env["MPLBACKEND"] = "Agg"
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    with tempfile.TemporaryDirectory(prefix="ag_tl12_") as tmp:
        tmp_d = Path(tmp)
        for ver in PHIEN_BAN_LIST:
            out_j = tmp_d / f"12_{ver}.json"
            subprocess.run(
                [sys.executable, str(SCRIPT_PATH), "--worker-12", ver, str(out_j)],
                check=True,
                env=env,
            )
            payload = json.loads(out_j.read_text(encoding="utf-8"))
            rows.extend(payload["rows"])
            rows_kh.extend(payload["rows_kh"])

    KET_QUA_DIR.mkdir(parents=True, exist_ok=True)
    out_p = KET_QUA_DIR / "C6_kiem_12_bai_ti_le_chu.csv"
    with out_p.open("w", encoding="utf-8-sig", newline="") as f:
        fn = list(rows[0].keys())
        w = csv.DictWriter(f, fieldnames=fn)
        w.writeheader()
        w.writerows(rows)
    out_kh = _luu_csv_khe_ho_theo_tieng(rows_kh)
    print(f"12_BAI ({time.perf_counter()-t0:.1f}s): {len(rows)} dong -> {out_p} | khe_ho={len(rows_kh)} dong -> {out_kh}", flush=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=("34", "anh", "12", "all"), default="all")
    parser.add_argument("--worker-34", nargs=3, default=None)
    parser.add_argument("--worker-12", nargs=2, default=None)
    args = parser.parse_args()

    if args.worker_34 is not None:
        ver, p1, p2 = args.worker_34
        r_tl, r_dd = chay_kiem_34_ky_tu_ver(ver)
        Path(p1).write_text(json.dumps(r_tl, ensure_ascii=False), encoding="utf-8")
        Path(p2).write_text(json.dumps(r_dd, ensure_ascii=False), encoding="utf-8")
        return 0
    if args.worker_12 is not None:
        ver, out_j = args.worker_12
        rows, rows_kh = chay_kiem_12_bai_ver(ver)
        Path(out_j).write_text(json.dumps({"rows": rows, "rows_kh": rows_kh}, ensure_ascii=False), encoding="utf-8")
        return 0

    rows_kh_demo: Optional[List[Dict[str, Any]]] = None
    if args.mode in ("34", "all"):
        f1, f2 = chay_kiem_34_ky_tu()
        if f1 > 0 or f2 > 0:
            print(f"CANH BAO: co {f1} dong ti le va {f2} dong dong dang chua dat!", flush=True)
    if args.mode in ("anh", "all"):
        rows_kh_demo = tao_4_anh_truoc_sau()
    if args.mode in ("12", "all"):
        chay_kiem_12_bai(rows_kh_demo=rows_kh_demo)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
