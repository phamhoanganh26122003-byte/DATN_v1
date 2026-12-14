"""Danh gia C4 dot 2: so sanh thoi gian video vs sau lap lich giao_dien, ben vung 3 chuoi va nhieu dong co.

Lenh tai tao:
    python -m tich_hop.lqg.danh_gia_c4
"""
from __future__ import annotations

import csv
import gc
import importlib.util
import json
import os
import sys
import time
import types
from pathlib import Path
import numpy as np

os.environ.setdefault("MPLBACKEND", "Agg")
import matplotlib.pyplot as plt

from tich_hop.ghep_chu import tao_quy_dao
from .gains import DEFAULT_LQG_V2_HEADER, doc_he_so, doc_he_so_lqr
from .mo_phong import mo_phong_3_che_do

TOOL_ROOT = Path(__file__).resolve().parents[2]
REPO_ROOT = TOOL_ROOT.parent
GIAO_DIEN_MODULES = REPO_ROOT / "giao_dien_dieu_khien_stm32" / "modules"
RESULTS_DIR = TOOL_ROOT / "results"
REF_NPZ = RESULTS_DIR / "codex_chu_c_reference.npz"

RATIOS = (18, 70, 100, 33, 21, 1)
SCALES = np.array([400.0 * r / 360.0 for r in RATIOS], dtype=float)
ROB_CASES = [
    ("m0.8", 0.8, 1.0, 0.00048),
    ("m1.2", 1.2, 1.0, 0.00048),
    ("k0.7", 1.0, 0.7, 0.00048),
    ("k1.3", 1.0, 1.3, 0.00048),
    ("d1ms", 1.0, 1.0, 0.001),
    ("worst_m1.2_k0.7_d1ms", 1.2, 0.7, 0.001),
]


def _load_gd_trajectory():
    old_dwb = sys.dont_write_bytecode
    sys.dont_write_bytecode = True
    try:
        pkg_name = "_c4_gd_modules"
        if pkg_name not in sys.modules:
            pkg = types.ModuleType(pkg_name)
            pkg.__path__ = [str(GIAO_DIEN_MODULES)]
            sys.modules[pkg_name] = pkg
        for mod_short in ("thong_so_robot", "trajectory"):
            full = f"{pkg_name}.{mod_short}"
            if full not in sys.modules:
                spec = importlib.util.spec_from_file_location(full, str(GIAO_DIEN_MODULES / f"{mod_short}.py"))
                assert spec is not None and spec.loader is not None
                mod = importlib.util.module_from_spec(spec)
                sys.modules[full] = mod
                spec.loader.exec_module(mod)
        return sys.modules[f"{pkg_name}.trajectory"]
    finally:
        sys.dont_write_bytecode = old_dwb


def _kin_stats(q_rad: np.ndarray, t_s: np.ndarray) -> dict:
    v = np.gradient(q_rad, t_s, axis=0)
    a = np.gradient(v, t_s, axis=0)
    v_step = np.abs(np.rad2deg(v)) * SCALES
    a_step = np.abs(np.rad2deg(a)) * SCALES
    return {
        "dur_s": round(float(t_s[-1] - t_s[0]), 3),
        "max_v_rad_s": round(float(np.max(np.abs(v))), 4),
        "max_a_rad_s2": round(float(np.max(np.abs(a))), 2),
        "max_step_s": int(round(float(np.max(v_step)))),
        "max_step_s2": int(round(float(np.max(a_step)))),
    }


def _lap_lich_giao_dien(qd, v_rps: float = 50.0, a_rps2: float = 50.0, dt_us: int = 20000):
    gd_traj = _load_gd_trajectory()
    rates, accels = gd_traj.motor_limits_to_steps(v_rps, a_rps2)
    t_raw = np.asarray(qd.t_s, dtype=float) - float(qd.t_s[0])
    pts_d2 = np.column_stack([t_raw, np.asarray(qd.q_deg, dtype=float)])
    fp, _ = gd_traj.fit_timing(pts_d2, SCALES, interval_us=dt_us, max_rate=rates, max_accel=accels)
    segs = list(gd_traj.to_segments(fp, SCALES, max_rate=rates, max_accel=accels))
    gd_traj.preflight_check_batch(fp, SCALES, max_rate=rates, max_accel=accels)
    arr = np.asarray(fp, dtype=float)
    t_sched = arr[:, 0]
    q_sched_rad = np.deg2rad(arr[:, 1:7])
    pd_sched = np.interp(t_sched * (t_raw[-1] / t_sched[-1]), t_raw, np.asarray(qd.but_xuong, dtype=float)) > 0.5
    stats = {
        "raw": _kin_stats(np.deg2rad(qd.q_deg), t_raw),
        "scheduled": _kin_stats(q_sched_rad, t_sched),
        "preflight_ok": True,
        "segments": len(segs),
        "v_limit_rps": v_rps,
        "a_limit_rps2": a_rps2,
        "dt_ms": dt_us / 1000.0,
    }
    return q_sched_rad, t_sched, pd_sched, stats


def _row(
    bai_test: str,
    kich_ban: str,
    bu_truoc: bool,
    luong_tu: bool,
    mass_scale: float,
    k_scale: float,
    delay_s: float,
    mode_name: str,
    res_item: dict,
) -> dict:
    m = res_item["metrics"]
    u_rms_max_mrad = float(np.max(m["u_RMS_rad"]) * 1000.0)
    extra_steps = float(sum(m["extra_STEP_per_s"]))
    psd_peak_j2 = float(m["e_v_psd_peak_hz"][1]) if m["e_v_psd_peak_hz"] is not None else 0.0
    psd_rms_j2 = float(m["e_v_psd_band_rms"][1]) if m["e_v_psd_band_rms"] is not None else 0.0
    return {
        "bai_test": bai_test,
        "kich_ban": kich_ban,
        "bu_truoc": int(bu_truoc),
        "luong_tu": int(luong_tu),
        "mass_scale": mass_scale,
        "k_scale": k_scale,
        "delay_ms": round(delay_s * 1000.0, 3),
        "mode": mode_name,
        "TCP_RMS_mm": round(float(m["TCP_RMS_mm"]), 5),
        "TCP_max_mm": round(float(m["TCP_max_mm"]), 5),
        "u_RMS_max_mrad": round(u_rms_max_mrad, 4),
        "extra_STEP_per_s": round(extra_steps, 2),
        "e_v_psd_peak_hz_J2": round(psd_peak_j2, 2),
        "e_v_psd_band_rms_J2": round(psd_rms_j2, 5),
    }


def _run_nominal(
    rows: list,
    bai_test: str,
    prefix: str,
    q_rad: np.ndarray,
    t_s: np.ndarray,
    pd: np.ndarray,
    g_v2: dict,
    lqr_v2: dict,
    include_cont: bool = True,
    luu_lich_su: bool = False,
):
    r_no_bt = mo_phong_3_che_do(q_rad, t_s, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd, bu_truoc=False, quantize=True, luu_lich_su=luu_lich_su)
    rows.append(_row(bai_test, f"{prefix}_khong_bt", False, True, 1.0, 1.0, 0.00048, "KHONG", r_no_bt["KHONG"]))

    r_fw = mo_phong_3_che_do(q_rad, t_s, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd, bu_truoc=True, use_tau_lqg=False, quantize=True, luu_lich_su=luu_lich_su)
    rows.append(_row(bai_test, f"{prefix}_xung_that", True, True, 1.0, 1.0, 0.00048, "KHONG+BT", r_fw["KHONG"]))
    rows.append(_row(bai_test, f"{prefix}_xung_that", True, True, 1.0, 1.0, 0.00048, "LQR+BT", r_fw["LQR"]))
    rows.append(_row(bai_test, f"{prefix}_xung_that", True, True, 1.0, 1.0, 0.00048, "LQG_v2_fw(tau=0)+BT", r_fw["LQG"]))

    r_pc = mo_phong_3_che_do(q_rad, t_s, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd, bu_truoc=True, use_tau_lqg=True, quantize=True, luu_lich_su=False)
    rows.append(_row(bai_test, f"{prefix}_xung_that", True, True, 1.0, 1.0, 0.00048, "LQG_v2_pc(tau)+BT", r_pc["LQG"]))
    del r_pc

    r_c = None
    if include_cont:
        r_c = mo_phong_3_che_do(q_rad, t_s, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd, bu_truoc=True, use_tau_lqg=True, quantize=False, luu_lich_su=luu_lich_su)
        rows.append(_row(bai_test, f"{prefix}_lien_tuc", True, False, 1.0, 1.0, 0.00048, "KHONG+BT", r_c["KHONG"]))
        rows.append(_row(bai_test, f"{prefix}_lien_tuc", True, False, 1.0, 1.0, 0.00048, "LQR+BT", r_c["LQR"]))
        rows.append(_row(bai_test, f"{prefix}_lien_tuc", True, False, 1.0, 1.0, 0.00048, "LQG_v2_pc(tau)+BT", r_c["LQG"]))
    gc.collect()
    return r_no_bt, r_fw, None, r_c


def main() -> dict:
    t0 = time.perf_counter()
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    g_orig = doc_he_so()
    g_v2 = doc_he_so(DEFAULT_LQG_V2_HEADER)
    lqr_v2 = doc_he_so_lqr()

    d = np.load(REF_NPZ)
    q_c, t_c, pd_c = np.asarray(d["q_ref"], float), np.asarray(d["t"], float), np.asarray(d["but_xuong"], bool)

    rows: list[dict] = []
    kin_summary = {"chu_c": _kin_stats(q_c, t_c)}

    print("[1/4] Doi chieu + nhieu dong co + ben vung tren chu c...", flush=True)
    r_c_old = mo_phong_3_che_do(q_c, t_c, gains=g_orig, lqr_gains=False, but_xuong=pd_c, bu_truoc=False, quantize=True)
    rows.append(_row("chu_c", "doi_chieu_goc", False, True, 1.0, 1.0, 0.00048, "LQR_proxy_cu", r_c_old["LQR"]))
    rows.append(_row("chu_c", "doi_chieu_goc", False, True, 1.0, 1.0, 0.00048, "LQG_goc_cu", r_c_old["LQG"]))

    r_c_nobt, r_c_fw, _, r_c_cont = _run_nominal(rows, "chu_c", "bu_truoc", q_c, t_c, pd_c, g_v2, lqr_v2, include_cont=True, luu_lich_su=True)

    # Nhieu buoc phia dong co J2 (0.6 mrad va 1.5 mrad)
    dist_plot = {}
    for amp in (0.0006, 0.0015):
        dist = np.zeros((len(t_c), 6), dtype=float)
        dist[pd_c, 1] = amp
        r_d_fw = mo_phong_3_che_do(q_c, t_c, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd_c, bu_truoc=True, use_tau_lqg=False, quantize=True, motor_disturb_rad=dist, luu_lich_su=False)
        r_d_pc = mo_phong_3_che_do(q_c, t_c, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd_c, bu_truoc=True, use_tau_lqg=True, quantize=True, motor_disturb_rad=dist, luu_lich_su=False)
        tag = f"nhieu_dong_co_J2_{amp*1e3:.1f}mrad"
        rows.append(_row("chu_c", tag, True, True, 1.0, 1.0, 0.00048, "KHONG+BT", r_d_fw["KHONG"]))
        rows.append(_row("chu_c", tag, True, True, 1.0, 1.0, 0.00048, "LQR+BT", r_d_fw["LQR"]))
        rows.append(_row("chu_c", tag, True, True, 1.0, 1.0, 0.00048, "LQG_v2_fw(tau=0)+BT", r_d_fw["LQG"]))
        rows.append(_row("chu_c", tag, True, True, 1.0, 1.0, 0.00048, "LQG_v2_pc(tau)+BT", r_d_pc["LQG"]))
        if abs(amp - 0.0006) < 1e-9:
            dist_plot = {
                "KHONG+BT": r_d_fw["KHONG"]["metrics"]["TCP_RMS_mm"],
                "LQR+BT": r_d_fw["LQR"]["metrics"]["TCP_RMS_mm"],
                "LQG_v2_fw(tau=0)+BT": r_d_fw["LQG"]["metrics"]["TCP_RMS_mm"],
            }
        del r_d_fw, r_d_pc
        gc.collect()

    rob_chu_c = [("nom", r_c_fw["KHONG"]["metrics"]["TCP_RMS_mm"], r_c_fw["LQR"]["metrics"]["TCP_RMS_mm"], r_c_fw["LQG"]["metrics"]["TCP_RMS_mm"])]
    for cname, ms, ks, dly in ROB_CASES:
        r_rfw = mo_phong_3_che_do(q_c, t_c, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd_c, mass_scale=ms, k_scale=ks, delay_s=dly, bu_truoc=True, use_tau_lqg=False, quantize=True, luu_lich_su=False)
        r_rpc = mo_phong_3_che_do(q_c, t_c, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd_c, mass_scale=ms, k_scale=ks, delay_s=dly, bu_truoc=True, use_tau_lqg=True, quantize=True, luu_lich_su=False)
        rows.append(_row("chu_c", f"ben_vung_{cname}", True, True, ms, ks, dly, "KHONG+BT", r_rfw["KHONG"]))
        rows.append(_row("chu_c", f"ben_vung_{cname}", True, True, ms, ks, dly, "LQR+BT", r_rfw["LQR"]))
        rows.append(_row("chu_c", f"ben_vung_{cname}", True, True, ms, ks, dly, "LQG_v2_fw(tau=0)+BT", r_rfw["LQG"]))
        rows.append(_row("chu_c", f"ben_vung_{cname}", True, True, ms, ks, dly, "LQG_v2_pc(tau)+BT", r_rpc["LQG"]))
        rob_chu_c.append((cname, r_rfw["KHONG"]["metrics"]["TCP_RMS_mm"], r_rfw["LQR"]["metrics"]["TCP_RMS_mm"], r_rfw["LQG"]["metrics"]["TCP_RMS_mm"]))
        del r_rfw, r_rpc
        gc.collect()

    print("[2/4] Tao va lap lich 3 chuoi tu ghep_chu.py + giao_dien...", flush=True)
    raw_vs_sched = []
    rob_3chuoi = {}
    for text, size_mm in [("A", 40.0), ("AN", 35.0), ("HOA", 40.0)]:
        qd = tao_quy_dao(text, co_chu_mm=size_mm)
        assert qd.meta["ik"]["ok"] and qd.q_deg is not None
        q_raw = np.deg2rad(qd.q_deg)
        t_raw = np.asarray(qd.t_s, float)
        pd_raw = np.asarray(qd.but_xuong, bool)

        print(f"  - {text}: raw {len(t_raw)} diem ({t_raw[-1]-t_raw[0]:.2f}s)...", flush=True)
        r_raw_nobt, r_raw_fw, _, _ = _run_nominal(rows, f"chuoi_{text}", "raw_video", q_raw, t_raw, pd_raw, g_v2, lqr_v2, include_cont=False)

        q_sch, t_sch, pd_sch, stats = _lap_lich_giao_dien(qd)
        kin_summary[f"chuoi_{text}"] = stats
        print(f"    sau lap lich giao_dien: {len(t_sch)} diem ({t_sch[-1]:.2f}s, preflight OK)...", flush=True)
        r_sch_nobt, r_sch_fw, _, _ = _run_nominal(rows, f"chuoi_{text}", "sau_lap_lich_gd", q_sch, t_sch, pd_sch, g_v2, lqr_v2, include_cont=True)

        raw_vs_sched.append({
            "label": f"{text} ({int(size_mm)}mm)",
            "raw_KHONG": r_raw_nobt["KHONG"]["metrics"]["TCP_RMS_mm"],
            "raw_LQG_fw": r_raw_fw["LQG"]["metrics"]["TCP_RMS_mm"],
            "sch_KHONG": r_sch_nobt["KHONG"]["metrics"]["TCP_RMS_mm"],
            "sch_KHONG_BT": r_sch_fw["KHONG"]["metrics"]["TCP_RMS_mm"],
            "sch_LQR_BT": r_sch_fw["LQR"]["metrics"]["TCP_RMS_mm"],
            "sch_LQG_fw_BT": r_sch_fw["LQG"]["metrics"]["TCP_RMS_mm"],
        })

        print(f"    chay 6 ca ben vung sau lap lich cho {text}...", flush=True)
        rob_list = [("nom", r_sch_fw["KHONG"]["metrics"]["TCP_RMS_mm"], r_sch_fw["LQR"]["metrics"]["TCP_RMS_mm"], r_sch_fw["LQG"]["metrics"]["TCP_RMS_mm"])]
        for cname, ms, ks, dly in ROB_CASES:
            rr = mo_phong_3_che_do(q_sch, t_sch, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd_sch, mass_scale=ms, k_scale=ks, delay_s=dly, bu_truoc=True, use_tau_lqg=False, quantize=True, luu_lich_su=False)
            rows.append(_row(f"chuoi_{text}", f"sau_lap_lich_ben_vung_{cname}", True, True, ms, ks, dly, "KHONG+BT", rr["KHONG"]))
            rows.append(_row(f"chuoi_{text}", f"sau_lap_lich_ben_vung_{cname}", True, True, ms, ks, dly, "LQR+BT", rr["LQR"]))
            rows.append(_row(f"chuoi_{text}", f"sau_lap_lich_ben_vung_{cname}", True, True, ms, ks, dly, "LQG_v2_fw(tau=0)+BT", rr["LQG"]))
            rob_list.append((cname, rr["KHONG"]["metrics"]["TCP_RMS_mm"], rr["LQR"]["metrics"]["TCP_RMS_mm"], rr["LQG"]["metrics"]["TCP_RMS_mm"]))
            del rr
            gc.collect()
        rob_3chuoi[text] = rob_list

    print("[3/4] Luu C4_so_sanh.csv va ve 3 hinh...", flush=True)
    csv_path = RESULTS_DIR / "C4_so_sanh.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    # Hinh 1: C4_so_sanh_chu_c.png
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.5))
    pd_grid = r_c_nobt["KHONG"]["but_xuong"]
    ax[0].plot(r_c_nobt["KHONG"]["tcp_ref_mm"][pd_grid, 0], -r_c_nobt["KHONG"]["tcp_ref_mm"][pd_grid, 2], "k--", lw=1.2, label="Tham chieu")
    ax[0].plot(r_c_old["LQG"]["tcp_mm"][pd_grid, 0], -r_c_old["LQG"]["tcp_mm"][pd_grid, 2], alpha=0.65, label="LQG goc cu (0.395 mm)")
    ax[0].plot(r_c_nobt["KHONG"]["tcp_mm"][pd_grid, 0], -r_c_nobt["KHONG"]["tcp_mm"][pd_grid, 2], alpha=0.8, label="KHONG (0.082 mm)")
    ax[0].plot(r_c_fw["LQG"]["tcp_mm"][pd_grid, 0], -r_c_fw["LQG"]["tcp_mm"][pd_grid, 2], lw=1.4, label="LQG_v2_fw(tau=0)+BT (0.039 mm)")
    ax[0].axis("equal")
    ax[0].set(title="Quy dao chu c (but xuong)", xlabel="DH X (mm)", ylabel="DH Y (mm)")
    ax[0].grid(True)
    ax[0].legend(fontsize=8)

    ax[1].plot(r_c_old["LQG"]["t_s"], np.linalg.norm(r_c_old["LQG"]["tcp_error_mm"], axis=1), alpha=0.55, label="LQG goc cu")
    ax[1].plot(r_c_old["LQR"]["t_s"], np.linalg.norm(r_c_old["LQR"]["tcp_error_mm"], axis=1), alpha=0.55, label="LQR proxy cu")
    ax[1].plot(r_c_nobt["KHONG"]["t_s"], np.linalg.norm(r_c_nobt["KHONG"]["tcp_error_mm"], axis=1), label="KHONG (khong BT)")
    ax[1].plot(r_c_fw["KHONG"]["t_s"], np.linalg.norm(r_c_fw["KHONG"]["tcp_error_mm"], axis=1), label="KHONG+BT")
    ax[1].plot(r_c_fw["LQR"]["t_s"], np.linalg.norm(r_c_fw["LQR"]["tcp_error_mm"], axis=1), "--", label="LQR+BT")
    ax[1].plot(r_c_fw["LQG"]["t_s"], np.linalg.norm(r_c_fw["LQG"]["tcp_error_mm"], axis=1), ":", lw=1.8, label="LQG_v2_fw(tau=0)+BT")
    ax[1].plot(r_c_cont["LQG"]["t_s"], np.linalg.norm(r_c_cont["LQG"]["tcp_error_mm"], axis=1), "k-", lw=0.9, alpha=0.7, label="LQG_v2_pc(tau)+BT (lien tuc)")
    ax[1].set(title="Sai so TCP theo thoi gian (chu c)", xlabel="t (s)", ylabel="TCP error (mm)")
    ax[1].grid(True)
    ax[1].legend(fontsize=7.5)
    fig.tight_layout()
    fig.savefig(RESULTS_DIR / "C4_so_sanh_chu_c.png", dpi=140)
    plt.close(fig)

    # Hinh 2: C4_ben_vung.png (chu c + 3 chuoi sau lap lich + nhieu dong co J2)
    fig, axes = plt.subplots(2, 2, figsize=(13, 8))
    for ax, (title, data) in zip(
        [axes[0, 0], axes[0, 1], axes[1, 0]],
        [("Ben vung chu c", rob_chu_c), ("Ben vung chuoi A (sau lap lich)", rob_3chuoi["A"]), ("Ben vung chuoi AN & HOA (max 3 che do)", rob_3chuoi["HOA"])],
    ):
        labels = [x[0] for x in data]
        xp = np.arange(len(labels))
        w = 0.25
        ax.bar(xp - w, [x[1] for x in data], width=w, label="KHONG+BT")
        ax.bar(xp, [x[2] for x in data], width=w, label="LQR+BT")
        ax.bar(xp + w, [x[3] for x in data], width=w, label="LQG_v2_fw(tau=0)+BT")
        ax.set_xticks(xp)
        ax.set_xticklabels(labels, rotation=22, ha="right", fontsize=8)
        ax.set(title=title, ylabel="TCP RMS (mm)")
        ax.grid(True, axis="y")
        ax.legend(fontsize=7.5)

    ax_d = axes[1, 1]
    d_lbl = ["KHONG+BT", "LQR+BT", "LQG_v2_fw(tau=0)+BT"]
    d_val = [dist_plot[k] for k in d_lbl]
    bars = ax_d.bar(d_lbl, d_val, color=["#7f8c8d", "#2980b9", "#27ae60"])
    for b, v in zip(bars, d_val):
        ax_d.text(b.get_x() + b.get_width() / 2.0, v + 0.002, f"{v:.4f}", ha="center", va="bottom", fontsize=8.5)
    ax_d.set(title="Nhieu buoc dong co J2 (+0.6 mrad, chu c)", ylabel="TCP RMS (mm)")
    ax_d.grid(True, axis="y")
    fig.tight_layout()
    fig.savefig(RESULTS_DIR / "C4_ben_vung.png", dpi=140)
    plt.close(fig)

    # Hinh 3: C4_chuoi_khac.png (raw_video vs sau_lap_lich_gd)
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.6))
    xt = np.arange(len(raw_vs_sched))
    w = 0.25
    ax[0].bar(xt - w / 2, [x["raw_KHONG"] for x in raw_vs_sched], width=w, label="Raw video KHONG")
    ax[0].bar(xt + w / 2, [x["sch_KHONG"] for x in raw_vs_sched], width=w, label="Sau lap lich giao_dien KHONG")
    ax[0].set_xticks(xt)
    ax[0].set_xticklabels([x["label"] for x in raw_vs_sched])
    ax[0].set(title="Anh huong thoi gian video vs sau lap lich (KHONG bu)", ylabel="TCP RMS (mm)")
    ax[0].grid(True, axis="y")
    ax[0].legend(fontsize=8)

    w2 = 0.2
    ax[1].bar(xt - 1.5 * w2, [x["sch_KHONG"] for x in raw_vs_sched], width=w2, label="KHONG (no BT)")
    ax[1].bar(xt - 0.5 * w2, [x["sch_KHONG_BT"] for x in raw_vs_sched], width=w2, label="KHONG+BT")
    ax[1].bar(xt + 0.5 * w2, [x["sch_LQR_BT"] for x in raw_vs_sched], width=w2, label="LQR+BT")
    ax[1].bar(xt + 1.5 * w2, [x["sch_LQG_fw_BT"] for x in raw_vs_sched], width=w2, label="LQG_v2_fw(tau=0)+BT")
    ax[1].set_xticks(xt)
    ax[1].set_xticklabels([x["label"] for x in raw_vs_sched])
    ax[1].set(title="Sau lap lich giao_dien: 3 che do (xung that)", ylabel="TCP RMS (mm)")
    ax[1].grid(True, axis="y")
    ax[1].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS_DIR / "C4_chuoi_khac.png", dpi=140)
    plt.close(fig)

    meta = {
        "command": "python -m tich_hop.lqg.danh_gia_c4",
        "elapsed_s": round(time.perf_counter() - t0, 2),
        "model_note": "Linear coupled flexible-joint model (no friction/backlash); k_nom, b_load, M2026 assumed.",
        "firmware_truth_note": (
            "Firmware main.c calls ctrl_step(..., NULL) so real firmware behavior corresponds to LQG_v2_fw(tau=0)+BT; "
            "LQG_v2_pc(tau)+BT is the theoretical upper bound if tau_ff is transmitted in a future protocol."
        ),
        "kinematics_raw_vs_scheduled": kin_summary,
        "headers": {
            "lqg_gains_h_sha256": g_orig["sha256"],
            "lqr_gains_h_sha256": lqr_v2["sha256"],
            "lqg_gains_v2_h_sha256": g_v2["sha256"],
        },
        "row_count": len(rows),
    }
    (RESULTS_DIR / "C4_meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    print("[4/4] Xong:", json.dumps(meta, indent=2), flush=True)
    return {"meta": meta, "rows": rows}


if __name__ == "__main__":
    main()
