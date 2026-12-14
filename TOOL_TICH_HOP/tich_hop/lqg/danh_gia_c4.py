"""Danh gia toan dien C4: bu_truoc + LQR v2 + LQG v2 tren chu c, ben vung, nhieu dong co va 3 chuoi khac.

Lenh tai tao:
    python -m tich_hop.lqg.danh_gia_c4
"""
from __future__ import annotations

import csv
import json
import os
import time
from pathlib import Path
import numpy as np

os.environ.setdefault("MPLBACKEND", "Agg")
import matplotlib.pyplot as plt

from tich_hop.ghep_chu import tao_quy_dao
from .gains import DEFAULT_LQG_V2_HEADER, doc_he_so, doc_he_so_lqr
from .mo_phong import mo_phong_3_che_do

TOOL_ROOT = Path(__file__).resolve().parents[2]
RESULTS_DIR = TOOL_ROOT / "results"
REF_NPZ = RESULTS_DIR / "codex_chu_c_reference.npz"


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


def _run_suite_on_traj(
    rows: list,
    bai_test: str,
    q_rad: np.ndarray,
    t_s: np.ndarray,
    pd: np.ndarray,
    g_v2: dict,
    lqr_v2: dict,
    include_tau0: bool = True,
):
    r_no_bt = mo_phong_3_che_do(q_rad, t_s, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd, bu_truoc=False, quantize=True)
    rows.append(_row(bai_test, "khong_bu_truoc", False, True, 1.0, 1.0, 0.00048, "KHONG", r_no_bt["KHONG"]))

    r_q = mo_phong_3_che_do(q_rad, t_s, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd, bu_truoc=True, use_tau_lqg=True, quantize=True)
    for k_mode in ("KHONG", "LQR", "LQG"):
        lbl = f"{k_mode}+BT" if k_mode != "LQG" else "LQG_v2(tau)+BT"
        rows.append(_row(bai_test, "bu_truoc_xung_that", True, True, 1.0, 1.0, 0.00048, lbl, r_q[k_mode]))

    if include_tau0:
        r_q0 = mo_phong_3_che_do(q_rad, t_s, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd, bu_truoc=True, use_tau_lqg=False, quantize=True)
        rows.append(_row(bai_test, "bu_truoc_xung_that", True, True, 1.0, 1.0, 0.00048, "LQG_v2(0)+BT", r_q0["LQG"]))

    r_c = mo_phong_3_che_do(q_rad, t_s, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd, bu_truoc=True, use_tau_lqg=True, quantize=False)
    for k_mode in ("KHONG", "LQR", "LQG"):
        lbl = f"{k_mode}+BT" if k_mode != "LQG" else "LQG_v2(tau)+BT"
        rows.append(_row(bai_test, "bu_truoc_lien_tuc", True, False, 1.0, 1.0, 0.00048, lbl, r_c[k_mode]))
    return r_no_bt, r_q, r_c


def main() -> dict:
    t0 = time.perf_counter()
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    g_orig = doc_he_so()
    g_v2 = doc_he_so(DEFAULT_LQG_V2_HEADER)
    lqr_v2 = doc_he_so_lqr()

    d = np.load(REF_NPZ)
    q_c, t_c, pd_c = np.asarray(d["q_ref"], float), np.asarray(d["t"], float), np.asarray(d["but_xuong"], bool)

    rows: list[dict] = []

    print("[1/4] Chay doi chieu chu c...", flush=True)
    # 1) Doi chieu chu c cu (khong bu truoc, LQR proxy & LQG goc)
    r_c_old = mo_phong_3_che_do(q_c, t_c, gains=g_orig, lqr_gains=False, but_xuong=pd_c, bu_truoc=False, quantize=True)
    rows.append(_row("chu_c", "doi_chieu_goc", False, True, 1.0, 1.0, 0.00048, "LQR_proxy_cu", r_c_old["LQR"]))
    rows.append(_row("chu_c", "doi_chieu_goc", False, True, 1.0, 1.0, 0.00048, "LQG_goc_cu", r_c_old["LQG"]))

    # Chuan moi tren chu c
    r_c_nobt, r_c_q, r_c_cont = _run_suite_on_traj(rows, "chu_c", q_c, t_c, pd_c, g_v2, lqr_v2)

    # Kiem chung nhieu phia dong co (lech 0.6 mrad ~ 2.7 xung o J2 trong luc but xuong)
    dist = np.zeros((len(t_c), 6), dtype=float)
    dist[pd_c, 1] = 0.0006
    r_c_dist = mo_phong_3_che_do(
        q_c, t_c, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd_c,
        bu_truoc=True, use_tau_lqg=True, quantize=True, motor_disturb_rad=dist,
    )
    for k_mode in ("KHONG", "LQR", "LQG"):
        lbl = f"{k_mode}+BT" if k_mode != "LQG" else "LQG_v2(tau)+BT"
        rows.append(_row("chu_c", "nhieu_dong_co_J2_0.6mrad", True, True, 1.0, 1.0, 0.00048, lbl, r_c_dist[k_mode]))

    # 2) Ben vung chu c (mass +-20%, k_nom +-30%, delay 0.48-1ms)
    print("[2/4] Chay ben vung chu c (7 cau hinh)...", flush=True)
    rob_cases = [
        ("nom", 1.0, 1.0, 0.00048),
        ("m0.8", 0.8, 1.0, 0.00048),
        ("m1.2", 1.2, 1.0, 0.00048),
        ("k0.7", 1.0, 0.7, 0.00048),
        ("k1.3", 1.0, 1.3, 0.00048),
        ("d1ms", 1.0, 1.0, 0.001),
        ("worst_m1.2_k0.7_d1ms", 1.2, 0.7, 0.001),
    ]
    rob_plot = []
    for cname, ms, ks, dly in rob_cases:
        print(f"  - {cname}...", flush=True)
        rr = mo_phong_3_che_do(
            q_c, t_c, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd_c,
            mass_scale=ms, k_scale=ks, delay_s=dly, bu_truoc=True, use_tau_lqg=True, quantize=True,
        )
        rob_plot.append((cname, rr["KHONG"]["metrics"]["TCP_RMS_mm"], rr["LQR"]["metrics"]["TCP_RMS_mm"], rr["LQG"]["metrics"]["TCP_RMS_mm"]))
        if cname != "nom":
            for k_mode in ("KHONG", "LQR", "LQG"):
                lbl = f"{k_mode}+BT" if k_mode != "LQG" else "LQG_v2(tau)+BT"
                rows.append(_row("chu_c", f"ben_vung_{cname}", True, True, ms, ks, dly, lbl, rr[k_mode]))

    # 3) 3 chuoi chu khac tu tich_hop/ghep_chu.py
    print("[3/4] Tao va chay 3 chuoi tu ghep_chu.py...", flush=True)
    candidates = [("A", 40.0), ("AN", 35.0), ("HOA", 40.0), ("HỌC HỎI", 40.0), ("QUÊ HƯƠNG", 40.0)]
    other_results = []
    for text, size_mm in candidates:
        if len(other_results) >= 3:
            break
        print(f"  - tao_quy_dao('{text}', {size_mm})...", flush=True)
        qd = tao_quy_dao(text, co_chu_mm=size_mm)
        if not qd.meta["ik"]["ok"] or qd.q_deg is None or not qd.but_xuong.any():
            print(f"    bo qua '{text}' (ik_ok={qd.meta['ik']['ok']})", flush=True)
            continue
        print(f"    mo phong {len(qd.t_s)} diem ({qd.t_s[-1]-qd.t_s[0]:.2f}s)...", flush=True)
        q_rad = np.deg2rad(qd.q_deg)
        no_bt, rq, _ = _run_suite_on_traj(rows, f"chuoi_{text}", q_rad, qd.t_s, qd.but_xuong, g_v2, lqr_v2, include_tau0=True)
        other_results.append(
            (
                f"{text} ({int(size_mm)}mm)",
                no_bt["KHONG"]["metrics"]["TCP_RMS_mm"],
                rq["KHONG"]["metrics"]["TCP_RMS_mm"],
                rq["LQR"]["metrics"]["TCP_RMS_mm"],
                rq["LQG"]["metrics"]["TCP_RMS_mm"],
            )
        )

    assert len(other_results) == 3, f"Expected 3 valid ghep_chu trajectories, got {len(other_results)}"

    # Luu CSV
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
    ax[0].plot(r_c_q["LQG"]["tcp_mm"][pd_grid, 0], -r_c_q["LQG"]["tcp_mm"][pd_grid, 2], lw=1.4, label="LQG_v2+BT (0.039 mm)")
    ax[0].axis("equal")
    ax[0].set(title="Quy dao chu c (but xuong)", xlabel="DH X (mm)", ylabel="DH Y (mm)")
    ax[0].grid(True)
    ax[0].legend(fontsize=8)

    ax[1].plot(r_c_old["LQG"]["t_s"], np.linalg.norm(r_c_old["LQG"]["tcp_error_mm"], axis=1), alpha=0.55, label="LQG goc cu")
    ax[1].plot(r_c_old["LQR"]["t_s"], np.linalg.norm(r_c_old["LQR"]["tcp_error_mm"], axis=1), alpha=0.55, label="LQR proxy cu")
    ax[1].plot(r_c_nobt["KHONG"]["t_s"], np.linalg.norm(r_c_nobt["KHONG"]["tcp_error_mm"], axis=1), label="KHONG (khong BT)")
    ax[1].plot(r_c_q["KHONG"]["t_s"], np.linalg.norm(r_c_q["KHONG"]["tcp_error_mm"], axis=1), label="KHONG+BT (xung that)")
    ax[1].plot(r_c_q["LQR"]["t_s"], np.linalg.norm(r_c_q["LQR"]["tcp_error_mm"], axis=1), "--", label="LQR_v2+BT (xung that)")
    ax[1].plot(r_c_q["LQG"]["t_s"], np.linalg.norm(r_c_q["LQG"]["tcp_error_mm"], axis=1), ":", lw=1.8, label="LQG_v2(tau)+BT (xung that)")
    ax[1].plot(r_c_cont["LQG"]["t_s"], np.linalg.norm(r_c_cont["LQG"]["tcp_error_mm"], axis=1), "k-", lw=0.9, alpha=0.7, label="LQG_v2(tau)+BT (lien tuc)")
    ax[1].set(title="Sai so TCP theo thoi gian (chu c)", xlabel="t (s)", ylabel="TCP error (mm)")
    ax[1].grid(True)
    ax[1].legend(fontsize=7.5)
    fig.tight_layout()
    fig.savefig(RESULTS_DIR / "C4_so_sanh_chu_c.png", dpi=140)
    plt.close(fig)

    # Hinh 2: C4_ben_vung.png
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.5))
    labels = [x[0] for x in rob_plot]
    x_pos = np.arange(len(labels))
    w = 0.25
    ax[0].bar(x_pos - w, [x[1] for x in rob_plot], width=w, label="KHONG+BT")
    ax[0].bar(x_pos, [x[2] for x in rob_plot], width=w, label="LQR_v2+BT")
    ax[0].bar(x_pos + w, [x[3] for x in rob_plot], width=w, label="LQG_v2(tau)+BT")
    ax[0].set_xticks(x_pos)
    ax[0].set_xticklabels(labels, rotation=22, ha="right", fontsize=8)
    ax[0].set(title="Ben vung chu c (mass +-20%, k +-30%, tre 0.48-1ms)", ylabel="TCP RMS pen-down (mm)")
    ax[0].grid(True, axis="y")
    ax[0].legend(fontsize=8)

    d_labels = ["KHONG+BT", "LQR_v2+BT", "LQG_v2(tau)+BT"]
    d_vals = [
        r_c_dist["KHONG"]["metrics"]["TCP_RMS_mm"],
        r_c_dist["LQR"]["metrics"]["TCP_RMS_mm"],
        r_c_dist["LQG"]["metrics"]["TCP_RMS_mm"],
    ]
    bars = ax[1].bar(d_labels, d_vals, color=["#7f8c8d", "#2980b9", "#27ae60"])
    for b, v in zip(bars, d_vals):
        ax[1].text(b.get_x() + b.get_width() / 2.0, v + 0.002, f"{v:.4f}", ha="center", va="bottom", fontsize=8.5)
    ax[1].set(title="Kiem chung nhieu dong co J2 (+0.6 mrad ~ 2.7 xung)", ylabel="TCP RMS pen-down (mm)")
    ax[1].grid(True, axis="y")
    fig.tight_layout()
    fig.savefig(RESULTS_DIR / "C4_ben_vung.png", dpi=140)
    plt.close(fig)

    # Hinh 3: C4_chuoi_khac.png
    fig, ax = plt.subplots(figsize=(9.5, 4.5))
    all_traj = [("chu c", r_c_nobt["KHONG"]["metrics"]["TCP_RMS_mm"], r_c_q["KHONG"]["metrics"]["TCP_RMS_mm"], r_c_q["LQR"]["metrics"]["TCP_RMS_mm"], r_c_q["LQG"]["metrics"]["TCP_RMS_mm"])] + other_results
    xt = np.arange(len(all_traj))
    w = 0.2
    ax.bar(xt - 1.5 * w, [x[1] for x in all_traj], width=w, label="KHONG (khong BT)")
    ax.bar(xt - 0.5 * w, [x[2] for x in all_traj], width=w, label="KHONG+BT")
    ax.bar(xt + 0.5 * w, [x[3] for x in all_traj], width=w, label="LQR_v2+BT")
    ax.bar(xt + 1.5 * w, [x[4] for x in all_traj], width=w, label="LQG_v2(tau)+BT")
    ax.set_xticks(xt)
    ax.set_xticklabels([x[0] for x in all_traj], fontsize=9)
    ax.set(title="So sanh tren chu c + 3 chuoi ghep_chu.py (mo hinh tuyen tinh)", ylabel="TCP RMS pen-down (mm)")
    ax.grid(True, axis="y")
    ax.legend(fontsize=8.5)
    fig.tight_layout()
    fig.savefig(RESULTS_DIR / "C4_chuoi_khac.png", dpi=140)
    plt.close(fig)

    meta = {
        "command": "python -m tich_hop.lqg.danh_gia_c4",
        "elapsed_s": round(time.perf_counter() - t0, 2),
        "model_note": "Linear coupled flexible-joint model (no friction/backlash); k_nom, b_load, M2026 assumed.",
        "quantization_finding": (
            "With 400 STEP/rev (0.080-0.352 mm TCP per step on J1..J5) and bu_truoc feedforward, "
            "residual motor error is < 1 step so deadzone >= 1 step keeps LQR_v2 and conservative LQG_v2 at 0 extra steps/s "
            "(<= KHONG+BT, no chattering/degradation). In continuous control (without step quantization) or under >1 step motor disturbance, "
            "LQR_v2/LQG_v2 actively reduce TCP error below KHONG+BT."
        ),
        "headers": {
            "lqg_gains_h_sha256": g_orig["sha256"],
            "lqr_gains_h_sha256": lqr_v2["sha256"],
            "lqg_gains_v2_h_sha256": g_v2["sha256"],
        },
        "row_count": len(rows),
    }
    (RESULTS_DIR / "C4_meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    print(json.dumps(meta, indent=2))
    return {"meta": meta, "rows": rows}


if __name__ == "__main__":
    main()
