"""Thiet ke lai LQR (co khau gan dung tich phan) va LQG (Kalman co trang thai nhieu phia dong co) cho mo hinh v461 (4000 PPR) — LENH_ANTIGRAVITY_14.

Lenh tai tao:
    python -m tich_hop.lqg.thiet_ke_v461
Xuat ra (CHI trong results/, KHONG chep vao firmware/):
    results/lqr_gains_v461.h
    results/lqg_gains_v461.h
    results/A4_audit72_v461.json
"""
from __future__ import annotations

import hashlib
import json
from datetime import datetime
from pathlib import Path
import numpy as np
from scipy.linalg import expm, solve_discrete_are

from .kiem_tra import _closed_loop_matrices, kiem_tra_72, kiem_tra_72_lqr
from .mo_hinh import (
    V461_ENC_CPR,
    V461_PPR,
    V461_RATIOS,
    V461_WORKSPACE_POSES_DEG,
    bl_v461,
    cc_v461,
    jm_v461,
    kk_v461,
    mg_v461,
    wn_v461,
    zz_v461,
)

TOOL_ROOT = Path(__file__).resolve().parents[2]
RESULTS_DIR = TOOL_ROOT / "results"
LQR_V461_OUT = RESULTS_DIR / "lqr_gains_v461.h"
LQG_V461_OUT = RESULTS_DIR / "lqg_gains_v461.h"
AUDIT_V461_OUT = RESULTS_DIR / "A4_audit72_v461.json"

TS = 0.001
LQR_V461_DEADZONE_STEPS = 4.0
LQR_V461_HYST = 1.05
LQG_V461_DEADZONE_STEPS = 2.0
LQG_V461_HYST = 1.05

# 4000 xung/vong motor (HBS57 DIP 4000 PPR) va encoder 4000 counts/vong
DQ_STEP_V461 = (2.0 * np.pi) / (V461_PPR * V461_RATIOS)
DELTA_ENC_V461 = (2.0 * np.pi) / (V461_ENC_CPR * V461_RATIOS)
ENC_SIGN_V461 = np.ones(6, dtype=np.int32)
UMAX_V461 = np.array([0.012, 0.010, 0.010, 0.012, 0.012, 0.012], dtype=float)
RATE_V461 = np.array([0.7853982, 0.4886922, 0.3839724, 0.7853982, 0.6981317, 0.8726646], dtype=float)
FF_EPS_V461 = 0.002


def _fmt_array(arr: np.ndarray) -> str:
    arr = np.asarray(arr)
    if arr.ndim == 0:
        if np.issubdtype(arr.dtype, np.integer):
            return str(int(arr))
        return repr(float(arr))
    return "{" + ", ".join(_fmt_array(sub) for sub in arr) + "}"


def thiet_ke_lqr_v461(ts: float = TS) -> dict:
    """Thiet ke LQR phia dong co [e_qm, e_wm, u_prev] co khau gan dung tich phan (K2 < 0).

    Bieu dien gia tang u_k = alpha_u * u_{k-1} + du_k voi phat tren du_k va sai so e_qm ->
    luat v_k = -(K0*eq_eff + K1*e_wm + K2*u_{k-1}) trong do -K2 in (0, 1) hoat dong nhu
    bo loc tich phan ro, triet nhieu buoc dong co 1-2 mrad ma giam rang cua luong tu hoa.
    """
    K_lqr = np.zeros((6, 3), dtype=float)
    alpha_u = np.array([0.995, 0.995, 0.995, 0.995, 0.995, 0.995], dtype=float)
    q_eq = np.array([600.0, 200.0, 200.0, 250.0, 250.0, 200.0], dtype=float)
    q_ew = np.array([0.001, 0.001, 0.001, 0.001, 0.001, 0.001], dtype=float)
    q_u = np.array([0.05, 0.05, 0.05, 0.05, 0.05, 0.05], dtype=float)
    r_du = np.array([80000.0, 80000.0, 80000.0, 80000.0, 80000.0, 80000.0], dtype=float)

    for j in range(6):
        w = float(wn_v461[j])
        z = float(zz_v461[j])
        ac = np.array([[0.0, 1.0], [-w * w, -2.0 * z * w]], dtype=float)
        bc = np.array([[0.0], [w * w]], dtype=float)
        Z = expm(np.block([[ac, bc], [np.zeros((1, 3))]]) * ts)

        au = float(alpha_u[j])
        A_aug = np.zeros((3, 3), dtype=float)
        A_aug[:2, :2] = Z[:2, :2]
        A_aug[:2, 2:3] = au * Z[:2, 2:3]
        A_aug[2, 2] = au
        B_aug = np.vstack([Z[:2, 2:3], [[1.0]]])

        Qm = np.diag([float(q_eq[j]), float(q_ew[j]), float(q_u[j])])
        Rm = np.array([[float(r_du[j])]], dtype=float)
        P = solve_discrete_are(A_aug, B_aug, Qm, Rm)
        K_du = np.linalg.solve(Rm + B_aug.T @ P @ B_aug, B_aug.T @ P @ A_aug).ravel()

        # u_k = alpha_u * u_{k-1} - K_du @ [e_qm, e_wm, u_{k-1}]
        K_lqr[j, 0] = K_du[0]
        K_lqr[j, 1] = K_du[1]
        K_lqr[j, 2] = K_du[2] - au

    return {
        "K": K_lqr,
        "DEADZONE_STEPS": LQR_V461_DEADZONE_STEPS,
        "HYST": LQR_V461_HYST,
        "TS": ts,
        "alpha_u": alpha_u.tolist(),
        "q_eq": q_eq.tolist(),
        "q_u": q_u.tolist(),
        "r_du": r_du.tolist(),
    }


def thiet_ke_lqg_v461(q_design: np.ndarray, ts: float = TS) -> dict:
    """Thiet ke LQG v461: Kalman co trang thai nhieu phia dong co d_m va giam chan khop dan hoi.

    Trang thai x = [e_m, e_l, ev_m, ev_l, d_m, u_prev]^T:
    - d_m tac dong truc tiep vao kenh dong co ac[2, 4] = w^2 voi cuc ro gan tich phan (-0.5 rad/s)
      de Kalman nhan dien va triet nhieu buoc/bu sai lech phia dong co.
    - Bo LQR phat sai so tai e_l, e_m va van toc khau ev_l, duoc tinh chinh de ben vung tre 0-3 ms.
    """
    M0, _ = mg_v461(q_design)
    G0 = np.column_stack(
        [
            (mg_v461(q_design + np.eye(6)[j] * 1e-5)[1] - mg_v461(q_design - np.eye(6)[j] * 1e-5)[1])
            / 2e-5
            for j in range(6)
        ]
    )
    sig_q = DELTA_ENC_V461 / np.sqrt(12.0)
    sig_w = DELTA_ENC_V461 / (ts * np.sqrt(6.0))

    A = np.zeros((6, 6, 6), dtype=float)
    B = np.zeros((6, 6), dtype=float)
    E = np.zeros((6, 6), dtype=float)
    C = np.zeros((6, 2, 6), dtype=float)
    K = np.zeros((6, 6), dtype=float)
    L = np.zeros((6, 6, 2), dtype=float)

    q_el_w = np.array([10.0, 10.0, 10.0, 10.0, 10.0, 5.0], dtype=float)
    q_em_w = np.array([120.0, 100.0, 100.0, 100.0, 100.0, 20.0], dtype=float)
    q_evl_w = np.array([0.01, 0.01, 0.01, 0.01, 0.01, 0.001], dtype=float)
    r_ctrl = np.array([3500.0, 4000.0, 4000.0, 4000.0, 4000.0, 10000.0], dtype=float)
    w_dm_sig = np.array([1.0e-6, 0.8e-6, 0.8e-6, 1.0e-6, 1.2e-6, 1.0e-7], dtype=float)
    v_q_floor = np.maximum(sig_q * 1.5, np.array([8.0e-5, 8.0e-5, 8.0e-5, 8.0e-5, 8.0e-5, 1.5e-3], dtype=float))
    v_vel_floor = np.maximum(12.0 * sig_w, 0.25)

    for j in range(6):
        m = float(M0[j, j])
        w = float(wn_v461[j])
        z = float(zz_v461[j])
        km = float(kk_v461[j])
        cm = float(cc_v461[j])
        j_m = float(jm_v461[j])
        b_l = float(bl_v461[j])

        # x = [e_m, e_l, ev_m, ev_l, d_m]; truc 6 (N=1, 1.57 mrad/buoc) dung cuc dm nhanh -3.0 de khong gay xung bu tho
        dm_pole = -0.2 if j < 5 else -3.0
        ac = np.array(
            [
                [0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0],
                [-(w * w + km / j_m), km / j_m, -(2.0 * z * w + cm / j_m), cm / j_m, w * w],
                [km / m, -(km + G0[j, j]) / m, cm / m, -(cm + b_l) / m, 0.0],
                [0.0, 0.0, 0.0, 0.0, dm_pole],
            ],
            dtype=float,
        )
        bc = np.array([[0.0], [0.0], [w * w], [0.0], [0.0]], dtype=float)
        ec = np.array([[0.0], [0.0], [0.0], [1.0 / m], [0.0]], dtype=float)

        aug = np.zeros((7, 7), dtype=float)
        aug[:5, :5] = ac
        aug[:5, 5:6] = bc
        aug[:5, 6:7] = ec
        Z = expm(aug * ts)

        a = np.zeros((6, 6), dtype=float)
        a[:5, :6] = Z[:5, :6]
        b = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 1.0], dtype=float)
        e_in = np.zeros(6, dtype=float)
        e_in[:5] = Z[:5, 6]
        c = np.array([[1.0, 0.0, 0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0, 0.0, 0.0]], dtype=float)

        Q = np.diag([float(q_em_w[j]), float(q_el_w[j]), 1e-4, float(q_evl_w[j]), 0.0, 2.0])
        R = np.array([[float(r_ctrl[j])]], dtype=float)
        P_lqr = solve_discrete_are(a, b[:, None], Q, R)
        k = np.linalg.solve(R + b[None, :] @ P_lqr @ b[:, None], b[None, :] @ P_lqr @ a).ravel()
        k[4] = 0.95 if j < 5 else 0.0

        W = np.diag([1e-11, 1e-11, 1e-7, 1e-7, float(w_dm_sig[j]) ** 2, 1e-18])
        V = np.diag([float(v_q_floor[j]) ** 2, float(v_vel_floor[j]) ** 2])
        P_kf = solve_discrete_are(a.T, c.T, W, V)
        l = P_kf @ c.T @ np.linalg.inv(c @ P_kf @ c.T + V)

        A[j] = a
        B[j] = b
        E[j] = e_in
        C[j] = c
        K[j] = k
        L[j] = l

    return {
        "A": A,
        "B": B,
        "E": E,
        "C": C,
        "K": K,
        "L": L,
        "q_design": q_design,
        "q_el_w": q_el_w.tolist(),
        "r_ctrl": r_ctrl.tolist(),
        "w_dm_sig": w_dm_sig.tolist(),
        "deadzone_steps": LQG_V461_DEADZONE_STEPS,
        "hyst": LQG_V461_HYST,
    }


def _write_lqr_v461_header(path: Path, lqr: dict, audit_summary: dict) -> str:
    now = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    lines = [
        f"/* TU DONG SINH boi python -m tich_hop.lqg.thiet_ke_v461 luc {now} - KHONG SUA TAY.",
        " * Ung vien LQR v461 (4000 PPR): 3 trang thai [e_qm, e_wm, u_prev], co khau gan dung tich phan (K2 < 0).",
        f" * Audit 72 truong hop (k_scale 0.7/1.0/1.3): {audit_summary} */",
        "#ifndef LQR_GAINS_V461_H",
        "#define LQR_GAINS_V461_H",
        "#define LQR_AXES 6u",
        f"#define LQR_PPR {int(V461_PPR)}",
        "#define LQR_MODEL_V461 1",
        f"#define LQR_TS {TS}",
        f"#define LQR_HYST {LQR_V461_HYST}",
        f"#define LQR_DEADZONE_STEPS {LQR_V461_DEADZONE_STEPS}",
        f"static const double LQR_K[6][3] = {_fmt_array(lqr['K'])};",
        "#endif",
        "",
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines), encoding="utf-8")
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _write_lqg_v461_header(path: Path, lqg: dict, audit_summary: dict) -> str:
    now = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    lines = [
        f"/* TU DONG SINH boi python -m tich_hop.lqg.thiet_ke_v461 luc {now} - KHONG SUA TAY.",
        " * Ung vien LQG v461 (4000 PPR, encoder 4000 counts/vong): Kalman co trang thai nhieu dong co d_m.",
        f" * Audit 72 truong hop (k_scale 0.7/1.0/1.3): {audit_summary} */",
        "#ifndef LQG_GAINS_V461_H",
        "#define LQG_GAINS_V461_H",
        "#include <stdint.h>",
        "#define LQG_AXES 6u",
        f"#define LQG_PPR {int(V461_PPR)}",
        "#define LQG_MODEL_V461 1",
        "#define LQG_MODE 2",
        f"#define LQG_TS {TS}",
        f"#define LQG_HYST {LQG_V461_HYST}",
        f"#define LQG_DEADZONE_STEPS {LQG_V461_DEADZONE_STEPS}",
        "#define LQG_TELEM_DIV 5u",
        "#define LQG_HAS_TAU_INPUT 1",
        f"static const double LQG_A[6][6][6] = {_fmt_array(lqg['A'])};",
        f"static const double LQG_B[6][6] = {_fmt_array(lqg['B'])};",
        f"static const double LQG_E[6][6] = {_fmt_array(lqg['E'])};",
        f"static const double LQG_C[6][2][6] = {_fmt_array(lqg['C'])};",
        f"static const double LQG_L[6][6][2] = {_fmt_array(lqg['L'])};",
        f"static const double LQG_K[6][6] = {_fmt_array(lqg['K'])};",
        f"static const double LQG_UMAX[6] = {_fmt_array(UMAX_V461)};",
        f"static const double LQG_RATE[6] = {_fmt_array(RATE_V461)};",
        f"static const double LQG_DQ_STEP[6] = {_fmt_array(DQ_STEP_V461)};",
        f"static const double LQG_DELTA_ENC[6] = {_fmt_array(DELTA_ENC_V461)};",
        "#define LQG_FF_ON 0",
        f"#define LQG_FF_EPS {FF_EPS_V461}",
        f"static const double LQG_FF[6] = {_fmt_array(np.zeros(6, dtype=np.float64))};",
        f"static const int8_t LQG_ENC_SIGN[6] = {_fmt_array(ENC_SIGN_V461)};",
        "#endif",
        "",
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines), encoding="utf-8")
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _max_rho_lqg_case(g: dict, k_mult: float, k_scale: float, delay_ms: int, poses: np.ndarray) -> float:
    gg_k = np.asarray(g["K"], dtype=np.float64) * float(k_mult)
    ac = np.zeros((36, 36))
    bc = np.zeros((36, 6))
    cc = np.zeros((12, 36))
    kc = np.zeros((6, 36))
    lc = np.zeros((36, 12))
    for j in range(6):
        i = slice(6 * j, 6 * j + 6)
        o = slice(2 * j, 2 * j + 2)
        ac[i, i] = g["A"][j]
        bc[i, j] = g["B"][j]
        cc[o, i] = g["C"][j]
        kc[j, i] = gg_k[j]
        lc[i, o] = g["L"][j]
    max_rho = 0.0
    for q in poses:
        for mass in (0.8, 1.0, 1.2):
            ap, bp, cp = _closed_loop_matrices(q, mass, k_scale, ts=TS, model="v461")
            nh = max(delay_ms, 1) * 12
            n = 72 + nh
            ym = np.zeros((12, n))
            if delay_ms == 0:
                ym[:, :30] = cp
            else:
                ym[:, 72 + (delay_ms - 1) * 12 : 72 + delay_ms * 12] = np.eye(12)
            H = np.zeros((36, n))
            H[:, 30:66] = ac @ (np.eye(36) - lc @ cc)
            H[:, 66:72] = bc
            H += ac @ lc @ ym
            u = -kc @ H
            F = np.zeros((n, n))
            F[:30, :30] = ap
            F[:30] += bp @ u
            F[30:66] = H
            F[66:72] = u
            F[72:84, :30] = cp
            if nh > 12:
                F[84:, 72:-12] = np.eye(nh - 12)
            rho = float(np.max(np.abs(np.linalg.eigvals(F))))
            if rho > max_rho:
                max_rho = rho
    return max_rho


def _max_rho_lqr_case(lqr_g: dict, k_mult: float, k_scale: float, delay_ms: int, poses: np.ndarray) -> float:
    km = np.asarray(lqr_g["K"], dtype=np.float64).copy()
    km[:, :2] *= float(k_mult)
    max_rho = 0.0
    for q in poses:
        for mass in (0.8, 1.0, 1.2):
            ap, bp, cp = _closed_loop_matrices(q, mass, k_scale, ts=TS, model="v461")
            nh = max(delay_ms, 1) * 12
            n = 36 + nh
            ym = np.zeros((12, n))
            if delay_ms == 0:
                ym[:, :30] = cp
            else:
                ym[:, 36 + (delay_ms - 1) * 12 : 36 + delay_ms * 12] = np.eye(12)
            u_mat = np.zeros((6, n))
            for j in range(6):
                u_mat[j] = -km[j, 0] * ym[2 * j] - km[j, 1] * ym[2 * j + 1]
            u_mat[:, 30:36] -= np.diag(km[:, 2])
            F = np.zeros((n, n))
            F[:30, :30] = ap
            F[:30] += bp @ u_mat
            F[30:36] = u_mat
            F[36:48, :30] = cp
            if nh > 12:
                F[48:, 36:-12] = np.eye(nh - 12)
            rho = float(np.max(np.abs(np.linalg.eigvals(F))))
            if rho > max_rho:
                max_rho = rho
    return max_rho


def tinh_bien_do_on_dinh_v461(lqr_f32: dict, lqg_f32: dict) -> dict:
    """Tinh bien do khuếch dai (gain margin) tai tre 3 ms, tre toi da cho phep, va max_rho vong ho."""
    poses = np.deg2rad(V461_WORKSPACE_POSES_DEG)
    ol_by_ks = {}
    for ks in (0.7, 1.0, 1.3):
        ol_rho = 0.0
        for q in poses:
            for mass in (0.8, 1.0, 1.2):
                ap, _, _ = _closed_loop_matrices(q, mass, ks, ts=TS, model="v461")
                r = float(np.max(np.abs(np.linalg.eigvals(ap))))
                if r > ol_rho:
                    ol_rho = r
        ol_by_ks[str(ks)] = round(ol_rho, 6)

    def _calc_margins(fn, ctrl_g: dict) -> dict:
        out_ks = {}
        for ks in (0.7, 1.0, 1.3):
            # Gain margin via bisection on k_mult in [1.0, 10.0] at worst delay 3 ms
            lo, hi = 1.0, 10.0
            if fn(ctrl_g, hi, ks, 3, poses) < 1.0:
                gm_mult = hi
                gm_capped = True
            else:
                for _ in range(14):
                    mid = 0.5 * (lo + hi)
                    if fn(ctrl_g, mid, ks, 3, poses) < 1.0:
                        lo = mid
                    else:
                        hi = mid
                gm_mult = lo
                gm_capped = False
            # Integer delay margin in 0..30 ms
            dm_ms = 0
            for d in range(0, 31):
                if fn(ctrl_g, 1.0, ks, d, poses) < 1.0:
                    dm_ms = d
                else:
                    break
            out_ks[str(ks)] = {
                "gain_margin_mult": round(gm_mult, 3),
                "gain_margin_db": round(float(20.0 * np.log10(gm_mult)), 2),
                "gain_margin_capped_at_10x": gm_capped,
                "delay_margin_ms": int(dm_ms),
            }
        min_gm = min(v["gain_margin_mult"] for v in out_ks.values())
        min_gm_db = min(v["gain_margin_db"] for v in out_ks.values())
        min_dm = min(v["delay_margin_ms"] for v in out_ks.values())
        return {
            "by_k_scale": out_ks,
            "worst_gain_margin_mult": min_gm,
            "worst_gain_margin_db": min_gm_db,
            "worst_delay_margin_ms": int(min_dm),
        }

    return {
        "open_loop_max_rho_by_k_scale": ol_by_ks,
        "note": "Cuc ~0.997 xuat phat tu mode co khi hop so hai it can (f~16.6Hz, zeta=0.035) cua vong ho tai Ts=1ms; bien do dieu khien do bang gain_margin tai delay=3ms va delay_margin_ms.",
        "lqr_v461": _calc_margins(_max_rho_lqr_case, lqr_f32),
        "lqg_v461": _calc_margins(_max_rho_lqg_case, lqg_f32),
    }


def main() -> dict:
    q_design = np.radians(V461_WORKSPACE_POSES_DEG[1])  # Tu the viet giua [0, 60, -25, 0, -75, 0]
    lqr = thiet_ke_lqr_v461()
    lqg = thiet_ke_lqg_v461(q_design)

    lqr_f32 = {
        "K": lqr["K"].astype(np.float32),
        "DEADZONE_STEPS": np.float32(lqr["DEADZONE_STEPS"]),
        "HYST": np.float32(lqr["HYST"]),
        "sha256": "pending",
    }
    lqg_f32 = {
        "A": lqg["A"].astype(np.float32),
        "B": lqg["B"].astype(np.float32),
        "E": lqg["E"].astype(np.float32),
        "C": lqg["C"].astype(np.float32),
        "K": lqg["K"].astype(np.float32),
        "L": lqg["L"].astype(np.float32),
        "MODEL_V461": 1,
        "sha256": "pending",
    }

    lqr_audit = {}
    lqg_audit = {}
    for ks in (0.7, 1.0, 1.3):
        r1 = kiem_tra_72_lqr(lqr_f32, k_scale=ks, model="v461")
        r2 = kiem_tra_72(gains=lqg_f32, k_scale=ks, model="v461")
        lqr_audit[str(ks)] = {"stable_count": r1["stable_count"], "max_rho": round(r1["max_rho"], 6)}
        lqg_audit[str(ks)] = {"stable_count": r2["stable_count"], "max_rho": round(r2["max_rho"], 6)}

    margins = tinh_bien_do_on_dinh_v461(lqr_f32, lqg_f32)
    lqr_sha = _write_lqr_v461_header(LQR_V461_OUT, lqr, lqr_audit)
    lqg_sha = _write_lqg_v461_header(LQG_V461_OUT, lqg, lqg_audit)

    summary = {
        "command": "python -m tich_hop.lqg.thiet_ke_v461",
        "model": "v461",
        "ppr": int(V461_PPR),
        "enc_cpr": int(V461_ENC_CPR),
        "dq_step_rad": DQ_STEP_V461.tolist(),
        "lqr_gains_v461_h": str(LQR_V461_OUT),
        "lqr_gains_v461_sha256": lqr_sha,
        "lqg_gains_v461_h": str(LQG_V461_OUT),
        "lqg_gains_v461_sha256": lqg_sha,
        "q_design_deg": np.degrees(q_design).tolist(),
        "stability_margins": margins,
        "lqr_v461": {
            "K": np.round(lqr["K"], 6).tolist(),
            "deadzone_steps": LQR_V461_DEADZONE_STEPS,
            "hyst": LQR_V461_HYST,
            "audit72_by_k_scale": lqr_audit,
        },
        "lqg_v461": {
            "K": np.round(lqg["K"], 6).tolist(),
            "L_max_per_joint": [round(float(np.max(np.abs(lqg["L"][j]))), 4) for j in range(6)],
            "deadzone_steps": LQG_V461_DEADZONE_STEPS,
            "hyst": LQG_V461_HYST,
            "ff_on": 0,
            "audit72_by_k_scale": lqg_audit,
        },
    }
    AUDIT_V461_OUT.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return summary


if __name__ == "__main__":
    main()
