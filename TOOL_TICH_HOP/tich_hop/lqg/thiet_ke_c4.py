"""Thiet ke lai LQR (encoder phia dong co) va LQG v2 (tren nen bu_truoc) cho C4.

Lenh tai tao:
    python -m tich_hop.lqg.thiet_ke_c4
"""
from __future__ import annotations

import hashlib
import json
from datetime import datetime
from pathlib import Path
import numpy as np
from scipy.linalg import expm, solve_discrete_are

from .gains import doc_he_so
from .kiem_tra import kiem_tra_72, kiem_tra_72_lqr
from .mo_hinh import bl, cc, jm, kk, mg, wn, zz

TOOL_ROOT = Path(__file__).resolve().parents[2]
INC_DIR = TOOL_ROOT / "firmware" / "ENCODER" / "Core" / "Inc"
REF_NPZ = TOOL_ROOT / "results" / "codex_chu_c_reference.npz"
AUDIT_OUT = TOOL_ROOT / "results" / "C4_audit72_v2.json"

TS = 0.001
LQR_DEADZONE_STEPS = 1.0
LQR_HYST = 0.75
LQG_HYST = 0.75


def _fmt_array(arr: np.ndarray) -> str:
    arr = np.asarray(arr)
    if arr.ndim == 0:
        if np.issubdtype(arr.dtype, np.integer):
            return str(int(arr))
        return repr(float(arr))
    return "{" + ", ".join(_fmt_array(sub) for sub in arr) + "}"


def _design_pose() -> np.ndarray:
    d = np.load(REF_NPZ)
    q = np.asarray(d["q_ref"], dtype=float)
    pd = np.asarray(d["but_xuong"], dtype=bool)
    idx = np.flatnonzero(pd)
    return q[idx[len(idx) // 2]] if len(idx) else q[len(q) // 2]


def thiet_ke_lqr_v2(ts: float = TS) -> dict:
    """Thiet ke dlqr rieng tren trang thai do duoc phia dong co [e_qm, e_wm, u_prev]."""
    K_lqr = np.zeros((6, 3), dtype=float)
    Qm = np.diag([400.0, 1e-4, 0.0])
    Rm = np.array([[100.0]])
    for j in range(6):
        w = float(wn[j])
        z = float(zz[j])
        ac = np.array([[0.0, 1.0], [-w * w, -2.0 * z * w]])
        bc = np.array([[0.0], [w * w]])
        Z = expm(np.block([[ac, bc], [np.zeros((1, 3))]]) * ts)
        Am = np.zeros((3, 3))
        Am[:2, :] = Z[:2, :]
        Bm = np.array([[0.0], [0.0], [1.0]])
        P = solve_discrete_are(Am, Bm, Qm, Rm)
        K_lqr[j] = np.linalg.solve(Rm + Bm.T @ P @ Bm, Bm.T @ P @ Am).ravel()
    return {
        "K": K_lqr,
        "DEADZONE_STEPS": LQR_DEADZONE_STEPS,
        "HYST": LQR_HYST,
        "TS": ts,
        "Q_diag": [400.0, 1e-4, 0.0],
        "R": 100.0,
    }


def thiet_ke_lqg_v2(g0: dict, q_design: np.ndarray, ts: float = TS) -> dict:
    """Thiet ke LQG v2 tren nen bu_truoc: Kalman nhan mo-men tai da biet tau_load."""
    M0, _ = mg(q_design)
    G0 = np.column_stack(
        [
            (mg(q_design + np.eye(6)[j] * 1e-5)[1] - mg(q_design - np.eye(6)[j] * 1e-5)[1])
            / 2e-5
            for j in range(6)
        ]
    )
    delta = g0["DELTA_ENC"].astype(float)
    sig_q = delta / np.sqrt(12.0)
    sig_w = delta / (ts * np.sqrt(6.0))

    A = np.zeros((6, 6, 6), dtype=float)
    B = np.zeros((6, 6), dtype=float)
    E = np.zeros((6, 6), dtype=float)
    C = np.zeros((6, 2, 6), dtype=float)
    K = np.zeros((6, 6), dtype=float)
    L = np.zeros((6, 6, 2), dtype=float)

    Q = np.diag([600.0, 400.0, 1e-4, 0.05, 0.0, 0.0])
    R = np.array([[1000.0]])

    for j in range(6):
        m = float(M0[j, j])
        w = float(wn[j])
        z = float(zz[j])
        km = float(kk[j])
        cm = float(cc[j])
        j_m = float(jm[j])
        b_l = float(bl[j])

        ac = np.array(
            [
                [0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0],
                [-(w * w + km / j_m), km / j_m, -(2.0 * z * w + cm / j_m), cm / j_m, 0.0],
                [km / m, -(km + G0[j, j]) / m, cm / m, -(cm + b_l) / m, 1.0],
                [0.0, 0.0, 0.0, 0.0, -2.0 * np.pi],
            ]
        )
        bc = np.array([[0.0], [0.0], [w * w], [0.0], [0.0]])
        ec = np.array([[0.0], [0.0], [-1.0 / j_m], [0.0], [0.0]])
        aug = np.zeros((7, 7))
        aug[:5, :5] = ac
        aug[:5, 5:6] = bc
        aug[:5, 6:7] = ec
        Z = expm(aug * ts)

        a = np.zeros((6, 6))
        a[:5, :6] = Z[:5, :6]
        b = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
        e_in = np.zeros(6)
        e_in[:5] = Z[:5, 6]
        c = np.array([[1.0, 0.0, 0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0, 0.0, 0.0]])

        P_lqr = solve_discrete_are(a, b[:, None], Q, R)
        k = np.linalg.solve(R + b[None, :] @ P_lqr @ b[:, None], b[None, :] @ P_lqr @ a).ravel()

        W = np.diag([5e-9, 1e-12, 5e-5, 1e-6, (0.002 / m) ** 2, 1e-18])
        V = np.diag([sig_q[j] ** 2, (10.0 * sig_w[j]) ** 2])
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
        "Q_diag": [600.0, 400.0, 1e-4, 0.05, 0.0, 0.0],
        "R": 1000.0,
        "W_motor": [5e-9, 5e-5],
        "w_d_scale": 0.002,
        "q_design": q_design,
    }


def _write_lqr_header(path: Path, lqr: dict, audit_summary: dict) -> str:
    now = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    lines = [
        f"/* TU DONG SINH boi python -m tich_hop.lqg.thiet_ke_c4 luc {now} - KHONG SUA TAY.",
        f" * LQR phia dong co 3 trang thai [e_qm, e_wm, u_prev], Ts = {TS} s, vung chet >= {LQR_DEADZONE_STEPS} xung.",
        f" * Audit 72 truong hop (k_scale 0.7/1.0/1.3): {audit_summary} */",
        "#ifndef LQR_GAINS_H",
        "#define LQR_GAINS_H",
        "#define LQR_AXES 6u",
        f"#define LQR_TS {TS}",
        f"#define LQR_HYST {LQR_HYST}",
        f"#define LQR_DEADZONE_STEPS {LQR_DEADZONE_STEPS}",
        f"static const double LQR_K[6][3] = {_fmt_array(lqr['K'])};",
        "#endif",
        "",
    ]
    path.write_text("\n".join(lines), encoding="utf-8")
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _write_lqg_v2_header(path: Path, g0: dict, lqg: dict, audit_summary: dict) -> str:
    now = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    lines = [
        f"/* TU DONG SINH boi python -m tich_hop.lqg.thiet_ke_c4 luc {now} - KHONG SUA TAY.",
        f" * LQG v2 tren nen bu_truoc: Q phat sai so bam khau e_ql, Kalman nhan LQG_E*tau_load da biet.",
        f" * Audit 72 truong hop (k_scale 0.7/1.0/1.3): {audit_summary} */",
        "#ifndef LQG_GAINS_V2_H",
        "#define LQG_GAINS_V2_H",
        "#include <stdint.h>",
        "#define LQG_AXES 6u",
        "#define LQG_MODE 1",
        f"#define LQG_TS {TS}",
        f"#define LQG_HYST {LQG_HYST}",
        "#define LQG_TELEM_DIV 5u",
        "#define LQG_HAS_TAU_INPUT 1",
        f"static const double LQG_A[6][6][6] = {_fmt_array(lqg['A'])};",
        f"static const double LQG_B[6][6] = {_fmt_array(lqg['B'])};",
        f"static const double LQG_E[6][6] = {_fmt_array(lqg['E'])};",
        f"static const double LQG_C[6][2][6] = {_fmt_array(lqg['C'])};",
        f"static const double LQG_L[6][6][2] = {_fmt_array(lqg['L'])};",
        f"static const double LQG_K[6][6] = {_fmt_array(lqg['K'])};",
        f"static const double LQG_UMAX[6] = {_fmt_array(g0['UMAX'].astype(np.float64))};",
        f"static const double LQG_RATE[6] = {_fmt_array(g0['RATE'].astype(np.float64))};",
        f"static const double LQG_DQ_STEP[6] = {_fmt_array(g0['DQ_STEP'].astype(np.float64))};",
        f"static const double LQG_DELTA_ENC[6] = {_fmt_array(g0['DELTA_ENC'].astype(np.float64))};",
        "#define LQG_FF_ON 0",
        f"#define LQG_FF_EPS {float(g0['FF_EPS'])}",
        f"static const double LQG_FF[6] = {_fmt_array(np.zeros(6, dtype=np.float64))};",
        f"static const int8_t LQG_ENC_SIGN[6] = {_fmt_array(g0['ENC_SIGN'].astype(np.int32))};",
        "#endif",
        "",
    ]
    path.write_text("\n".join(lines), encoding="utf-8")
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> dict:
    g0 = doc_he_so()
    q_design = _design_pose()
    lqr = thiet_ke_lqr_v2()
    lqg = thiet_ke_lqg_v2(g0, q_design)

    # Audit float32-casted gains across k_scale in {0.7, 1.0, 1.3} (72*3 = 216 cases each)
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
        "sha256": "pending",
    }

    lqr_audit = {}
    lqg_audit = {}
    for ks in (0.7, 1.0, 1.3):
        r1 = kiem_tra_72_lqr(lqr_f32, k_scale=ks)
        r2 = kiem_tra_72(gains=lqg_f32, k_scale=ks)
        lqr_audit[str(ks)] = {"stable_count": r1["stable_count"], "max_rho": round(r1["max_rho"], 6)}
        lqg_audit[str(ks)] = {"stable_count": r2["stable_count"], "max_rho": round(r2["max_rho"], 6)}

    lqr_path = INC_DIR / "lqr_gains.h"
    lqg_path = INC_DIR / "lqg_gains_v2.h"
    lqr_sha = _write_lqr_header(lqr_path, lqr, lqr_audit)
    lqg_sha = _write_lqg_v2_header(lqg_path, g0, lqg, lqg_audit)

    summary = {
        "command": "python -m tich_hop.lqg.thiet_ke_c4",
        "lqg_gains_orig_sha256": g0["sha256"],
        "lqr_gains_h": str(lqr_path),
        "lqr_gains_sha256": lqr_sha,
        "lqg_gains_v2_h": str(lqg_path),
        "lqg_gains_v2_sha256": lqg_sha,
        "q_design_rad": np.asarray(q_design, dtype=float).tolist(),
        "lqr_v2": {"Q_diag": lqr["Q_diag"], "R": lqr["R"], "deadzone_steps": LQR_DEADZONE_STEPS, "audit72_by_k_scale": lqr_audit},
        "lqg_v2": {"Q_diag": lqg["Q_diag"], "R": lqg["R"], "W_motor": lqg["W_motor"], "w_d_scale": lqg["w_d_scale"], "ff_on": 0, "has_tau_input": 1, "audit72_by_k_scale": lqg_audit},
    }
    AUDIT_OUT.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return summary


if __name__ == "__main__":
    main()
