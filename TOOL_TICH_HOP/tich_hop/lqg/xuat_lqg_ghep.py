"""Sinh firmware_lqg_ghep/lqg_ghep_v461.h tu thiet ke LQG ghep (UNG VIEN, khong chep vao firmware). 20/12 Claude.
python -m tich_hop.lqg.xuat_lqg_ghep [rw] [hyst]"""
import sys
from datetime import datetime
from pathlib import Path
import numpy as np
from .lqg_ghep import thiet_ke_ghep
from .gains import doc_he_so, DEFAULT_LQG_V461_HEADER
from .mo_hinh import mg_v461, bl_v461, friction_v461

ROOT = Path(__file__).resolve().parents[2]
Q_THIET_KE_DO = (-4.28, 72.48, -15.82, 7.35, -72.24, -7.57)  # trung binh tu the khop cua 34 chu Excel v461 (20/12)


def _arr(a):
    a = np.asarray(a)
    if a.ndim == 1:
        return "{" + ", ".join(f"{float(x):.9e}f" for x in a) + "}"
    return "{" + ",\n ".join(_arr(r) for r in a) + "}"


def xuat(rw=1.0, hyst=1.5, q_design=None, ra=None):
    g = doc_he_so(DEFAULT_LQG_V461_HEADER)
    qd = np.radians(Q_THIET_KE_DO) if q_design is None else np.asarray(q_design, float)
    d = thiet_ke_ghep(qd, delta_enc=g["DELTA_ENC"], rw=rw)
    M0, _ = mg_v461(qd)
    G0 = np.column_stack([(mg_v461(qd + np.eye(6)[j] * 1e-5)[1] - mg_v461(qd - np.eye(6)[j] * 1e-5)[1]) / 2e-5 for j in range(6)])
    L = [f"/* TU DONG SINH {datetime.now():%Y-%m-%d %H:%M} boi tich_hop/lqg/xuat_lqg_ghep.py - KHONG SUA TAY. UNG VIEN, CHUA NAP.",
         f" * LQG ghep 6 khop v461, rw={rw}, HYST={hyst}, q_thiet_ke(do)={np.round(np.degrees(qd), 3).tolist()} */",
         "#ifndef LQG_GHEP_V461_H", "#define LQG_GHEP_V461_H", "#include <stdint.h>", "#define LQGG_NX 30",
         f"#define LQGG_TS {float(g['TS'])}f", f"#define LQGG_HYST {hyst}f",
         f"static const float LQGG_UMAX[6] = {_arr(g['UMAX'])};", f"static const float LQGG_RATE[6] = {_arr(g['RATE'])};",
         f"static const float LQGG_DQ_STEP[6] = {_arr(g['DQ_STEP'])};",
         "static const uint8_t LQGG_KHOP_TAT[6] = {0, 0, 0, 0, 0, 1};",
         f"static const float LQGG_L[30][6] = {_arr(d['L'])};", f"static const float LQGG_K[6][30] = {_arr(d['K'])};",
         f"static const float LQGG_AA[24][30] = {_arr(d['Aa'][:24])};", f"static const float LQGG_BA[24][6] = {_arr(d['Ba'][:24])};",
         f"static const float LQGG_EA[24][6] = {_arr(d['Ea'][:24])};",
         "/* mo-men tham chieu: tau = -(M0*a_ref + B*v_ref + G0*dq_ref + Fc*tanh(v_ref/0.02)) (dau nhu mo phong) */",
         f"static const float LQGG_M0[6][6] = {_arr(M0)};", f"static const float LQGG_G0[6][6] = {_arr(G0)};",
         f"static const float LQGG_B[6] = {_arr(bl_v461)};", f"static const float LQGG_FC[6] = {_arr(friction_v461)};",
         "typedef struct { float xh[LQGG_NX]; float u[6]; float e_q[6]; int32_t hold[6]; } lqg_ghep_state_t;",
         "void lqg_ghep_reset(lqg_ghep_state_t *s);",
         "void lqg_ghep_step(lqg_ghep_state_t *s, const float yq[6], const float tau[6], const int32_t inj_applied[6], uint8_t apply, int32_t hold_out[6]);",
         "void lqg_ghep_capnhat(lqg_ghep_state_t *s, const float yq[6], int32_t hold_out[6]);",
         "void lqg_ghep_du_doan(lqg_ghep_state_t *s, const int32_t inj_applied[6], const float tau[6], uint8_t apply);",
         "void lqg_ghep_tau_ref(const float a_ref[6], const float v_ref[6], const float dq_ref[6], float tau[6]);",
         "#endif", ""]
    p = Path(ra) if ra else ROOT / "firmware_lqg_ghep" / "lqg_ghep_v461.h"
    p.parent.mkdir(parents=True, exist_ok=True); p.write_text("\n".join(L), encoding="utf-8")
    return p, d


if __name__ == "__main__":
    a = sys.argv
    print(xuat(float(a[1]) if len(a) > 1 else 1.0, float(a[2]) if len(a) > 2 else 1.5)[0])
