"""Thiet ke lai LQG v461 nham RUNG KHAU (20/12, Claude) - cung cau truc firmware (tung khop 6 trang thai).

Lay nguyen ham thiet_ke_lqg_v461 va cho phep doi trong so: r_ctrl (nhan r_scale), q_el (nhan qel_scale),
q_evl (nhan qevl_scale), nhieu qua trinh van toc khau (w_l). Ket qua la dict gains dung truc tiep cho
mo_phong_3_che_do (python) va de xuat header ung vien. Khong ghi vao firmware.
"""
import inspect
import numpy as np
from . import thiet_ke_v461 as _tk
from .gains import doc_he_so, DEFAULT_LQG_V461_HEADER


def thiet_ke(q_design, *, r_scale=1.0, qel_scale=1.0, qevl_scale=1.0, wl=1e-7, k_dm=0.95, deadzone=None, hyst=None):
    src = inspect.getsource(_tk.thiet_ke_lqg_v461)
    src = src.replace("r_ctrl = np.array([3500.0, 4000.0, 4000.0, 4000.0, 4000.0, 10000.0], dtype=float)",
                      "r_ctrl = np.array([3500.0, 4000.0, 4000.0, 4000.0, 4000.0, 10000.0], dtype=float) * _r_scale")
    src = src.replace("q_el_w = np.array([10.0, 10.0, 10.0, 10.0, 10.0, 5.0], dtype=float)",
                      "q_el_w = np.array([10.0, 10.0, 10.0, 10.0, 10.0, 5.0], dtype=float) * _qel_scale")
    src = src.replace("q_evl_w = np.array([0.01, 0.01, 0.01, 0.01, 0.01, 0.001], dtype=float)",
                      "q_evl_w = np.array([0.01, 0.01, 0.01, 0.01, 0.01, 0.001], dtype=float) * _qevl_scale")
    src = src.replace("W = np.diag([1e-11, 1e-11, 1e-7, 1e-7,", "W = np.diag([1e-11, 1e-11, 1e-7, _wl,")
    src = src.replace("k[4] = 0.95 if j < 5 else 0.0", "k[4] = _k_dm if j < 5 else 0.0")
    for a, b in [("_r_scale", r_scale), ("_qel_scale", qel_scale), ("_qevl_scale", qevl_scale), ("_wl", wl), ("_k_dm", k_dm)]:
        assert a in src
    ns = dict(vars(_tk)); ns.update(_r_scale=r_scale, _qel_scale=qel_scale, _qevl_scale=qevl_scale, _wl=wl, _k_dm=k_dm)
    exec(compile(src, "<thiet_ke_rung>", "exec"), ns)
    d = ns["thiet_ke_lqg_v461"](np.asarray(q_design, float))
    g = dict(doc_he_so(DEFAULT_LQG_V461_HEADER))
    for k in ("A", "B", "C", "K", "L", "E"):
        g[k] = np.asarray(d[k], dtype=np.float32)
    if deadzone is not None:
        g["DEADZONE_STEPS"] = np.float32(deadzone)
    if hyst is not None:
        g["HYST"] = np.float32(hyst)
    g["sha256"] = "ung_vien_rung"
    return g
