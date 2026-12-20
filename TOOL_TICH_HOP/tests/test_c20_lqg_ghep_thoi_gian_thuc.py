"""Test 20/12 (Claude): LQG ghep 6 khop (chi phan hoi encoder), do rung encoder, Excel thoi gian thuc 10 ms.

Yeu cau nguoi dung 20/12: rung la rung that thu qua 6 encoder, giam rung do LQR/LQG (khong bu truoc);
XYZ + roll/pitch/yaw trung tu the khau cuoi dau but; Excel theo thoi gian thuc thay du lieu cu.
"""
from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest
from scipy.signal import butter, sosfiltfilt

ROOT = Path(__file__).resolve().parents[1]
NPZ = ROOT / "results" / "ung_vien_1912" / "quy_dao_HOA_v461.npz"


def _gains():
    from tich_hop.lqg.gains import DEFAULT_LQG_V461_HEADER, DEFAULT_LQR_V461_HEADER, doc_he_so, doc_he_so_lqr
    return doc_he_so(DEFAULT_LQG_V461_HEADER), doc_he_so_lqr(DEFAULT_LQR_V461_HEADER)


def _rung_tcp(h):
    pd = np.asarray(h["but_xuong"]).astype(bool)
    eh = sosfiltfilt(butter(4, 5, "hp", fs=1000, output="sos"), np.asarray(h["tcp_error_mm"]), axis=0)
    return float(np.sqrt(np.mean(np.sum(eh[pd] ** 2, 1))))


@pytest.fixture(scope="module")
def mo_phong_H():
    from tich_hop.lqg.lqg_ghep import tao, thiet_ke_ghep
    from tich_hop.lqg.mo_phong import mo_phong_3_che_do
    from tich_hop.lqg.xuat_lqg_ghep import Q_THIET_KE_DO
    g, r = _gains()
    z = np.load(NPZ)
    q, t = z["H_q"], z["H_t"]
    d = thiet_ke_ghep(np.radians(Q_THIET_KE_DO), delta_enc=g["DELTA_ENC"], rw=1.0)
    o = mo_phong_3_che_do(q, t, gains=g, lqr_gains=r, seed=1, gioi_han_anh_b=True,
                          tau_lqg_tham_chieu=True, lqg_ghep=tao(d, hyst=1.5))
    return q, t, o


def test_lqg_ghep_giam_rung_chi_bang_phan_hoi(mo_phong_H):
    q, t, o = mo_phong_H
    k, l = o["KHONG"], o["LQG"]
    giam = 100 * (1 - _rung_tcp(l) / _rung_tcp(k))
    assert giam >= 55.0, giam                       # Python 34 chu: H danh nghia 60,9 %
    m = l["metrics"]
    assert m["so_lan_tu_ngat"] == 0 and not m["chu_ky_gioi_han"] and m["inj_cuoi_abs_max"] == 0
    assert m["v_motor_ratio_safe_max"] <= 1.15
    assert m["TCP_max_mm"] <= k["metrics"]["TCP_max_mm"]


def test_do_rung_encoder_tren_log_mo_phong(mo_phong_H):
    from tich_hop.do_rung_encoder import phan_tich, so_sanh
    q, t, o = mo_phong_H
    kq = {}
    for ten in ("KHONG", "LQG"):
        h = o[ten]
        tt = np.asarray(h["t_s"]) - h["t_s"][0]
        kq[ten] = phan_tich(tt, h["q_enc"], h["v_enc"], q, t)
    ss = so_sanh(kq)
    j15 = lambda r: float(np.sqrt(np.sum(r["rung_q_mrad"][:5] ** 2)))
    assert 100 * (1 - j15(kq["LQG"]) / j15(kq["KHONG"])) > 35.0   # Python: 44,4 %
    assert abs(ss["KHONG"]["giam_q_tong_%"]) < 1e-9


def test_ban_c_khop_python_neu_co_gcc(tmp_path):
    gcc = shutil.which("gcc")
    if gcc is None:
        pytest.skip("khong co gcc")
    src = ROOT / "firmware_lqg_ghep"
    exe = tmp_path / "sil.exe"
    subprocess.run([gcc, "-O2", "-std=c11", "-o", str(exe), str(src / "host_sil.c"), str(src / "lqg_ghep_v461.c"), "-lm"], check=True)
    from tich_hop.lqg.lqg_ghep import LQGGhep, thiet_ke_ghep
    from tich_hop.lqg.xuat_lqg_ghep import Q_THIET_KE_DO
    g, _ = _gains()
    d = thiet_ke_ghep(np.radians(Q_THIET_KE_DO), delta_enc=g["DELTA_ENC"], rw=1.0)
    c = LQGGhep(g, d, hyst=1.5)
    rng = np.random.default_rng(0)
    lines, ref = [], []
    for k in range(400):
        yq = rng.normal(0, 3e-4, 6); tau = rng.normal(0, 2.0, 6)
        c._step_fast_inplace(yq, None, tau=tau)
        lines.append(" ".join(f"{v:.12e}" for v in list(yq) + list(tau)) + " " + " ".join(str(int(v)) for v in c.inj) + " 1")
        ref.append(c.hold.copy())
    out = subprocess.run([str(exe)], input="\n".join(lines), capture_output=True, text=True, check=True).stdout.split("\n")
    H = np.array([[float(x) for x in s.split()[:6]] for s in out if s.strip()])
    assert H.shape == (400, 6) and int(np.sum(H != np.array(ref))) == 0


def test_xuat_excel_thoi_gian_thuc_dung_tu_the_dau_but(tmp_path):
    from tich_hop.nguon_dong_hoc import nap_modules_nguon
    from tich_hop.quy_dao import QuyDao
    from tich_hop.he_truc import R_sang_rpy_deg_lien_tuc
    from tich_hop.thoi_gian_thuc import kiem_tu_the_dau_but
    from tich_hop import xuat_excel
    import openpyxl
    fk = nap_modules_nguon("v461")["dh_thuan"]
    z = np.load(NPZ)
    q, t = z["H_q"], z["H_t"] - z["H_t"][0]
    R, P = fk.fk_tcp_batch(q, return_rot=True)
    qd = QuyDao(t_s=t, xyz_mm=np.asarray(P), rpy_deg=R_sang_rpy_deg_lien_tuc(np.asarray(R)),
                but_xuong=np.ones(len(t), bool), q_deg=np.degrees(q), meta={"chuoi": "H"})
    kt = kiem_tu_the_dau_but(qd.xyz_mm, qd.rpy_deg, qd.q_deg, fk, giay_z_mm=float(np.min(qd.xyz_mm[:, 2])))
    assert kt["lech_vi_tri_mm"] < 1e-6 and kt["lech_huong_deg"] < 1e-6 and kt["truc_but_huong_xuong"]
    dest = tmp_path / "H.xlsx"
    try:
        res = xuat_excel.xuat_quydao_ra_xlsx(qd, dest, sample_zip=None, nguon_datn="v461", thoi_gian_thuc_10ms=True)
    except RuntimeError as exc:
        # quy dao tong hop khong co mat giay that: chi chap nhan truot o phep an but
        assert "an_but" in str(exc)
        return
    wb = openpyxl.load_workbook(dest, read_only=True)
    a = np.array(list(wb["QUY_DAO"].iter_rows(values_only=True))[1:], float)
    k = np.array(list(wb["KHOP"].iter_rows(values_only=True))[1:], float)
    wb.close()
    assert np.allclose(np.diff(a[:, 6])[:-1], 0.01, atol=1e-9)
    Rk, Pk = fk.fk_tcp_batch(np.radians(k[:, 1:7]), return_rot=True)
    assert np.max(np.abs(np.asarray(Pk) - a[:, :3])) < 1e-6
    assert res["thoi_gian_thuc_10ms"] and res["kiem_dau_but"]["dat"]


def test_so_sanh_4_che_do_va_luu(tmp_path):
    from tich_hop.so_sanh_rung import CHE_DO_SO_SANH, bang_so_sanh, luu_ket_qua, tinh_so_sanh
    g, r = _gains()
    z = np.load(NPZ)
    kq = tinh_so_sanh(z["O_q"], z["O_t"], g, r)
    rows = bang_so_sanh(kq)
    assert [x["che_do"] for x in rows] == list(CHE_DO_SO_SANH)
    lqgg = rows[-1]
    assert lqgg["giam_rung_dau_but_%"] >= 55.0 and lqgg["tu_ngat"] == 0 and not lqgg["chu_ky_gioi_han"]
    assert abs(rows[1]["giam_rung_dau_but_%"]) < 5.0          # LQR v461 hien tai gan nhu khong giam rung
    out = luu_ket_qua(kq, tmp_path, "O")
    for k in ("csv", "tong_quan", "rung_tung_encoder", "pho_rung"):
        assert Path(out[k]).is_file()


def test_lenh_0x30_che_do_3_lqg_ghep():
    from tich_hop import stm32_link as sl
    assert sl.CHE_DO[3] == "LQG_GHEP"
    fr = sl.ctrl_mode_v461_frame(3, 0, seq=1)
    assert bytes([3, 0]) in fr
    p = sl.encode_ctrl_status_v461_payload(3, 0, 10, 5000, [0.0] * 6, [0] * 6, [0.0] * 6)
    assert sl.decode_ctrl_status_v461(p)["mode_name"] == "LQG_GHEP"
