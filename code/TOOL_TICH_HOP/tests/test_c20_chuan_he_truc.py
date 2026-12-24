"""Chuan he quy chieu dau but: moi FK/quy uoc trong tool phai trung tich_hop.chuan_he_truc (20/12 Claude)."""
import importlib
import sys
import types
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tich_hop import chuan_he_truc as C  # noqa: E402
from tich_hop.he_truc import D6_CHUAN_MM, T_6_BUT, rpy_deg_sang_R  # noqa: E402

RNG = np.random.default_rng(20)
Q = RNG.uniform(np.radians([-170, 0, -60, -180, -120, -360]), np.radians([170, 150, 90, 180, 120, 360]), (500, 6))


def _v461():
    d = ROOT / "nguon_v461" / "python" / "modules"
    if "_v461m" not in sys.modules:
        pk = types.ModuleType("_v461m"); pk.__path__ = [str(d)]; sys.modules["_v461m"] = pk
    return importlib.import_module("_v461m.dh_thuan"), importlib.import_module("_v461m.dh_nghich"), \
        importlib.import_module("_v461m.thong_so_robot")


def test_hang_so_chuan_trung_v461_va_he_truc():
    _, _, ts = _v461()
    assert tuple(map(float, ts.A_MM)) == C.A_MM and tuple(map(float, ts.D_MM)) == C.D_MM
    assert tuple(map(float, ts.ALPHA_DO)) == C.ALPHA_DO
    assert D6_CHUAN_MM == C.D_MM[5] and np.array_equal(T_6_BUT, C.T_6_BUT)


def test_fk_v461_va_quy_uoc_rpy():
    fk, ik, _ = _v461()
    R, P = fk.fk_tcp_batch(Q, return_rot=True)
    Rc, Pc = C.fk_dau_but(Q)
    assert np.abs(np.asarray(P) - Pc).max() < 1e-9 and C.goc_lech_do(np.asarray(R), Rc).max() < 1e-9
    r = RNG.uniform(-180, 180, (200, 3))
    assert max(np.abs(ik.rpy_sang_R(*np.radians(v)) - rpy_deg_sang_R(v)).max() for v in r) < 1e-12


def test_fk_mo_phong_lqg_v461_trung_chuan():
    from tich_hop.lqg.mo_hinh import tcp_batch_v461
    assert C.kiem_vi_tri(tcp_batch_v461, Q, don_vi_m=True) < 1e-9


def test_mo_hinh_cad_datn_cung_he_truc_chi_khac_chieu_dai():
    from tich_hop.lqg.mo_hinh import tcp_batch  # cung cong thuc compute_robot_kinematics.m cua datn
    assert C.kiem_vi_tri(tcp_batch, Q, don_vi_m=True, he_world=True,
                         a_mm=C.CAD_M2026_A_MM, d_mm=C.CAD_M2026_D_MM) < 2e-3
    assert C.kiem_vi_tri(tcp_batch, Q, don_vi_m=True, he_world=True) > 5.0   # bo chieu dai CAD != chuan


def test_world_base_khu_nhau():
    p = RNG.normal(size=(50, 3))
    assert np.allclose(C.world_sang_base(C.base_sang_world(p)), p)
    assert np.allclose(C.base_sang_world([0, 0, 1]), [0, 1, 0])    # +Z0 len = +Y world (g = -Y)
