"""Kiểm mặt giấy qua bộ xuất thật. Chỉ thay đầu vào vì API xuất không nhận vị trí giấy."""
from copy import deepcopy

import numpy as np
import pytest

from tich_hop import xuat_excel as excel


def make(z=0., offset=0., plane=None, letter="B"):
    return deepcopy(excel.tao_quy_dao_ti_le_chu_viet(
        letter, co_chu_mm=60.,
        vi_tri_giay=dict(kho_giay="FREE", paper_z_robot_mm=z,
                         z_offset_mm=offset, paper_plane=plane or {"enabled": False}),
        cfg=dict(phien_ban_xu_ly_anh="V42.5", nguon_datn="v461", he_so_rong=1.),
    ))


def export(q, tmp_path, monkeypatch, letter="B"):
    monkeypatch.setattr(excel, "tao_quy_dao_ti_le_chu_viet", lambda *args, **kwargs: q)
    result = excel.xuat_bo_excel_theo_co_chu(
        out_dir=tmp_path, co_chu_mm=60., phien_ban="V42.5", nguon_datn="v461",
        tokens=[letter], tao_zip=False, sample_zip=None,
    )
    return result["rows_report"][0]


def check_depth(q, surface):
    down = q.but_xuong
    depth = surface - q.xyz_mm[:, 2]
    assert down.any() and (~down).any()
    assert 0 <= depth[down].min() <= depth[down].max() <= 8
    assert depth[~down].max() <= 0, depth[~down].max()
    assert depth[~down].min() < 0


@pytest.mark.parametrize("height", [0., 20., -20.])
def test_flat_paper(height, tmp_path, monkeypatch):
    q = make(height)
    np.testing.assert_allclose(q.xyz_mm - [0, 0, height], make().xyz_mm, atol=1e-6, rtol=0)
    check_depth(q, height)
    if height == 20:
        assert np.min(q.xyz_mm[~q.but_xuong, 2]) > 20
    row = export(q, tmp_path, monkeypatch)
    assert row["dat_tat_ca"] and row["doc_nguoc_ok"], row["ly_do_truot"]


def test_tilted_paper(tmp_path, monkeypatch):
    q = make(offset=2., plane=dict(enabled=True, a=.03, b=-.02, c=8.))
    x, y, z = q.xyz_mm.T
    surface = .03*x - .02*y + 8. + 2.
    assert np.ptp(surface) > 0
    check_depth(q, surface)
    row = export(q, tmp_path, monkeypatch)
    assert row["dat_tat_ca"], row["ly_do_truot"]


@pytest.mark.parametrize("tilted", [False, True])
@pytest.mark.parametrize("depth", [8., 9.])
def test_depth_gate_with_explicit_cfg(tilted, depth, tmp_path, monkeypatch):
    # Kiểm tra riêng phép kiểm. Sai số đồng dạng do sửa một nút không thay thế lý do an_but.
    plane = dict(enabled=tilted, a=.03, b=-.02, c=8.)
    q = make(20., 2., plane)
    q.meta["cfg"] = dict(paper_z_robot_mm=20., z_offset_mm=2., paper_plane=plane)
    x, y, z = q.xyz_mm.T
    surface = .03*x - .02*y + 10. if tilted else np.full(len(z), 22.)
    i = np.argmax(np.where(q.but_xuong, surface, -np.inf))
    z[i] = surface[i] - depth
    assert z.min() > -8
    row = export(q, tmp_path, monkeypatch)
    if depth == 9:
        assert not row["da_xuat_xlsx"]
        assert "an_but=9.00mm" in row["ly_do_truot"], row["ly_do_truot"]
    else:
        assert "an_but=" not in row["ly_do_truot"], row["ly_do_truot"]


@pytest.mark.parametrize("tilted", [False, True])
def test_overpress_native_metadata(tilted, tmp_path, monkeypatch):
    q = make(20., plane=dict(enabled=tilted, a=.03, b=-.02, c=8.))
    i = np.flatnonzero(q.but_xuong)[0]
    x, y, _ = q.xyz_mm[i]
    q.xyz_mm[i, 2] = (.03*x - .02*y + 8. if tilted else 20.) - 9.
    row = export(q, tmp_path, monkeypatch)
    assert not row["da_xuat_xlsx"]
    assert "an_but=9.00mm" in row["ly_do_truot"], row["ly_do_truot"]


def test_original_A_tilt_limit(tmp_path, monkeypatch):
    # A chạm giới hạn theo pháp tuyến. Kiểm cả độ sâu đứng mà Excel quy định.
    q = make(offset=2., plane=dict(enabled=True, a=.03, b=-.02, c=8.), letter="A")
    x, y, z = q.xyz_mm.T
    maximum = np.max(.03*x - .02*y + 10. - z)
    row = export(q, tmp_path, monkeypatch, letter="A")
    assert ("an_but=" in row["ly_do_truot"]) == bool(maximum > 8.0 + 1e-6), (
        maximum, row["ly_do_truot"])
