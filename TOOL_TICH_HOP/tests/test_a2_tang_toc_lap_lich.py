"""Unit test cho bộ kiểm MOVE firmware (2a) và lập lịch không giãn đều (2b) — LENH_ANTIGRAVITY_07."""
from __future__ import annotations

import gc
import os
from pathlib import Path
import sys

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.dieu_khien import SCALES_STEP_PER_DEG, kiem_tra_quy_dao  # noqa: E402
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402
from tich_hop.nguon_dong_hoc import lay_thong_so_nguon  # noqa: E402
from tich_hop.kiem_move_firmware import (  # noqa: E402
    ACCEL_LIMIT_HZ_S,
    REASON_ACCEL_JUMP,
    REASON_BAD_DT,
    REASON_STEP_RATE,
    STEP_LIMIT_HZ,
    kiem_tra_chuoi_move,
    kiem_tra_points_firmware,
)
from tich_hop.lap_lich_khong_deu import (  # noqa: E402
    CHO_PHEP_LAP_LICH_KHONG_DEU,
    MAX_POINTS_LIMIT,
    MAX_SEGMENTS_TIMER4,
    do_sai_so_but_xuong_theo_s,
    do_sai_so_hinh_hoc_quy_dao,
    do_toc_do_dau_but_tren_giay,
    do_toc_do_video_nguon,
    lap_ke_hoach_khong_deu,
)

SCALES_DATN_V1 = lay_thong_so_nguon("datn_v1").scales_step_per_deg
_QD_CACHE = {}


def _lay_qd_mau(ky_tu: str):
    if ky_tu not in _QD_CACHE:
        # Dùng chữ gốc V42.4 + nguồn datn_v1 (400 ppr, MOVE) cho các ngưỡng đối chiếu đơn ký tự LENH 07
        _QD_CACHE[ky_tu] = tao_quy_dao(
            ky_tu,
            co_chu_mm=40.0,
            cfg={"phien_ban_xu_ly_anh": "V42.4", "ti_le_chu_viet": False, "nguon_datn": "datn_v1"},
        )
        v21 = sys.modules.get("core.v21_plan")
        if v21 is not None:
            for attr in ("_PLAN_CACHE", "_IK_CACHE"):
                obj = getattr(v21, attr, None)
                if isinstance(obj, dict):
                    obj.clear()
        gc.collect()
    return _QD_CACHE[ky_tu]


def test_2a_bat_dung_reason_3_5_7():
    for bad_us in (1990, 60010, 20005):
        res = kiem_tra_chuoi_move([(bad_us, (0, 0, 0, 0, 0, 0))])
        assert not res.ok
        assert res.loi_dau_tien is not None
        assert res.loi_dau_tien.reason == REASON_BAD_DT

    ramp = []
    pos = 0
    for d in list(range(9, 1000, 9)) + [1000]:
        pos += d
        ramp.append((20000, (pos, 0, 0, 0, 0, 0)))
    assert kiem_tra_chuoi_move(ramp).ok

    res5 = kiem_tra_chuoi_move(ramp + [(20000, (pos + 1001, 0, 0, 0, 0, 0))])
    assert not res5.ok
    assert res5.loi_dau_tien is not None
    assert res5.loi_dau_tien.reason == REASON_STEP_RATE
    assert res5.loi_dau_tien.axis == 1

    res7a = kiem_tra_chuoi_move([(20000, (0, 10, 0, 0, 0, 0))])
    assert not res7a.ok
    assert res7a.loi_dau_tien is not None
    assert res7a.loi_dau_tien.reason == REASON_ACCEL_JUMP
    assert res7a.loi_dau_tien.axis == 2

    res7b = kiem_tra_chuoi_move([(20000, (0, 0, 8, 0, 0, 0)), (20000, (0, 0, 6, 0, 0, 0))])
    assert not res7b.ok
    assert res7b.loi_dau_tien is not None
    assert res7b.loi_dau_tien.reason == REASON_ACCEL_JUMP
    assert res7b.loi_dau_tien.axis == 3

    assert kiem_tra_chuoi_move([(30000, (0, 0, 0, 19, 0, 0))]).ok
    res7c = kiem_tra_chuoi_move([(30000, (0, 0, 0, 20, 0, 0))])
    assert not res7c.ok
    assert res7c.loi_dau_tien is not None
    assert res7c.loi_dau_tien.reason == REASON_ACCEL_JUMP


def test_2a_ke_hoach_fit_timing_hien_co_0_loi():
    qd = _lay_qd_mau("A")
    for a_rps2 in (50.0, 10.0):
        kh = kiem_tra_quy_dao(qd, v_max_rps=50.0, a_max_rps2=a_rps2, dt_s=0.02, che_do_lap_lich="fit_timing", nguon_datn="datn_v1")
        assert kh.ok
        res_fw = kiem_tra_points_firmware(kh.points, SCALES_DATN_V1, kiem_tra_dung_cuoi=True)
        assert res_fw.ok
        assert res_fw.so_loi == 0
        res_pc = kiem_tra_points_firmware(
            kh.points,
            SCALES_DATN_V1,
            step_limit_hz=kh.max_rate,
            accel_limit_hz_s=kh.max_accel,
            kiem_tra_dung_cuoi=True,
        )
        assert res_pc.ok
        assert res_pc.so_loi == 0


def test_2b_co_mac_dinh_tat():
    assert CHO_PHEP_LAP_LICH_KHONG_DEU is False
    qd = _lay_qd_mau("A")
    try:
        lap_ke_hoach_khong_deu(qd, v_max_rps=50.0, a_max_rps2=50.0)
        raise AssertionError("Phải từ chối khi không bật cờ CHO_PHEP_LAP_LICH_KHONG_DEU")
    except RuntimeError:
        pass


def test_2b_chu_A_va_H_nhanh_hon_0_loi_2a_va_trung_hinh_hoc():
    qd_a = _lay_qd_mau("A")
    for a_rps2 in (50.0, 10.0):
        kh_cu = kiem_tra_quy_dao(qd_a, v_max_rps=50.0, a_max_rps2=a_rps2, dt_s=0.02, che_do_lap_lich="fit_timing", nguon_datn="datn_v1")
        kh_moi = lap_ke_hoach_khong_deu(qd_a, bat_co=True, v_max_rps=50.0, a_max_rps2=a_rps2, dt_s=0.02, nguon_datn="datn_v1", che_do_xuat="move")

        assert kh_moi.ok
        assert kh_moi.n_points <= MAX_POINTS_LIMIT
        assert kh_moi.n_segments <= MAX_SEGMENTS_TIMER4
        assert kh_moi.phase_durations_s[1] < 0.5 * kh_cu.phase_durations_s[1]

        res_fw = kiem_tra_points_firmware(
            kh_moi.points,
            SCALES_DATN_V1,
            step_limit_hz=STEP_LIMIT_HZ,
            accel_limit_hz_s=ACCEL_LIMIT_HZ_S,
            kiem_tra_dung_cuoi=True,
        )
        assert res_fw.ok and res_fw.so_loi == 0

        res_pc = kiem_tra_points_firmware(
            kh_moi.points,
            SCALES_DATN_V1,
            step_limit_hz=kh_moi.max_rate,
            accel_limit_hz_s=kh_moi.max_accel,
            kiem_tra_dung_cuoi=True,
        )
        assert res_pc.ok and res_pc.so_loi == 0

        n1, n2, _ = kh_moi.phase_points
        i0 = max(0, n1 - 1)
        i1 = i0 + n2
        m1, m2, _ = kh_cu.phase_points
        j0 = max(0, m1 - 1)
        j1 = j0 + m2
        # So sánh trực tiếp đường đi đã lập lịch cũ (fit_timing) vs mới (cùng nội suy tuyến tính Q, nguồn datn_v1)
        err_h = do_sai_so_hinh_hoc_quy_dao(
            kh_cu.points[j0:j1, 1:7],
            kh_moi.points[i0:i1, 1:7],
            nguon_datn="datn_v1",
        )
        assert err_h["max_err_xyz_mm"] < 0.10
        assert err_h["max_err_q_deg"] < 0.10
        assert err_h["z_but_xuong_lech_mm"] < 0.02
        assert err_h["tilt_lech_deg"] < 0.05
        # Đối chiếu thêm Z bút xuống thực của lịch mới với q_deg nguồn ở pha bút xuống
        err_goc = do_sai_so_hinh_hoc_quy_dao(
            qd_a.q_deg,
            kh_moi.points[i0:i1, 1:7],
            but_xuong_goc=qd_a.but_xuong,
            but_xuong_moi=kh_moi.but_xuong_planned[i0:i1],
            nguon_datn="datn_v1",
        )
        assert err_goc["z_but_xuong_moi_max_mm"] < 0.0

    # Chữ H V42.4 từng lỗi >100k mẫu ở fit_timing do dt nguồn 5e-6s -> lập lịch mới phải OK
    qd_h = _lay_qd_mau("H")
    kh_h = lap_ke_hoach_khong_deu(qd_h, bat_co=True, v_max_rps=50.0, a_max_rps2=50.0, dt_s=0.02, nguon_datn="datn_v1", che_do_xuat="move")
    assert kh_h.ok
    assert kh_h.info["kiem_2a_fw"]["so_loi"] == 0
    assert kh_h.info["kiem_2a_pc"]["so_loi"] == 0


def test_2b_tran_toc_do_tren_giay_mac_dinh_tat_va_khi_bat():
    qd_a = _lay_qd_mau("A")
    z_lim = float(qd_a.xyz_mm[qd_a.but_xuong, 2].max()) + 1.0
    dh_old = lay_thong_so_nguon("datn_v1")
    from tich_hop.nguon_dong_hoc import nap_modules_nguon
    dh_thuan_old = nap_modules_nguon("datn_v1")["dh_thuan"]

    # Mặc định v_giay_max_mm_s=None (TẮT) -> không giới hạn tốc độ bút trên giấy
    kh_topp = lap_ke_hoach_khong_deu(qd_a, bat_co=True, v_max_rps=50.0, a_max_rps2=50.0, dt_s=0.02, nguon_datn="datn_v1", che_do_xuat="move")
    assert kh_topp.info["non_uniform"]["v_giay_max_mm_s"] is None
    n1, n2, _ = kh_topp.phase_points
    i0, i1 = max(0, n1 - 1), max(0, n1 - 1) + n2
    vd_topp = do_toc_do_dau_but_tren_giay(
        kh_topp.points[i0:i1], kh_topp.but_xuong_planned[i0:i1], z_max_giay_mm=z_lim, dh_thuan=dh_thuan_old
    )
    assert vd_topp["v_giay_p95_mm_s"] > 20.0

    # Khi bật v_giay_max_mm_s=5.0 -> tốc độ bút xuống bị hãm đúng trần, 0 lỗi 2a, đường đi trùng
    kh_cap = lap_ke_hoach_khong_deu(
        qd_a, bat_co=True, v_max_rps=50.0, a_max_rps2=50.0, dt_s=0.02, v_giay_max_mm_s=5.0, nguon_datn="datn_v1", che_do_xuat="move"
    )
    assert kh_cap.ok
    assert kh_cap.info["non_uniform"]["v_giay_max_mm_s"] == 5.0
    assert kh_cap.info["kiem_2a_fw"]["so_loi"] == 0
    assert kh_cap.info["kiem_2a_pc"]["so_loi"] == 0
    c1, c2, _ = kh_cap.phase_points
    j0, j1 = max(0, c1 - 1), max(0, c1 - 1) + c2
    vd_cap = do_toc_do_dau_but_tren_giay(
        kh_cap.points[j0:j1], kh_cap.but_xuong_planned[j0:j1], z_max_giay_mm=z_lim, dh_thuan=dh_thuan_old
    )
    assert vd_cap["v_giay_p95_mm_s"] <= 5.05
    assert vd_cap["v_giay_tb_mm_s"] <= 5.0
    assert vd_cap["v_giay_max_mm_s"] <= 7.0
    assert kh_cap.phase_durations_s[1] > kh_topp.phase_durations_s[1]
    assert kh_cap.phase_durations_s[1] < 111.12


def test_2b_hinh_hoc_but_xuong_theo_s_va_toc_do_video():
    from tich_hop.nguon_dong_hoc import nap_modules_nguon
    dh_thuan_old = nap_modules_nguon("datn_v1")["dh_thuan"]
    for ch in ("A", "Ă", "Ê", "H"):
        qd = _lay_qd_mau(ch)
        vv = do_toc_do_video_nguon(qd)
        assert 10.0 <= vv["v_video_p50_mm_s"] <= 120.0
        assert vv["v_video_p95_mm_s"] >= vv["v_video_p50_mm_s"]

        for vg in (None, vv["v_video_p95_mm_s"]):
            kh = lap_ke_hoach_khong_deu(
                qd, bat_co=True, v_max_rps=50.0, a_max_rps2=50.0, dt_s=0.02, v_giay_max_mm_s=vg, nguon_datn="datn_v1", che_do_xuat="move"
            )
            assert kh.ok
            assert kh.info["kiem_2a_fw"]["so_loi"] == 0
            assert kh.info["kiem_2a_pc"]["so_loi"] == 0
            n1, n2, _ = kh.phase_points
            i0 = max(0, n1 - 1)
            pts_d2 = kh.points[i0 : i0 + n2]
            ss = do_sai_so_but_xuong_theo_s(qd, pts_d2, scales=SCALES_DATN_V1, dh_thuan=dh_thuan_old)
            assert ss["max_dz_but_xuong_mm"] <= 0.020
            assert ss["max_dxy_but_xuong_mm"] <= 0.050


def test_2b_scurve_gioi_han_giat_mac_dinh_tat_va_khi_bat():
    import numpy as np
    from tich_hop.nguon_dong_hoc import nap_modules_nguon
    dh_thuan_old = nap_modules_nguon("datn_v1")["dh_thuan"]

    qd_a = _lay_qd_mau("A")
    kh_default = lap_ke_hoach_khong_deu(qd_a, bat_co=True, v_max_rps=50.0, a_max_rps2=50.0, dt_s=0.02, nguon_datn="datn_v1", che_do_xuat="move")
    assert kh_default.info["non_uniform"]["t_giat_s"] is None

    kh_sc = lap_ke_hoach_khong_deu(
        qd_a,
        bat_co=True,
        v_max_rps=50.0,
        a_max_rps2=50.0,
        dt_s=0.02,
        v_giay_max_mm_s=10.0,
        t_giat_s=0.20,
        nguon_datn="datn_v1",
        che_do_xuat="move",
    )
    assert kh_sc.ok
    assert kh_sc.info["non_uniform"]["t_giat_s"] == 0.20
    assert kh_sc.info["kiem_2a_fw"]["so_loi"] == 0
    assert kh_sc.info["kiem_2a_pc"]["so_loi"] == 0
    assert kh_sc.n_segments <= 29000
    n1, n2, _ = kh_sc.phase_points
    i0 = max(0, n1 - 1)
    pts_d2 = kh_sc.points[i0 : i0 + n2]
    pd_d2 = kh_sc.but_xuong_planned[i0 : i0 + n2]
    ss = do_sai_so_but_xuong_theo_s(qd_a, pts_d2, scales=SCALES_DATN_V1, dh_thuan=dh_thuan_old)
    assert ss["max_dz_but_xuong_mm"] <= 0.020
    assert ss["max_dxy_but_xuong_mm"] <= 0.050
    # Tại các điểm chuyển bút xuống <-> bút nhấc vận tốc khớp ~ 0
    trans = np.flatnonzero(pd_d2[:-1] != pd_d2[1:])
    if len(trans) > 0:
        dq_trans = np.max(np.abs(np.diff(pts_d2[:, 1:7], axis=0)[trans]), axis=1)
        assert float(np.max(dq_trans)) < 0.08




