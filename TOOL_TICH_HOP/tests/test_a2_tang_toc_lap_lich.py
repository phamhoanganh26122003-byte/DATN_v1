"""Unit test cho bộ kiểm MOVE firmware (2a) và lập lịch không giãn đều (2b) — LENH_ANTIGRAVITY_07."""
from __future__ import annotations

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
from tich_hop.kiem_move_firmware import (  # noqa: E402
    REASON_ACCEL_JUMP,
    REASON_BAD_DT,
    REASON_STEP_RATE,
    kiem_tra_chuoi_move,
    kiem_tra_points_firmware,
)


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
    qd = tao_quy_dao("A", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.4"})
    for a_rps2 in (50.0, 10.0):
        kh = kiem_tra_quy_dao(qd, v_max_rps=50.0, a_max_rps2=a_rps2, dt_s=0.02, che_do_lap_lich="fit_timing")
        assert kh.ok
        res_fw = kiem_tra_points_firmware(kh.points, SCALES_STEP_PER_DEG, kiem_tra_dung_cuoi=True)
        assert res_fw.ok
        assert res_fw.so_loi == 0
        res_pc = kiem_tra_points_firmware(
            kh.points,
            SCALES_STEP_PER_DEG,
            step_limit_hz=kh.max_rate,
            accel_limit_hz_s=kh.max_accel,
            kiem_tra_dung_cuoi=True,
        )
        assert res_pc.ok
        assert res_pc.so_loi == 0
