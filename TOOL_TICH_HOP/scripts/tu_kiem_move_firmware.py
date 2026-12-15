"""Tự kiểm bộ kiểm tra chuỗi MOVE giả lập firmware (Mốc 2a — LENH_ANTIGRAVITY_07).

Chạy:
    $env:OPENBLAS_NUM_THREADS="1"; $env:OMP_NUM_THREADS="1"; $env:MKL_NUM_THREADS="1"
    $env:PYTHONPATH="E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/host_build/deps"
    E:/datn/.venv/Scripts/python.exe TOOL_TICH_HOP/scripts/tu_kiem_move_firmware.py
"""
from __future__ import annotations

import datetime
import os
from pathlib import Path
import sys
from typing import List, Tuple

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
sys.dont_write_bytecode = True

SCRIPT_PATH = Path(__file__).resolve()
TOOL_ROOT = SCRIPT_PATH.parents[1]
RESULTS_DIR = TOOL_ROOT / "results"
OUT_TXT = RESULTS_DIR / "A2_kiem_move_firmware_tu_kiem.txt"

if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.dieu_khien import SCALES_STEP_PER_DEG, kiem_tra_quy_dao  # noqa: E402
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402
from tich_hop.kiem_move_firmware import (  # noqa: E402
    ACCEL_LIMIT_HZ_S,
    REASON_ACCEL_JUMP,
    REASON_BAD_DT,
    REASON_STEP_RATE,
    STEP_LIMIT_HZ,
    kiem_tra_chuoi_move,
    kiem_tra_points_firmware,
)


def chay_tu_kiem() -> Tuple[bool, List[str]]:
    lines: List[str] = []
    now = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    lines.append("=== TU KIEM BO KIEM MOVE FIRMWARE (MOC 2a - LENH_ANTIGRAVITY_07) ===")
    lines.append(f"Thoi diem: {now}")
    lines.append(
        "Nguon luat: TOOL_TICH_HOP/firmware/ENCODER/Core/Src/main.c dong 517-521, 2166-2205 "
        f"(STEP_LIMIT_HZ={STEP_LIMIT_HZ}, ACCEL_LIMIT_HZ_S={ACCEL_LIMIT_HZ_S}, dt=2000..60000 us boi 10 us)"
    )
    lines.append("")

    all_ok = True

    def _ghi_ca(ten: str, dat: bool, mo_ta: str) -> None:
        nonlocal all_ok
        if not dat:
            all_ok = False
        lines.append(f"[{'PASS' if dat else 'FAIL'}] {ten}: {mo_ta}")

    # 1. Kế hoạch thật hiện có từ fit_timing (chữ A V42.4 ở 50/50 và 50/10)
    lines.append("--- PHAN 1: KE HOACH HIEN CO TU fit_timing (PHAI 0 LOI) ---")
    qd_a = tao_quy_dao("A", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.4"})
    for v_rps, a_rps2 in ((50.0, 50.0), (50.0, 10.0)):
        kh = kiem_tra_quy_dao(
            qd_a, v_max_rps=v_rps, a_max_rps2=a_rps2, dt_s=0.02, che_do_lap_lich="fit_timing", bu_truoc=False
        )
        t0 = tuple(int(round(float(x) * s)) for x, s in zip(kh.points[0, 1:7], SCALES_STEP_PER_DEG))
        kq_seg = kiem_tra_chuoi_move(kh.segments, target_ban_dau=t0)
        kq_pts = kiem_tra_points_firmware(kh.points, SCALES_STEP_PER_DEG, kiem_tra_dung_cuoi=True)
        kq_pc = kiem_tra_points_firmware(
            kh.points,
            SCALES_STEP_PER_DEG,
            step_limit_hz=kh.max_rate,
            accel_limit_hz_s=kh.max_accel,
            kiem_tra_dung_cuoi=True,
        )
        dat = kh.ok and kq_seg.ok and kq_pts.ok and kq_pc.ok and kq_seg.so_loi == 0
        _ghi_ca(
            f"fit_timing A V42.4 ({int(v_rps)}/{int(a_rps2)})",
            dat,
            f"kh.ok={kh.ok}, so_doan={kq_seg.so_doan}, tong_t={kq_seg.tong_thoi_gian_s:.2f}s, "
            f"fw_loi={kq_seg.so_loi}, pc_loi={kq_pc.so_loi}, "
            f"max_rate_fw={kq_seg.max_rate_hz} Hz ({kq_seg.max_rate_ratio*100:.2f}% tran 50kHz), "
            f"max_rate_pc_ratio={kq_pc.max_rate_ratio*100:.2f}%, max_dr_pc_ratio={kq_pc.max_delta_rate_ratio:.3f}",
        )

    # 2. Các ca biên hợp lệ (0 lỗi)
    lines.append("")
    lines.append("--- PHAN 2: CAC CA BIEN HOP LE (PHAI 0 LOI) ---")
    kq_b1 = kiem_tra_chuoi_move([(2000, (1, 0, 0, 0, 0, 0))], target_ban_dau=(0, 0, 0, 0, 0, 0))
    _ghi_ca("Bien dt_min=2000us hop le", kq_b1.ok, f"so_loi={kq_b1.so_loi}, max_rate={kq_b1.max_rate_hz} Hz")

    kq_b2 = kiem_tra_chuoi_move([(60000, (72, 0, 0, 0, 0, 0))], target_ban_dau=(0, 0, 0, 0, 0, 0))
    _ghi_ca("Bien dt_max=60000us hop le", kq_b2.ok, f"so_loi={kq_b2.so_loi}, max_rate={kq_b2.max_rate_hz} Hz")

    # Ramp len 999 step (rate=49950 Hz) roi +1000 step (rate=50000 Hz, delta=50 <= 450)
    ramp_segs = []
    pos = 0
    for step_d in list(range(9, 1000, 9)) + [1000]:
        pos += step_d
        ramp_segs.append((20000, (pos, 0, 0, 0, 0, 0)))
    kq_b3 = kiem_tra_chuoi_move(ramp_segs, target_ban_dau=(0, 0, 0, 0, 0, 0))
    _ghi_ca(
        "Bien ramp dung allowance=450 & dung max_d=1000 (50000 Hz)",
        kq_b3.ok and kq_b3.max_rate_hz == 50000,
        f"so_doan={kq_b3.so_doan}, so_loi={kq_b3.so_loi}, max_rate={kq_b3.max_rate_hz} Hz, "
        f"max_dr_ratio={kq_b3.max_delta_rate_ratio:.3f}",
    )

    # 3. Các ca cố ý vi phạm -> phải bắt đúng reason 3 / 5 / 7
    lines.append("")
    lines.append("--- PHAN 3: CAC CA CO Y VI PHAM (PHAI BAT DUNG REASON 3 / 5 / 7) ---")

    for ten_dt, bad_us in (("dt < 2000 (1990us)", 1990), ("dt > 60000 (60010us)", 60010), ("dt % 10 != 0 (20005us)", 20005)):
        kq = kiem_tra_chuoi_move([(bad_us, (0, 0, 0, 0, 0, 0))])
        dat = (not kq.ok) and kq.loi_dau_tien is not None and kq.loi_dau_tien.reason == REASON_BAD_DT
        _ghi_ca(
            f"Vi pham reason 3: {ten_dt}",
            dat,
            f"reason={kq.loi_dau_tien.reason if kq.loi_dau_tien else None}, chi_tiet={kq.loi_dau_tien.chi_tiet if kq.loi_dau_tien else ''}",
        )

    segs_r5 = list(ramp_segs) + [(20000, (pos + 1001, 0, 0, 0, 0, 0))]
    kq_r5 = kiem_tra_chuoi_move(segs_r5, target_ban_dau=(0, 0, 0, 0, 0, 0))
    dat_r5 = (not kq_r5.ok) and kq_r5.loi_dau_tien is not None and kq_r5.loi_dau_tien.reason == REASON_STEP_RATE
    _ghi_ca(
        "Vi pham reason 5: d = max_d + 1 (1001 > 1000 @ 20ms)",
        dat_r5,
        f"reason={kq_r5.loi_dau_tien.reason if kq_r5.loi_dau_tien else None}, "
        f"axis=J{kq_r5.loi_dau_tien.axis if kq_r5.loi_dau_tien else None}, "
        f"chi_tiet={kq_r5.loi_dau_tien.chi_tiet if kq_r5.loi_dau_tien else ''}",
    )

    kq_r7a = kiem_tra_chuoi_move([(20000, (0, 10, 0, 0, 0, 0))], target_ban_dau=(0, 0, 0, 0, 0, 0))
    dat_r7a = (
        (not kq_r7a.ok)
        and kq_r7a.loi_dau_tien is not None
        and kq_r7a.loi_dau_tien.reason == REASON_ACCEL_JUMP
        and kq_r7a.loi_dau_tien.axis == 2
    )
    _ghi_ca(
        "Vi pham reason 7: dau chuoi prev_rate=0 (rate=500 > allowance=450 @ 20ms)",
        dat_r7a,
        f"reason={kq_r7a.loi_dau_tien.reason if kq_r7a.loi_dau_tien else None}, "
        f"chi_tiet={kq_r7a.loi_dau_tien.chi_tiet if kq_r7a.loi_dau_tien else ''}",
    )

    kq_r7b = kiem_tra_chuoi_move(
        [(20000, (0, 0, 8, 0, 0, 0)), (20000, (0, 0, 6, 0, 0, 0))],
        target_ban_dau=(0, 0, 0, 0, 0, 0),
    )
    dat_r7b = (
        (not kq_r7b.ok)
        and kq_r7b.loi_dau_tien is not None
        and kq_r7b.loi_dau_tien.reason == REASON_ACCEL_JUMP
        and kq_r7b.loi_dau_tien.axis == 3
    )
    _ghi_ca(
        "Vi pham reason 7: doi chieu dot ngot (+400 -> -100 Hz, change=500 > 450)",
        dat_r7b,
        f"reason={kq_r7b.loi_dau_tien.reason if kq_r7b.loi_dau_tien else None}, "
        f"chi_tiet={kq_r7b.loi_dau_tien.chi_tiet if kq_r7b.loi_dau_tien else ''}",
    )

    kq_r7c_ok = kiem_tra_chuoi_move([(30000, (0, 0, 0, 19, 0, 0))])
    kq_r7c_fail = kiem_tra_chuoi_move([(30000, (0, 0, 0, 20, 0, 0))])
    dat_r7c = (
        kq_r7c_ok.ok
        and (not kq_r7c_fail.ok)
        and kq_r7c_fail.loi_dau_tien is not None
        and kq_r7c_fail.loi_dau_tien.reason == REASON_ACCEL_JUMP
    )
    _ghi_ca(
        "Bien chia nguyen us=30000 (allowance=633: d=19 -> 633 OK, d=20 -> 666 reason 7)",
        dat_r7c,
        f"ok_19={kq_r7c_ok.ok}, fail_20_reason={kq_r7c_fail.loi_dau_tien.reason if kq_r7c_fail.loi_dau_tien else None}",
    )

    lines.append("")
    lines.append(f"KET LUAN TONG: {'DAT 100% TAT CA CA TU KIEM' if all_ok else 'CO CA KHONG DAT'}")
    lines.append(
        "Lenh tai tao: OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 "
        "PYTHONPATH=TOOL_TICH_HOP/results/host_build/deps "
        "E:\\datn\\.venv\\Scripts\\python.exe TOOL_TICH_HOP/scripts/tu_kiem_move_firmware.py"
    )
    return all_ok, lines


def main() -> int:
    ok, lines = chay_tu_kiem()
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    text = "\n".join(lines) + "\n"
    OUT_TXT.write_text(text, encoding="utf-8")
    print(text)
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
