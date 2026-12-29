"""So các cách bù trong mô phỏng SÁT LOG THẬT (mo_phong_sat_log.py), bằng đúng mã C sẽ nạp xuống STM32. MÔ PHỎNG, để đoán trước robot thật.

    python cham_sat_log.py [--chu A,E] [--robot 6]          10 chữ × 6 robot, khoảng 10 phút, 2 nhân

Mỗi lượt chạy hai lần: không có và có nhiễu động cơ đo thật (phần sai lệch encoder ngày 24/12 mà gợn và ma sát chưa giải thích được).
Bản tải từ GitHub không kèm file nhiễu đo thật (nhieu_do_that_chu_a.npz) nên chỉ chạy phần không nhiễu."""
import argparse, os, sys, time, warnings
from multiprocessing import Pool
from pathlib import Path
sys.dont_write_bytecode = True; os.environ.setdefault("OPENBLAS_NUM_THREADS", "1"); O = Path(__file__).resolve().parent; sys.path.insert(0, str(O))
import numpy as np
from mo_phong_sat_log import M
import noi_tool  # noqa: F401 - cho Python thấy tool
from tich_hop.b_lap_lich import lq_nhin_truoc as L
CACH = ["KHÔNG", "LQR", "LQG cũ (trước 26/12)", "LQG, bỏ phần Kalman", "LQG"]
CO_NHIEU = (O.parent / "nhieu_do_that_chu_a.npz").is_file()


def nhieu(n, hat):
    """Nhiễu động cơ đo thật (chữ "a", khớp 2-5), lặp lại cho đủ dài, bắt đầu ở chỗ ngẫu nhiên."""
    z = M.nhieu_that_chu_a()["nhieu"][300:17000]; k = np.random.default_rng(hat).integers(0, len(z)); m = np.clip(np.minimum(np.arange(n), n - np.arange(n)) / 300, 0, 1)[:, None]; return z[(np.arange(n) + k) % len(z)] * m


def mot(v):
    c, i, kw = v; h = M.nap(c, "c62"); t, q, qm = h["t"], h["q_lenh_do"], h["q_muon_do"]; ts = dict(khop="nhan_dang")          # như configs/bu_san_robot.json của tool
    with warnings.catch_warnings(): warnings.simplefilter("ignore"); b = L.tinh_bu(t, q, qm, tham_so=ts); d = L.lam_tron_nut(t, q + b, qm, tham_so=ts)
    y = dict(M.doi_lenh(h, q + b)); y["pvt"] = d; y = M._dung(y); nh = nhieu(len(h["x"]), 1000 * i + sum(map(ord, c))) if CO_NHIEU else None; o = []
    for z in ({}, dict(nhieu=nh))[:1 + CO_NHIEU]:
        for hh, m in ((h, "KHONG"), (h, "LQR"), (h, "LQG"), (y, "CHI_GON"), (y, "LQG_NHIN_TRUOC")): r = M.chay(hh, m, **kw, **z); o.append([r["rung"], r["lech"], r["net"], r["canh"]])
    return o


if __name__ == "__main__":
    p = argparse.ArgumentParser(); p.add_argument("--chu", default=",".join(M.DO_CHU)); p.add_argument("--robot", type=int, default=6); a = p.parse_args(); ds = a.chu.split(","); R = M.robot_ngau_nhien(a.robot, 77); t0 = time.time()
    with Pool(min(4, os.cpu_count() or 1)) as P: r = np.array(P.map(mot, [(c, i, kw) for c in ds for i, kw in enumerate(R)], 1)).reshape(len(ds), len(R), 1 + CO_NHIEU, len(CACH), 4)
    print(f"Mô phỏng sát log thật: {len(ds)} chữ × {len(R)} robot, {time.time() - t0:.0f} s. Lúc bút trên giấy, µm")
    for g, ten in enumerate(("KHÔNG có nhiễu đo thật", "CÓ nhiễu động cơ đo thật")[:1 + CO_NHIEU]):
        print(ten); x = r[:, :, g]
        for j, n in enumerate(CACH): print(f"  {n:22s} rung 5-40 Hz {x[..., j, 0].mean():5.1f}, giảm {100 * (1 - x[..., j, 0].mean() / x[..., 0, 0].mean()):3.0f} %, robot xấu nhất {x[..., j, 0].mean(0).max():5.1f} | sai số đầu bút {x[..., j, 1].mean():4.0f}, giảm {100 * (1 - x[..., j, 1].mean() / x[..., 0, 1].mean()):3.0f} % | canh dao động {x[..., j, 3].sum():.0f}")
    if not CO_NHIEU: print("Không có nhieu_do_that_chu_a.npz (lấy từ log robot thật, không kèm trong repo) nên bỏ phần có nhiễu đo thật.")
