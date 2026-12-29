"""Thử tool bằng âm tiết tiếng Việt ngẫu nhiên: ghép chữ → lập lịch → kiểm giới hạn → (tùy chọn) bù rung sẵn.

    python thu_tool.py 60              60 âm tiết, hạt 1, cỡ 25–60 mm; in từng ca hỏng và một dòng tổng
    python thu_tool.py 60 --hat 7      bộ khác
    python thu_tool.py 20 --bu         tính thêm phần LQR của LQG (2–15 giây mỗi chữ)
    python thu_tool.py --chu "HOA MAI" --co 40     một bài

HỎNG gồm: văng lỗi (LOI), hoặc tool từ chối một âm tiết viết đúng ở cỡ chữ bình thường (TU CHOI). Mọi số là SỐ TÍNH của tool, không phải số đo robot."""
from __future__ import annotations

import argparse, os, sys, time, traceback
from pathlib import Path

sys.dont_write_bytecode = True; os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
O = Path(__file__).resolve().parent; sys.path.insert(0, str(O)); os.chdir(O)
import numpy as np

DAU = dict(zip("AĂÂEÊIOÔƠUƯY", ("AÁÀẢÃẠ", "ĂẮẰẲẴẶ", "ÂẤẦẨẪẬ", "EÉÈẺẼẸ", "ÊẾỀỂỄỆ", "IÍÌỈĨỊ", "OÓÒỎÕỌ", "ÔỐỒỔỖỘ", "ƠỚỜỞỠỢ", "UÚÙỦŨỤ", "ƯỨỪỬỮỰ", "YÝỲỶỸỴ")))
AM_DAU = "B C CH D Đ G GI H KH L M N NG NH PH QU R S T TH TR V X".split() + [""]
# (vần, vị trí nguyên âm mang dấu)
VAN = [("A", 0), ("AN", 0), ("ANG", 0), ("ANH", 0), ("AI", 0), ("AO", 0), ("AM", 0), ("AC", 0), ("ACH", 0), ("AT", 0), ("AY", 0), ("ĂN", 0), ("ĂNG", 0), ("ĂC", 0), ("ÂN", 0), ("ÂM", 0), ("ÂY", 0), ("ÂU", 0), ("ÂT", 0),
       ("O", 0), ("ON", 0), ("ONG", 0), ("OA", 0), ("OI", 0), ("OC", 0), ("Ô", 0), ("ÔN", 0), ("ÔNG", 0), ("ÔI", 0), ("ƠN", 0), ("Ơ", 0), ("U", 0), ("UNG", 0), ("UC", 0), ("UÂN", 1), ("UÔNG", 1), ("Ư", 0), ("ƯNG", 0), ("ƯƠNG", 1), ("ƯỚC", -1)]
VAN = [v for v in VAN if v[1] >= 0]
VAN_E_I = [("E", 0), ("EM", 0), ("EN", 0), ("Ê", 0), ("ÊN", 0), ("ÊNH", 0), ("I", 0), ("INH", 0), ("IM", 0), ("IÊN", 1), ("IÊT", 1), ("IÊU", 1)]
TAC = ("C", "CH", "T", "P")


def am_tiet(n: int, hat: int) -> list:
    """n âm tiết đúng luật ghép vần cơ bản, không trùng, lặp lại được theo hạt."""
    r = np.random.default_rng(hat); ra = []
    while len(ra) < n:
        a = AM_DAU[r.integers(len(AM_DAU))]; ds = VAN + (VAN_E_I if a not in ("C", "G", "NG", "GI", "D", "") else []); v, i = ds[r.integers(len(ds))]
        if a == "QU" and v[0] in "OÔUƯ" or a == "GI" and v[0] == "I": continue
        tac = v.endswith(TAC) and len(v) > 1; d = int(r.choice([1, 5] if tac else range(6))); s = a + v[:i] + DAU[v[i]][d] + v[i + 1:]
        if s not in ra: ra.append(s)
    return ra


def mot(chuoi: str, co: float, bu: bool = False) -> dict:
    from tich_hop.a_ghep_chu.ghep_chu import tao_quy_dao
    from tich_hop.b_lap_lich.dieu_khien import kiem_tra_quy_dao
    t0 = time.time(); r = dict(chu=chuoi, co=co)
    try:
        k = kiem_tra_quy_dao(tao_quy_dao(chuoi, co))
        if not k.ok: return dict(r, tt="TU CHOI", vi="; ".join(map(str, k.issues))[:300], giay=time.time() - t0)
        P = np.asarray(k.points_goc, float); d = k.pvt_q46_info["q46_dict"]; r.update(tt="DAT", viet_s=float(P[-1, 0] - P[0, 0]), doan=len(d["dt_slots"]))
        if bu:
            from tich_hop.b_lap_lich import bu_san as B
            ly = B.dung_duoc(k)
            if ly: return dict(r, tt="TU CHOI", vi="phần LQR: " + ly, giay=time.time() - t0)
            t1 = time.time(); k2 = B.lap_ke_hoach(k, B.chay_rieng(B.dau_vao(k))); r.update(bu_s=time.time() - t1, bu_xung=max(k2.info["bu_san"]["bu_max_xung"]))
    except Exception as e:
        return dict(r, tt="LOI", vi=f"{type(e).__name__}: {e} @ {traceback.extract_tb(e.__traceback__)[-1].name}"[:300], giay=time.time() - t0)
    return dict(r, giay=time.time() - t0)


if __name__ == "__main__":
    a = argparse.ArgumentParser(); a.add_argument("n", nargs="?", type=int, default=60); a.add_argument("--hat", type=int, default=1); a.add_argument("--bu", action="store_true"); a.add_argument("--chu"); a.add_argument("--co", type=float); v = a.parse_args()
    ds = [v.chu] if v.chu else am_tiet(v.n, v.hat); co = np.random.default_rng(v.hat + 1000).choice([25., 30., 40., 50., 60.], len(ds)) if v.co is None else [v.co] * len(ds); R = []
    for c, x in zip(ds, co):
        r = mot(c, float(x), v.bu); R.append(r)
        if r["tt"] != "DAT" or v.chu: print(f"  {r['tt']:8s} {c} cỡ {x:g} mm  {r.get('vi', '')}" + (f"  viết {r['viet_s']:.1f} s, {r['doan']} đoạn" if "viet_s" in r else ""), flush=True)
    D = [r for r in R if r["tt"] == "DAT"]; print(f"TONG {len(R)} ca: DAT {len(D)}, TU CHOI {sum(r['tt'] == 'TU CHOI' for r in R)}, LOI {sum(r['tt'] == 'LOI' for r in R)} | lập lịch trung vị {np.median([r['giay'] - r.get('bu_s', 0) for r in R]):.1f} s, lâu nhất {max(r['giay'] - r.get('bu_s', 0) for r in R):.1f} s"
          + (f" | phần LQR trung vị {np.median([r['bu_s'] for r in D]):.1f} s, lâu nhất {max(r['bu_s'] for r in D):.1f} s" if v.bu and D else ""))
