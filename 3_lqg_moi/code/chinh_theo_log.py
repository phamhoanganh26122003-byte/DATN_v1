"""Chỉnh bộ bù rung theo ĐÚNG robot này, từ MỘT log chạy KHÔNG bù (việc A2). Người dùng không phải đo tay gì thêm.

    from chinh_theo_log import chinh
    ts, kq = chinh(p, goc, enc, but, q0)          # ts đưa thẳng vào tinh_bu(..., tham_so=ts) và lam_tron_nut(..., tham_so=ts); ts không có "tap" là chưa đủ tin để chỉnh, lý do ở kq["ly_do"]
    python chinh_theo_log.py ../../2_tool_dieu_khien/ket_qua/robot_that/bai.jsonl -o robot_nay.json          # log KHÔNG bù của tool từ 25/12; cũng nhận .npz
    python chinh_theo_log.py log1.jsonl log2.jsonl …             # nhiều log KHÔNG của cùng robot: gộp lại, chắc hơn
    python chinh_theo_log.py bai.jsonl --stm32_moi -o ../../2_tool_dieu_khien/configs/bu_san_robot.json              # STM32 đã nạp bản khử gợn này (tự khử gợn khớp 1, 5): để gợn khớp 1 lại cho nó

Nhận dạng: đáp ứng khớp 1 (loại S hay R, tốc độ driver, trễ), ma sát đổi chiều khớp 2 (biên độ và hành trình), khối lượng, độ cứng (chỉ tổ hợp thấy được từ encoder), gợn khớp 1, 3, 5.
Thay cho tập robot lệch rất rộng của bộ mặc định, bộ bù lấy trung bình trên các robot rút từ phân bố hậu nghiệm: chỗ nào log nói rõ thì hẹp, chỗ nào không thấy thì vẫn rộng như cũ.
Gợn khớp 4 KHÔNG đưa vào đường: STM32 đang khử, đưa vào nữa là bù hai lần. Khớp 1 và 5 cũng vậy nếu firmware có bản khử gợn này: khi đó đặt gon_khop1=False."""
import json, sys
import numpy as np
from nhan_dang_log import DQ, Log, chon_khop1

SO_ROBOT = 16; NGUONG = dict(wn1=.12, du=6., dai_s=5., khop1=100.)                    # độ lệch chuẩn tối đa của log(wn khớp 1); phần ngẫu nhiên tối đa (xung, khớp bất kỳ trừ 2); log ngắn nhất (s); mức chênh tối thiểu giữa hai loại khớp 1, đã nhân trọng số tin của log


def _robot(L, z, be):
    """Một robot, dạng dict số thường cho tham_so['tap'], từ thông số phi tuyến z và các hệ số tuyến tính be."""
    th = L.TB + L.SD * z; w = np.exp(th[:5]); t = dict(zip(L.ten, be)); R = L.khop1 == "R"; k = dict(nd=R, wn=[float(x) for x in np.r_[w[0] * (4. if R else 1.), w[1:], 1.]], m=float(np.exp(th[5])), ks=float(np.exp(th[6])), tre=float(np.clip(t["tre1"], -6, 6)), fr=float(np.clip(t["ma_sat_khau"], .05, 2.5)), lag=1.5)
    k["ms"] = {"1": [[float(t[f"ma_sat2_{h}"]), float(h)] for h in (11, 18, 24)]}
    if R: k["ms"].update({str(j): [[float(t[f"ma_sat{j + 1}"]), 2.]] for j in (0, 2, 3, 4)}); k["tre_nd"] = [0.] + [float(np.clip(t[f"tre{j}"], -6, 6)) for j in range(2, 6)]
    k["wn"] = np.clip(k["wn"], .25, 11.).tolist(); k["m"], k["ks"] = float(np.clip(k["m"], .5, 2.)), float(np.clip(k["ks"], .4, 3.)); return k


def chinh(p, goc, enc, but, q0, *, bu_san=None, xung_bu=None, gon_khop1=True, so=SO_ROBOT, hat=0):
    """Trả (tham_so, kq). Không bao giờ văng lỗi: không đủ tin thì tham_so là {} (bộ mặc định) hoặc {"khop": "nhan_dang"} (log nói rõ khớp 1 kiểu R), và kq["ly_do"] nói vì sao."""
    kq = dict(ly_do="")
    try:
        p, goc, enc = (np.asarray(x, float) for x in (p, goc, enc)); but = np.asarray(but, bool)
        if not (np.isfinite(p).all() and np.isfinite(goc).all() and np.isfinite(enc).all()): raise ValueError("log có giá trị không hợp lệ")
        if len(p) < 1000 * NGUONG["dai_s"]: raise ValueError(f"log chỉ dài {len(p) / 1000:.1f} s, cần ít nhất {NGUONG['dai_s']:.0f} s")
        L, cl = chon_khop1(p, goc, enc, but, q0, bu_san=bu_san, xung_bu=xung_bu); z = L.z; th = L.TB + L.SD * z; L.dung(th, True); be, BB = L.kq[5], L.kq[8]; C = np.linalg.inv(L.hesse()); sd = np.sqrt(np.diag(C)) * L.SD; Cb = np.linalg.inv(BB)
        t = dict(zip(L.ten, be)); st = dict(zip(L.ten, np.sqrt(np.diag(Cb)))); g = np.random.default_rng(hat); A, B = np.linalg.cholesky(C), np.linalg.cholesky(Cb)
        kq.update(khop1=L.khop1, chenh=round(float(cl), 1), tin=round(float(L.tin), 3), wn=np.exp(th[:5]).round(3).tolist(), wn_sai=sd[:5].round(3).tolist(), khoi_luong=round(float(np.exp(th[5])), 3), do_cung=round(float(np.exp(th[6])), 3), ngau_nhien=np.exp(th[7:12]).round(2).tolist(), tuyen_tinh={k: [round(float(t[k]), 3), round(float(st[k]), 3)] for k in L.ten})
        ly = []
        if L.khop1 == "S" and sd[0] > NGUONG["wn1"]: ly.append(f"tốc độ driver khớp 1 còn sai tới {100 * sd[0]:.0f} %")
        if max(np.exp(th[[7, 9, 10, 11]])) > NGUONG["du"]: ly.append("encoder có phần không giải thích được quá lớn")
        if abs(cl) < NGUONG["khop1"]: ly.append("chưa phân biệt được loại đáp ứng khớp 1")
        if ly: raise ValueError("; ".join(ly))
        tap = [_robot(L, z, be)]
        while len(tap) < so: tap.append(_robot(L, z + np.clip(A @ g.standard_normal(12), -1.5, 1.5), be + B @ g.standard_normal(len(be))))
        gon = []
        for j, ws in ((0, 40), (2, 80), (4, 40), (4, 20)):
            a, b, s = t[f"gon{j + 1}_{ws}c"], t[f"gon{j + 1}_{ws}s"], np.hypot(st[f"gon{j + 1}_{ws}c"], st[f"gon{j + 1}_{ws}s"]); r = np.hypot(a, b)
            if (j not in (0, 4) or gon_khop1) and r > 1.5 * s and r < 1.5: gon.append([j, float(ws), float(a), float(b)])          # chỉ nhận gợn rõ hơn sai số
        kq["gon"] = [[j + 1, ws, round(a, 3), round(b, 3)] for j, ws, a, b in gon]; return dict(tap=tap, gon=gon), kq
    except Exception as e:
        kq["ly_do"] = f"{e}" if isinstance(e, ValueError) else f"lỗi khi nhận dạng: {type(e).__name__}: {e}"
        return ({"khop": "nhan_dang"} if kq.get("khop1") == "R" and abs(kq["chenh"]) >= NGUONG["khop1"] else {}), kq          # không đủ tin từng thông số nhưng log nói rõ kiểu khớp 1 thì vẫn dùng bộ của kiểu đó


def gop(kqs, so=SO_ROBOT):
    """Gộp kết quả của nhiều log cùng một robot: robot mẫu lấy lần lượt từ từng log; gợn lấy trung bình véc-tơ nên pha càng không lặp lại thì bù càng ít. kqs: danh sách (tham_so, kq) của chinh()."""
    T = [t for t, _ in kqs if "tap" in t]
    if not T: return next((t for t, _ in kqs if t), {})
    tap = [t["tap"][i] for i in range(so) for t in T if i < len(t["tap"])][:so]; g = {}
    for t in T:
        for j, ws, a, b in t["gon"]: g[j, ws] = g.get((j, ws), 0) + np.array([a, b]) / len(T)
    return dict(tap=tap, gon=[[j, ws, float(a), float(b)] for (j, ws), (a, b) in sorted(g.items()) if np.hypot(a, b) > .05])


if __name__ == "__main__":
    import argparse
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); a.add_argument("log", nargs="+"); a.add_argument("-o", default="robot_nay.json"); a.add_argument("--stm32_moi", action="store_true"); a = a.parse_args()
    from so_sanh_lan_chay import doc, mo_rong
    try: files = mo_rong(a.log)
    except ValueError as e: sys.exit(str(e))
    K = []
    for f in files:
        try:
            d = np.load(f, allow_pickle=False) if f.endswith(".npz") else None; d = {k: d[k] for k in ("p", "goc", "enc", "but", "q0")} if d is not None and "goc" in d else doc(f)
        except (OSError, ValueError, KeyError) as e: sys.exit(f"Không đọc được log {f}: {e}")
        K.append(chinh(*(d[k] for k in ("p", "goc", "enc", "but", "q0")), bu_san=d.get("bu_san"), xung_bu=d.get("xung_bu"), gon_khop1=not a.stm32_moi)); print(f, json.dumps({k: K[-1][1].get(k) for k in ("khop1", "tin", "wn", "gon", "ly_do")}, ensure_ascii=False))
    ts, kq = gop(K), next((k for t, k in K if "tap" not in t), K[0][1])
    with open(a.o, "w", encoding="utf-8") as f: f.write(json.dumps(ts))
    print(f"Đã ghi {a.o}: bộ thông số của đúng robot này." if "tap" in ts else f"Đã ghi {a.o}, nhưng chưa đủ tin để chỉnh theo robot này nên chỉ chọn " + ("bộ chung cho robot có khớp 1 như log 24/12" if ts else "bộ mặc định") + f". Lý do: {kq['ly_do']}")
    print("Dùng trong tool: chép file này thành configs/bu_san_robot.json")
