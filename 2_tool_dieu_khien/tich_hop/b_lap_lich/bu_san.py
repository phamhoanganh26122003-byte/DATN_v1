"""Phần LQR của LQG (C83, 26/12/2026): tính trước cho CẢ BÀI khi robot chưa chạy, rồi cộng vào quỹ đạo.

LQG = LQR nhìn trước (file này, trên máy tính) + Kalman từ encoder (STM32, chế độ 4).
Lịch êm của tool → cộng phần LQR trơn (tinh_bu) → chọn số xung nguyên từng nút sao cho đầu bút rung ít nhất (lam_tron_nut). Hai hàm này ở
lq_nhin_truoc.py. STM32 ở chế độ 4 không tính lại phần LQR, chỉ thêm phần cần encoder: Kalman ước lượng lệch động cơ khớp 2 và khử gợn khớp 1, 4, 5.
Chạy lịch này ở chế độ 1 (LQR) hoặc 3 (LQG trước 26/12) là bù hai lần.

Khớp 1 có thêm phần bù cánh tay lắc (`bu_tay`, C116): cả cánh tay lắc quanh trục đế ở tần số 1975 / tầm với (mm), 3,3–6 Hz, đo trên log 31/12. Khi khớp 1 tăng hay giảm tốc, tay đến
muộn hơn động cơ đúng bằng gia tốc / (2 pi f)^2 rồi lắc tiếp; cho động cơ đi sớm chừng ấy thì chính cây bút đi đúng nét. Bật tắt: khóa "tay" trong configs/bu_san_robot.json, ô đánh dấu cạnh Chạy LQG.

Mọi mức giảm rung của cách này đang là SỐ MÔ PHỎNG, chưa đo trên robot.

Bù cho robot nào: đọc configs/bu_san_robot.json nếu có (xem tham_so_robot), không có thì dùng bộ mặc định.

Phép tính mất vài giây và chiếm khóa Python, nên chạy ở tiến trình riêng (tool khựng quá 200 ms thì STM32 tự dừng):
    python -m tich_hop.b_lap_lich.bu_san      đọc npz từ stdin, trả npz ra stdout; không ghi file nào
"""
from __future__ import annotations

import dataclasses
import io
import json
import sys
from pathlib import Path
from typing import Any, Dict, Optional

import numpy as np

CHE_DO_LQG = 4                          # chế độ STM32: Kalman và khử gợn, không tính lại phần LQR
LECH_DAU_BUT_MAX_MM = 1.0               # giả định: đường lệnh đã bù lệch đường lệnh gốc quá mức này ở đầu bút thì coi là hỏng (38 chữ đo được tối đa 0,5 mm)
MU_CHI_LO_RUNG = 0.02                   # trọng số mu trước 26/12: gần như không bù võng tĩnh, rung giảm như nhau
TOC_DO_MAX = 7.8                        # vòng/s: trần an toàn của mọi động cơ; safe_motor_rps của nguồn v461 cho khớp 2-5 tới 11,7-13,9 nên không đủ chặt
LECH_NUT_MAX_XUNG = 2.01                # nút tròn được lệch đường chưa tròn tối đa 2 xung (đúng luật của lam_tron_nut); cộng 0,01 vì hệ số độ ↔ xung ở hai nơi lệch nhau cỡ 2e-8, tức 3e-5 xung ở góc lớn
KHOA = ("dt_slots", "dp", "v0_raw", "v1_raw")
CAU_HINH_ROBOT = Path(__file__).resolve().parents[2] / "configs" / "bu_san_robot.json"


def tham_so_robot(duong_dan: Optional[Path] = None) -> Dict[str, Any]:
    """Thông số robot cho phần tính bù. File không bắt buộc, nội dung là một trong hai:
        {"khop": "nhan_dang", "tay": 1.0}      robot có khớp 1 như 12 log thật 24/12 (driver lọc lệnh, động cơ cứng); tay: bù mấy phần cánh tay lắc, 0 đến 1
        kết quả của mo_phong_bu_san/chinh_theo_log.py      robot này, theo một log KHÔNG bù
    Không có file thì trả {} (bộ mặc định, chịu được cả hai kiểu khớp 1). File hỏng thì báo lỗi chứ không lặng lẽ dùng bộ khác."""
    f = Path(duong_dan or CAU_HINH_ROBOT)
    if not f.is_file():
        return {}
    try:
        d = json.loads(f.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError) as exc:
        raise RuntimeError(f"không đọc được {f.name}: {exc}. Sửa lại hoặc xóa file này để dùng bộ mặc định") from exc
    from . import lq_nhin_truoc as L

    if not isinstance(d, dict) or set(d) - set(L.THAM_SO) - {"tay"} or not 0 <= float(d.get("tay", 0)) <= 1:
        raise RuntimeError(f"{f.name} không phải bộ thông số của phần tính bù. Sửa lại hoặc xóa file này để dùng bộ mặc định")
    return d


def ten_bo(d: Dict[str, Any]) -> str:
    """Tên ngắn của bộ thông số, ghi vào kế hoạch để biết lịch đã bù cho robot nào."""
    return "theo log của robot này" if d.get("tap") else {"nhan_dang": "như 12 log 24/12", "mo_phong": "như mo_phong_v4"}.get(str(d.get("khop", "lai")), "mặc định")


def dung_duoc(kh: Any) -> str:
    """Lý do không tính được phần LQR cho kế hoạch này; rỗng là được."""
    if kh is None or not kh.ok:
        return "chưa có lịch chạy đạt kiểm tra"
    if (kh.info or {}).get("bu_san"):
        return "lịch này đã có phần LQR rồi, cộng nữa là bù hai lần; hãy tính từ lịch gốc"
    if kh.nguon_datn != "v461" or kh.kieu_lenh != "PVT_Q46" or not (kh.pvt_q46_info or {}).get("q46_dict"):
        return "chỉ dùng được với robot v461 và lịch PVT"
    if kh.points_but is None or kh.points_goc is None or len(kh.points_goc) < 2 or np.abs(np.diff(kh.points_goc[:, 0]) - 0.02).max() > 1e-6:
        return "chỉ dùng được với lịch êm của tool (bấm TÍNH để tool lập lại)"
    P, B, x = np.asarray(kh.points_goc, float), np.asarray(kh.points_but, float), np.asarray(kh.but_xuong_planned)
    if B.shape != P.shape or x.shape != (len(P),) or not x.astype(bool).any() or len(kh.pvt_q46_info["q46_dict"]["dt_slots"]) != len(P) - 1:
        return "kế hoạch thiếu đường đầu bút, dấu bút chạm giấy hoặc bảng nút khớp với đường khớp"
    if not (np.isfinite(P).all() and np.isfinite(B).all()):
        return "đường khớp có số không hợp lệ"
    return ""


def dau_vao(kh: Any, tham_so: Optional[Dict[str, Any]] = None) -> bytes:
    """Gói số liệu của kế hoạch để gửi sang tiến trình tính. tham_so: None thì đọc configs/bu_san_robot.json."""
    ly_do = dung_duoc(kh)
    if ly_do:
        raise RuntimeError(ly_do)
    from ..d_lqr_lqg import mo_hinh as mh

    P, B = np.asarray(kh.points_goc, float), np.asarray(kh.points_but, float)
    f = io.BytesIO(); np.savez(f, d6_mm=np.array(mh.d6_mm()), t=P[:, 0] - P[0, 0], q=P[:, 1:7], qm=B[:, 1:7], but=np.asarray(kh.but_xuong_planned, float),
                                tham_so=np.array(json.dumps(tham_so_robot() if tham_so is None else tham_so)))
    return f.getvalue()


def bu_tay(t: np.ndarray, q: np.ndarray, he_so: float) -> np.ndarray:
    """Phần cộng thêm cho khớp 1 (độ, ở các nút 20 ms) để cánh tay chứ không phải động cơ đi đúng đường q: gia tốc / (2 pi f)^2, f = TAY_F / tầm với.
    Gia tốc lấy từ đường đã lọc 12 Hz. Bằng 0 ở hai đầu, lúc robot đứng yên."""
    from scipy.interpolate import CubicSpline
    from scipy.signal import butter, sosfiltfilt

    from ..d_lqr_lqg import mo_hinh as mh
    from ..d_lqr_lqg.lqg_phan_lech import TAY_F

    if not he_so or len(t) < 30:
        return np.zeros(len(t))
    x = np.arange(0, t[-1] + 5e-4, 1e-3); r = np.interp(x, t, np.linalg.norm(mh.tcp_batch_v461(np.radians(q))[:, :2], axis=1) * 1e3)
    z = sosfiltfilt(butter(3, 12, fs=1000, output="sos"), CubicSpline(t, q[:, 0], bc_type="clamped")(x)); a = np.gradient(np.gradient(z)) * 1e6
    s = np.interp(t, x, he_so * a / (2 * np.pi * TAY_F / np.maximum(r, 200.0)) ** 2 * np.clip(np.minimum(x, x[-1] - x) / 0.3, 0, 1)); s[[0, -1]] = 0.0; return s


def tinh(t: np.ndarray, q: np.ndarray, qm: np.ndarray, but: np.ndarray, tham_so: Optional[Dict[str, Any]] = None) -> Dict[str, np.ndarray]:
    """Phần bù (độ) và bảng nút. Lỗi thì báo lỗi, không trả lịch chưa bù dưới tên đã bù."""
    from ..d_lqr_lqg import he_so_lqr

    tham_so = dict(tham_so or {}); cu = tham_so.pop("_cu", False); tay = float(tham_so.pop("tay", 0.0))                 # _cu: phần thử của cửa sổ K, u cần đúng cách tính bên dưới, dù đang chọn "chữ: u mới"
    if he_so_lqr.dang_dung() and not cu:                   # configs/he_so_lqr_lqg.json chọn "chu": "moi"; mặc định là cách tính bên dưới
        return {**he_so_lqr.tinh_cho_bu_san(t, q, qm, but), "d6_mm": np.array(he_so_lqr.mh.d6_mm())}
    from . import lq_nhin_truoc as L

    q0, qm0 = np.asarray(q, float), np.asarray(qm, float)
    for tay in dict.fromkeys((tay, 0.5 * tay, 0.0)):         # khớp 1 đi thêm cho tay lắc; sát trần gia tốc hoặc dời đường lệnh quá xa thì bớt lại, không nới giới hạn nào
        q, qm = q0.copy(), qm0.copy(); q[:, 0] += bu_tay(t, q0, tay); qm[:, 0] += bu_tay(t, qm0, tay)
        if not tay:
            break
        if L._vuot(np.asarray(t, float), q):
            continue
        b = L.tinh_bu(t, q, qm, but, {**tham_so, "mu": 0.0}); x = np.asarray(but, float) > .5
        if not L.LY_DO["tinh_bu"] and not (x.any() and np.abs(L.mh.tcp_batch_v461(np.radians(q + b)) - L.mh.tcp_batch_v461(np.radians(q0)))[x].max() * 1e3 > .97 * LECH_DAU_BUT_MAX_MM):
            break
    b = L.tinh_bu(t, q, qm, but, tham_so)
    # Cụm chữ dài, tay vươn xa: phần bù võng tĩnh dời đường lệnh gần tới mức chặn LECH_DAU_BUT_MAX_MM thì tính lại, chỉ lo phần rung
    x, fk = np.asarray(but, float) > .5, L.mh.tcp_batch_v461
    if "mu" not in tham_so:
        for mu in (MU_CHI_LO_RUNG, MU_CHI_LO_RUNG / 5, 0.0):     # bài nhiều dòng tay vươn xa có khi phải bỏ hẳn phần võng tĩnh
            if L.LY_DO["tinh_bu"] or not x.any() or np.abs(fk(np.radians(q + b)) - fk(np.radians(q0)))[x].max() * 1e3 <= .97 * LECH_DAU_BUT_MAX_MM:
                break
            tham_so = {**tham_so, "mu": mu}; b = L.tinh_bu(t, q, qm, but, tham_so)
    if L.LY_DO["tinh_bu"]:
        raise ValueError(L.LY_DO["tinh_bu"])
    d = L.lam_tron_nut(t, q + b, qm, tham_so)
    if L.LY_DO["lam_tron_nut"]:
        raise ValueError(L.LY_DO["lam_tron_nut"])
    b = b + (q - q0)
    return {"b": b, "tay": np.array(tay), "bo": np.array(ten_bo(tham_so or {})), "d6_mm": np.array(L.mh.d6_mm()), **{k: d[k] for k in KHOA}}


def doc_ket_qua(du_lieu: bytes) -> Dict[str, np.ndarray]:
    try:
        with np.load(io.BytesIO(du_lieu), allow_pickle=False) as z:
            r = {k: z[k] for k in z.files}
    except Exception as exc:                               # npz cụt, chữ in lẫn vào...: np.load văng nhiều loại lỗi khác nhau
        raise RuntimeError(f"không đọc được kết quả của phần tính bù ({type(exc).__name__})") from exc
    if "loi" in r:
        raise RuntimeError(str(r["loi"]))
    return r


def _khac_lich(P: np.ndarray, b: np.ndarray, bang: Any, bang_goc: Any, but: np.ndarray) -> str:
    """Kết quả tính có đúng là của lịch này và có thật sự đã bù không; rỗng là đúng. Bảng nút là thứ robot chạy, còn b chỉ để hiển thị và kiểm,
    nên phải đối chiếu hai thứ với nhau: kết quả tính cho chữ khác có thể cùng số nút và cùng về chỗ cũ."""
    dt, dp, v0, v1 = bang
    if np.abs(b[[0, -1]]).max() > 1e-9 or np.abs(b[:, 5]).max() > 1e-9:
        return "phần bù phải bằng 0 ở hai đầu và ở khớp 6"
    if not b[but].any() or all((np.asarray(bang_goc[k], np.int64) == x).all() for k, x in zip(KHOA[1:], bang[1:])):
        return "lịch chưa được bù: phần bù bằng 0 lúc bút chạm giấy"
    x = np.radians(P[:, 1:7] + b) * np.asarray(TI_SO, float) * 4000 / (2 * np.pi); n = np.vstack([np.zeros((1, 6)), np.cumsum(dp, 0)]) + np.floor(x[0] + .5)
    if np.abs(n - x).max() > LECH_NUT_MAX_XUNG:
        k, j = np.unravel_index(np.abs(n - x).argmax(), n.shape)
        return f"bảng nút không phải của lịch này: khớp {j + 1} lệch {abs(n[k, j] - x[k, j]):.0f} xung ở giây {P[k, 0] - P[0, 0]:.2f}"
    if (v0[1:] != v1[:-1]).any() or v0[0].any() or v1[-1].any():
        return "tốc độ trong bảng nút không liền nhau hoặc không bắt đầu và kết thúc bằng 0"
    return ""


def lap_ke_hoach(kh: Any, r: Dict[str, np.ndarray]) -> Any:
    """Kế hoạch mới chạy lịch đã bù. Kiểm lại từ đầu bằng đúng các cổng của tool; không đạt thì báo lỗi."""
    from ..dung_chung.nguon_dong_hoc import lay_thong_so_nguon, nap_modules_nguon
    from .pvt_q46 import PVT_SLOT_HZ, PVT_SLOT_US, PVT_VEL_SCALE, kiem_tra_pvt_q46_bang_python, kiem_tra_pvt_q46_oracle_c

    spec, mods = lay_thong_so_nguon("v461"), nap_modules_nguon("v461")
    tr, pr, ts = mods["trajectory"], mods["protocol"], mods["thong_so_robot"]
    ly_do = dung_duoc(kh)
    if ly_do:
        raise RuntimeError(ly_do)
    goc = kh.pvt_q46_info["q46_dict"]; P = np.asarray(kh.points_goc, float); n = len(P)
    if any(k not in r for k in ("b",) + KHOA) or any(np.asarray(r[k]).dtype.kind not in "iu" for k in KHOA):
        raise RuntimeError("kết quả tính bù thiếu số liệu")
    if "d6_mm" in r and abs(float(r["d6_mm"]) - spec.d_mm[5]) > 1e-6:
        raise RuntimeError(f"phần bù tính cho đầu bút d6 = {float(r['d6_mm']):g} mm, lịch đang dùng {spec.d_mm[5]:g} mm; tính lại")
    b = np.asarray(r["b"], float); dt, dp, v0, v1 = bang = [np.asarray(r[k], np.int64) for k in KHOA]
    if b.shape != (n, 6) or dt.shape != (n - 1,) or any(x.shape != (n - 1, 6) for x in (dp, v0, v1)) or not np.isfinite(b).all():
        raise RuntimeError("phần bù không khớp số nút của lịch")
    if not (dt == np.asarray(goc["dt_slots"], np.int64)).all() or not (dp.sum(0) == np.asarray(goc["dp"], np.int64).sum(0)).all():
        raise RuntimeError("lịch đã bù khác thời gian hoặc khác điểm cuối của lịch gốc")
    x = np.asarray(kh.but_xuong_planned, bool); ly_do = _khac_lich(P, b, bang, goc, x)
    if ly_do:
        raise RuntimeError(ly_do)
    q2 = P[:, 1:7] + b
    if (q2 < np.asarray(ts.Q_MIN_DO) - 1e-9).any() or (q2 > np.asarray(ts.Q_MAX_DO) + 1e-9).any():
        raise RuntimeError("lịch đã bù vượt giới hạn góc khớp")

    m = np.empty((n - 1, 19)); m[:, 0], m[:, 1:7], m[:, 7:13], m[:, 13:19] = dt, dp, v0 / PVT_VEL_SCALE, v1 / PVT_VEL_SCALE
    d = tr.precompute_q46_segments(m, as_arrays=True, max_rate=np.asarray(spec.safe_step_rate_hz, float), max_accel=np.asarray(spec.safe_step_accel_hz_s, float),
                                   slot_us=PVT_SLOT_US, vel_scale=PVT_VEL_SCALE)
    if any((np.asarray(d[k], np.int64) != x).any() for k, x in zip(KHOA, (dt, dp, v0, v1))):
        raise RuntimeError("đóng gói PVT làm đổi bảng nút")
    khung = list(pr.pack_pvt_q46_frames(d, start_seq=0, as_bytes=False))
    py = kiem_tra_pvt_q46_bang_python(d, safe_step_rate_hz=spec.safe_step_rate_hz, safe_step_accel_hz_s=spec.safe_step_accel_hz_s, pvt_fw_cap_hz=spec.pvt_fw_cap_hz)
    c = kiem_tra_pvt_q46_oracle_c(khung)
    # đỉnh tốc độ và gia tốc của chính đa thức bậc ba STM32 sẽ phát
    h = dt[:, None] / PVT_SLOT_HZ; tb = dp / h; a0, a1 = (6 * tb - 4 * v0 / .16 - 2 * v1 / .16) / h, (-6 * tb + 2 * v0 / .16 + 4 * v1 / .16) / h
    u = np.linspace(0, 1, 9)[None, :, None]; v = v0[:, None] / .16 + h[:, None] * u * (a0[:, None] + .5 * u * (a1 - a0)[:, None])
    amax, vmax = np.maximum(np.abs(a0), np.abs(a1)).max(0) / 4000.0, np.abs(v).max((0, 1)) / 4000.0
    loi = list(py.get("issues") or []) + ([] if c.get("ok") else ["bộ kiểm C của STM32 từ chối bảng nút"])
    if (amax > np.asarray(spec.safe_motor_accel_rps2) + 1e-6).any() or (vmax > np.minimum(np.asarray(spec.safe_motor_rps), TOC_DO_MAX) + 1e-6).any():
        loi.append(f"vượt giới hạn động cơ: tốc độ {vmax.round(2).tolist()} vòng/s, gia tốc {amax.round(2).tolist()} vòng/s²")
    fk = mods["dh_thuan"].fk_batch; X0, X1 = fk(np.radians(P[:, 1:7])), fk(np.radians(q2))
    lech = np.abs(X1 - X0)[x].max(0)
    if lech.max() > LECH_DAU_BUT_MAX_MM:
        loi.append(f"đường lệnh đã bù lệch đường gốc {lech.max():.2f} mm ở đầu bút")
    if loi:
        raise RuntimeError("; ".join(loi[:3]))
    tt = {"bat": True, "d6_mm": float(spec.d_mm[5]), "bo_thong_so": str(r.get("bo", "mặc định")), "tay_lac": float(r.get("tay", 0.0)), "bu_max_xung": (np.abs(np.radians(b)) / (2 * np.pi / 4000 / np.asarray(TI_SO, float))).max(0).round(1).tolist(), "lech_lenh_max_mm": lech.round(3).tolist(),
          "v_vong_s": vmax.round(3).tolist(), "a_vong_s2": amax.round(2).tolist()}
    return dataclasses.replace(kh, points=np.column_stack([P[:, 0], q2]), points_goc=np.column_stack([P[:, 0], q2]), prepacked_payloads=khung,
                               pvt_q46_info={**kh.pvt_q46_info, "q46_dict": d, "kiem_python": py, "oracle_c": c}, info={**kh.info, "bu_san": tt})


TI_SO = (18, 70, 100, 33, 21, 1)        # tỉ số truyền v461, để đổi độ ↔ xung


def kiem_truoc_khi_gui(kh: Any, che_do_stm32: int, muon_bu_san: bool = True) -> str:
    """Cổng cuối, gọi ngay trước khi gửi khung: lịch, tên gọi và chế độ STM32 phải đi với nhau, và khung sắp gửi phải đúng là bảng nút đã kiểm.
    Trả lý do không được chạy; rỗng là chạy được."""
    from ..dung_chung.nguon_dong_hoc import nap_modules_nguon

    da_bu = bool(((kh.info or {}).get("bu_san") or {}).get("bat")) if kh is not None and kh.ok else None
    if da_bu is None:
        return "chưa có lịch chạy đạt kiểm tra"
    if muon_bu_san and not da_bu:
        return "lịch đang có chưa cộng phần LQR; đưa chữ vào lại từ tab Ghép chữ"
    if da_bu and not muon_bu_san:
        return "lịch đang có đã cộng phần LQR của LQG, không dùng cho lượt KHÔNG hoặc LQR được; lập lịch lại"
    if da_bu and int(che_do_stm32) != CHE_DO_LQG:
        return f"lịch đã cộng phần LQR cần STM32 ở chế độ {CHE_DO_LQG} (LQG), đang là chế độ {int(che_do_stm32)}: chạy vậy là bù hai lần"
    if kh.kieu_lenh == "PVT_Q46":
        khung = nap_modules_nguon("v461")["protocol"].pack_pvt_q46_frames(kh.pvt_q46_info["q46_dict"], start_seq=0, as_bytes=False)
        if [bytes(x) for x in khung] != [bytes(x) for x in kh.prepacked_payloads]:
            return "khung sắp gửi khác bảng nút đã kiểm; lập lịch lại"
    return ""


def chay_rieng(du_lieu: bytes, cho_s: float = 180.0) -> Dict[str, np.ndarray]:
    """Tính ở tiến trình riêng, ưu tiên thấp hơn tool. Gọi từ luồng phụ."""
    import os
    import subprocess

    co = 0x08000000 | 0x00004000 if sys.platform == "win32" else 0
    goc = str(Path(__file__).resolve().parents[2])         # đặt PYTHONPATH để vẫn tìm được gói khi máy bật PYTHONSAFEPATH
    try:
        p = subprocess.run([sys.executable, "-m", "tich_hop.b_lap_lich.bu_san"], input=du_lieu, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=cho_s, cwd=goc, creationflags=co,
                           env={**os.environ, "OPENBLAS_NUM_THREADS": "1", "PYTHONIOENCODING": "utf-8", "PYTHONPATH": os.pathsep.join(x for x in (goc, os.environ.get("PYTHONPATH")) if x)})
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(f"phần tính bù chạy quá {cho_s:.0f} giây nên đã dừng; hãy thử chữ ngắn hơn") from exc
    except OSError as exc:
        raise RuntimeError(f"không mở được tiến trình tính bù: {exc}") from exc
    if p.returncode or not p.stdout:
        ly_do = [x for x in p.stderr.decode("utf-8", "replace").splitlines() if x.strip()]
        raise RuntimeError("phần tính bù dừng giữa chừng" + (f": {ly_do[-1][:200]}" if ly_do else f" (mã {p.returncode})"))
    return doc_ket_qua(p.stdout)


def main() -> int:
    ra = sys.stdout.buffer; sys.stdout = sys.stderr          # không để chữ in lẫn vào số liệu
    try:
        with np.load(io.BytesIO(sys.stdin.buffer.read()), allow_pickle=False) as z:
            if "d6_mm" in z.files:                           # tiến trình riêng bắt đầu với 258 mm: đổi theo chiều dài bút của lịch
                from ..d_lqr_lqg import mo_hinh as mh

                mh.dat_d6(float(z["d6_mm"]))
            r: Dict[str, Any] = tinh(z["t"], z["q"], z["qm"], z["but"], json.loads(str(z["tham_so"])) if "tham_so" in z.files else None)
    except Exception as exc:
        r = {"loi": np.array(str(exc) or type(exc).__name__)}
    f = io.BytesIO(); np.savez(f, **r); ra.write(f.getvalue()); ra.flush()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
