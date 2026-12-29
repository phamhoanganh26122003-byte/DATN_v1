"""Xuất HỒ SƠ KẾT QUẢ: một thư mục tự đủ để gửi người khác kiểm tra trên máy khác (C60, 24/12/2026).

    python -m tich_hop.e_robot_that.ho_so <thu_muc_chua_ho_so> <file.jsonl> [<file.jsonl> ...]
In ra stdout từng dòng JSON (ASCII): {"buoc": ...} khi đang làm, {"xong": thư mục} hoặc {"loi": ...} ở cuối. Chạy ở tiến trình riêng để
không làm nghẽn phần nói chuyện với STM32. Chỉ đọc log; ghi mỗi file một lần; chọn lại đúng các lần chạy cũ thì ghi đè thư mục cũ.

Không kèm mã của Nvtalibaba (main.c, giao diện, nguon_v461): chỉ kèm hai file bộ điều khiển LQR/LQG của đồ án.
"""
from __future__ import annotations

import hashlib
import html
import json
import re
import shutil
import sys
import time
import unicodedata
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from ..dung_chung.duong_dan import FIRMWARE
from .du_lieu_robot import HEADER_LQG, THU_MUC_LOG, ma_thiet_ke_tool, phan_tich_log, so_sanh_log

MAU_HO_SO = Path(__file__).resolve().parent / "mau_ho_so"
THU_MUC_HO_SO = THU_MUC_LOG.parent / "ho_so"
CHE_DO = {0: "KHÔNG", 1: "LQR", 3: "LQG cũ", 4: "LQG"}
TOI_DA_MOI_CHE_DO = 10
J6 = [f"J{j + 1}" for j in range(6)]


# ---------------------------------------------------------------- chọn lần chạy
def _meta(p: Path) -> Optional[Dict[str, Any]]:
    try:
        with Path(p).open(encoding="utf-8") as f:
            m = json.loads(f.readline())
    except (OSError, ValueError):
        return None
    return m if m.get("loai") == "meta" and m.get("kieu") == "quy_dao" and m.get("chuoi") and m.get("che_do") in CHE_DO else None


def _khoa(m: Dict[str, Any]) -> Tuple[Any, ...]:
    return m.get("chuoi"), m.get("co_chu_mm"), str(m.get("lich") or ""), m.get("ma_tool"), m.get("v_viet_mm_s")


def cung_nhom_moi_nhat(thu_muc: Path = THU_MUC_LOG) -> List[Path]:
    """Các lần chạy cùng chữ, cỡ chữ, lịch và mã hệ số với lần chạy quỹ đạo mới nhất (tối đa 10 lần mỗi chế độ)."""
    ds = [(p, m) for p in sorted(Path(thu_muc).glob("robot_*.jsonl"), reverse=True) if "_TAY_" not in p.name for m in [_meta(p)] if m]
    if not ds:
        return []
    k, dem, ra = _khoa(ds[0][1]), {}, []
    for p, m in ds:
        if _khoa(m) == k and dem.get(m["che_do"], 0) < TOI_DA_MOI_CHE_DO:
            dem[m["che_do"]] = dem.get(m["che_do"], 0) + 1
            ra.append(p)
    return sorted(ra)


def dem_che_do(paths: Sequence[Path]) -> str:
    d = [CHE_DO.get((_meta(p) or {}).get("che_do"), "?") for p in paths]
    return ", ".join(f"{d.count(c)} {c}" for c in ("KHÔNG", "LQR", "LQG", "LQG cũ", "?") if c in d)


def uoc_dung_luong_mb(paths: Sequence[Path]) -> float:
    return sum(Path(p).stat().st_size for p in paths) * 3.4 / 1e6 + 3.0


def ten_thu_muc(paths: Sequence[Path]) -> str:
    chu = sorted({str((_meta(p) or {}).get("chuoi") or "") for p in paths})
    s = unicodedata.normalize("NFD", "_".join(chu).replace("đ", "d").replace("Đ", "D"))
    s = "".join(c for c in s if c.isascii() and (c.isalnum() or c == "_"))[:30].strip("_") or "robot"
    return f"HO_SO_{s}_{max('_'.join(Path(p).stem.split('_')[1:3]) for p in paths)}_{len(paths)}lan"


# ---------------------------------------------------------------- thống kê
def _giam_lap(m: Sequence[float], k: Sequence[float]) -> Optional[Tuple[float, float]]:
    """Khoảng tin cậy 95 % của % giảm trung bình, t của Welch trên lôgarit. Cần ≥ 2 lần mỗi bên."""
    from scipy.stats import t as T
    if len(m) < 2 or len(k) < 2:
        return None
    a, b = np.log(np.asarray(m, float)), np.log(np.asarray(k, float))
    va, vb = a.var(ddof=1) / len(a), b.var(ddof=1) / len(b); se = np.sqrt(va + vb)
    if se <= 0:
        return None
    df = (va + vb) ** 2 / (va ** 2 / (len(a) - 1) + vb ** 2 / (len(b) - 1)); h = T.ppf(0.975, df) * se; d = a.mean() - b.mean()
    return float(100 * (1 - np.exp(d + h))), float(100 * (1 - np.exp(d - h)))


def tong_hop(nhom: Dict[str, List[Dict[str, Any]]]) -> Dict[str, Any]:
    """nhom: chế độ → các lần chạy dùng được (kết quả phan_tich_log)."""
    k = nhom.get("KHÔNG") or []; ra: Dict[str, Any] = {}
    for c, rs in nhom.items():
        y = np.array([r["rung_dau_but_um"] for r in rs]); goc = np.array([r["rung_enc_mrad"][:5] for r in rs]); v = np.array([r["van_toc_rung_mrad_s"][:5] for r in rs])
        d: Dict[str, Any] = {"so_lan": len(rs), "rung_dau_but_um": float(y.mean()), "do_lech_chuan_um": float(y.std(ddof=1)) if len(y) > 1 else None,
                             "rung_goc_mrad": goc.mean(0).tolist(), "van_toc_rung_mrad_s": v.mean(0).tolist(), "rung_goc_gop_mrad": float(np.mean([r["rung_enc_tong_mrad"] for r in rs])), "giam_goc_%": None, "giam_%": None, "ktc95": None, "ktc_loai": None, "doi_tung_khop_%": None}
        if c != "KHÔNG" and k:
            y0 = np.array([r["rung_dau_but_um"] for r in k]); d["giam_%"] = float(100 * (1 - y.mean() / y0.mean()))
            g0 = np.array([r["rung_enc_mrad"][:5] for r in k]).mean(0)
            t = lambda R: np.mean([r["rung_enc_tong_mrad"] for r in R])
            d["giam_goc_%"] = float(100 * (1 - t(rs) / t(k)))
            d["doi_tung_khop_%"] = [float(100 * (a / b - 1)) if b > 0 else None for a, b in zip(goc.mean(0), g0)]
            d["ktc95"] = _giam_lap(y, y0); d["ktc_loai"] = "chạy lặp" if d["ktc95"] else None
            if d["ktc95"] is None:
                from .du_lieu_robot import _khoang_tin_cay
                a, b = (r["_dp"][np.asarray(r["_chay"], bool)] for r in (k[-1], rs[-1])); d["ktc95"] = _khoang_tin_cay(a, b, 1000.0); d["ktc_loai"] = "trong một lần chạy" if d["ktc95"] else None
        ra[c] = d
    if len(nhom.get("LQR") or []) >= 2 and len(nhom.get("LQG cũ") or []) >= 2:
        a, b = ([r["rung_dau_but_um"] for r in nhom[c]] for c in ("LQG cũ", "LQR"))
        ra["LQG_so_voi_LQR"] = {"giam_%": float(100 * (1 - np.mean(a) / np.mean(b))), "ktc95": _giam_lap(a, b)}
    return ra


# ---------------------------------------------------------------- thông số
def doc_header(p: Path = HEADER_LQG) -> Dict[str, np.ndarray]:
    """Mọi mảng `static const` trong header hệ số đang nạp xuống STM32."""
    s = re.sub(r"/\*.*?\*/", "", Path(p).read_text(encoding="utf-8"), flags=re.S); ra: Dict[str, np.ndarray] = {}
    for ten, so, gt in re.findall(r"static const \w+ LQGRK_(\w+)((?:\[\d+\])*)\s*=\s*(.*?);", s, re.S):
        x = np.array([float(v) for v in re.findall(r"[-+]?\d+\.?\d*(?:e[-+]?\d+)?", gt.replace("f", ""))])
        n = [int(v) for v in re.findall(r"\d+", so)]; ra[ten] = x.reshape(n) if n else x[0]
    return ra


def _hang_so_main() -> Dict[str, List[int]]:
    """Ba ngưỡng phần bù khai trong main.c (chỉ đọc số, không chép mã)."""
    ra = {}
    try:
        s = (FIRMWARE / "Core" / "Src" / "main.c").read_text(encoding="utf-8", errors="replace")
        for ten in ("CTRL_INJ_CAP_PER_MS", "CTRL_INJ_ERR_TRIP", "CTRL_INJ_TOTAL_MAX"):
            m = re.search(ten + r"\[AXES\]\s*=\s*\{([^}]*)\}", s)
            if m:
                ra[ten] = [int(x) for x in m.group(1).split(",")]
    except OSError:
        pass
    return ra


def _sha(p: Path) -> str:
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def thong_so(d6_mm: float = 258.0) -> Dict[str, Any]:
    from ..b_lap_lich import loc_quy_dao, dieu_khien as dk
    from ..dung_chung.chuan_he_truc import A_MM, ALPHA_DO, D_MM
    from ..d_lqr_lqg import lqg_toi_uu as tu, mo_hinh as mh
    from ..d_lqr_lqg.lqg_rung_khau import MAC_DINH, Q_THIET_KE_DO
    h, loc = doc_header(), loc_quy_dao.tuy_chon(); dq = h["DQ_STEP"]
    dau = Path(HEADER_LQG).read_text(encoding="utf-8")
    rho = [float(x) for x in re.findall(r"rho\([^)]*\)=([\d.]+)", dau)]
    p = {**MAC_DINH, **tu.tham_so()}
    f = lambda x: [float(v) for v in np.asarray(x, float).reshape(-1)]
    return {
        "robot": {"dh_d_mm": f((*D_MM[:5], d6_mm)), "dh_a_mm": f(A_MM), "dh_alpha_do": f(ALPHA_DO), "ti_so_truyen": f(mh.V461_RATIOS), "xung_moi_vong": 4000, "dem_encoder_moi_vong": 4000,
                  "mrad_moi_xung": f(dq * 1e3), "xung_moi_do": f(np.pi / 180 / dq), "goc_min_do": f(mh.V461_Q_MIN_DEG), "goc_max_do": f(mh.V461_Q_MAX_DEG), "goc_home_do": f(np.degrees(mh.V461_Q_HOME_RAD)),
                  "khoi_luong_khau_kg": f(mh.V461_MASSES_KG)},
        "mo_hinh": {"tu_the_thiet_ke_do": f(Q_THIET_KE_DO), "do_cung_k_Nm_rad": f(mh.kk_v461), "giam_chan_c_Nms_rad": f(mh.cc_v461), "quan_tinh_dong_co_kgm2": f(mh.jm_v461), "ma_sat_nhot_B_Nms_rad": f(h["B"]),
                    "ma_sat_kho_Fc_Nm": f(h["FC"]), "driver_omega_n_rad_s": f(mh.wn_v461), "driver_zeta": f(mh.zz_v461), "tre_chap_hanh_ms": 0.48, "chu_ky_ms": 1.0},
        "lich": {"toc_do_toi_da_vong_s": [min(float(x), dk.SMOOTH_VMAX_RPS) for x in dk.SAFE_MOTOR_RPS_45V], "gia_toc_toi_da_vong_s2": [min(float(x), dk.SMOOTH_AMAX_RPS2) for x in dk.SAFE_MOTOR_ACCEL_RPS2_45V],
                 "T_J_s": float(dk.SMOOTH_DEFAULT_TJ_S), "loc_bat": bool(loc["bat"]), "cua_so_loc_ms": f(loc["cua_so_ms"]), "phat_som_ms": f(loc["phat_som_ms"])},
        "lqr": {"r": f(np.broadcast_to(p["rw"], 6)), "q_khau": float(p["q_load"]), "q_dong_co": float(p["q_motor"]), "gamma_bu_mo_men": f(np.broadcast_to(p["he_so_tau"], 6)), "phan_ma_sat_kho": float(p["he_so_ma_sat"]),
                "rho_A_BK": rho[0] if rho else None},
        "lqg": {"w_nhieu_luc": float(p["w_luc"]), "g_tin_encoder": float(p["he_so_hc"]), "fc_bo_troi_cham_hz": float(p["loc_cham_hz"]), "tre_d_ms": f(h["D_REF"]), "tre_con_lai_d_phay_ms": f(h["D_M"]),
                "nguong_canh_dao_dong_xung": f(h["CANH"])[:5], "rho_A_ALC": rho[1] if len(rho) > 1 else None},
        "gioi_han_bu": {"u_max_xung": f(np.round(h["UMAX"] / dq, 3)), "toc_do_u_xung_ms": f(np.round(h["RATE"] * 1e-3 / dq, 3)), "vung_tre_xung": float(h["HYST"]), **{k: v for k, v in _hang_so_main().items()}},
        "khu_gon": {"khop": [j + 1 for j in range(6) if h["GON_KHOP"][j]], "chu_ky_xung": float(h["GON_CHU_KY"]), "mu": float(h["GON_HS"][0]), "loc_troi_cham": float(h["GON_HS"][1]), "hoc_tu_xung_ms": float(h["GON_HS"][2]),
                    "hoc_den_xung_ms": float(h["GON_HS"][3]), "chan_he_so_xung": float(h["GON_HS"][4])},
        "do_rung": {"mau_moi_giay": 1000, "dai_tan_hz": [5, 40], "bo_loc": "Butterworth thông dải bậc 4, lọc xuôi rồi ngược", "khoi_boc_lai_s": 0.5},
        "ma_tran": {k: h[k].tolist() for k in ("K", "K2", "KT", "L", "M0", "G0")},
    }


# ---------------------------------------------------------------- trình bày
def so(x: Any, n: int = 1) -> str:
    return "–" if x is None or (isinstance(x, float) and not np.isfinite(x)) else f"{x:.{n}f}".replace(".", ",").replace("-", "−")


def gon(x: float) -> str:
    """Số gọn cho bảng thông số: 4 chữ số có nghĩa, dấu phẩy thập phân."""
    x = float(x)
    if x == 0:
        return "0"
    if abs(x) >= 1e5 or abs(x) < 1e-3:
        m, e = f"{x:.3e}".split("e"); return f"{m.rstrip('0').rstrip('.')}·10<sup>{int(e)}</sup>".replace(".", ",").replace("-", "−")
    s = f"{x:.{max(0, 4 - 1 - int(np.floor(np.log10(abs(x)))))}f}"
    return (s.rstrip("0").rstrip(".") if "." in s else s).replace(".", ",").replace("-", "−")


def gio(s: str) -> str:
    """"2026-12-24 12:41:25" → "12:41:25 24/12/2026"."""
    m = re.fullmatch(r"(\d{4})-(\d\d)-(\d\d) (\S+)", str(s))
    return f"{m[4]} {m[3]}/{m[2]}/{m[1]}" if m else html.escape(str(s))


def bang(dau: Sequence[str], hang: Sequence[Sequence[Any]], lop: str = "") -> str:
    return (f'<div class="cuon"><table class="{lop}"><thead><tr>' + "".join(f"<th>{x}</th>" for x in dau) + "</tr></thead><tbody>"
            + "".join("<tr>" + "".join(f"<td>{x}</td>" for x in h) + "</tr>" for h in hang) + "</tbody></table></div>")


def _ktc(k: Optional[Sequence[float]]) -> str:
    return "–" if not k else f"{so(k[0])} đến {so(k[1])} %"


def _do(x: Any) -> Any:
    """mrad → độ (số, danh sách hoặc None)."""
    return None if x is None else [_do(v) for v in x] if isinstance(x, (list, tuple)) else float(x) * 0.18 / np.pi


def ket_luan(th: Dict[str, Any]) -> List[str]:
    c = []
    for m in ("LQR", "LQG cũ"):
        d = th.get(m)
        if not d or d["giam_%"] is None:
            continue
        g, k = d["giam_%"], d["ktc95"]
        ro = "" if k is None or k[0] > 0 or k[1] < 0 else ", chưa đủ rõ vì khoảng tin cậy chứa 0"
        c.append(f"<b>{m}</b> {'giảm' if d['giam_goc_%'] >= 0 else 'làm tăng'} rung góc gộp J1–J5 <b>{so(abs(d['giam_goc_%']))} %</b>; quy ra đầu bút {'giảm' if g >= 0 else 'tăng'} <b>{so(abs(g))} %</b>" + (f" (khoảng tin cậy 95 %: {_ktc(k)}, {d['ktc_loai']}){ro}" if k else "") + f", {d['so_lan']} lần chạy.")
        t = d["doi_tung_khop_%"]; giam, tang = ([f"J{j + 1} {so(abs(x), 0)} %" for j, x in enumerate(t) if x is not None and (x < -15 if am else x > 15)] for am in (True, False))
        if giam or tang:
            c.append(f"{m}, từng khớp: " + "; ".join(([f"giảm {', '.join(giam)}"] if giam else []) + ([f"tăng {', '.join(tang)}"] if tang else [])) + ".")
    s = th.get("LQG_so_voi_LQR")
    if s and s["ktc95"]:
        k = s["ktc95"]; c.append("Chưa đủ căn cứ nói LQR và LQG khác nhau." if k[0] <= 0 <= k[1] else f"LQG {'ít' if s['giam_%'] > 0 else 'nhiều'} rung hơn LQR {so(abs(s['giam_%']))} % ({_ktc(k)}).")
    return c or ["Chưa đủ lần chạy để so sánh: cần ít nhất một lần KHÔNG bù và một lần LQR hoặc LQG."]


def _gioi_han(nhom: List[Dict[str, Any]]) -> List[str]:
    c = ["Số µm được <b>tính từ encoder ở động cơ</b> qua động học của tay, không đo trực tiếp ở đầu bút. Rung do tay đàn hồi sau hộp số thì encoder động cơ không thấy trực tiếp.",
         "LQR/LQG cố ý cho động cơ lệch đi vài chục xung để đầu bút đứng yên, nên rung đo ở encoder của một khớp có thể tăng. Số liệu này không cho biết phần tăng đó có lợi hay có hại ở đầu bút.",
         "Mức giảm chỉ đúng cho dải 5–40 Hz. Dải này là lựa chọn của đồ án, không phải tiêu chuẩn."]
    it = [f"{g['chu']}: {m} mới {d['so_lan']} lần" for g in nhom for m, d in g["tong_hop"].items() if m in ("KHÔNG", "LQR", "LQG cũ") and d["so_lan"] < 3]
    if it:
        c.append("Có chế độ chạy chưa đủ 3 lần (" + "; ".join(html.escape(x) for x in it) + "), nên chưa đánh giá chắc được khác nhau giữa các lần chạy.")
    if len(nhom) == 1:
        c.append(f"Mới thử với một chữ (“{html.escape(str(nhom[0]['chu']))}”); chữ khác có thể cho mức giảm khác.")
    return c


KIEU = """
:root{color-scheme:light}*{box-sizing:border-box}body{margin:0;background:#fff;color:#1b1f24;font:16px/1.6 "Segoe UI",Arial,sans-serif}
main{max-width:1080px;margin:0 auto;padding:32px 24px 80px}h1{font-size:28px;line-height:1.25;margin:0 0 4px}h2{font-size:22px;margin:48px 0 12px;padding-top:16px;border-top:2px solid #1b1f24}
h3{font-size:18px;margin:32px 0 8px}h4{font-size:16px;margin:0 0 6px}p{margin:8px 0;max-width:80ch}ul,ol{max-width:80ch}nav a{margin-right:18px;white-space:nowrap}a{color:#0b57a4}
.phu{color:#4b5563}.kl{background:#f3f6fa;padding:14px 20px;margin:16px 0}.kl p{margin:4px 0}.cb{background:#fdf1dc;padding:12px 18px;margin:16px 0}
.cuon{overflow-x:auto;margin:12px 0}table{border-collapse:collapse;font-size:14.5px;font-variant-numeric:tabular-nums}th,td{padding:6px 9px;border-bottom:1px solid #d5dae1;text-align:right;white-space:nowrap}
th{border-bottom:2px solid #1b1f24;font-weight:600;white-space:normal;vertical-align:bottom}th:first-child,td:first-child{text-align:left}table.chu th,table.chu td{text-align:left;white-space:normal;min-width:150px}figure{margin:20px 0 28px}figure img{width:100%;height:auto;display:block}figcaption{color:#374151;font-size:14.5px;margin-top:6px;max-width:90ch}
.ct{padding:14px 0 10px;border-bottom:1px solid #e3e7ec;break-inside:avoid}.ct .so{color:#4b5563;font-weight:400}.ct .noi{font-weight:400;color:#4b5563;font-size:14px;margin-left:8px}.m{overflow-x:auto;padding:6px 0;font-size:18px}.m math{text-align:left}.ma{color:#4b5563;font-size:13.5px;margin:2px 0}
code{font:14px Consolas,monospace;background:#f1f3f5;padding:1px 5px}pre{background:#f1f3f5;padding:12px 16px;overflow-x:auto}@media print{main{max-width:none;padding:0}nav{display:none}h2{break-after:avoid}figure{break-inside:avoid}.cuon{overflow:visible}table{font-size:11px}th,td{padding:3px 6px}}
"""

CHU_THICH = {
    "so_sanh": "So sánh lần chạy mới nhất của mỗi chế độ, đơn vị độ. a: rung góc gộp J1–J5, vạch sai số là khoảng tin cậy 95 % trong một lần chạy. b, c: góc và vận tốc rung từng khớp. d: rung theo thời gian. e: phổ trước khi lọc.",
    "lap_lai": "Độ lặp lại giữa các lần chạy. a: mỗi chấm là một lần chạy, vạch ngang là trung bình. b: cột là trung bình, chấm là từng lần.",
    "duong_but": "Nét chữ tính từ góc khớp lúc bút ở sát giấy, nhìn từ trên xuống. Màu là góc rung RMS trong từng khoảng 50 ms.",
    "bam_goc": "Cột đầu: góc mong muốn và góc thực tế của 6 khớp (hai đường gần trùng nhau). Các cột sau: sai lệch, chưa lọc.",
    "xung_bu": "Góc (độ) LQR/LQG cộng thêm vào từng khớp trong lúc chạy.",
    "pho_tung_khop": "Phổ sai lệch của từng khớp, chưa lọc. Chỗ LQR/LQG nằm trên đường KHÔNG bù là tần số rung tăng.",
}


def _hinh(ten: str, ct: str) -> str:
    return f'<figure><img src="hinh/{ten}" alt="{html.escape(re.sub("<[^>]+>", "", ct))}" loading="lazy"><figcaption>{ct}</figcaption></figure>'


def _cong_thuc(ts: Dict[str, Any]) -> Tuple[str, bool]:
    s = (MAU_HO_SO / "cong_thuc.html").read_text(encoding="utf-8")
    m = re.search(r"SHA256 ([0-9a-f]{64})", s)
    try:
        c = hashlib.sha256((FIRMWARE / "Core" / "Src" / "lqg_rung_khau_v461.c").read_bytes().replace(b"\r\n", b"\n")).hexdigest()
    except OSError:
        c = None
    w, g = ts["lich"]["cua_so_loc_ms"] + [0, 0], ts["khu_gon"]
    thay = {"TJ": so(ts["lich"]["T_J_s"], 2), "T1": gon(w[0]), "T2": gon(w[1]), "F1": so(1000 / w[0]) if w[0] else "–", "F2": so(1000 / w[1]) if w[1] else "–", "SOM": "; ".join(gon(x) for x in ts["lich"]["phat_som_ms"]),
            "RHO_K": so(ts["lqr"]["rho_A_BK"], 4), "RHO_L": so(ts["lqg"]["rho_A_ALC"], 4), "GON": gon(g["chu_ky_xung"]), "MU": gon(g["mu"]), "GV0": gon(g["hoc_tu_xung_ms"]), "GV1": gon(g["hoc_den_xung_ms"]),
            "GMAX": gon(g["chan_he_so_xung"]), "HYST": gon(ts["gioi_han_bu"]["vung_tre_xung"])}
    for k, v in thay.items():
        s = s.replace(f"@@{k}@@", v)
    assert "@@" not in s, "còn chỗ trống trong phần công thức"
    return s, c is not None and m is not None and c == m.group(1)


def _bang_thong_so(ts: Dict[str, Any]) -> str:
    r, m, l, q, k, g, h = ts["robot"], ts["mo_hinh"], ts["lich"], ts["lqr"], ts["lqg"], ts["khu_gon"], ts["gioi_han_bu"]
    d = lambda t, x: [t, *[gon(v) for v in x]] + ["–"] * (6 - len(x))
    o = ["<h3>Robot</h3>", bang(["", *J6], [d("DH d (mm)", r["dh_d_mm"]), d("DH a (mm)", r["dh_a_mm"]), d("DH α (độ)", r["dh_alpha_do"]), d("Tỉ số truyền", r["ti_so_truyen"]), d("1 xung (độ)", _do(r["mrad_moi_xung"])), d("Xung mỗi độ", r["xung_moi_do"]),
                                                       d("Góc nhỏ nhất (độ)", r["goc_min_do"]), d("Góc lớn nhất (độ)", r["goc_max_do"]), d("Góc HOME (độ)", r["goc_home_do"]), d("Khối lượng khâu (kg)", r["khoi_luong_khau_kg"])]),
         "<p>Động cơ 4000 xung mỗi vòng, encoder 4000 đếm mỗi vòng, gắn ở trục động cơ.</p>",
         "<h3>Lịch êm</h3>", bang(["", *J6], [d("Trần tốc độ động cơ (vòng/s)", l["toc_do_toi_da_vong_s"]), d("Trần gia tốc động cơ (vòng/s²)", l["gia_toc_toi_da_vong_s2"]), d("Phát sớm (ms)", l["phat_som_ms"])]),
         f"<p>Bo đầu gia tốc T<sub>J</sub> = {gon(l['T_J_s'])} s. Lọc hai cửa sổ: {' ms và '.join(gon(x) for x in l['cua_so_loc_ms'])} ms ({'đang bật' if l['loc_bat'] else 'đang tắt'}). Trần là giá trị mặc định của tool; tốc độ robot thật sự chạy ở bảng Từng lần chạy.</p>",
         "<h3>Mô hình thiết kế</h3>", bang(["", *J6], [d("Tư thế thiết kế (độ)", m["tu_the_thiet_ke_do"]), d("Độ cứng k (N·m/rad)", m["do_cung_k_Nm_rad"]), d("Giảm chấn c (N·m·s/rad)", m["giam_chan_c_Nms_rad"]), d("Quán tính động cơ J<sub>m</sub> (kg·m²)", m["quan_tinh_dong_co_kgm2"]),
                                                                  d("Ma sát nhớt B (N·m·s/rad)", m["ma_sat_nhot_B_Nms_rad"]), d("Ma sát khô F<sub>c</sub> dùng khi bù (N·m)", m["ma_sat_kho_Fc_Nm"]), d("Driver ω<sub>n</sub> (rad/s)", m["driver_omega_n_rad_s"]), d("Driver ζ", m["driver_zeta"])]),
         "<p>Độ cứng, giảm chấn, quán tính và ma sát là giá trị khai trong mô hình, chưa đo riêng trên robot này. ω<sub>n</sub> của J2 đến J5 chỉnh theo log robot thật.</p>",
         "<h3>LQR và LQG</h3>", bang(["", *J6], [d("Trọng số lệnh bù r", q["r"]), d("Phần bù trực tiếp mô-men γ", q["gamma_bu_mo_men"]), d("Trễ lệnh tới encoder d (ms)", k["tre_d_ms"]), d("Trễ chưa có trong mô hình d′ (ms)", k["tre_con_lai_d_phay_ms"]), d("Ngưỡng canh dao động (xung)", k["nguong_canh_dao_dong_xung"])]),
         f"<p>q<sub>l</sub> = {gon(q['q_khau'])}, q<sub>m</sub> = {gon(q['q_dong_co'])}, phần ma sát khô được bù = {gon(q['phan_ma_sat_kho'])}. Kalman: w = {gon(k['w_nhieu_luc'])}, mức tin encoder g = {gon(k['g_tin_encoder'])}, f<sub>c</sub> = {gon(k['fc_bo_troi_cham_hz'])} Hz. Chu kỳ 1 ms.</p>",
         "<h3>Giới hạn phần bù</h3>", bang(["", *J6], [d("Biên độ lớn nhất (xung)", h["u_max_xung"]), d("Đổi nhanh nhất (xung/ms)", h["toc_do_u_xung_ms"])] + [d(t, h[x]) for t, x in (("Bộ phát nhận tối đa (xung/ms)", "CTRL_INJ_CAP_PER_MS"), ("Tự ngắt khi encoder lệch quá (xung), chỉ LQG", "CTRL_INJ_ERR_TRIP"), ("Tự ngắt khi tổng bù quá (xung)", "CTRL_INJ_TOTAL_MAX")) if x in h]),
         f"<p>Khử gợn: khớp {', '.join(str(x) for x in g['khop'])}, chu kỳ {gon(g['chu_ky_xung'])} xung, μ = {gon(g['mu'])}, mỗi hệ số tối đa ±{gon(g['chan_he_so_xung'])} xung.</p>"]
    for ten, kh in (("K<sub>τ</sub>: bù trực tiếp mô-men (rad mỗi N·m)", "KT"), ("M<sub>0</sub>: quán tính (kg·m²)", "M0"), ("G<sub>0</sub>: trọng lực (N·m/rad)", "G0")):
        M = np.asarray(ts["ma_tran"][kh]); o += [f"<h3>Ma trận {ten}</h3>", bang(["", *J6], [[J6[i], *[gon(x) for x in M[i]]] for i in range(6)])]
    K = np.asarray(ts["ma_tran"]["K"]); ten = ["góc động cơ", "góc khâu", "vận tốc động cơ", "vận tốc khâu", "lệnh bù kỳ trước"]
    o.append("<h3>Ma trận K của LQR (6 × 30)</h3><p>Chia theo nhóm trạng thái, mỗi nhóm 6 khớp. Cột ứng với góc động cơ kỳ trước bằng 0 nên không ghi. K<sub>2</sub> (6 × 30) và L (36 × 12) ở <code>KET_QUA.xlsx</code> và <code>thong_so/lqg_rung_khau_v461.h</code>.</p>")
    for n, t in enumerate(ten):
        o += [f"<p><b>Nhân với {t}</b></p>", bang(["Lệnh bù khớp", *J6], [[J6[i], *[gon(x) for x in K[i, 6 * n:6 * n + 6]]] for i in range(6)])]
    return "\n".join(o)


def _bao_cao(nhom: List[Dict[str, Any]], lan: List[Dict[str, Any]], ts: Dict[str, Any], hinh_lan: Dict[str, str], khop_ma: bool, ma_log: List[str], fw: Dict[str, str]) -> str:
    e = html.escape; ct, ct_dung = _cong_thuc(ts); o = []
    chu = ", ".join(f"“{e(str(g['chu']))}” {gon(g['co_chu_mm'] or 0)} mm" for g in nhom)
    o.append(f"<h1>Hồ sơ kết quả giảm rung tay máy 6 bậc bằng LQR và LQG</h1><p class='phu'>Chữ {chu}. {len(lan)} lần chạy trên robot thật, từ {gio(lan[0]['bat_dau'])} đến {gio(lan[-1]['bat_dau'])}. Hồ sơ lập lúc {time.strftime('%H:%M ngày %d/%m/%Y')}.</p>")
    o.append('<nav><a href="#kq">Kết quả</a><a href="#hinh">Đồ thị</a><a href="#lan">Từng lần chạy</a><a href="#ct">Công thức</a><a href="#ts">Thông số</a><a href="#kt">Tự kiểm tra lại</a></nav>')
    o.append('<h2 id="kq">1. Kết quả</h2>')
    if not khop_ma:
        o.append(f'<div class="cb"><b>Lưu ý:</b> mã hệ số trong các lần chạy ({", ".join(ma_log)}) khác bộ hệ số đang có trong tool lúc lập hồ sơ ({fw["ma_he_so"]}). Kết quả đo vẫn đúng, nhưng các bảng thông số LQR/LQG ở mục 5 không phải của những lần chạy này.</div>')
    for g in nhom:
        th = g["tong_hop"]
        if len(nhom) > 1:
            o.append(f"<h3>Chữ “{e(str(g['chu']))}”, {gon(g['co_chu_mm'] or 0)} mm, {e(g['lich'])}</h3>")
        o.append('<div class="kl">' + "".join(f"<p>{x}</p>" for x in ket_luan(th)) + "</div>")
        o.append(bang(["Chế độ", "Số lần", "Rung góc J1–J5 (độ)", "Giảm", "Quy ra đầu bút (µm)", "Độ lệch chuẩn", "Đầu bút giảm so với KHÔNG", "Khoảng tin cậy 95 %", *[f"{x} (độ)" for x in J6[:5]]],
                      [[("KHÔNG bù" if c == "KHÔNG" else c), d["so_lan"], so(_do(d["rung_goc_gop_mrad"]), 4), "mốc" if c == "KHÔNG" else "–" if d["giam_goc_%"] is None else so(d["giam_goc_%"]) + " %", so(d["rung_dau_but_um"]), so(d["do_lech_chuan_um"], 2), "mốc" if c == "KHÔNG" else "–" if d["giam_%"] is None else so(d["giam_%"]) + " %", _ktc(d["ktc95"]) + (f"<br><span class='phu'>{d['ktc_loai']}</span>" if d["ktc95"] else ""),
                        *[so(x, 4) for x in _do(d["rung_goc_mrad"])]] for c in ("KHÔNG", "LQR", "LQG cũ") for d in [th.get(c)] if d]))
    o.append("<p>Rung là RMS trong dải 5–40 Hz, tính trong lúc robot chạy quỹ đạo.</p><h3>Điều kết quả này chưa nói được</h3><ul>" + "".join(f"<li>{x}</li>" for x in _gioi_han(nhom)) + "</ul>")
    lt = next((r["thong_so_lich"] for r in reversed(lan) if r["thong_so_lich"]), None)
    lich = [["Lịch đã gửi xuống STM32", f"{gon(lt['tong_s'])} s, {lt['so_doan']} đoạn. Tốc độ động cơ lớn nhất J1 đến J6: {'; '.join(gon(x) for x in lt['v_vong_s'])} vòng/s. Gia tốc lớn nhất: {'; '.join(gon(x) for x in lt['a_vong_s2'])} vòng/s²"]] if lt else []
    o.append("<h3>Điều kiện chạy</h3>" + bang(["Mục", "Giá trị"], [["Lịch chạy", e(", ".join(sorted({g['lich'] for g in nhom})))], ["Mã hệ số STM32 báo về", ", ".join(ma_log)], ["Mã hệ số trong tool", fw["ma_he_so"] + (" (khớp)" if khop_ma else " (KHÔNG khớp)")],
                                                                              ["File firmware đi cùng tool, SHA256", f"<code>{fw['bin'][:16]}…</code>" if fw["bin"] else "–"], ["Phản hồi", "encoder ở 6 động cơ, 1000 lần mỗi giây; không dùng IMU"]] + lich, "chu"))
    o.append('<h2 id="hinh">2. Đồ thị</h2><p>Mọi hình vẽ từ số đo thật của robot: không trừ phần bù, không trộn mô phỏng.</p>')
    for g in nhom:
        if len(nhom) > 1:
            o.append(f"<h3>Chữ “{e(str(g['chu']))}”</h3>")
        o += [_hinh(t, c) for t, c in g["hinh"]]
    o.append('<h2 id="lan">3. Từng lần chạy</h2>')
    o.append(bang(["Bắt đầu", "Chữ", "Chế độ", "Quy ra đầu bút (µm)", "Khi viết (µm)", *[f"{x} (độ)" for x in J6[:5]], "Chạy (s)", "Mẫu thiếu", "Dùng để so sánh"],
                  [[gio(r["bat_dau"]), e(str(r["chu"])), r["che_do"], so(r["rung_dau_but_um"]), so(r["rung_dau_but_khi_viet_um"]), *[so(x, 4) for x in _do(r["rung_goc_mrad"][:5])], so(r["thoi_gian_s"], 2), r["mau_thieu"], "có" if r["dung"] else "không: " + e(r["ly_do"])] for r in lan]))
    o.append("<h3>Vận tốc rung, tốc độ động cơ và góc bù</h3>" + bang(["Bắt đầu", "Chế độ", *[f"Vận tốc rung {x} (độ/s)" for x in J6[:5]]], [[gio(r["bat_dau"]), r["che_do"], *[so(x, 3) for x in _do(r["van_toc_rung_mrad_s"][:5])]] for r in lan]))
    o.append(bang(["Tốc độ động cơ lớn nhất, trung bình trên 0,2 s (vòng/s)", "Chế độ", *J6], [[gio(r["bat_dau"]), r["che_do"], *[so(x, 1) for x in r["toc_do_lon_nhat_vong_s"]]] for r in lan]))
    o.append(bang(["Góc bù lớn nhất (độ)", "Chế độ", *J6], [[gio(r["bat_dau"]), r["che_do"], *[so(x * y, 3) for x, y in zip(r["xung_bu_lon_nhat"], _do(ts["robot"]["mrad_moi_xung"]))]] for r in lan]))
    o.append("<h3>Đồ thị từng lần chạy</h3>" + "".join(_hinh(hinh_lan[r["file"]], f"{gio(r['bat_dau'])}, {'KHÔNG bù' if r['che_do'] == 'KHÔNG' else r['che_do']}, từ trên xuống là J1 đến J6. J6 quay quanh trục bút nên không làm đầu bút lệch.") for r in lan if r["file"] in hinh_lan))
    o.append('<h2 id="ct">4. Công thức đã dùng</h2><p>Đủ các bước từ chữ tới xung động cơ và tới con số rung, theo thứ tự tính. Bên cạnh mỗi công thức là nơi tính và tên hàm trong mã.</p>')
    if not ct_dung:
        o.append('<div class="cb"><b>Lưu ý:</b> mã bộ điều khiển trên STM32 đã đổi sau khi phần công thức này được viết. Cần rà lại mục E đến H.</div>')
    o.append(ct)
    o.append('<h2 id="ts">5. Thông số</h2>' + _bang_thong_so(ts))
    o.append("""<h2 id="kt">6. Tự kiểm tra lại trên máy khác</h2>
<p>Không cần robot và không cần phần mềm điều khiển.</p>
<ol><li>Cài Python 3.9 trở lên từ <a href="https://www.python.org/downloads/">python.org</a>.</li><li>Mở cửa sổ lệnh tại thư mục này, chạy <code>python -m pip install numpy scipy</code>.</li><li>Chạy <code>python kiem_tra.py</code>. Trên Windows có thể bấm đúp <code>KIEM_TRA.cmd</code>.</li></ol>
<p>Chương trình kiểm file có bị sửa không, tính lại rung từ số liệu gốc bằng hai cách, rồi so với bảng ở mục 1.</p>""")
    o.append(bang(["File", "Nội dung"], [["<code>BAO_CAO.html</code>", "Báo cáo này"], ["<code>KET_QUA.xlsx</code>", "Bảng kết quả, thông số, ma trận K, K₂, K<sub>τ</sub>, L"], ["<code>hinh/</code>", "Toàn bộ đồ thị (PNG)"],
                                               ["<code>so_lieu/goc/*.jsonl</code>", "Số liệu gốc robot gửi về, giữ nguyên từng byte"], ["<code>so_lieu/*.csv</code>", "Cùng số liệu, 1000 dòng mỗi giây: góc, sai lệch, xung bù, rung. Dấu chấm thập phân, cột cách nhau bằng dấu phẩy"],
                                               ["<code>thong_so/thong_so_va_ket_qua.json</code>", "Mọi thông số và kết quả, để máy đọc"], ["<code>thong_so/lqg_rung_khau_v461.h, .c</code>", "Bộ hệ số và mã bộ điều khiển chạy trên STM32"], ["<code>kiem_tra.py</code>", "Chương trình tính lại, độc lập với tool"], ["<code>SHA256.txt</code>", "Mã kiểm từng file"]], "chu"))
    o.append("<p>Phần phát xung, truyền thông và an toàn của firmware không kèm theo vì thuộc bản quyền của Nvtalibaba/DATN.</p>")
    return ("<!doctype html><html lang='vi'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'><title>Hồ sơ kết quả giảm rung</title><style>" + KIEU + "</style></head><body><main>" + "\n".join(o) + "</main></body></html>")


# ---------------------------------------------------------------- ghi file
def _csv(r: Dict[str, Any], p: Path, dq: np.ndarray) -> None:
    from .ho_so_hinh import _bu
    i = np.flatnonzero(np.asarray(r["_chay"], bool)); a, b = max(0, i[0] - 300), min(len(r["_t"]), i[-1] + 501); s = slice(a, b)
    e = np.rint(r["_e"][s]); u = _bu(r)[s]
    X = np.column_stack([r["_t"][s] - r["_t"][i[0]], np.asarray(r["_chay"], int)[s], np.degrees(r["_q_mm"][s]), e, u, np.degrees(r["_f"][s, :5]), np.degrees(r["_v"][s, :5]), r["_dp"][s]])
    dau = ["t_s", "dang_chay"] + [f"goc_mong_muon_do_{x}" for x in J6] + [f"sai_lech_encoder_xung_{x}" for x in J6] + [f"xung_bu_{x}" for x in J6] + [f"goc_rung_do_{x}" for x in J6[:5]] + [f"van_toc_rung_do_s_{x}" for x in J6[:5]] + ["dau_but_x_um", "dau_but_y_um", "dau_but_z_um"]
    np.savetxt(p, X, delimiter=",", header=",".join(dau), comments="", fmt=["%.3f", "%d"] + ["%.4f"] * 6 + ["%d"] * 12 + ["%.6f"] * 5 + ["%.4f"] * 5 + ["%.1f"] * 3, encoding="utf-8")


def _xlsx(p: Path, nhom: List[Dict[str, Any]], lan: List[Dict[str, Any]], ts: Dict[str, Any]) -> None:
    from openpyxl import Workbook
    from openpyxl.styles import Font
    from openpyxl.utils import get_column_letter
    wb = Workbook(); dam = Font(name="Calibri", bold=True)

    def trang(ten: str, hang: List[List[Any]], dong_dau: int = 1) -> None:
        w = wb.create_sheet(ten)
        for i, h in enumerate(hang, 1):
            for j, v in enumerate(h, 1):
                c = w.cell(i, j, v if not isinstance(v, str) or not v.startswith("=") else "'" + v)
                if i <= dong_dau:
                    c.font = dam
        for j in range(1, max(len(h) for h in hang) + 1):
            w.column_dimensions[get_column_letter(j)].width = min(46, max(9, max(len(f"{h[j - 1]:.4g}" if isinstance(h[j - 1], float) else str(h[j - 1])) for h in hang if len(h) >= j and h[j - 1] is not None) + 2)) if any(len(h) >= j and h[j - 1] is not None for h in hang) else 9
        w.freeze_panes = w.cell(dong_dau + 1, 2)
    wb.remove(wb.active)
    trang("Tổng hợp", [["Chữ", "Cỡ (mm)", "Lịch", "Chế độ", "Số lần", "Rung đầu bút (µm)", "Độ lệch chuẩn (µm)", "Giảm (%)", "KTC 95 % thấp", "KTC 95 % cao", "Loại khoảng tin cậy", "Rung góc J1–J5 (độ)", "Rung góc giảm (%)", *[f"Góc rung {x} (độ)" for x in J6[:5]], *[f"Vận tốc rung {x} (độ/s)" for x in J6[:5]]]]
          + [[g["chu"], g["co_chu_mm"], g["lich"], c, d["so_lan"], d["rung_dau_but_um"], d["do_lech_chuan_um"], d["giam_%"], *(d["ktc95"] or (None, None)), d["ktc_loai"], _do(d["rung_goc_gop_mrad"]), d["giam_goc_%"], *_do(d["rung_goc_mrad"]), *_do(d["van_toc_rung_mrad_s"])] for g in nhom for c, d in g["tong_hop"].items() if c in ("KHÔNG", "LQR", "LQG cũ")])
    trang("Từng lần chạy", [["File", "Bắt đầu", "Chữ", "Chế độ", "Rung đầu bút (µm)", "Khi viết (µm)", "Chạy (s)", "Mẫu thiếu", "Dùng", "Lý do", *[f"Góc rung {x} (độ)" for x in J6], *[f"Vận tốc rung {x} (độ/s)" for x in J6], *[f"Tốc độ {x} (vòng/s)" for x in J6], *[f"Xung bù {x}" for x in J6]]]
          + [[r["file"], r["bat_dau"], r["chu"], r["che_do"], r["rung_dau_but_um"], r["rung_dau_but_khi_viet_um"], r["thoi_gian_s"], r["mau_thieu"], "có" if r["dung"] else "không", r["ly_do"], *_do(r["rung_goc_mrad"]), *_do(r["van_toc_rung_mrad_s"]), *r["toc_do_lon_nhat_vong_s"], *r["xung_bu_lon_nhat"]] for r in lan])
    hang: List[List[Any]] = [["Nhóm", "Thông số", *J6]]
    for n, d in ts.items():
        if n != "ma_tran":
            hang += [[n, k, *(v if isinstance(v, list) else [v])] for k, v in d.items()]
    trang("Thông số", hang)
    tt = [f"{a}_{x}" for a in ("góc động cơ", "góc khâu", "vận tốc động cơ", "vận tốc khâu", "bù kỳ trước", "góc động cơ kỳ trước") for x in J6]
    for ten, kh, cot, dg in (("K", "K", tt[:30], J6), ("K2", "K2", tt[:30], J6), ("K_tau", "KT", J6, J6), ("L", "L", [f"{a}_{x}" for a in ("góc", "vận tốc") for x in J6], tt), ("M0", "M0", J6, J6), ("G0", "G0", J6, J6)):
        trang(ten, [["", *cot]] + [[dg[i], *map(float, h)] for i, h in enumerate(ts["ma_tran"][kh])])
    wb.save(p)


def _tom_tat_lan(p: Path, r: Dict[str, Any]) -> Dict[str, Any]:
    from .ho_so_hinh import _bu
    m = _meta(p) or {}; ch = np.asarray(r["_chay"], bool); q = r.get("_q_mm")
    v = [None] * 6
    if q is not None:
        x = q[ch] / np.asarray(r["_dq"]) / 4000.0; v = (np.abs(x[200:] - x[:-200]).max(0) / 0.2).round(2).tolist()       # trung bình trên 0,2 s: STATUS chỉ ~100 Hz và trễ đường truyền dao động vài ms
    return {"file": Path(p).name, "bat_dau": m.get("bat_dau", ""), "chu": m.get("chuoi"), "co_chu_mm": m.get("co_chu_mm"), "lich": str(m.get("lich") or "") + (f", viết {m['v_viet_mm_s']:g} mm/s" if m.get("v_viet_mm_s") else ""), "che_do": CHE_DO.get(m.get("che_do"), r["ten_che_do"]),
            "thoi_gian_s": float(ch.sum() / r["fs"]), "rung_dau_but_um": r.get("rung_dau_but_um"), "rung_dau_but_khi_viet_um": r.get("rung_dau_but_viet_um"), "rung_goc_mrad": r["rung_enc_mrad"], "van_toc_rung_mrad_s": r["van_toc_rung_mrad_s"],
            "toc_do_lon_nhat_vong_s": v, "xung_bu_lon_nhat": np.abs(_bu(r)[ch]).max(0).astype(int).tolist() if r.get("co_bu") else [0] * 6, "mau_thieu": r["mat_mau"], "ma_he_so": [f"{x:08X}" for x in r["ma_fw"]],
            "tu_ngat_bu": r["ngat"], "lqg_da_ve_lqr": r.get("ve_lqr", False), "thong_so_lich": m.get("thong_so_lich"), "d6_mm": float(r.get("d6_mm", m.get("d6_mm", 258.0))), "dung": True, "ly_do": ""}


def _loai(lan: List[Dict[str, Any]], R: Dict[str, Dict[str, Any]]) -> None:
    """Đánh dấu lần chạy không dùng để so sánh, kèm lý do. Không giấu: vẫn nằm trong bảng và trong số liệu gốc."""
    for k in {(r["chu"], r["co_chu_mm"], r["lich"]) for r in lan}:
        g = [r for r in lan if (r["chu"], r["co_chu_mm"], r["lich"]) == k]; tb = float(np.median([r["thoi_gian_s"] for r in g]))
        for r in g:
            x = R[r["file"]]
            ly = ("encoder khớp " + ", ".join(map(str, x["khop_hong"])) + " không theo lệnh" if x["khop_hong"] else "LQG: quỹ đạo đã kèm phần LQR, so bằng rung đầu bút dựng lại (so_sanh_dau_but.txt), không so bằng sai lệch encoder" if r["che_do"] == "LQG" else "thiếu trạng thái, không tính được đầu bút" if r["rung_dau_but_um"] is None else "STM32 đã tự ngắt bù" if r["tu_ngat_bu"]
                  else "LQG đã tự về LQR" if r["lqg_da_ve_lqr"] else "STM32 lấy lại mốc giữa chừng" if x["_nhay_moc"] else f"dừng giữa chừng ({r['thoi_gian_s']:.1f} s)" if abs(r["thoi_gian_s"] - tb) > 0.03 * tb
                  else "thiếu nhiều mẫu" if r["mau_thieu"] > 0.01 * 1000 * r["thoi_gian_s"] else "")
            r["dung"], r["ly_do"] = not ly, ly


def _so_sanh_dau_but(paths: Sequence[Path]) -> str:
    """Bảng của 3_lqg_moi/code/so_sanh_lan_chay.py cho các lần chạy này; không tính được thì trả lý do."""
    import os
    import subprocess
    import sys

    f = Path(__file__).resolve().parents[3] / "3_lqg_moi" / "code" / "so_sanh_lan_chay.py"
    if not f.is_file():
        return "Chưa tính: thiếu thư mục 3_lqg_moi cạnh tool."
    try:
        p = subprocess.run([sys.executable, str(f), *map(str, paths)], capture_output=True, timeout=1800, cwd=str(f.parent), creationflags=0x08000000 | 0x00004000 if sys.platform == "win32" else 0,
                           env={**os.environ, "PYTHONIOENCODING": "utf-8", "OPENBLAS_NUM_THREADS": "1", "PYTHONDONTWRITEBYTECODE": "1", "PYTHONPATH": str(f.parent)})
    except (OSError, subprocess.TimeoutExpired) as exc:
        return f"Chưa tính được: {exc}"
    o, e = (x.decode("utf-8", "replace").strip() for x in (p.stdout, p.stderr))
    return o if not p.returncode and o else "Chưa tính được: " + (e.splitlines() or ["không rõ lý do"])[-1]


def xuat(paths: Sequence[Path], thu_muc: Path = THU_MUC_HO_SO, noi: Callable[[str], None] = lambda s: None) -> Path:
    from . import ho_so_hinh as H, ve_rung as V
    paths = sorted({Path(p) for p in paths}, key=lambda p: p.name)
    if not paths:
        raise ValueError("Chưa có lần chạy nào để lập hồ sơ.")
    noi("Đang tính lại từng lần chạy…")
    R: Dict[str, Dict[str, Any]] = {}; loi = []
    for p in paths:
        try:
            if _meta(p) is None:
                raise ValueError("không phải lần chạy quỹ đạo có ghi chữ và chế độ")
            R[p.name] = phan_tich_log(p)
        except Exception as exc:
            loi.append(f"{p.name}: {exc}")
    if not R:
        raise ValueError("Không file nào dùng được. " + "; ".join(loi))
    paths = [p for p in paths if p.name in R]
    lan = [_tom_tat_lan(p, R[p.name]) for p in paths]; _loai(lan, R)
    if not any(r["rung_dau_but_um"] is not None for r in lan):
        raise ValueError("Các file này thiếu trạng thái robot nên không tính được rung đầu bút.")
    d6 = sorted({r["d6_mm"] for r in lan})
    if len(d6) > 1:
        raise ValueError("Các lần chạy này dùng đầu bút d6 khác nhau (" + "; ".join(f"{x:g}" for x in d6) + " mm). Lập hồ sơ riêng cho từng loại.")
    ts, mt = thong_so(d6[0]), ma_thiet_ke_tool(); ma_log = sorted({x for r in lan for x in r["ma_he_so"]}); ma_t = f"{mt['ma']:08X}" if mt.get("ma") is not None else "–"
    khop = ma_log == [ma_t]
    bin_ = FIRMWARE / "build" / "ENCODER_KHU_GON.bin"; fw = {"ma_he_so": ma_t, "bin": _sha(bin_) if bin_.is_file() else ""}

    ra = Path(thu_muc) / ten_thu_muc(paths)
    for d in ("hinh", "so_lieu/goc", "thong_so"):
        (ra / d).mkdir(parents=True, exist_ok=True)
    nhom: List[Dict[str, Any]] = []; thu_tu = []
    for r in lan:
        k = (r["chu"], r["co_chu_mm"], r["lich"])
        if k not in thu_tu:
            thu_tu.append(k)
    for n, k in enumerate(thu_tu, 1):
        g: Dict[str, List[Dict[str, Any]]] = {}
        for c in ("KHÔNG", "LQR", "LQG cũ"):
            ds = [R[r["file"]] for r in lan if r["dung"] and r["che_do"] == c and (r["chu"], r["co_chu_mm"], r["lich"]) == k]
            if ds:
                g[c] = ds
        hinh: List[Tuple[str, str]] = []; tien = f"chu{n}_" if len(thu_tu) > 1 else ""
        if g:
            noi(f"Đang vẽ đồ thị chữ “{k[0]}”…")
            moi = so_sanh_log([Path(g[c][-1]["file"]) for c in g]) if "KHÔNG" in g else [g[c][-1] for c in g]
            for o, r in zip(moi, [g[c][-1] for c in g]):
                r.update({x: o.get(x) for x in ("giam_%", "giam_ktc", "giam_khop_%", "giam_goc_%")})
            moi = [g[c][-1] for c in g]
            for ten, f in (("so_sanh", lambda p: V.ve_so_sanh(moi, p)), ("lap_lai", lambda p: H.ve_lap_lai(g, p)), ("duong_but", lambda p: H.ve_duong_but(moi, p)), ("bam_goc", lambda p: H.ve_bam_goc(moi, p)),
                           ("xung_bu", lambda p: H.ve_xung_bu(moi, p)), ("pho_tung_khop", lambda p: H.ve_pho_tung_khop(moi, p))):
                p = f"{tien}{len(hinh) + 1:02d}_{ten}.png"
                if f(ra / "hinh" / p):
                    hinh.append((p, CHU_THICH[ten]))
            for j in range(5):
                p = f"{tien}{len(hinh) + 1:02d}_tung_buoc_J{j + 1}.png"
                if V.ve_chuoi_tin_hieu(moi, ra / "hinh" / p, khop=j):
                    hinh.append((p, f"Khớp J{j + 1}: từng bước từ góc encoder tới góc rung và vận tốc rung."))
        nhom.append({"chu": k[0], "co_chu_mm": k[1], "lich": k[2], "tong_hop": tong_hop(g) if g else {}, "hinh": hinh})
    hinh_lan: Dict[str, str] = {}; dq = np.asarray(ts["robot"]["mrad_moi_xung"]) * 1e-3
    for i, (p, r) in enumerate(zip(paths, lan), 1):
        noi(f"Đang ghi số liệu lần {i}/{len(paths)}…")
        x = R[p.name]; ten = f"lan_{p.stem.replace('robot_', '')}"
        if H.ve_mot_lan_file(x, ra / "hinh" / f"{ten}.png"):
            hinh_lan[p.name] = f"{ten}.png"
        if x.get("_q_mm") is not None:
            _csv(x, ra / "so_lieu" / f"{p.stem}.csv", dq)
        shutil.copyfile(p, ra / "so_lieu" / "goc" / p.name)
    noi("Đang viết báo cáo…")
    for f in (HEADER_LQG, FIRMWARE / "Core" / "Src" / "lqg_rung_khau_v461.c"):
        if Path(f).is_file():
            shutil.copyfile(f, ra / "thong_so" / Path(f).name)
    (ra / "thong_so" / "thong_so_va_ket_qua.json").write_text(json.dumps({"lap_luc": time.strftime("%Y-%m-%d %H:%M:%S"), "ma_he_so_trong_log": ma_log, "ma_he_so_trong_tool": ma_t, "khop_ma": khop, "firmware_bin_sha256": fw["bin"], "bo_qua": loi,
                                                                              "ket_qua": [{k: v for k, v in g.items() if k != "hinh"} for g in nhom], "cac_lan_chay": lan, "thong_so": ts}, ensure_ascii=False, indent=1), encoding="utf-8")
    _xlsx(ra / "KET_QUA.xlsx", nhom, lan, ts)
    bc = _bao_cao(nhom, lan, ts, hinh_lan, khop, ma_log, fw)
    if any(r["che_do"] == "LQG" for r in lan):
        noi("Đang dựng lại rung đầu bút để so LQG (1–2 phút)…")
        chu = _so_sanh_dau_but(paths)
        (ra / "so_sanh_dau_but.txt").write_text(chu + "\n", encoding="utf-8")
        bc = bc.replace("</body>", "<h2>LQG: so bằng rung đầu bút dựng lại từ encoder</h2><p>Quỹ đạo của LQG đã kèm phần LQR tính cho cả bài, nên không so bằng sai lệch encoder như các bảng trên. "
                        f"Bảng dưới dựng lại chuyển động của khâu từ encoder và mô hình tay máy: ước lượng, chưa phải đo trực tiếp ở đầu bút.</p><pre>{html.escape(chu)}</pre></body>")
    (ra / "BAO_CAO.html").write_text(bc, encoding="utf-8")
    for t in ("kiem_tra.py", "KIEM_TRA.cmd"):
        shutil.copyfile(MAU_HO_SO / t, ra / t)
    co = sorted(["BAO_CAO.html", "KET_QUA.xlsx", "kiem_tra.py", "KIEM_TRA.cmd"] + (["so_sanh_dau_but.txt"] if (ra / "so_sanh_dau_but.txt").is_file() else []) + [f"hinh/{t}" for g in nhom for t, _ in g["hinh"]] + [f"hinh/{t}" for t in hinh_lan.values()] + [f"so_lieu/goc/{p.name}" for p in paths]
                + [f"so_lieu/{p.stem}.csv" for p in paths if R[p.name].get("_q_mm") is not None] + [f"thong_so/{t}" for t in ("thong_so_va_ket_qua.json", "lqg_rung_khau_v461.h", "lqg_rung_khau_v461.c") if (ra / "thong_so" / t).is_file()])
    (ra / "SHA256.txt").write_bytes("".join(f"{_sha(ra / f)}  {f}\n" for f in co).encode("utf-8"))
    return ra


def main(argv: Optional[Sequence[str]] = None) -> int:
    a = list(sys.argv[1:] if argv is None else argv)
    in_ = lambda d: print(json.dumps(d), flush=True)
    try:
        ra = xuat([Path(x) for x in a[1:]], Path(a[0]), lambda s: in_({"buoc": s}))
    except Exception as exc:
        in_({"loi": str(exc) or type(exc).__name__}); return 1
    in_({"xong": str(ra), "mb": round(sum(f.stat().st_size for f in ra.rglob("*") if f.is_file()) / 1e6, 1)}); return 0


if __name__ == "__main__":
    raise SystemExit(main())
