"""Hệ số LQR/LQG của robot thật: một chỗ để chỉnh, tính lại K và u, xem trước kết quả, rồi dùng cho lịch chạy.

Vì sao có file này (log 28/12/2026): độ cứng khớp khai trong mo_hinh.py cao hơn robot thật nhiều lần (khớp 1: 18000 so với khoảng 800 N·m/rad,
khớp 2: 12000 so với khoảng 2900), nên phần bù u nhỏ hơn mức cần. Bộ số ở đây lấy từ log encoder của robot, và sửa được trong cửa sổ "Hệ số LQR/LQG".

Bài toán (LQR có nhìn trước, tính ở máy tính, không cần nạp lại STM32):
    lệnh c → driver D(s) → góc động cơ (+ lỗi động cơ e đã biết) → khớp mềm G(s) → góc khâu ql
    tìm u = c − y nhỏ nhất theo    Σ Q·|ql − y|² + R·|u''|²       (y: đường khâu phải đi, biết trước cả bài)
e gồm ma sát đảo chiều, độ võng của driver, và (nếu chọn log) lỗi động cơ đo ở lần chạy trước của đúng bài đó, lọc Kalman hai chiều.
Cả bài biết trước nên nghiệm tính bằng FFT, từng tần số một; giống nghiệm LQR + tiến trước với cửa sổ nhìn trước dài vô hạn.

Cùng bộ số đó còn tính lại cả bộ LQG chạy trong STM32 (thiet_ke_stm32): K (6×36) từ Q, R và ma trận Kalman K_f (36×12) từ W, V, đều bằng
phương trình Riccati, rồi K_τ. Muốn STM32 dùng thì xuất .h, build và nạp lại firmware. Trả .h về bộ cũ: python -m tich_hop.d_lqr_lqg.xuat_lqg_rung_khau

Chỉ cần numpy và scipy. Không mở COM, không gửi gì xuống robot."""
from __future__ import annotations

import copy
import json
import zlib
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy import fft as sfft
from scipy.interpolate import CubicSpline
from scipy.signal import butter, lfilter, sosfiltfilt

from . import mo_hinh as mh

TI_SO = np.array([18.0, 70.0, 100.0, 33.0, 21.0, 1.0])
XUNG_VONG = 4000.0
DQ = 2 * np.pi / XUNG_VONG / TI_SO                         # rad mỗi xung, sau hộp số
HOME_RAD = np.radians([0.0, 90.0, 0.0, 0.0, -90.0, 0.0])
CAU_HINH = Path(__file__).resolve().parents[2] / "configs" / "he_so_lqr_lqg.json"
TOC_DO_TRAN = 7.8                                          # vòng/s: trên 8 vòng/s bảng điều khiển cắt vận tốc nút (32 000 xung/s) và lịch bị giật
GIA_TOC_TRAN = np.array([6.0, 25.0, 30.0, 30.0, 29.0, 4.0])  # vòng/s²
TRE_CHUNG_MS = 3.0                                         # cả tay đi sau lịch 3 ms cho mọi khớp như nhau: không làm méo nét

# ---- bộ số mặc định: nhận dạng từ log robot 28/12/2026 (hai log 34 chữ và năm log chữ b, a, d) -------------------------------------------------
MAC_DINH: Dict[str, Any] = {
    "ten": "log 28/12/2026",
    "cach": "bang",                                        # nút LQR/LQG lấy u ở đâu: "bang" = tool tính sẵn, cộng vào lịch; "stm32" = STM32 tự tính bằng K, K_f mới (phải nạp .h); "cu" = như trước khi có cửa sổ này
    "chu": "cu",                                           # nút LQG của CHỮ GHÉP lấy u ở đâu: "cu" = bu_san.py (đã chạy trên robot 28/12), "moi" = bộ số này. Để "cu" vì mô phỏng 34 chữ × 4 robot (28/12): cách cũ giảm rung 76 % nếu khớp cứng như khai cũ, 47 % nếu mềm như bộ số này; bộ số này với α = 0,5: 53 % và 52 %
    "ma_stm32": "",                                        # mã thiết kế của file .h đã xuất, kèm dấu của bộ số lúc xuất, để biết STM32 đang nạp đúng bộ này chưa
    "do_cung": [800.0, 2900.0, 3050.0, 4000.0, 2500.0],    # N·m/rad; K1–K3 nhận dạng từ log, K4–K5 theo khai báo
    "tat_dan": [0.12, 0.026, 0.03, 0.05, 0.05],            # K1, K2 nhận dạng; còn lại giả định
    "tre_ms": [0.0, 2.0, 2.3, 1.6, 0.8],                   # đo: lệnh → encoder; K1 dùng hai số loc_k1 bên dưới
    "loc_k1": [80.0, 0.75],                                # đo: driver K1 lọc lệnh bậc hai, 80 rad/s, tắt dần 0,75 (chậm khoảng 19 ms)
    "vong_dong_co": [1.0, 0.65, 0.12, 0.0, 0.0],           # đo: xung/N·m, trục động cơ lùi khi có tải
    "ma_sat_xung": [1.7, 11.0, 1.0, 1.4, 1.5],             # đo: biên độ lỗi mỗi khi khớp đổi chiều, xung động cơ
    "ma_sat_doan": [6.0, 12.0, 2.0, 2.0, 2.0],             # đo: quãng đi để lỗi đó đổi dấu, xung
    "khoi_luong": 1.0,                                     # nhân cho mô hình khối lượng
    "bu": [0.5, 0.5, 0.5, 0.5, 0.5],                       # phần u thật sự dùng từng khớp: 0 tắt, 1 đủ. Để 0,5 vì mô phỏng cho thấy dù độ cứng thật vẫn như khai cũ thì nửa u cũng không làm rung hơn
    "Q": [1.0, 1.0, 1.0, 1.0, 1.0],                        # phạt lệch góc khâu
    "R": [0.3, 0.3, 0.3, 0.3, 0.3],                        # phạt u: lớn thì u êm hơn nhưng giảm rung ít hơn. Trong STM32 là phạt u, 1 = mức cũ (2; 1; 0,8; 1,5; 1); ở bảng tính sẵn là phạt gia tốc của u
    "u_max": [80.0, 120.0, 120.0, 60.0, 60.0],             # xung: phần bù rung của khớp nào quá mức này thì thu nhỏ lại cho vừa
    "W": [1.0, 0.3, 0.3, 0.3, 0.3],                        # Kalman trong STM32: mỗi ms động cơ đi khác mô hình chừng này xung (độ lệch chuẩn). Lớn thì K_f lớn: sửa theo encoder nhanh hơn, dễ mất ổn định hơn
    "V": [1.0, 1.0, 1.0, 1.0, 1.0],                        # Kalman trong STM32: bước đọc của encoder, xung (phương sai V²/12). Lớn thì K_f nhỏ
    "dung_khi_lech": 1500.0,                               # xung: đang chạy mà encoder lệch lệnh quá mức này thì tool gửi STOP (0: không). Bình thường lệch dưới 600
    "log_hoc": "",                                         # file log của lần chạy trước (đúng bài sắp chạy); có thì lấy lỗi động cơ đo thật thay cho mô hình ma sát
}
CACH = ("bang", "stm32", "cu")
CHU = ("cu", "moi")
BO_CU = ("hoc_log", "hoc_log_hz", "dung")                  # khóa của bản trước, gặp trong file cấu hình thì bỏ qua
GIOI_HAN = {"do_cung": (100.0, 60000.0), "tat_dan": (0.0, 1.0), "tre_ms": (0.0, 40.0), "vong_dong_co": (0.0, 10.0), "ma_sat_xung": (0.0, 40.0), "ma_sat_doan": (0.5, 400.0),
            "bu": (0.0, 1.5), "Q": (0.0, 1000.0), "R": (1e-4, 1e4), "u_max": (0.0, 300.0), "W": (0.0, 20.0), "V": (0.1, 50.0)}
R_GOC_HZ = 12.0                                            # R = 1 nghĩa là từ khoảng 12 Hz trở lên u bị phạt đáng kể


# ---- đọc, ghi, kiểm ------------------------------------------------------------------------------------------------------------------------------
def mac_dinh() -> Dict[str, Any]:
    return copy.deepcopy(MAC_DINH)


def kiem(hs: Dict[str, Any]) -> List[str]:
    """Danh sách lỗi của bộ số; rỗng là dùng được."""
    loi = [f"thiếu '{k}'" for k in MAC_DINH if k not in hs] + [f"không biết '{k}'" for k in hs if k not in MAC_DINH]
    for k, (a, b) in GIOI_HAN.items():
        try:
            x = np.asarray(hs.get(k), float)
        except (TypeError, ValueError):
            loi.append(f"'{k}' có giá trị không phải số"); continue
        if x.shape != (5,) or not np.isfinite(x).all():
            loi.append(f"'{k}' phải là 5 số (K1 đến K5)")
        elif (x < a).any() or (x > b).any():
            loi.append(f"'{k}' phải nằm trong {a:g} đến {b:g}")
    try:
        w, z = (float(v) for v in hs.get("loc_k1", ()))
        if not (20 <= w <= 2000 and 0.3 <= z <= 2):
            loi.append("'loc_k1' phải là [20–2000 rad/s, 0,3–2]")
    except (TypeError, ValueError):
        loi.append("'loc_k1' phải là hai số")
    if hs.get("cach") not in CACH or hs.get("chu") not in CHU or not isinstance(hs.get("log_hoc"), str) or not isinstance(hs.get("ma_stm32"), str):
        loi.append("'cach' phải là bang, stm32 hoặc cu; 'chu' phải là cu hoặc moi; 'log_hoc', 'ma_stm32' là chữ")
    for k, a, b in (("khoi_luong", 0.3, 3.0), ("dung_khi_lech", 0.0, 30000.0)):
        try:
            v = float(hs.get(k))
        except (TypeError, ValueError):
            v = np.nan
        if not a <= v <= b:
            loi.append(f"'{k}' phải nằm trong {a:g} đến {b:g}")
    return loi


def ten_day_du(hs: Dict[str, Any], stm32: bool = False) -> str:
    """Tên bộ số kèm phần u đang dùng, ghi vào log để biết lần chạy đó dùng gì."""
    if stm32:
        return f"{hs['ten']}, K, K_f trong STM32 {str(hs['ma_stm32']).partition('-')[0]}".strip()
    b = [f"{float(x):g}".replace(".", ",") for x in hs["bu"]]; return f"{hs['ten']}, u × " + (b[0] if len(set(b)) == 1 else "(" + "; ".join(b) + ")")


def doc(duong_dan: Optional[Path] = None) -> Dict[str, Any]:
    """Bộ số đang dùng: file cấu hình nếu có, không thì mặc định. File hỏng thì báo lỗi, không lặng lẽ dùng bộ khác."""
    f = Path(duong_dan or CAU_HINH)
    if not f.is_file():
        return mac_dinh()
    try:
        d = json.loads(f.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError) as exc:
        raise RuntimeError(f"không đọc được {f.name}: {exc}") from exc
    d = d if isinstance(d, dict) else {}; hs = {**mac_dinh(), **({"cach": "cu"} if d.get("dung") is False else {}), **{k: v for k, v in d.items() if k not in BO_CU}}
    loi = kiem(hs)
    if loi:
        raise RuntimeError(f"{f.name}: " + "; ".join(loi[:3]))
    return hs


def luu(hs: Dict[str, Any], duong_dan: Optional[Path] = None) -> Path:
    loi = kiem(hs)
    if loi:
        raise ValueError("; ".join(loi[:4]))
    f = Path(duong_dan or CAU_HINH); noi = json.dumps(hs, ensure_ascii=False, indent=1) + "\n"
    if not f.is_file() or f.read_text(encoding="utf-8") != noi:      # nội dung như cũ thì không ghi lại
        f.parent.mkdir(parents=True, exist_ok=True); f.write_text(noi, encoding="utf-8")
    return f


# ---- mô hình ---------------------------------------------------------------------------------------------------------------------------------------
def mg_nhieu(Q: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Ma trận quán tính M (n×6×6) và mô-men trọng lực G (n×6) ở nhiều tư thế, như mo_hinh.mg_v461."""
    n = len(Q); R, p = np.broadcast_to(np.eye(3), (n, 3, 3)).copy(), np.zeros((n, 3)); goc, truc, M, G = [], [], np.zeros((n, 6, 6)), np.zeros((n, 6)); g = np.array([0.0, 0.0, -9.80665])
    for i in range(6):
        goc.append(p); truc.append(R[:, :, 2]); c, s, ca, sa = np.cos(Q[:, i]), np.sin(Q[:, i]), mh.V461_ALPHA_COS[i], mh.V461_ALPHA_SIN[i]; A = np.zeros((n, 3, 3))
        A[:, 0, 0], A[:, 0, 1], A[:, 0, 2], A[:, 1, 0], A[:, 1, 1], A[:, 1, 2], A[:, 2, 1], A[:, 2, 2] = c, -s * ca, s * sa, s, c * ca, -c * sa, sa, ca
        p = p + np.einsum("nij,nj->ni", R, np.column_stack([mh.V461_A_M[i] * c, mh.V461_A_M[i] * s, np.full(n, mh.V461_D_M[i])])); R = R @ A
        tam = p + R @ mh._V461_COM_LOC[i]; I = R @ mh._V461_I_LOC[i] @ R.transpose(0, 2, 1); jv, jw = np.zeros((n, 3, 6)), np.zeros((n, 3, 6)); m = float(mh.V461_MASSES_KG[i])
        for j in range(i + 1):
            jv[:, :, j] = np.cross(truc[j], tam - goc[j]); jw[:, :, j] = truc[j]
        T = jv.transpose(0, 2, 1); M += m * T @ jv + jw.transpose(0, 2, 1) @ I @ jw; G -= m * T @ g
    return 0.5 * (M + M.transpose(0, 2, 1)), G


def quan_tinh(hs: Dict[str, Any], tu_the: np.ndarray) -> np.ndarray:
    return mg_nhieu(np.atleast_2d(np.asarray(tu_the, float)))[0][0, :5, :5] * float(hs["khoi_luong"])


def robot_cung() -> Dict[str, Any]:
    """Robot mô phỏng có độ cứng, tắt dần như khai trong mo_hinh.py (k_s khớp 1: 18000). Log 28/12 chưa đủ để loại trường hợp này, nên cửa sổ hiện cả hai."""
    from .lqg_rung_khau import Q_THIET_KE_DO

    k, c = mh.kk_v461[:5], mh.cc_v461[:5]; M = np.diag(mh.mg_v461(np.radians(np.asarray(Q_THIET_KE_DO, float)))[0])[:5]
    return {**mac_dinh(), "do_cung": k.tolist(), "tat_dan": (c / (2 * np.sqrt(k * M))).tolist()}


def tan_so_rieng(hs: Dict[str, Any], tu_the: np.ndarray) -> np.ndarray:
    """Tần số rung riêng (Hz) của tay máy khi động cơ đứng yên; so được với log."""
    w2 = np.linalg.eigvals(np.linalg.solve(quan_tinh(hs, tu_the), np.diag(np.asarray(hs["do_cung"], float))))
    return np.sort(np.sqrt(np.abs(w2.real)) / 2 / np.pi)


def dap_ung(hs: Dict[str, Any], f: np.ndarray, tu_the: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """D[f, 5]: lệnh → động cơ; Gm[f, 5, 5]: động cơ → khâu; Gt[f, 5, 5]: mô-men → khâu."""
    s = 2j * np.pi * f; w, z = (float(v) for v in hs["loc_k1"]); D = np.exp(-s[:, None] * np.asarray(hs["tre_ms"], float)[None] * 1e-3); D[:, 0] *= w * w / (s * s + 2 * z * w * s + w * w)
    M = quan_tinh(hs, tu_the); k = np.asarray(hs["do_cung"], float); c = 2 * np.asarray(hs["tat_dan"], float) * np.sqrt(k * np.diag(M))
    N = np.diag(k)[None] + np.diag(c)[None] * s[:, None, None]; Gt = np.linalg.inv(M[None] * (s ** 2)[:, None, None] + N)
    return D, Gt @ N, Gt


def he_so_tinh(hs: Dict[str, Any]) -> np.ndarray:
    """K_τ tĩnh của từng khớp: số xung phải thêm cho mỗi N·m tải."""
    return 1.0 / (np.asarray(hs["do_cung"], float) * DQ[:5]) + np.asarray(hs["vong_dong_co"], float)


def z_ma_sat(p: np.ndarray, doan: float) -> np.ndarray:
    """Trạng thái ma sát −1…1: đổi dấu dần sau mỗi lần khớp đảo chiều, theo quãng đi (mô hình Dahl, nghiệm kín trên từng đoạn một chiều)."""
    z = np.zeros(len(p)); d = np.sign(np.diff(p)); i = np.flatnonzero(d)
    if not len(i):
        return z
    cat = np.r_[0, i[1:][d[i[1:]] != d[i[:-1]]], len(p) - 1]; z0 = 0.0
    for a, b in zip(cat[:-1], cat[1:]):
        c = d[i[np.searchsorted(i, a)]]; z[a:b + 1] = c * (1 - np.maximum(0.0, np.sqrt(max(0.0, 1 - c * z0)) - c * (p[a:b + 1] - p[a]) / (2 * doan)) ** 2); z0 = z[b]
    return z


def _pho(y: np.ndarray, N: int) -> np.ndarray:
    """FFT của đường y (n×m) nối về đầu bằng nửa sóng cos để không có bước nhảy."""
    n = len(y); w = 0.5 + 0.5 * np.cos(np.pi * np.arange(1, N - n + 1) / (N - n + 1)); return sfft.rfft(np.concatenate([y, y[-1:] * w[:, None] + y[:1] * (1 - w[:, None])]), axis=0)


def mo_men(hs: Dict[str, Any], y: np.ndarray) -> np.ndarray:
    """M(q)·q'' (N·m, n×5) dọc đường khâu y (rad, 1 kHz); gia tốc lấy từ đường đã làm trơn dưới 40 Hz vì lịch gốc làm tròn theo xung."""
    a = np.gradient(np.gradient(sosfiltfilt(butter(4, 40, fs=1000, output="sos"), y, axis=0), axis=0), axis=0) * 1e6
    i = np.unique(np.r_[np.arange(0, len(y), 20), len(y) - 1]); M = mg_nhieu(y[i])[0][:, :5, :5].reshape(len(i), 25) * float(hs["khoi_luong"]); t = np.arange(len(y))
    k = np.clip(np.searchsorted(i, t, "right") - 1, 0, len(i) - 2); g = ((t - i[k]) / (i[k + 1] - i[k]))[:, None]
    return np.einsum("nij,nj->ni", (M[k] * (1 - g) + M[k + 1] * g).reshape(-1, 5, 5), a[:, :5])


# ---- lỗi động cơ lấy từ log: Kalman hai chiều (tiến rồi lùi) ------------------------------------------------------------------------------------
W_LOG = np.array([5.0, 23.0, 3.0, 6.0, 1.6])                    # xung²/s: lỗi động cơ của từng khớp đổi nhanh chậm ra sao, đo từ hai lần chạy cùng chữ b (28/12, 13:01 và 13:12)
V_LOG = np.array([0.006, 0.0005, 0.0004, 0.0005, 0.002])        # xung²/Hz: phần không lặp lại giữa hai lần chạy đó


def k_f_log() -> np.ndarray:
    """Hệ số Kalman ổn định của từng khớp khi trạng thái là lỗi động cơ trôi ngẫu nhiên (W_LOG) và số đo lẫn phần không lặp lại (V_LOG)."""
    w, v = W_LOG * 1e-3, V_LOG / 2 * 1e3; p = (w + np.sqrt(w * w + 4 * w * v)) / 2; return p / (p + v)


def loc_hai_chieu(x: np.ndarray, k: np.ndarray) -> np.ndarray:
    y = np.empty_like(x)
    for j in range(x.shape[1]):
        b, a = [k[j]], [1.0, k[j] - 1.0]; t = lfilter(b, a, x[:, j], zi=[(1 - k[j]) * x[0, j]])[0]; y[:, j] = lfilter(b, a, t[::-1], zi=[(1 - k[j]) * t[-1]])[0][::-1]
    return y


# ---- tính u ---------------------------------------------------------------------------------------------------------------------------------------
def tinh_u(hs: Dict[str, Any], y: np.ndarray, but: np.ndarray, hoc: Optional[np.ndarray] = None) -> np.ndarray:
    """u (rad, n×5) để cộng vào đường khâu y (rad, n×6, 1 kHz) thành lệnh gửi động cơ.

    but: bút chạm giấy từng mẫu (chọn tư thế làm mô hình). hoc: lỗi động cơ đo ở lần chạy trước của đúng bài này (rad, n×5), đã canh giờ với y."""
    y = np.asarray(y, float); n = len(y); but = np.asarray(but, bool); tu_the = y[but].mean(0) if but.any() else y.mean(0)
    N = sfft.next_fast_len(n + 6000, real=True); f = np.fft.rfftfreq(N, 1e-3); kf = f <= 60.0; f = f[kf]; s = 2j * np.pi * f
    D, Gm, Gt = dap_ung(hs, f, tu_the); P = Gm * D[:, None, :]; PH = P.conj().transpose(0, 2, 1); Q = np.asarray(hs["Q"], float)
    Rf = np.asarray(hs["R"], float)[None] * ((f / R_GOC_HZ) ** 4)[:, None] * 0.02 + 1e-9
    A = PH @ (Q[None, :, None] * P); A[:, np.arange(5), np.arange(5)] += Rf
    tau = mo_men(hs, y); M0 = quan_tinh(hs, tu_the); a = np.gradient(np.gradient(sosfiltfilt(butter(4, 40, fs=1000, output="sos"), y[:, :5], axis=0), axis=0), axis=0) * 1e6
    lech_tai = tau - a @ M0.T                               # phần quán tính khác với tư thế viết, tính như tải đã biết
    vong = -np.asarray(hs["vong_dong_co"], float) * tau * DQ[:5]
    ms_b, ms_d = np.asarray(hs["ma_sat_xung"], float), np.asarray(hs["ma_sat_doan"], float)
    dich = y[:, :5] + tau / np.asarray(hs["do_cung"], float)      # góc động cơ phải đạt, dùng để biết chỗ đảo chiều
    e = vong - np.stack([ms_b[j] * DQ[j] * z_ma_sat((dich[:, j] - dich[0, j]) / DQ[j], ms_d[j]) if ms_b[j] > 0 else np.zeros(n) for j in range(5)], 1)
    e = e - e[0]
    if hoc is not None:
        hoc = np.asarray(hoc, float); e = e + loc_hai_chieu(hoc - hoc[0] - e, k_f_log()); e = e - e[0]      # mô hình ma sát là dự đoán, log sửa lại nó
    Y, E, L = (_pho(x, N)[kf] for x in (y[:, :5] - y[0, :5], e, lech_tai))
    tre = np.exp(-s * TRE_CHUNG_MS * 1e-3)[:, None]
    lech = tre * Y - (P @ Y[:, :, None])[:, :, 0] - (Gm @ E[:, :, None])[:, :, 0] + (Gt @ L[:, :, None])[:, :, 0]
    U = np.zeros((N // 2 + 1, 5), complex); U[kf] = np.linalg.solve(A, PH @ (Q[None, :, None] * lech[:, :, None]))[:, :, 0]
    u = sfft.irfft(U, N, axis=0)[:n]; som = phat_som(hs, y) - y[:, :5]; u = som + (u - som) * np.asarray(hs["bu"], float)      # hệ số "bu" chỉ nhân phần bù rung, phần phát sớm giữ nguyên
    w = np.minimum(1.0, np.minimum(np.arange(n), np.arange(n)[::-1]) / 150.0); return u * (0.5 - 0.5 * np.cos(np.pi * w))[:, None]      # 0,15 s đầu và cuối đưa u về 0


# ---- từ u thành bảng nút PVT --------------------------------------------------------------------------------------------------------------------
def _gia_toc_doan(D, v0, v1, h):
    """Gia tốc lớn nhất (xung/s²) của đoạn bậc ba đi D xung trong h giây, vận tốc hai đầu v0, v1 (xung/s)."""
    return np.maximum(np.abs(6 * D / h ** 2 - (4 * v0 + 2 * v1) / h), np.abs(-6 * D / h ** 2 + (2 * v0 + 4 * v1) / h))


def _ha_gia_toc(n, r, y, vr, tran, h, le=8, dv=10):
    """Một khớp: làm tròn xung có thể đẩy gia tốc của đoạn PVT quá trần. Chọn lại số xung nguyên và vận tốc của vài nút quanh chỗ vượt (quy hoạch động),
    sao cho mọi đoạn dưới trần và lệch đường chưa tròn ít nhất (không quá 2 xung). n: xung, r: vận tốc nút (bội 6,25 xung/s). Sửa tại chỗ, trả số đoạn còn vượt."""
    m = len(n); g = lambda: _gia_toc_doan(np.diff(n), r[:-1] / .16, r[1:] / .16, h); vuot = np.flatnonzero(g() > tran)
    if not len(vuot):
        return 0
    a, b = np.maximum(vuot - le, 0), np.minimum(vuot + 1 + le, m - 1); i = np.r_[True, a[1:] > b[:-1]]
    for a, b in zip(a[i], b[np.r_[i[1:], True]]):
        for he, no, d_ in ((1.0, 1, dv), (1.0195, 1, dv), (1.0195, 2, 2 * dv)):
            O, U = (z.ravel().astype(float) for z in np.meshgrid(np.arange(-no, no + 1), np.arange(-d_, d_ + 1), indexing="ij")); k = np.arange(a, b + 1)
            N = np.floor(y[k] + .5)[:, None] + O; R = np.rint(vr[k])[:, None] + U; phi = .3 * (N - y[k][:, None]) ** 2 + (.02 * (R - vr[k][:, None])) ** 2; phi[np.abs(N - y[k][:, None]) > 1.99] = np.inf
            for e in (0, -1):
                N[e], R[e], phi[e] = n[k[e]], r[k[e]], np.inf; phi[e, 0] = 0.0
            C = phi[0]; L = np.zeros((len(k), len(O)), int)
            for j in range(1, len(k)):
                q = _gia_toc_doan(N[j][None] - N[j - 1][:, None], R[j - 1][:, None] / .16, R[j][None] / .16, h) / tran
                T = C[:, None] + np.where(q <= he, 100 * np.maximum(q - .85, 0) ** 2, np.inf); L[j] = T.argmin(0); C = T[L[j], np.arange(len(O))] + phi[j]
            if np.isfinite(C[0]):
                break
        if not np.isfinite(C[0]):
            continue
        c = 0
        for j in range(len(k) - 1, 0, -1):
            n[k[j]], r[k[j]] = N[j, c], R[j, c]; c = L[j, c]
    return int((g() > tran * 1.0195).sum())


def _nhip(x: np.ndarray, buoc: int) -> np.ndarray:
    """Các mốc 1 kHz làm nút: đều `buoc` ms, nút cuối đúng cuối bài."""
    i = np.arange(0, len(x), buoc); return np.r_[i, len(x) - 1] if i[-1] != len(x) - 1 else i


def _duong_1k(t: np.ndarray, q: np.ndarray) -> np.ndarray:
    n = int(round((t[-1] - t[0]) * 1000)) + 1; return CubicSpline(t - t[0], q, bc_type="clamped")(np.arange(n) * 1e-3)


def phat_som(hs: Dict[str, Any], y: np.ndarray) -> np.ndarray:
    """Đường y phát sớm vừa đủ để bù độ chậm riêng của từng động cơ (K1 khoảng 19 ms), chưa có phần bù rung. rad, n×5."""
    w, z = (float(v) for v in hs["loc_k1"]); som = np.asarray(hs["tre_ms"], float) - TRE_CHUNG_MS; som[0] += 2000.0 * z / w; t = np.arange(len(y), dtype=float)
    return np.stack([np.interp(t + som[j], t, y[:, j]) for j in range(5)], 1)


def _u_vua(hs: Dict[str, Any], u: np.ndarray, but: np.ndarray, y: np.ndarray, lenh_goc: Optional[np.ndarray] = None, lech_max_mm: float = 1e9) -> Tuple[np.ndarray, List[str]]:
    """Khớp nào phần bù rung vượt u_max thì thu nhỏ cả phần bù của khớp đó cho vừa (không cắt ngọn, cắt ngọn sinh giật). Phần phát sớm không tính vào u_max."""
    ghi = []; nen = phat_som(hs, y); du = y[:, :5] + u - nen; lon = np.abs(du / DQ[:5]).max(0); um = np.asarray(hs["u_max"], float)
    for j in np.flatnonzero(lon > um):
        ghi.append(f"K{j + 1}: max|u| = {lon[j]:.0f} > u_max = {um[j]:.0f} → u × {um[j] / lon[j]:.2f}".replace(".", ",")); du[:, j] *= um[j] / lon[j]
    u = nen + du - y[:, :5]
    if lenh_goc is not None and np.any(but):
        c = y.copy(); c[:, :5] += u; X = mh.tcp_batch_v461(c[but][::5]) - mh.tcp_batch_v461(lenh_goc[but][::5]); lech = 1000 * np.abs(X).max()
        if lech > lech_max_mm:                               # cổng của tool: đường đã bù lệch đường gốc quá 1 mm thì coi là hỏng; thu nhỏ u thay vì nới cổng
            he = 0.985 * lech_max_mm / lech; u = u * he + (lenh_goc[:, :5] - y[:, :5]) * (1 - he); ghi.append(f"|Δy| > 1 mm → u × {he:.2f}".replace(".", ","))
    return u, ghi


GHI_CHU: List[str] = []                                    # ghi chú của lần tính gần nhất


def dang_dung() -> bool:
    """Nút LQG của chữ ghép trong tool có dùng bộ hệ số này không. Nút đó luôn chạy lịch bù sẵn (STM32 ở chế độ 4), kể cả khi Excel chọn u ← STM32."""
    return doc()["chu"] == "moi"


def tinh_cho_bu_san(t: np.ndarray, q: np.ndarray, qm: np.ndarray, but: np.ndarray, hs: Optional[Dict[str, Any]] = None) -> Dict[str, np.ndarray]:
    """Lịch êm của tool (nút 20 ms, độ): trả phần bù b và bảng nút, đúng dạng kết quả của bu_san.tinh. Lỗi thì báo lỗi."""
    hs = doc() if hs is None else hs; loi = kiem(hs)
    if loi:
        raise ValueError("; ".join(loi[:3]))
    t, q, qm, but = (np.asarray(x, float) for x in (t, q, qm, but)); GHI_CHU.clear()
    if len(t) < 60 or np.abs(np.diff(t) - 0.02).max() > 1e-6:
        raise ValueError("chỉ dùng được với lịch êm của tool, nút đều 20 ms và dài hơn 1,2 giây")
    y, goc = _duong_1k(t, np.radians(qm)), _duong_1k(t, np.radians(q)); b_ = np.interp(np.arange(len(y)) * 1e-3, t - t[0], but) > 0.999; hoc = None
    if hs.get("log_hoc"):
        hoc, ly = loi_hoc(Path(hs["log_hoc"]), q, hs)
        if hoc is None:
            GHI_CHU.append("không dùng e_log: " + ly)
    u, ghi = _u_vua(hs, tinh_u(hs, y, b_, hoc), b_, y, goc, 0.99); GHI_CHU.extend(ghi)
    i = np.arange(len(t)) * 20; c = q.copy(); c[1:-1, :5] = np.degrees(y[i[1:-1], :5] + u[i[1:-1]]); x = np.radians(c) / DQ
    n = np.floor(x + .5); vr = CubicSpline(t - t[0], x, bc_type="clamped")(t - t[0], 1) * .16; r = np.rint(vr); r[[0, -1]] = 0
    for j in range(6):
        _ha_gia_toc(n[:, j], r[:, j], x[:, j], vr[:, j], .98 * GIA_TOC_TRAN[j] * XUNG_VONG, 0.02)
    b = c - q; b[:, 5] = 0; b[[0, -1]] = 0; n, r = n.astype(np.int64), r.astype(np.int64)
    return {"b": b, "bo": np.array(ten_day_du(hs) + (" + học log" if hoc is not None else "") + ("" if not GHI_CHU else " (" + "; ".join(GHI_CHU) + ")")), "dt_slots": np.full(len(t) - 1, 8000, np.int64), "dp": np.diff(n, axis=0), "v0_raw": r[:-1], "v1_raw": r[1:]}


# ---- lịch của bảng điều khiển (quỹ đạo Excel) --------------------------------------------------------------------------------------------------
def duong_tu_bang(dt_slots: np.ndarray, dp: np.ndarray, v0: np.ndarray, v1: np.ndarray) -> np.ndarray:
    """Đường (xung kể từ lúc bắt đầu, từng 1 ms) mà STM32 phát từ bảng PVT; v0, v1 là xung/s."""
    h = np.asarray(dt_slots, float) / 400000.0; dp, v0, v1 = (np.asarray(x, float) for x in (dp, v0, v1)); T = np.r_[0, np.cumsum(h)]; t = np.arange(int(np.floor(T[-1] * 1000 + 1e-6)) + 1) * 1e-3
    k = np.clip(np.searchsorted(T, t, "right") - 1, 0, len(h) - 1); g = ((t - T[k]) / h[k])[:, None]; H = h[k][:, None]
    return np.concatenate([np.zeros((1, dp.shape[1])), np.cumsum(dp, 0)])[k] + dp[k] * (3 * g ** 2 - 2 * g ** 3) + H * (v0[k] * (g ** 3 - 2 * g ** 2 + g) + v1[k] * (g ** 3 - g ** 2))


def dinh_bang(dt_slots: np.ndarray, dp: np.ndarray, v0: np.ndarray, v1: np.ndarray) -> Tuple[np.ndarray, np.ndarray, int]:
    """Tốc độ (vòng/s) và gia tốc (vòng/s²) lớn nhất từng khớp của bảng PVT, và số đoạn bị bảng cắt vận tốc ở 32 000 xung/s."""
    h = np.asarray(dt_slots, float)[:, None] / 400000.0; dp, v0, v1 = (np.asarray(x, float) for x in (dp, v0, v1)); a = _gia_toc_doan(dp, v0, v1, h).max(0) / XUNG_VONG
    v = np.maximum(np.abs(np.concatenate([v0, v1])).max(0), np.abs(1.5 * dp / h - (v0 + v1) / 4).max(0)) / XUNG_VONG; return v, a, int((np.maximum(np.abs(v0), np.abs(v1)) >= 31999).any(1).sum())


def but_cham(y: np.ndarray, d6_mm: Optional[float] = None) -> np.ndarray:
    """Bút chạm giấy: đầu bút ở dưới mặt giấy (z ≤ 0). Không có đoạn nào thì coi như cả bài. d6_mm: bút của lần chạy đang đọc; trống là bút đang đặt."""
    z = np.concatenate([mh.tcp_batch_v461(y[i:i + 20000:4], d6_mm)[:, 2] for i in range(0, len(y), 20000)]); b = np.repeat(z, 4)[:len(y)] <= 0; return b if b.mean() > 0.02 else np.ones(len(y), bool)


def bu_bang(hs: Dict[str, Any], q0_do: Sequence[float], dt_slots, dp, v0, v1) -> Dict[str, Any]:
    """Cộng u vào lịch của bảng điều khiển. q0_do: góc khớp lúc bắt đầu (độ). Trả bảng nút mới nhịp 20 ms (dt_slots, dp, v0, v1 tính bằng xung/s), cùng thời gian và điểm cuối."""
    loi = kiem(hs)
    if loi:
        raise ValueError("; ".join(loi[:3]))
    dt_slots = np.asarray(dt_slots, np.int64); v, a, cat = dinh_bang(dt_slots, dp, v0, v1)
    if cat or v.max() > TOC_DO_TRAN + 0.05:
        raise ValueError(f"lịch chạy quá nhanh (khớp {v.argmax() + 1}: {v.max():.1f} vòng/s, trần {TOC_DO_TRAN:g}); hạ tốc độ rồi bấm TÍNH lại")
    x = duong_tu_bang(dt_slots, dp, v0, v1); y = np.radians(np.asarray(q0_do, float))[None] + x * DQ; but = but_cham(y); u, ghi = _u_vua(hs, tinh_u(hs, y, but), but, y)
    c = x.copy(); c[:, :5] += u / DQ[:5]; i = _nhip(c, 20); T = int(dt_slots.sum()); s = np.r_[i[:-1] * 400, T]                    # mốc nút tính bằng slot 2,5 µs
    if s[-1] - s[-2] < 800 and len(s) > 2:                                                                                     # đoạn cuối ngắn hơn 2 ms thì gộp vào đoạn trước
        i, s = np.delete(i, -2), np.delete(s, -2)
    ts = s / 400000.0; X = c[i]; X[-1] = np.asarray(dp, np.int64).sum(0); N = np.floor(X + .5); V = CubicSpline(ts, X, bc_type="clamped")(ts, 1); d2, d0, d1 = np.diff(N, axis=0).astype(np.int64), np.rint(V[:-1]).astype(np.int64), np.rint(V[1:]).astype(np.int64)
    dt2 = np.diff(s).astype(np.int64); v2, a2, cat2 = dinh_bang(dt2, d2, d0, d1)
    if cat2 or v2.max() > TOC_DO_TRAN + 0.15:
        raise ValueError(f"cộng u xong khớp {v2.argmax() + 1} lên {v2.max():.2f} vòng/s, quá trần {TOC_DO_TRAN:g}; hạ tốc độ rồi bấm TÍNH lại")
    tran = np.maximum(1.2 * a, 1.5 * GIA_TOC_TRAN)
    if (a2 > tran).any():
        j = int((a2 / tran).argmax()); raise ValueError(f"cộng u xong gia tốc khớp {j + 1} lên {a2[j]:.0f} vòng/s², lịch gốc {a[j]:.0f}; tăng R hoặc giảm phần bù của khớp này")
    return {"dt_slots": dt2, "dp": d2, "v0": d0, "v1": d1, "u_xung": (y[:, :5] + u - phat_som(hs, y)) / DQ[:5], "c": c[:, :5], "y": y, "but": but, "v_rps": v2, "a_rps2": a2, "a_goc": a, "ghi_chu": ghi}


# ---- xem trước kết quả ---------------------------------------------------------------------------------------------------------------------------
_DAI = {"2–40 Hz": butter(4, [2.0, 40.0], "bandpass", fs=1000, output="sos"), "5–40 Hz": butter(4, [5.0, 40.0], "bandpass", fs=1000, output="sos")}


def rung_dau_but(hs_robot: Dict[str, Any], dong_co: np.ndarray, y: np.ndarray, but: np.ndarray, d6_mm: Optional[float] = None) -> Dict[str, Any]:
    """Rung đầu bút (mm) khi động cơ đi đúng `dong_co` (rad, n×5): khâu mềm theo hs_robot, so với đường phải đi y (rad, n×6). Trả rung từng dải và đường lệch (mm, mỗi 1 ms)."""
    n = len(y); N = sfft.next_fast_len(n + 6000, real=True); f = np.fft.rfftfreq(N, 1e-3); kf = f <= 150.0; tu_the = y[but].mean(0) if np.any(but) else y.mean(0); _, Gm, Gt = dap_ung(hs_robot, f[kf], tu_the)
    a = np.gradient(np.gradient(sosfiltfilt(butter(4, 40, fs=1000, output="sos"), y[:, :5], axis=0), axis=0), axis=0) * 1e6; L = mo_men(hs_robot, y) - a @ quan_tinh(hs_robot, tu_the).T
    Q = np.zeros((N // 2 + 1, 5), complex); Q[kf] = (Gm @ _pho(dong_co - y[0, :5], N)[kf][:, :, None])[:, :, 0] - (Gt @ _pho(L, N)[kf][:, :, None])[:, :, 0]
    ql = np.column_stack([sfft.irfft(Q, N, axis=0)[:n] + y[0, :5], y[:, 5]]); i = np.arange(0, n, 2); t = np.arange(n); y_t = np.column_stack([np.interp(t - TRE_CHUNG_MS, t, y[:, j]) for j in range(5)] + [y[:, 5]])
    fk = lambda q: np.concatenate([mh.tcp_batch_v461(q[k:k + 20000], d6_mm) for k in range(0, len(q), 20000)]); e = 1000 * (fk(ql[i]) - fk(y_t[i])); e = np.stack([np.interp(t, i, e[:, k]) for k in range(3)], 1)
    return {"lech_mm": e, **{ten: float(np.sqrt((sosfiltfilt(s, e, axis=0)[but] ** 2).sum(1).mean())) for ten, s in _DAI.items()}}


def dong_co_tu_lenh(hs_robot: Dict[str, Any], lenh: np.ndarray, y: np.ndarray, loi: Optional[np.ndarray] = None) -> np.ndarray:
    """Góc động cơ (rad, n×5) khi gửi `lenh`: driver chậm, võng vì tải, ma sát lúc đảo chiều. Có `loi` (đo từ log) thì dùng nó thay cho võng và ma sát theo mô hình."""
    n = len(lenh); N = sfft.next_fast_len(n + 6000, real=True); f = np.fft.rfftfreq(N, 1e-3); kf = f <= 150.0; D = dap_ung(hs_robot, f[kf], y.mean(0))[0]; U = np.zeros((N // 2 + 1, 5), complex)
    U[kf] = D * _pho(lenh - lenh[0], N)[kf]; m = sfft.irfft(U, N, axis=0)[:n] + lenh[0]
    if loi is not None:
        return m + loi
    tau = mo_men(hs_robot, y); b, d = np.asarray(hs_robot["ma_sat_xung"], float), np.asarray(hs_robot["ma_sat_doan"], float)
    e = -np.asarray(hs_robot["vong_dong_co"], float) * tau * DQ[:5] - np.stack([b[j] * DQ[j] * z_ma_sat((m[:, j] - m[0, j]) / DQ[j], d[j]) for j in range(5)], 1); return m + e


def xem_truoc(hs: Dict[str, Any], y: np.ndarray, but: np.ndarray, lenh_goc: Optional[np.ndarray] = None, hs_robot: Optional[Dict[str, Any]] = None, hoc: Optional[np.ndarray] = None) -> Dict[str, Any]:
    """So rung đầu bút khi không bù và khi có u, trên robot mô phỏng theo bộ số lấy từ log (hs_robot, mặc định MAC_DINH). Đây là SỐ MÔ PHỎNG."""
    rb = mac_dinh() if hs_robot is None else hs_robot; g = y[:, :5] if lenh_goc is None else lenh_goc[:, :5]; u, ghi = _u_vua(hs, tinh_u(hs, y, but, hoc), but, y)
    r0 = rung_dau_but(rb, dong_co_tu_lenh(rb, g, y, hoc), y, but); r1 = rung_dau_but(rb, dong_co_tu_lenh(rb, y[:, :5] + u, y, hoc), y, but)
    if hoc is not None:
        ghi = list(ghi) + ["giả định e lặp lại như e_log"]
    return {"u": u, "u_xung": (y[:, :5] + u - phat_som(hs, y)) / DQ[:5], "khong": r0, "co": r1, "ghi_chu": ghi}


# ---- log robot thật (lịch của tool: meta có "duong_goc") -------------------------------------------------------------------------------------
TROI_MS = -0.728e-3                                        # đồng hồ lịch chạy nhanh hơn nhịp 1 kHz của STM32 0,728 ms mỗi giây (đo trên log 24/12 và 28/12)


def d6_cua_log(meta: Optional[Dict[str, Any]]) -> float:
    """Chiều dài đầu bút (mm) của lần chạy. Trước 29/12 log không ghi, và lịch của tool khi đó chỉ có loại 258 mm."""
    return float((meta or {}).get("d6_mm", 258.0))


def doc_log(duong_dan: Path) -> Dict[str, Any]:
    """Đọc log *.jsonl của Tab 5, canh giờ với lịch đã chạy. Trả goc, bu (xung, 1 kHz), dc (góc động cơ đo, xung), nut_do (độ), sai (xung, độ canh lệch), giay."""
    meta, st, tk, e, tm = None, [], [], [], []
    with open(duong_dan, encoding="utf-8") as fh:
        for dong in fh:
            try:
                r = json.loads(dong)
            except ValueError:
                continue
            k = r.get("loai")
            if k == "meta":
                meta = r
            elif k == "status":
                st.append((r["t"], r["uptime_ms"], r["encoder"], r["commanded"]))
            elif k == "tlm":
                if tk and r["tick"] < tk[-1]:
                    tk, e, tm = [], [], []                  # STM32 đếm lại từ đầu: chỉ giữ đoạn cuối
                for i, x in enumerate(r["e"]):
                    tk.append(r["tick"] + i); e.append(x); tm.append(r["t"])
    g = (meta or {}).get("duong_goc") or (meta or {}).get("lich_excel")
    if not g:
        raise ValueError("log này không có đường gốc (chạy từ Excel, hoặc ghi bằng bản tool cũ)")
    if len(tk) < 1500 or len(st) < 50:
        raise ValueError("log quá ngắn")
    nut = np.asarray(g["goc_do_x1e5"], float) / 1e5; bu = np.asarray(g.get("phan_bu_do_x1e5") or np.zeros_like(nut), float) / 1e5; tn = np.arange(len(nut)) * float(np.atleast_1d(g.get("nut_ms", 20.0))[0]) * 1e-3
    x = _duong_1k(tn, (np.radians(nut) - HOME_RAD) / DQ); xb = _duong_1k(tn, np.radians(bu) / DQ); p = x + xb; n = len(p); tk, e, tm = np.asarray(tk, float), np.asarray(e, float), np.asarray(tm, float)
    t_, up, enc, cmd = np.array([s[0] for s in st], float), np.array([s[1] for s in st], float), np.array([s[2] for s in st], float), np.array([s[3] for s in st], float); nha = np.round(HOME_RAD / DQ); cm = cmd - nha
    L = enc - cmd + nha; est = int(np.median(up - tk[0] - (t_ - tm[0]) * 1000.0)); kq = []                                   # uptime_ms ↔ tick, dò theo sai lệch encoder có trong cả hai loại khung
    for d in range(est - 150, est + 151):
        i = (up - d - tk[0]).astype(int); ok = (i >= 0) & (i < len(e)); s = e[np.clip(i, 0, len(e) - 1)][:, :4] - L[:, :4]
        if ok.sum() > 40:
            s = s[ok]; kq.append((np.abs(s - np.median(s, 0)).sum(1).mean(), d))
    if not kq:
        raise ValueError("không canh được giờ giữa hai loại khung trong log")
    ts = up - min(kq)[1]; chay = np.flatnonzero(np.abs(np.diff(cm[:, :3], axis=0)).sum(1) > 3)
    if len(chay) < 20:
        raise ValueError("robot không chạy trong log này")
    t0 = ts[chay[0]]; tt = np.arange(n, dtype=float); lay = (ts >= t0 - 100) & (ts <= ts[chay[-1]] + 100); ts, cm = ts[lay], cm[lay]

    def sai(o):
        z = ts - o - TROI_MS * (ts - t0); ok = (z >= 0) & (z <= n - 1); return np.inf if ok.mean() < 0.5 else np.median(np.abs(np.stack([np.interp(z[ok], tt, p[:, j]) for j in range(3)], 1) - cm[ok][:, :3]).sum(1))
    o = min((sai(o), o) for o in np.arange(t0 - 3000.0, t0 + 1500.0, 4.0))[1]; s, o = min((sai(v), v) for v in np.arange(o - 6, o + 6.1, 0.25))
    if not s < 12:
        raise ValueError(f"không canh được log với lịch đã chạy (lệch {s:.0f} xung)")
    z = tk - o - TROI_MS * (tk - t0); E = np.stack([np.interp(tt, z, e[:, j]) for j in range(6)], 1)
    return {"meta": meta, "goc": x, "bu": xb, "dc": p + E, "nut_do": nut, "sai": float(s), "co": (tt >= z[0]) & (tt <= z[-1]), "giay": n / 1000.0, "som_ms": g.get("phat_som_ms", [15.0, 0, 0, 0, 0, 16.0])}


def loi_dong_co(hs: Dict[str, Any], lg: Dict[str, Any]) -> np.ndarray:
    """Lỗi động cơ đo được (rad, n×5, 1 kHz): góc động cơ đo trừ góc phải đạt khi driver chỉ chậm chứ không trượt, không võng."""
    c = (lg["goc"] + lg["bu"])[:, :5] * DQ[:5]; n = len(c); N = sfft.next_fast_len(n + 6000, real=True); f = np.fft.rfftfreq(N, 1e-3); D = dap_ung(hs, f, HOME_RAD)[0]; m = sfft.irfft(D * _pho(c - c[0], N), N, axis=0)[:n] + c[0]
    e = lg["dc"][:, :5] * DQ[:5] - m; e[~lg["co"]] = 0.0; return sosfiltfilt(butter(4, 60, fs=1000, output="sos"), e, axis=0)


def loi_hoc(duong_dan: Path, q_do: np.ndarray, hs: Optional[Dict[str, Any]] = None) -> Tuple[Optional[np.ndarray], str]:
    """Lỗi động cơ của lần chạy trước, chỉ khi log đó chạy đúng bài đang lập lịch. Trả (lỗi, "") hoặc (None, lý do)."""
    try:
        lg = doc_log(Path(duong_dan))
    except (OSError, ValueError, KeyError) as exc:
        return None, str(exc)
    a = lg["nut_do"]
    if a.shape != np.shape(q_do) or np.abs(a - np.asarray(q_do, float)).max() > 3e-4:
        return None, "log là của bài khác"
    if lg["co"].mean() < 0.9:
        return None, "log không đủ cả bài"
    e = loi_dong_co(hs or doc(), lg); lon = np.abs(e / DQ[:5]).max(0)
    if (lon > 60).any():
        return None, f"lỗi động cơ trong log quá lớn (khớp {int(lon.argmax()) + 1}: {lon.max():.0f} xung), có thể đã trượt bước"
    return e, ""


def duong_phai_di(lg: Dict[str, Any]) -> Tuple[np.ndarray, np.ndarray]:
    """(y, lệnh gốc) của một log, rad, n×6, 1 kHz. Lịch êm của tool phát sớm K1 15 ms và K6 16 ms nên phải lùi lại mới ra đường nét chữ."""
    c = HOME_RAD + lg["goc"] * DQ; t = np.arange(len(c), dtype=float); return np.stack([np.interp(t - float(lg["som_ms"][j]), t, c[:, j]) for j in range(6)], 1), c


def dong_co_do(hs_robot: Dict[str, Any], lg: Dict[str, Any]) -> np.ndarray:
    """Góc động cơ đo thật (rad, n×5), bỏ nhiễu do encoder đếm nguyên xung (trên 60 Hz)."""
    c = (lg["goc"] + lg["bu"])[:, :5] * DQ[:5]; n = len(c); N = sfft.next_fast_len(n + 6000, real=True); D = dap_ung(hs_robot, np.fft.rfftfreq(N, 1e-3), HOME_RAD)[0]
    return HOME_RAD[:5] + sfft.irfft(D * _pho(c - c[0], N), N, axis=0)[:n] + c[0] + loi_dong_co(hs_robot, lg)


# ---- K, K_f, K_τ cho STM32 (chế độ 1 LQR và 3 LQG; muốn dùng phải build và nạp lại firmware) ---------------------------------------------------
HE_SO_TAU_STM32 = 0.5                                      # STM32 không biết trước quỹ đạo và lấy gia tốc tức thời của lịch, bù đủ 100 % thì giật; mô phỏng tốt nhất quanh 0,4–0,6
W_MO_MEN = 1e-4                                            # (N·m)²: phần nhiễu mô-men. Bản cũ để 0,01 và không có phần động cơ, nên mọi sai lệch encoder bị hiểu là tải lạ
KY_TU = ("θ", "q", "θ'", "q'", "u⁻", "θ⁻")                  # 6 nhóm × 6 khớp = 36 trạng thái: góc động cơ, góc khâu, hai tốc độ, u và góc động cơ của 1 ms trước


class _muon_mo_hinh:
    """Tạm đổi độ cứng, tắt dần, khối lượng trong mo_hinh.py sang bộ số này, xong trả lại như cũ."""

    def __init__(self, hs: Dict[str, Any]) -> None:
        self.hs = hs

    def __enter__(self) -> None:
        from .lqg_rung_khau import Q_THIET_KE_DO

        M = np.diag(mh.mg_v461(np.radians(np.asarray(Q_THIET_KE_DO, float)))[0])[:5] * float(self.hs["khoi_luong"]); k = np.asarray(self.hs["do_cung"], float)
        self.cu = mh.kk_v461.copy(), mh.cc_v461.copy(); mh.kk_v461[:5] = k; mh.cc_v461[:5] = 2 * np.asarray(self.hs["tat_dan"], float) * np.sqrt(k * M)

    def __exit__(self, *_a: Any) -> None:
        mh.kk_v461[:], mh.cc_v461[:] = self.cu


def _trong_so(hs: Dict[str, Any]) -> Dict[str, Any]:
    from .lqg_toi_uu import tham_so

    cfg = dict(tham_so()); r = np.array(np.broadcast_to(np.asarray(cfg["rw"], float), 6)); r[:5] *= np.asarray(hs["R"], float) / np.maximum(np.asarray(hs["Q"], float), 1e-6)
    cfg.update(rw=tuple(float(x) for x in r), he_so_tau=(HE_SO_TAU_STM32,) * 5 + (0.0,), he_so_hc=1.0, he_so_ma_sat=0.0, w_luc=W_MO_MEN, mass_scale=float(hs["khoi_luong"])); return cfg


def _thiet_ke(**kw: Any) -> Dict[str, Any]:
    from .gains import doc_he_so
    from .lqg_rung_khau import Q_THIET_KE_DO, thiet_ke_rung_khau

    return thiet_ke_rung_khau(np.radians(Q_THIET_KE_DO), delta_enc=np.asarray(doc_he_so()["DELTA_ENC"], float), **kw)


def kalman(d: Dict[str, Any], W: Sequence[float], V: Sequence[float]) -> np.ndarray:
    """Ma trận Kalman K_f (36×12) = P Cᵀ (C P Cᵀ + V)⁻¹, P là nghiệm phương trình Riccati của (A, C, W, V). W: xung mỗi ms ở động cơ; V: bước đọc encoder (xung), 6 số."""
    from scipy.linalg import solve_discrete_are

    A, B, E, C, ts = d["Aa"], d["Ba"], d["Ea"], d["C"], float(d["ts"]); s2 = (np.asarray(V, float) * DQ) ** 2 / 12; Vm = np.zeros((12, 12))
    Vm[:6, :6], Vm[6:, 6:], Vm[:6, 6:] = np.diag(s2), np.diag(2 * s2 / ts ** 2), np.diag(s2 / ts); Vm[6:, :6] = Vm[:6, 6:]
    P = solve_discrete_are(A.T, C.T, B @ np.diag((np.asarray(W, float) * DQ) ** 2) @ B.T + W_MO_MEN * E @ E.T + 1e-14 * np.eye(len(A)), Vm); return P @ C.T @ np.linalg.inv(C @ P @ C.T + Vm)


def thiet_ke_stm32(hs: Dict[str, Any]) -> Dict[str, Any]:
    """Cả bộ LQG của STM32 theo bộ số này: K (6×36), L là K_f (36×12), K2 = K·A^d, KT là K_τ (6×6), cùng A, B, E, C."""
    with _muon_mo_hinh(hs):
        d = _thiet_ke(**_trong_so(hs))
    A = d["Aa"]; d["L"] = kalman(d, list(hs["W"]) + [0.3], list(hs["V"]) + [1.0]); a = np.append(np.asarray(hs["bu"], float), 0.0)[:, None]; d["K_goc"], d["KT_goc"] = d["K"].copy(), d["KT"].copy()      # chưa nhân α, để hiện ra; trong .h là α·K, α·K_τ
    d["K2"] = a * np.vstack([d["K"][j] @ np.linalg.matrix_power(A, int(d["d_m"][j])) for j in range(6)]); d["K"], mu = a * d["K"], float(hs["khoi_luong"]); d["KT"], d["Ea"] = a * mu * d["KT"], mu * d["Ea"]      # M0 trong .h là bản CAD, nên phần μ nhân vào K_τ và E
    d["rho_vong_kin"] = float(np.abs(np.linalg.eigvals(A - d["Ba"] @ d["K"])).max()); d["rho_kalman"] = float(np.abs(np.linalg.eigvals(A - A @ d["L"] @ d["C"])).max()); return d


def dang_nap() -> Dict[str, Any]:
    """Bộ K, K_f, K_τ mà tool đang kèm (bộ đã nạp trong STM32 nếu mã thiết kế khớp)."""
    from .lqg_toi_uu import tham_so

    return _thiet_ke(**tham_so())


def on_dinh(hs: Dict[str, Any], d: Dict[str, Any], them_tre_ms: float = 0.0, nhan_w1: float = 1.0) -> float:
    """Bán kính phổ của vòng u → động cơ (trễ T, bộ lọc K1) → encoder → Kalman → u, 1 ms một nhịp. Dưới 1 là ổn định."""
    A, B, C, L, K, K2 = d["Aa"], d["Ba"], d["C"], d["L"], d["K"], d["K2"]; dm = np.asarray(d["d_m"], int); loc = float(d["loc"]); ts = float(d["ts"]); T = np.append(np.asarray(hs["tre_ms"], float) + them_tre_ms, 0.0); w, z = float(hs["loc_k1"][0]) * nhan_w1, float(hs["loc_k1"][1])
    nm, nt = int(dm.max()) + 1, int(np.ceil(T.max())) + 2; n = 36 + 36 + 6 + 6 + 6 * nm + 6 * nt + 2; X = np.eye(n); o = np.cumsum([0, 36, 36, 6, 6, 6 * nm, 6 * nt, 2]); xh, xe, ch, rt, vm, vu, k1 = (X[a:b] for a, b in zip(o[:-1], o[1:]))
    vm, vu = vm.reshape(nm, 6, n), vu.reshape(nt, 6, n)                       # vm[i]: góc động cơ mô hình i nhịp trước; vu[i]: u phát ra i + 1 nhịp trước
    lay = lambda j: vu[int(T[j]), j] * (1 - T[j] % 1) + vu[int(T[j]) + 1, j] * (T[j] % 1); enc = np.stack([k1[0]] + [lay(j) for j in range(1, 5)] + [0 * k1[0]])
    qm = np.concatenate([xh[None, :6], vm[:-1]]); r = enc - np.stack([qm[dm[j], j] for j in range(6)]); ch = ch + loc * (r - ch); r = r - ch; y = np.concatenate([r, (r - rt) / ts]); xe = xe + L @ (y - C @ xe); u = -K @ xh - K2 @ xe
    f, g = k1[0], k1[1]
    for _ in range(4):
        g = g + (w * w * (u[0] - f) - 2 * z * w * g) * ts / 4; f = f + g * ts / 4
    F = np.concatenate([A @ xh + B @ u, A @ xe, ch, r, qm.reshape(6 * nm, n), np.concatenate([u[None], vu[:-1]]).reshape(6 * nt, n), np.stack([f, g])]); return float(np.abs(np.linalg.eigvals(F)).max())


def do_on_dinh(hs: Dict[str, Any], d: Dict[str, Any]) -> Tuple[float, float]:
    """(đúng mô hình, xấu nhất khi driver chậm thêm 3 ms hoặc bộ lọc K1 lệch ±20 %)."""
    return on_dinh(hs, d), max(on_dinh(hs, d, 3.0), on_dinh(hs, d, 0.0, 0.8), on_dinh(hs, d, 0.0, 1.25))


def xem_truoc_stm32(hs: Dict[str, Any], y: np.ndarray, but: np.ndarray, lenh_goc: Optional[np.ndarray] = None, hs_robot: Optional[Dict[str, Any]] = None, hoc: Optional[np.ndarray] = None, d: Optional[Dict[str, Any]] = None, che_do: int = 3, giay: float = 25.0) -> Dict[str, Any]:
    """Chạy vòng kín từng 1 ms: luật LQG của STM32 (bản Python của mã C) với robot theo hs_robot, chỉ `giay` giây đầu có viết. Đây là SỐ MÔ PHỎNG."""
    from .gains import doc_he_so
    from .lqg_rung_khau import LQGRungKhau

    rb = mac_dinh() if hs_robot is None else hs_robot; d = thiet_ke_stm32(hs) if d is None else d; cham = np.flatnonzero(but); n = min(len(y), (int(cham[0]) if len(cham) else 0) + int(giay * 1000)); y, but = y[:n], np.asarray(but, bool)[:n]      # từ lúc còn đứng yên: cắt giữa chừng thì khớp 2 rung giả gần 1 giây
    g = y if lenh_goc is None else lenh_goc[:n]; t0 = dong_co_tu_lenh(rb, g[:, :5], y, None if hoc is None else hoc[:n]); e0 = np.concatenate([t0[:1], t0[:-1]]) / DQ[:5] - g[:, :5] / DQ[:5]; dg = g - g[0]      # encoder đọc được ở nhịp k là góc động cơ của nhịp k − 1
    v = np.gradient(g, axis=0) * 1e3; M0 = mh.mg_v461(np.asarray(d["q_design"], float))[0]; tau = -(np.gradient(sosfiltfilt(butter(4, 40, fs=1000, output="sos"), v, axis=0), axis=0) * 1e3 @ M0.T + v * mh.bl_v461)
    hs_c = doc_he_so(); bo = LQGRungKhau(hs_c, d, hyst=0.55); bo.d = d if che_do == 3 else {**d, "L": d["L"] * 0}; T = np.asarray(rb["tre_ms"], float); w, z = (float(x) for x in rb["loc_k1"]); k0, k1 = T.astype(int), T % 1; U = np.zeros((n + 64, 5)); f = fv = 0.0; ra = np.zeros((n, 5)); j = np.arange(5); yq = np.zeros(6); cu = np.zeros(5)
    for i in range(n):
        yq[:5] = np.rint(e0[i] + cu) * DQ[:5]; bo.dat_tham_chieu(dg[i]); bo._step_fast_inplace(yq, None, apply=1, tau=tau[i]); m = i + 63; U[m] = bo.inj[:5]; cu = U[m - k0, j] * (1 - k1) + U[m - k0 - 1, j] * k1
        for _ in range(4):
            fv += (w * w * (U[m, 0] - f) - 2 * z * w * fv) * 2.5e-4; f += fv * 2.5e-4
        cu[0] = f; ra[i] = cu
    r0 = rung_dau_but(rb, t0, y, but); r1 = rung_dau_but(rb, t0 + ra * DQ[:5], y, but); return {"khong": r0, "co": r1, "u_xung": U[63:63 + n], "tu_ngat": bool(bo.da_tat_hc), "giay": n / 1000.0}


def _dau(hs: Dict[str, Any]) -> str:
    """Dấu của các số quyết định K, K_f, K_τ."""
    return f"{zlib.crc32(json.dumps([hs[k] for k in ('do_cung', 'tat_dan', 'khoi_luong', 'Q', 'R', 'W', 'V', 'bu')]).encode()):08X}"


def ma_stm32(hs: Dict[str, Any]) -> Tuple[Optional[int], bool]:
    """(mã thiết kế của .h đã xuất, bộ số hiện tại còn đúng là bộ đã xuất không). Chưa xuất thì (None, False)."""
    m, _, d = str(hs.get("ma_stm32", "")).partition("-")
    try:
        return int(m, 16), d == _dau(hs)
    except ValueError:
        return None, False


def xuat_header(hs: Dict[str, Any], thu_muc: Path) -> Dict[str, Any]:
    """Ghi lqg_rung_khau_v461.h với K, K_f, K_τ theo bộ số này, bằng chính bộ sinh header của tool. Bỏ phần trọng lực tĩnh (với độ cứng thật nó đẩy bút lệch hơn 1 mm) và phần ma sát trong τ."""
    from . import xuat_lqg_rung_khau as X

    loi = kiem(hs)
    if loi:
        raise ValueError("; ".join(loi[:3]))
    d = thiet_ke_stm32(hs); r, xau = do_on_dinh(hs, d)
    if not (r < 1 and xau < 1 and d["rho_vong_kin"] < 1 and d["rho_kalman"] < 1):
        raise ValueError(f"bộ này mất ổn định (ρ = {max(r, xau):.4f} ≥ 1), không ghi file; giảm W hoặc α, hoặc tăng V, R".replace(".", ","))
    thu_muc = Path(thu_muc); cu = X.G_TRONG_LUC, X.thiet_ke_rung_khau; cfg = {**_trong_so(hs), "W_xung": tuple(hs["W"]), "V_xung": tuple(hs["V"]), "alpha": tuple(hs["bu"]), "k_s": tuple(hs["do_cung"])}
    try:
        X.G_TRONG_LUC, X.thiet_ke_rung_khau = np.zeros((6, 6)), lambda *_a, **_k: d; X.xuat(thu_muc, **cfg)
    finally:
        X.G_TRONG_LUC, X.thiet_ke_rung_khau = cu
    f = thu_muc / "lqg_rung_khau_v461.h"; khai, tinh = X.ma_thiet_ke_header(f)
    if khai != tinh:
        raise RuntimeError("mã thiết kế trong header không khớp với các hệ số, không dùng file này")
    return {"file": f.name, "ma": f"0x{khai:08X}", "ma_stm32": f"0x{khai:08X}-{_dau(hs)}", "d": d, "rho": (r, xau)}
