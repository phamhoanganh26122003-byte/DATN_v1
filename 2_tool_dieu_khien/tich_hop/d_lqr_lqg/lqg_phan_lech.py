"""Bộ LQG đang chạy trong STM32 (C105): tính K, L từ các trọng số, đọc và ghi lqg_phan_lech_he_so.h, và tính vòng kín để xem trước rung.

Từng khớp, đơn vị xung động cơ, nhịp 1 ms:
    y(k) = d(k) + n(k) + u(k - T) + nhiễu đọc      d: lệch chậm (ma sát, võng tải); n: rung riêng của động cơ quanh 110 Hz; khớp 4 thêm gợn bước 80 xung
    Kalman:  x^ += L (y - C x^ - u(k-T))           L sinh từ W, W_n, W_g (d, n, gợn đổi nhanh chừng nào) và V (sai số đọc encoder)
    LQR:     u(k) = u(k-1) - K [d^; u(k-1); ...]   K sinh từ Q (phạt lệch) và R (phạt đổi u)
Hai phương trình Riccati giải trong `khop`. Bộ số đang nạp nằm ngay trong file .h (dòng chú thích đầu), không lưu ở đâu khác.
Chỉ cần numpy.   python -m tich_hop.d_lqr_lqg.lqg_phan_lech      in K, L của bộ đang nằm trong file .h
"""
from __future__ import annotations

import re
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

FILE_H = Path(__file__).resolve().parents[3] / "4_stm32" / "firmware_stm32_khu_gon" / "Core" / "Inc" / "lqg_phan_lech_he_so.h"
KHOP = (1, 3)                                                # khớp 2 và 4: hai khớp chạy LQG. Chỉ số bắt đầu từ 0.
O_K, O_L = ("Q", "R"), ("W", "W_n", "W_g", "V")              # ô nào sinh K, ô nào sinh L
KHOA_BO = O_K + O_L

THAM_SO: Dict[str, Tuple[float, ...]] = {                    # bộ C105 (29/12/2026), giữ làm mốc để quay về
    #            J1     J2     J3     J4     J5     J6
    "bat":     (0,     1,     0,     1,     0,     0),       # 1: khớp này chạy LQG
    "gon":     (0,     0,     0,     1,     0,     0),       # 1: Kalman có thêm gợn bước động cơ, chu kỳ 80 xung (chỉ một khớp)
    "giu_vao": (1,     0,     0,     0,     1,     1),       # 1: giữ phần khử gợn có sẵn trong firmware; 0: bỏ
    "T_d":     (0.0,   2.0,   2.3,   1.6,   0.8,   0.0),     # ms: driver trễ, lệnh -> encoder (đo trên log 24/12 và 28/12)
    "T":       (19.8,  2.8,   3.1,   2.4,   1.6,   20.0),    # ms: từ lúc yêu cầu xung bù tới lúc encoder thấy = T_d + 0,8 ms đường phát xung
    "W":       (0.30,  0.30,  0.30,  0.05,  0.30,  0.30),    # xung mỗi ms
    "W_g":     (0.0,   0.0,   0.0,   0.004, 0.0,   0.0),     # xung mỗi ms
    "W_n":     (0.30,  0.30,  0.30,  0.05,  0.30,  0.30),    # xung mỗi ms
    "V":       (1.0,   1.0,   1.0,   1.25,  1.0,   1.0),     # xung
    "Q":       (1.0,   1.0,   1.0,   1.0,   1.0,   1.0),
    "R":       (1e4,   30.0,  300.0, 300.0, 300.0, 1e6),
    "u_max":   (20.0,  60.0,  40.0,  20.0,  20.0,  0.0),     # xung, phần u_d
    "v_max":   (1.0,   2.0,   2.0,   2.0,   2.0,   0.0),     # xung mỗi ms, phần u_d
    "nguong":  (1.5,   1.5,   1.5,   3.0,   1.5,   1e6),     # xung RMS trên 60 Hz: quá mức này thì khớp đó tự ngắt LQG
}
KHOANG = {"Q": (0.01, 1e3), "R": (0.1, 1e5), "W": (0.001, 5.0), "W_n": (0.001, 5.0), "W_g": (0.0002, 0.02), "V": (0.2, 20.0)}      # ngoài khoảng này gần như chắc chắn là gõ nhầm; W_g còn vì dự trữ ổn định bên dưới không tính phần gợn
DU_TRU_MIN = 2.0                                             # phải tăng độ lợi ít nhất chừng này lần vòng mới mất ổn định (6 dB, mức hay dùng cho dự trữ biên độ)
F_N, ZETA_N = 110.0, 0.30                                    # rung riêng của động cơ: đo ở J3 96-127 Hz
NHO, RO, T_ONG = 8, 2e-4, 0.8                                # T_ONG: phần trễ của đường phát xung trong STM32, ms
CAP = (2, 4, 5, 4, 4, 1)                                     # xung bù đổi tối đa mỗi ms trong firmware (CTRL_INJ_CAP_PER_MS, main.c)
MS_B, MS_XS, MS_TRE = 11.7, 16.0, 3                          # ma sát đảo chiều khớp 2 mà u của tool đã bù sẵn: KL_MS_B, KL_MS_XS, LQGRK_D_REF trong lqg_rung_khau_v461


# ---------------------------------------------------------------- thiết kế
def riccati(A, B, Q, R, lan=60):
    """P = A'PA - A'PB (R + B'PB)^-1 B'PA + Q, giải bằng phép nhân đôi."""
    n = len(A); a, g, h, eye = A.copy(), B @ np.linalg.solve(R, B.T), Q.copy(), np.eye(n)
    for _ in range(lan):
        w = eye + g @ h; v1 = np.linalg.solve(w, a); v2 = np.linalg.solve(w, g).T
        g2 = g + a @ v2 @ a.T; h2 = h + v1.T @ h @ a; a = a @ v1; d = np.abs(h2 - h).max() / np.abs(h2).max(); g, h = (g2 + g2.T) / 2, (h2 + h2.T) / 2
        if d < 1e-13:
            break
    return h


def mo_hinh_rung():
    w = 2 * np.pi * F_N * 1e-3; s = -ZETA_N * w; wd = w * np.sqrt(1 - ZETA_N ** 2); e = np.exp(s); c, n = np.cos(wd), np.sin(wd)
    return np.array([[e * (c - s / wd * n), e * n / wd], [-e * w * w / wd * n, e * (c + s / wd * n)]])


def khop(T, W, V, W_n, Q, R):
    An = mo_hinh_rung(); Ak = np.zeros((3, 3)); Ak[0, 0] = 1 - RO; Ak[1:, 1:] = An; Ck = np.array([[1.0, 1.0, 0.0]])
    Vv = np.array([[V * V / 12]]); P = riccati(Ak.T, Ck.T, np.diag([W * W, 0.0, W_n * W_n]) + 1e-12 * np.eye(3), Vv); Kf = (P @ Ck.T / (Ck @ P @ Ck.T + Vv)).ravel()
    i0, le = int(T), T - int(T); n = 2 + i0; A = np.zeros((n, n)); B = np.zeros((n, 1)); A[0, 0] = 1 - RO; A[1, 1] = 1; B[1] = 1      # x = [d, u(k-1), ..., u(k-i0-1)], vào là mức đổi u
    for i in range(2, n):
        A[i, i - 1] = 1
    C = np.zeros((1, n)); C[0, 0] = 1; C[0, i0] += 1 - le; C[0, i0 + 1] += le
    Rr = np.array([[float(R)]]); P = riccati(A, B, Q * C.T @ C + 1e-10 * np.eye(n), Rr); K = (np.linalg.solve(Rr + B.T @ P @ B, B.T @ P @ A)).ravel(); return Kf, K, An, i0, le


def dap_ung(Kf, K, An, i0, le, f):
    """u / y của riêng bộ điều khiển (nó tự biết u của mình), tại các tần số f (Hz)."""
    z = np.exp(2j * np.pi * np.asarray(f, float) * 1e-3); Ak = np.zeros((3, 3)); Ak[0, 0] = 1 - RO; Ak[1:, 1:] = An; Ck = np.array([[1.0, 1.0, 0.0]]); L = Kf[:, None]; ra = []
    F = Ak @ (np.eye(3) - L @ Ck)                            # x^+ = x^- + L (y - uT u - C x^-);  x^-(k+1) = A x^+
    for zi in z:
        uT = zi ** -i0 * (1 - le) + zi ** -(i0 + 1) * le                     # u(k - T) theo u(k)
        g = np.linalg.solve(zi * np.eye(3) - F, Ak @ L); X = (np.eye(3) - L @ Ck) @ g + L      # x^+ theo (y - uT u)
        ku = sum(K[1 + i] * zi ** -(i + 1) for i in range(len(K) - 1)); m = K[0] * X[0, 0]                                  # (1 - z^-1) u = -m (y - uT u) - ku u
        ra.append(-m / (1 - 1 / zi + ku - m * uT))
    return np.array(ra)


def du_tru(Kf, K, An, i0, le, r=0.2, zeta=0.028):
    """Phải tăng độ lợi lên mấy lần thì vòng mới mất ổn định, khi động cơ có rung riêng 85-135 Hz tắt dần 0,028 (đo ở J3) và trễ thêm tới 1,5 ms."""
    f = np.concatenate([np.linspace(0.3, 60, 300), np.linspace(60.1, 160, 1000), np.linspace(160.5, 480, 300)]); C = dap_ung(Kf, K, An, i0, le, f); s = 2j * np.pi * f; tot = np.inf; mod = 1.0
    for them in (0.0, 1.5):
        for f0 in (0, 85, 95, 105, 115, 125, 135):
            P = np.exp(-s * (i0 + le + them) * 1e-3)
            if f0:
                w = 2 * np.pi * f0; P = P * ((1 - r) + r * w * w / (s * s + 2 * zeta * w * s + w * w))
            L = C * P; q = np.flatnonzero(np.sign(L.imag[1:]) != np.sign(L.imag[:-1])); re = L.real[q] - L.imag[q] * (L.real[q + 1] - L.real[q]) / (L.imag[q + 1] - L.imag[q]); re = re[re > 0]
            tot = min(tot, 1 / re.max()) if len(re) else tot; mod = min(mod, np.abs(1 - L).min())
    return float(tot), float(mod), float(abs(dap_ung(Kf, K, An, i0, le, [110.0])[0]))


def tinh(ts: Dict[str, Sequence[float]]) -> List[Dict[str, Any]]:
    ra = []
    for j in range(6):
        Kf, K, An, i0, le = khop(*(ts[x][j] for x in ("T", "W", "V", "W_n", "Q", "R"))); ra.append(dict(Kf=Kf, K=K, An=An, i0=i0, le=le))
    return ra


def kiem_bo(ts: Dict[str, Sequence[float]]) -> str:
    """Lý do không được dùng bộ số này; rỗng là được. Số nằm trong khoảng nhưng vòng kém chắc cũng bị chặn."""
    for j in KHOP:
        for k in KHOA_BO:
            if k == "W_g" and not ts["gon"][j]:
                continue
            x, (a, b) = float(ts[k][j]), KHOANG[k]
            if not a <= x <= b:
                return f"khớp {j + 1}: {k} = {x:g} nằm ngoài khoảng {a:g} đến {b:g}".replace(".", ",")
        a = khop(*(ts[x][j] for x in ("T", "W", "V", "W_n", "Q", "R"))); g = du_tru(*a)[0]
        if not (np.isfinite(a[0]).all() and np.isfinite(a[1]).all()):
            return f"khớp {j + 1}: không giải được K, L"
        if g < DU_TRU_MIN:
            return f"khớp {j + 1}: dự trữ ổn định chỉ {g:.1f} lần, cần ít nhất {DU_TRU_MIN:g}".replace(".", ",") + ". Tăng R hoặc V, hoặc giảm W"
    return ""


# ---------------------------------------------------------------- file .h
def chu_h(ts: Dict[str, Sequence[float]]) -> str:
    if sum(map(bool, ts["gon"])) > 1:
        raise ValueError("chỉ một khớp được có trạng thái gợn")
    ra = tinh(ts); f = lambda x: f"{float(x):.8g}" + ("" if any(c in f"{float(x):.8g}" for c in ".e") else ".0") + "f"; dong = []
    for j, a in enumerate(ra):
        if a["i0"] + 1 >= NHO:                               # driver khớp này chậm quá cho LQG (J1, J6)
            if ts["bat"][j]:
                raise ValueError(f"J{j + 1}: T = {ts['T'][j]} ms quá dài, không chạy LQG khớp này")
            a = dict(a, i0=0, le=0.0, K=np.zeros(2), Kf=np.zeros(3))
        ku = list(a["K"][1:]) + [0.0] * (NHO - len(a["K"]) + 1)
        w2 = (ts['W'][j] ** 2, ts['W_g'][j] ** 2, ts['W_n'][j] ** 2)
        dong.append(f"    {{ {ts['bat'][j]}u, {ts['gon'][j]}u, {ts['giu_vao'][j]}u, {a['i0']}u, {int(ts['T_d'][j])}u, {f(a['le'])}, {f(ts['T_d'][j] - int(ts['T_d'][j]))}, {{{', '.join(f(x) for x in a['Kf'])}}}, {{{', '.join(f(x) for x in w2)}}}, {f(ts['V'][j] ** 2 / 12)}, {f(a['K'][0])}, {{{', '.join(f(x) for x in ku)}}}, {f(ts['v_max'][j])}, {f(ts['u_max'][j])}, {f(ts['nguong'][j])} }}, /* J{j + 1} */")
    An = ra[0]["An"]
    return f"""/* TỰ SINH bởi tool: tab Điều khiển robot, nút K, L (lqg_phan_lech.py). Đừng sửa tay.
 * J1..J6: W = {ts['W']}, W_g = {ts['W_g']}, W_n = {ts['W_n']}, V = {ts['V']},
 *         Q = {ts['Q']}, R = {ts['R']}, T (ms) = {ts['T']}, T_d = {ts['T_d']}
 * rung riêng động cơ: {F_N:g} Hz, tắt dần {ZETA_N:g} */
#ifndef LQG_PHAN_LECH_HE_SO_H
#define LQG_PHAN_LECH_HE_SO_H
#include <stdint.h>
#define LQGL_NHO {NHO}u
#define LQGL_CHET 0.6f /* xung: u đổi quá mức này mới phát xung */
/* thông cao bậc 2, 60 Hz và trung bình trượt 50 ms, để canh xung bù dao động */
#define LQGL_CR_B0 0.7656f
#define LQGL_CR_A1 (-1.47548044f)
#define LQGL_CR_A2 0.58691951f
#define LQGL_CR_LOC 0.0198f
#define LQGL_CR_CHO 60u
#define LQGL_T_ONG {f(T_ONG)} /* ms: trễ của đường phát xung trong STM32 */
#define LQGL_2PI_80 0.078539816f
typedef struct {{
    uint8_t bat, gon, giu_vao, tre, dc; /* chạy LQG; Kalman có gợn; giữ phần bù có sẵn; phần nguyên của T, T_d */
    float le, dl;              /* phần lẻ của T, T_d */
    float kf[3];               /* K_f không gợn: d, n, n' */
    float w2[3], vv;           /* W^2 của d, gợn, n; V^2/12: cho Kalman có gợn */
    float kd, ku[LQGL_NHO];    /* K: d, u(k-1), u(k-2), ... */
    float v_max, u_max, nguong;
}} lqgl_hs_t;
static const float LQGL_AN[4] = {{{', '.join(f(x) for x in An.ravel())}}};
static const lqgl_hs_t LQGL_HS[6] = {{
{chr(10).join(dong)}
}};
#endif
"""


def doc_h(duong: Optional[Path] = None) -> Dict[str, Tuple[float, ...]]:
    """Bộ trọng số ghi trong file .h (dòng chú thích do chính `chu_h` ghi) cùng các cờ và giới hạn trong bảng. Không có file .h (bản tải từ GitHub) thì trả bộ C105."""
    p = Path(duong or FILE_H)
    if not p.is_file():
        return {k: tuple(v) for k, v in THAM_SO.items()}
    s = p.read_text(encoding="utf-8"); ts: Dict[str, Tuple[float, ...]] = {}
    for k in ("W", "W_g", "W_n", "V", "Q", "R", "T", "T_d"):
        m = re.search(r"(?<![\w])" + k + r"(?: \(ms\))? = \(([^)]*)\)", s)
        if m is None or len(m.group(1).split(",")) != 6:
            raise ValueError(f"{p.name}: không đọc được {k}")
        ts[k] = tuple(float(x) for x in m.group(1).split(","))
    hang = re.findall(r"^\s*\{ (\d)u, (\d)u, (\d)u, .*\}, ([\d.e+-]+)f, ([\d.e+-]+)f, ([\d.e+-]+)f \}, /\* J\d \*/", s, re.M)
    if len(hang) != 6:
        raise ValueError(f"{p.name}: bảng hệ số không đủ 6 khớp")
    for i, k in enumerate(("bat", "gon", "giu_vao")):
        ts[k] = tuple(int(h[i]) for h in hang)
    for i, k in enumerate(("v_max", "u_max", "nguong"), 3):
        ts[k] = tuple(float(h[i]) for h in hang)
    if chu_h(ts).split("#ifndef", 1)[1] != s.replace("\r\n", "\n").split("#ifndef", 1)[1]:
        raise ValueError(f"{p.name}: K, L trong bảng không khớp với các trọng số ghi ở đầu file (file bị sửa tay?)")
    return ts


def ghi_h(ts: Dict[str, Sequence[float]], duong: Optional[Path] = None) -> bool:
    """Ghi bộ số vào file .h; trả False nếu file đã đúng bộ này rồi (không ghi lại)."""
    ly = kiem_bo(ts)
    if ly:
        raise ValueError(ly)
    p = Path(duong or FILE_H); moi = chu_h(ts)
    if not p.parent.is_dir():
        raise FileNotFoundError(f"không có thư mục {p.parent}: bản này không kèm mã STM32 nên không ghi được bộ số")
    if p.is_file() and p.read_text(encoding="utf-8").split("#ifndef", 1)[1] == moi.split("#ifndef", 1)[1]:
        return False
    with p.open("w", encoding="utf-8", newline="\n") as fh:
        fh.write(moi)
    return True


# ---------------------------------------------------------------- vòng kín
def _tre(u: np.ndarray, T: float) -> np.ndarray:
    """u(k - T), T có phần lẻ thì nội suy thẳng giữa hai mẫu."""
    i, le = int(T), T - int(T); a = np.r_[np.zeros(i), u[:len(u) - i]] if i else u; return a * (1 - le) + np.r_[0.0, a[:-1]] * le


def ma_sat_da_bu(X: np.ndarray) -> np.ndarray:
    """lqgrk_da_bu_san() của STM32: phần lệch do ma sát đảo chiều khớp 2 mà đường lệnh chế độ 4 đã bù sẵn (xung). X: vị trí lệnh, xung, mỗi ms."""
    z = 0.0; ra = np.zeros(len(X)); X = np.rint(X); dx = np.diff(X, prepend=X[:1])
    for i, a in enumerate(dx):
        if a:
            c = 1.0 if a > 0 else -1.0; b = max(0.0, max(0.0, 1 - c * z) ** .5 - abs(a) / (2 * MS_XS)); z = c * (1 - b * b)
        ra[i] = z
    v = -MS_B * np.r_[np.zeros(MS_TRE), ra[:-MS_TRE]]; return np.trunc(v + np.where(v < 0, -.5, .5))


def nhieu_ngoai(e: np.ndarray, X: np.ndarray, j: int, ts: Dict[str, Sequence[float]], moc: np.ndarray, da_bu: Optional[np.ndarray] = None) -> Tuple[np.ndarray, np.ndarray, float]:
    """Log chạy LQG: (lệch khi không có xung bù, xung bù mỗi ms, sai số tính lại). moc: xung bù robot ghi trong log, 7 ms một số, chỗ không có là NaN.
    Giữa hai mốc thì tính lại xung bù từ encoder bằng đúng phép tính của STM32 rồi nắn theo hai mốc; sau đó lấy e đo được trừ phần đó, trễ T.
    Sai số: RMS (xung) của mức phải nắn thêm sau mỗi 7 ms. ts phải là bộ số robot đã dùng lúc chạy log."""
    u = vong_kin(e, X, j, ts, da_bu, moc)["u"]; i = np.flatnonzero(np.isfinite(moc)); c = np.asarray(moc)[i] - u[i]; u = u + np.interp(np.arange(len(u)), i, c)
    return np.asarray(e, float) - _tre(u, ts["T"][j]), u, float(np.sqrt(np.mean(np.diff(c) ** 2)))


def vong_kin(d: np.ndarray, X: np.ndarray, j: int, ts: Dict[str, Sequence[float]], da_bu: Optional[np.ndarray] = None, _moc: Optional[np.ndarray] = None) -> Dict[str, Any]:
    """Chạy đúng phép tính của lqg_phan_lech() trong STM32 cho một khớp, trên lệch không bù d (xung, mỗi ms một số) và vị trí lệnh X (xung).
    Động cơ: xung bù tới encoder sau T ms, không méo. da_bu: phần `ma_sat_da_bu` khi đường lệnh đã cộng u của tool.
    Trả e (xung, sau khi bù), u (xung bù), tu_ngat. _moc (chỉ `nhieu_ngoai` dùng): d đã là e đo được, chỉ tính lại u; Kalman nhìn xung bù robot thật sự đã phát."""
    a = khop(*(ts[x][j] for x in ("T", "W", "V", "W_n", "Q", "R"))); Kf, K, An, i0, le = a; n = len(d); d = [float(x) for x in d]; tr = [0.0] * n if da_bu is None else [float(x) for x in da_bu]; X = [int(x) for x in np.rint(X)]
    gon = bool(ts["gon"][j]); dc, dl = int(ts["T_d"][j]), ts["T_d"][j] - int(ts["T_d"][j]); kd, ku = float(K[0]), [float(x) for x in K[1:]]
    um, vm, ng2 = float(ts["u_max"][j]), float(ts["v_max"][j]), float(ts["nguong"][j]) ** 2; cap = CAP[j]; p80 = 2 * np.pi / 80
    x = np.zeros(7); Pm = np.diag([1.0, 4, 4, 4, 4, .1, .1]); A = np.eye(7); A[5:, 5:] = An; w2 = np.array([ts["W"][j] ** 2] + [ts["W_g"][j] ** 2] * 4 + [0.0, ts["W_n"][j] ** 2]); vv = ts["V"][j] ** 2 / 12
    x0 = x5 = x6 = 0.0; k0, k1, k2 = (float(v) for v in Kf); a0, a1, a2, a3 = (float(v) for v in An.ravel())
    us, uo = [0.0] * NHO, [0.0] * NHO; cu = [X[0]] * NHO; phat = [0.0] * (n + 1); ra_e, ra_u = np.empty(n), np.zeros(n); h = yc = 0; nl = hp1 = hp2 = tran = buoc = 0.0; du_moc = 0.0; dem = 0; cat = False; cos, sin = np.cos, np.sin
    for i in range(n):
        uT0 = phat[i - i0] if i >= i0 else 0.0; uT1 = phat[i - i0 - 1] if i > i0 else 0.0; e = d[i] if _moc is not None else d[i] + uT0 * (1 - le) + uT1 * le; ra_e[i] = e; ye = float(np.floor(e + .5)) - tr[i]; xi = X[i]
        if i == 0:
            x0 = x[0] = ye; continue
        cu = [xi] + cu[:-1]; y = ye + (xi - cu[dc]) * (1 - dl) + (xi - cu[dc + 1]) * dl; v = .25 * (xi - cu[4]); av = abs(v); us = [yc + du_moc] + us[:-1]; nu = y - us[i0 - 1] * (1 - le) - us[i0] * le
        if gon:
            p = p80 * ((xi % 80 + ye) % 80); co, si = cos(p), sin(p); C = np.array([1.0, co, si, co * co - si * si, 2 * co * si, 1.0, 0.0]); nu -= float(C @ x); hoc = .03 < av < 3.2
            if not hoc:
                Ch = C.copy(); Ch[1:5] = 0
            else:
                Ch = C
            Pc = Pm @ Ch; S = vv + float(Ch @ Pc); x = x + Pc * (nu / S); Pm = A @ (Pm - np.outer(Pc, Pc) / S) @ A.T; Pm[np.diag_indices(7)] += w2
            for q in range(1, 5):
                if Pm[q, q] > 4:
                    Pm[q, q] = 4.0
            dh = float(x[0])
        else:
            nu -= x0 + x5; x0 += k0 * nu; x5 += k1 * nu; x6 += k2 * nu; dh = x0
        du = -kd * dh - sum(b * c for b, c in zip(ku, uo)); du = max(-vm, min(vm, du)); ud = max(-um, min(um, uo[0] + du)); uo = [ud] + uo[:-1]; ut = ud
        if gon:
            m = max(0.0, min(1.0, (3.2 - av) * 1.6)); p = p80 * (xi % 80 + T_ONG * v); co, si = cos(p), sin(p); ut -= m * max(-8.0, min(8.0, float(x[1] * co + x[2] * si + x[3] * (co * co - si * si) + x[4] * 2 * co * si))); x = A @ x
        else:
            x5, x6 = a0 * x5 + a1 * x6, a2 * x5 + a3 * x6
        if abs(ut - h) > .6:
            h = int(ut + .5) if ut >= 0 else int(ut - .5)
        o = .7656 * h + hp1; hp1 = -2 * .7656 * h + 1.47548044 * o + hp2; hp2 = .7656 * h - .58691951 * o; nl += .0198 * (o * o - nl)
        if nl <= ng2:
            dem = 0
        elif dem < 60:
            dem += 1
        elif not cat:
            cat = True; tran = float(abs(h)); buoc = tran / 50
        hh = h
        if cat:
            tran = max(0.0, tran - buoc); m = int(tran + .5); hh = max(-m, min(m, h))
        yc += max(-cap, min(cap, hh - yc)); phat[i] = float(yc); ra_u[i] = yc
        if _moc is not None and _moc[i] == _moc[i]:          # NaN thì khác chính nó: không phải mốc
            du_moc = float(_moc[i]) - yc
    return {"e": ra_e, "u": ra_u, "tu_ngat": cat}


def bang_chu(ts: Dict[str, Sequence[float]]) -> str:
    """K, L và dự trữ ổn định của hai khớp, dạng chữ."""
    x = lambda v: "[" + "; ".join(f"{t:.4f}" for t in v) + "]"; ra = []
    for j in KHOP:
        a = khop(*(ts[k][j] for k in ("T", "W", "V", "W_n", "Q", "R"))); g, _, g110 = du_tru(*a)
        ra.append(f"J{j + 1}: K = {x(a[1][:2])}   L = {x(a[0])}   dự trữ {g:.1f} lần   độ lợi ở 110 Hz {g110:.3f}")
    return "\n".join(ra)


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8"); print(bang_chu(doc_h()))
