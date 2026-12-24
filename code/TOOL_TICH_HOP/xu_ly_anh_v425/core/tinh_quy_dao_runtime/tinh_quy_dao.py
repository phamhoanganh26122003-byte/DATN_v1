"""File 1: giao diện tạo quỹ đạo khâu 6 -> chuoi_quy_dao.xlsx (+ chuoi_goc.xlsx), mô phỏng thử và biểu đồ.

Chạy:  python tinh_quy_dao.py
Cần 3 file cùng thư mục: thong_so_robot.py (thông số chung), dh_nghich.py (IK), dh_thuan.py (FK + khung mô phỏng). Chỉ cần numpy, openpyxl, matplotlib.

Loại quỹ đạo
  1. Theo phương trình: x(t), y(t), z(t) (mm), t (s) chạy 0 -> T = ta + tc + td. Tốc độ theo hình thang:
     tăng tốc ta, giữ tốc tc, giảm tốc td (t thật được ánh xạ sang t của phương trình, đi đúng hình học, đầu/cuối dừng).
  2a. Điểm - điểm: đi thẳng giữa các điểm liền nhau. Mỗi điểm có tốc độ đi qua v (mm/s, điểm đầu và cuối = 0),
     mỗi đoạn có thời gian và góc quay khâu cuối (giữ suốt đoạn). Tốc độ trên đoạn đổi tuyến tính:
       - 2 điểm: tăng tốc ta, giữ tốc tc, giảm tốc td (thời gian đoạn = ta + tc + td);
       - từ 3 điểm: đoạn đầu tăng tốc trong ta rồi đổi dần tới v điểm sau; đoạn cuối đổi dần rồi giảm tốc về 0 trong td;
         đoạn giữa đổi dần từ v điểm trước tới tốc độ giữa đoạn (ở nửa thời gian) rồi tới v điểm sau.
  2b. Đi 1 mạch: spline bậc 3 tự nhiên qua mọi điểm (tham số theo độ dài dây cung), đi theo độ dài cung với tốc độ
     hình thang ta / (T - ta - td) / td; góc quay khâu cuối cố định.
Góc quay khâu cuối: quanh trục CỐ ĐỊNH x, y, z của hệ gốc, R = Rz(rz)·Ry(ry)·Rx(rx) (độ).
Đường d: tự thêm vào đầu quỹ đạo, đi từ tư thế ban đầu robot q = 0 90 0 0 -90 0 (độ, = dh_nghich.Q0_MAC_DINH)
  tới điểm đầu quỹ đạo trong không gian khớp;
  cả 6 khớp cùng tốc độ hình thang (tăng tốc / giữ tốc / giảm tốc nhập riêng) nên mỗi khớp tăng hoặc giảm đều,
  cùng bắt đầu và cùng dừng; số điểm của đường d nhập riêng. IK của quỹ đạo chọn nhánh nghiệm gần tư thế này.
Nút Tính khoảng cách: trước khi Tạo, xem quãng đường khâu cuối thực đi trên đường d, góc khớp đổi nhiều nhất,
  chiều dài quỹ đạo và tốc độ trung bình tương ứng để căn thời gian.
Nút Tạo: kiểm lỗi, giải IK từng điểm, ghi chuoi_quy_dao.xlsx (x y z rx ry rz t) và chuoi_goc.xlsx (q1..q6 t),
  cả 2 file gồm đường d rồi tới quỹ đạo.
Nút Mô phỏng thử: mô phỏng chuoi_goc.xlsx vừa tạo theo thời gian thật. Mở lên chỉ có khung 1 (Thông số: bảng số,
  nút, 2 thanh trượt); nút Chia khung mở thêm 1..3 khung trống, mỗi khung có nút Thêm (3D Robot, Quỹ đạo khâu cuối,
  6 biểu đồ) và Xóa khung; nút Biểu đồ mở 1 nội dung vào khung chọn được.
"""
import os
import sys
import time
import numpy as np

# This independent workspace copy may use Python's bytecode cache. Never change
# sys.dont_write_bytecode process-wide: it slows every subsequently loaded tool.
HERE = os.path.dirname(os.path.abspath(__file__))

from .xyz_timed_input import read_trajectory, consecutive_geometry, TrajectoryInputError
from . import dh_nghich as nghich        # noqa: E402
from . import dh_thuan as thuan          # noqa: E402
from openpyxl import Workbook     # noqa: E402

N_DIEM = 100
Q_NHA = np.array([float(s) for s in nghich.Q0_MAC_DINH.split(",")])   # tư thế ban đầu robot = đầu đường d (độ)
NHA_CHU = " ".join(f"{v:g}" for v in Q_NHA)
FILE_QUY_DAO = os.path.join(HERE, "chuoi_quy_dao.xlsx")
FILE_GOC = os.path.join(HERE, "chuoi_goc.xlsx")
COT_QUY_DAO = ["x (mm)", "y (mm)", "z (mm)", "rx (độ)", "ry (độ)", "rz (độ)", "t (s)"]
COT_GOC = [f"q{i} (độ)" for i in range(1, 7)] + ["t (s)"]
HAM = {"sin": np.sin, "cos": np.cos, "tan": np.tan, "sqrt": np.sqrt, "exp": np.exp,
       "log": np.log, "pi": np.pi, "abs": np.abs}


class LoiNhap(ValueError):
    """Lỗi do thông số nhập: hiện lên ô lỗi của giao diện."""


# ================= tính quỹ đạo (không phụ thuộc giao diện) =================

def tinh_bt(bt, t, T=0.0, ten="biểu thức"):
    """Tính biểu thức theo t (và T); biểu thức hằng trả mảng cùng cỡ t."""
    try:
        v = eval(bt, {"__builtins__": {}}, dict(HAM, t=t, T=T))
        v = np.broadcast_to(np.asarray(v, dtype=np.float64), np.shape(t)).copy()
    except Exception as e:  # noqa: BLE001 - mọi lỗi cú pháp/tính toán đều báo cho người nhập
        raise LoiNhap(f"{ten} = '{bt}': không tính được ({e})") from None
    if not np.all(np.isfinite(v)):
        raise LoiNhap(f"{ten} = '{bt}': cho giá trị không hữu hạn")
    return v


def so(chuoi, ten, min_=None, duong=False):
    """Đọc 1 số từ ô nhập (cho phép biểu thức như 2*pi)."""
    if str(chuoi).strip() == "":
        raise LoiNhap(f"{ten}: chưa nhập")
    v = float(tinh_bt(str(chuoi), np.zeros(()), ten=ten))
    if duong and v <= 0:
        raise LoiNhap(f"{ten} = {v:g}: phải > 0")
    if min_ is not None and v < min_:
        raise LoiNhap(f"{ten} = {v:g}: phải >= {min_:g}")
    return v


def hinh_thang(t, T, ta, td):
    """Tỉ lệ quãng đường s(t) trong [0, 1]: tăng tốc ta, giữ tốc, giảm tốc td, tổng T (ta + td <= T)."""
    t = np.clip(t, 0.0, T)
    vm = 1.0 / (T - ta / 2.0 - td / 2.0)
    with np.errstate(all="ignore"):
        s = np.where(t < ta, 0.5 * vm * t * t / max(ta, 1e-300),
                     np.where(t <= T - td, vm * (t - ta / 2.0),
                              1.0 - 0.5 * vm * (T - t) ** 2 / max(td, 1e-300)))
    return np.clip(s, 0.0, 1.0)


def quy_dao_phuong_trinh(bx, by, bz, ta, tc, td, rpy, n=N_DIEM):
    """-> (t, P (n,3) mm, RPY (n,3) độ)."""
    for ten, v in (("Thời gian tăng tốc", ta), ("Thời gian giữ tốc", tc), ("Thời gian giảm tốc", td)):
        if v < 0:
            raise LoiNhap(f"{ten} = {v:g} s: phải >= 0")
    T = ta + tc + td
    if T <= 0:
        raise LoiNhap("Tổng thời gian ta + tc + td phải > 0")
    t = np.linspace(0.0, T, n)
    u = hinh_thang(t, T, ta, td) * T          # t của phương trình
    P = np.column_stack([tinh_bt(bx, u, T, "x(t)"), tinh_bt(by, u, T, "y(t)"), tinh_bt(bz, u, T, "z(t)")])
    return t, P, np.tile(rpy, (n, 1))


def _quang_duong(tau, L, T, v0, v1, a, b):
    """Quãng đường trên đoạn thẳng: tốc độ v0 -> vm (trong a), giữ vm, vm -> v1 (trong b); tổng thời gian T."""
    c = T - a - b
    vm = (L - a * v0 / 2.0 - b * v1 / 2.0) / (T - a / 2.0 - b / 2.0)
    dA, dC = (v0 + vm) / 2.0 * a, vm * c
    tau = np.clip(tau, 0.0, T)
    with np.errstate(all="ignore"):
        tb = tau - a - c
        s = np.where(tau < a, v0 * tau + (vm - v0) / (2.0 * max(a, 1e-300)) * tau * tau,
                     np.where(tau <= a + c, dA + vm * (tau - a),
                              dA + dC + vm * tb + (v1 - vm) / (2.0 * max(b, 1e-300)) * tb * tb))
    return s, vm


def quy_dao_diem_diem(P_diem, v_diem, T_doan, rpy_doan, ta, td, tc=None, n=N_DIEM):
    """Đi thẳng qua các điểm. P_diem (m,3) mm, v_diem (m) mm/s, T_doan (m-1) s, rpy_doan (m-1,3) độ."""
    P_diem = np.asarray(P_diem, float)
    m = len(P_diem)
    if m < 2:
        raise LoiNhap("Điểm - điểm cần ít nhất 2 điểm")
    if ta < 0 or td < 0:
        raise LoiNhap("Thời gian tăng tốc / giảm tốc phải >= 0")
    v = np.array(v_diem, float)
    v[0] = v[-1] = 0.0
    if np.any(v < 0):
        raise LoiNhap("Vận tốc tại điểm phải >= 0")
    if m == 2:
        if tc is None or tc <= 0:
            raise LoiNhap("2 điểm: thời gian giữ tốc phải > 0 (tổng tăng + giảm phải bé hơn thời gian đi hết đoạn)")
        T_doan = [ta + tc + td]
        doc = [(ta, td)]
    else:
        T_doan = list(T_doan)
        for k, Tk in enumerate(T_doan):
            if Tk <= 0:
                raise LoiNhap(f"Đoạn {k + 1}->{k + 2}: thời gian phải > 0")
        if ta >= T_doan[0]:
            raise LoiNhap(f"Thời gian tăng tốc {ta:g} s phải bé hơn thời gian đoạn đầu {T_doan[0]:g} s")
        if td >= T_doan[-1]:
            raise LoiNhap(f"Thời gian giảm tốc {td:g} s phải bé hơn thời gian đoạn cuối {T_doan[-1]:g} s")
        doc = [(T / 2.0, T / 2.0) for T in T_doan]
        doc[0] = (ta, T_doan[0] - ta)
        doc[-1] = (T_doan[-1] - td, td)
    L = np.linalg.norm(np.diff(P_diem, axis=0), axis=1)
    for k in range(m - 1):
        _, vm = _quang_duong(0.0, L[k], T_doan[k], v[k], v[k + 1], *doc[k])
        if vm < -1e-9:
            raise LoiNhap(f"Đoạn {k + 1}->{k + 2} (dài {L[k]:.1f} mm, {T_doan[k]:g} s): vận tốc tại điểm quá lớn, "
                          f"tốc độ giữa đoạn tính ra âm ({vm:.1f} mm/s); giảm v hoặc tăng thời gian đoạn")
    moc = np.concatenate([[0.0], np.cumsum(T_doan)])
    t = np.linspace(0.0, moc[-1], n)
    k_doan = np.clip(np.searchsorted(moc, t, side="right") - 1, 0, m - 2)
    P, RPY = np.empty((n, 3)), np.empty((n, 3))
    rpy_doan = np.asarray(rpy_doan, dtype=np.float64)
    for k in range(m - 1):   # tính mọi điểm của 1 đoạn cùng lúc
        o = k_doan == k
        if not o.any():
            continue
        s, _ = _quang_duong(t[o] - moc[k], L[k], T_doan[k], v[k], v[k + 1], *doc[k])
        huong = (P_diem[k + 1] - P_diem[k]) / L[k] if L[k] > 0 else np.zeros(3)
        P[o] = P_diem[k] + s[:, None] * huong
        RPY[o] = rpy_doan[min(k, len(rpy_doan) - 1)]
    return t, P, RPY


def spline_tu_nhien(u, Y):
    """Spline bậc 3 tự nhiên qua (u_i, Y_i) -> hàm f(uu) (Y nhiều cột)."""
    m, h = len(u), np.diff(u)
    # Hệ 3 đường chéo (M_0 = M_{m-1} = 0): giải Thomas O(m) thay ma trận đầy m x m (nhiều điểm từ Excel vẫn nhẹ)
    duoi, cheo, tren = h[:-1], 2.0 * (h[:-1] + h[1:]), h[1:]
    d = 6.0 * (np.diff(Y, axis=0)[1:] / h[1:, None] - np.diff(Y, axis=0)[:-1] / h[:-1, None])
    c2, d2 = np.empty(m - 2), np.empty_like(d)
    c2[0], d2[0] = tren[0] / cheo[0], d[0] / cheo[0]
    for i in range(1, m - 2):
        mau = cheo[i] - duoi[i] * c2[i - 1]
        c2[i] = tren[i] / mau
        d2[i] = (d[i] - duoi[i] * d2[i - 1]) / mau
    M = np.zeros((m, Y.shape[1]))
    M[m - 2] = d2[-1]
    for i in range(m - 4, -1, -1):
        M[i + 1] = d2[i] - c2[i] * M[i + 2]

    def f(uu):
        k = np.clip(np.searchsorted(u, uu, side="right") - 1, 0, m - 2)
        hk, a, b = h[k][:, None], (u[k + 1] - uu)[:, None], (uu - u[k])[:, None]
        return (M[k] * a ** 3 + M[k + 1] * b ** 3) / (6 * hk) + (Y[k] / hk - M[k] * hk / 6) * a \
            + (Y[k + 1] / hk - M[k + 1] * hk / 6) * b
    return f


def quy_dao_mot_mach(P_diem, T, ta, td, rpy, n=N_DIEM):
    """Đường cong spline qua các điểm (tối thiểu 3), tốc độ hình thang theo độ dài cung."""
    P_diem = np.asarray(P_diem, float)
    # Only geometry-only input reaches this function. Timed input bypasses spline.
    try:
        P_diem, kept_indices = consecutive_geometry(P_diem)
    except TrajectoryInputError as exc:
        raise LoiNhap(str(exc)) from exc
    day = np.linalg.norm(np.diff(P_diem, axis=0), axis=1)
    if T <= 0:
        raise LoiNhap("Thời gian đi hết đường cong phải > 0")
    if ta < 0 or td < 0:
        raise LoiNhap("Thời gian tăng tốc / giảm tốc phải >= 0")
    if ta + td >= T:
        raise LoiNhap(f"Tổng tăng tốc + giảm tốc = {ta + td:g} s phải bé hơn thời gian đi hết đường cong {T:g} s")
    if len(P_diem) <= 2:
        t = np.linspace(0.0, T, n)
        start, end = P_diem[0], P_diem[-1]
        P = start + hinh_thang(t, T, ta, td)[:, None] * (end-start)
        return t, P, np.tile(rpy, (n, 1))
    u = np.concatenate([[0.0], np.cumsum(day)])
    f = spline_tu_nhien(u, P_diem)
    uu = np.linspace(0.0, u[-1], max(20000, 40 * len(P_diem)))   # bảng độ dài cung: đủ dày dù có nhiều điểm
    cung = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(f(uu), axis=0), axis=1))])
    t = np.linspace(0.0, T, n)
    P = f(np.interp(hinh_thang(t, T, ta, td) * cung[-1], cung, uu))
    return t, P, np.tile(rpy, (n, 1))


def giai_ik(P, RPY, q0_do=None):
    """IK cả quỹ đạo, chuỗi nghiệm liên tục (dh_nghich.ik_lien_tuc; ưu tiên nhánh gần q0_do)
    -> (Q rad (n,6), lỗi [(chỉ số, lý do)], nhảy nghiệm [(chỉ số, khớp, góc trước, góc sau)])."""
    if q0_do is None:
        q0_do = [float(s) for s in nghich.Q0_MAC_DINH.split(",")]
    Rs = nghich.rpy_sang_R_nhieu(np.radians(RPY)).tolist()   # ma trận quay của cả quỹ đạo, tính một lần
    return nghich.ik_lien_tuc(Rs, np.asarray(P, dtype=np.float64).tolist(), np.radians(q0_do))


def _bao_loi_ik(t, P, loi, nhay):
    """Lỗi IK -> LoiNhap: điểm ngoài vùng hoạt động, hoặc không có chuỗi nghiệm liền mạch (phải nhảy nghiệm)."""
    if loi:
        dong = [f"{len(loi)}/{len(P)} điểm ngoài vùng hoạt động của robot:"]
        dong += [f"  điểm {k + 1} (" + (f"t = {t[k]:.3f} s, " if t is not None else "")
                 + f"x y z = {P[k, 0]:.1f} {P[k, 1]:.1f} {P[k, 2]:.1f} mm): {ly}" for k, ly in loi[:8]]
        if len(loi) > 8:
            dong.append(f"  ... và {len(loi) - 8} điểm khác")
        raise LoiNhap("\n".join(dong))
    if nhay:
        raise LoiNhap("\n".join(
            ["Không có nghiệm IK liên tục: dù chọn nhánh nào, robot cũng phải nhảy tư thế đột ngột:"]
            + nghich.mo_ta_nhay(nhay, t)
            + ["Quỹ đạo buộc khớp vượt giới hạn hoặc đi qua điểm kỳ dị: dời quỹ đạo, đổi góc quay khâu cuối."]))


def ghi_excel(duong_dan, ten_cot, du_lieu, ten_sheet):
    wb = Workbook()
    ws = wb.active
    ws.title = ten_sheet
    ws.append(ten_cot)
    for hang in np.asarray(du_lieu, dtype=np.float64).tolist():   # ghi đủ chữ số, không làm tròn
        ws.append(hang)
    for cot in "ABCDEFG"[:len(ten_cot)]:
        ws.column_dimensions[cot].width = 13
    wb.save(duong_dan)


def doc_diem_excel(duong_dan):
    """Đọc điểm từ Excel (sheet đang mở): cột A, B, C = X, Y, Z (mm), mỗi hàng 1 điểm.
    Hàng trống bỏ qua; hàng không đủ 3 số (vd. tiêu đề) bỏ qua và báo lại. -> (mảng (n, 3), số thứ tự hàng bỏ qua)."""
    from openpyxl import load_workbook
    try:
        wb = load_workbook(duong_dan, read_only=True, data_only=True)
    except Exception as e:  # noqa: BLE001 - file hỏng / không phải Excel: báo cho người dùng
        raise LoiNhap(f"Không mở được file Excel ({e})") from None
    P, bo = [], []
    try:
        for so_hang, r in enumerate(wb.active.iter_rows(max_col=3, values_only=True), start=1):
            r = list(r) + [None] * (3 - len(r))
            if all(v is None or (isinstance(v, str) and not v.strip()) for v in r):
                continue
            try:
                if any(isinstance(v, bool) for v in r):
                    raise ValueError
                xyz = [float(v.strip().replace(",", ".")) if isinstance(v, str) else float(v) for v in r]
                if not all(np.isfinite(xyz)):
                    raise ValueError
            except (TypeError, ValueError):
                bo.append(so_hang)
                continue
            P.append(xyz)
    finally:
        wb.close()
    if len(P) < 3:
        raise LoiNhap(f"Chỉ đọc được {len(P)} điểm (cần ít nhất 3 hàng có đủ số ở cột A, B, C)")
    return np.array(P), bo


def duong_d(q_dau, ta, tc, td, n):
    """Đường d từ Q_NHA tới q_dau (độ): 6 khớp cùng tỉ lệ hình thang -> mỗi khớp tăng/giảm đều, cùng dừng.
    n điểm từ tư thế gốc tới ngay trước điểm đầu quỹ đạo -> (t, Q độ)."""
    for ten, v in (("tăng tốc", ta), ("giữ tốc", tc), ("giảm tốc", td)):
        if v < 0:
            raise LoiNhap(f"Đường d: thời gian {ten} = {v:g} s phải >= 0")
    T = ta + tc + td
    if T <= 0:
        raise LoiNhap("Đường d: tổng thời gian tăng + giữ + giảm phải > 0")
    if n != int(n) or not 1 <= n <= 100000:
        raise LoiNhap("Đường d: số điểm phải là số nguyên từ 1 đến 100000")
    t = np.linspace(0.0, T, int(n) + 1)   # điểm cuối trùng điểm đầu quỹ đạo: bỏ
    Q = Q_NHA + hinh_thang(t, T, ta, td)[:, None] * (np.asarray(q_dau, float) - Q_NHA)
    return t[:-1], Q[:-1]


def do_dai(P):
    """Độ dài đường gấp khúc qua các điểm P (n,3) (mm)."""
    return float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum())


def khoang_cach(P, RPY, t=None):
    """Số liệu để căn thời gian (không phụ thuộc thời gian nhập): giải IK điểm đầu như nút Tạo rồi tính
    -> dict: thang (mm, đường thẳng từ khâu cuối ở tư thế gốc tới điểm đầu), d (mm, quãng đường khâu cuối thực
    đi trên đường d), dq (độ, khớp đổi nhiều nhất), qd (mm, chiều dài quỹ đạo)."""
    Q, loi, nhay = giai_ik(P, RPY, Q_NHA)   # cả quỹ đạo: điểm đầu thuộc đúng nhánh liên tục như khi nhấn Tạo
    _bao_loi_ik(t, P, loi, nhay)
    q_dau = np.degrees(Q[0])
    Q = Q_NHA + np.linspace(0.0, 1.0, 2000)[:, None] * (q_dau - Q_NHA)   # hình học đường d (không cần thời gian)
    Pd = thuan.fk6_nhieu(np.radians(Q))[:, :3, 3]
    return {"thang": float(np.linalg.norm(Pd[-1] - Pd[0])), "d": do_dai(Pd),
            "dq": float(np.abs(q_dau - Q_NHA).max()), "qd": do_dai(P)}


def tao_va_ghi(t, P, RPY, ta_d, tc_d, td_d, n_d):
    """Giải IK, thêm đường d (n_d điểm) phía trước; lỗi -> LoiNhap (không ghi file); đạt -> ghi 2 file.
    Trả (t toàn bộ, Q độ toàn bộ, số điểm đường d)."""
    t, P, RPY = np.asarray(t,float), np.asarray(P,float), np.asarray(RPY,float)
    if len(t)<2 or P.shape!=(len(t),3) or RPY.shape!=(len(t),3):
        raise LoiNhap("XYZ, góc và thời gian phải có cùng số mẫu, ít nhất 2 mẫu.")
    if not np.isfinite(P).all() or not np.isfinite(RPY).all() or not np.isfinite(t).all() or np.any(np.diff(t)<=0):
        raise LoiNhap("XYZ/góc/thời gian không hợp lệ hoặc thời gian không tăng; chưa ghi file.")
    Q, loi, nhay = giai_ik(P, RPY, Q_NHA)
    _bao_loi_ik(t, P, loi, nhay)
    Q = np.degrees(Q)
    t_d, Q_d = duong_d(Q[0], ta_d, tc_d, td_d, n_d)
    T6 = thuan.fk6_nhieu(np.radians(Q_d))
    P_all = np.vstack([T6[:, :3, 3], P])
    RPY_all = np.vstack([[np.degrees(thuan.R_sang_rpy(T[:3, :3])) for T in T6], RPY])
    Q_all = np.vstack([Q_d, Q])
    if not np.isfinite(Q_all).all():raise LoiNhap("Góc khớp không hữu hạn; chưa ghi file.")
    limits=(Q_all < np.asarray(nghich.Q_MIN_DO)-1e-7)|(Q_all > np.asarray(nghich.Q_MAX_DO)+1e-7)
    if limits.any():
        row,joint=np.argwhere(limits)[0]
        raise LoiNhap(f"Vượt giới hạn khớp {joint+1}, mẫu {row+1}: {Q_all[row,joint]:.6f} độ; chưa ghi file.")
    reconstructed=thuan.fk6_nhieu(np.radians(Q))[:,:3,3]
    if np.max(np.linalg.norm(reconstructed-P,axis=1))>.05:
        raise LoiNhap("FK không khớp XYZ nguồn trong dung sai 0.05 mm; chưa ghi file.")
    t_all = np.concatenate([t_d, t + ta_d + tc_d + td_d])
    ghi_excel(FILE_QUY_DAO, COT_QUY_DAO, np.column_stack([P_all, RPY_all, t_all]), "chuoi_quy_dao")
    ghi_excel(FILE_GOC, COT_GOC, np.column_stack([Q_all, t_all]), "chuoi_goc")
    return t_all, Q_all, len(t_d)


def dao_ham(Y, t):
    """Đạo hàm bậc 1 và 2 theo t (sai phân bậc 2)."""
    d1 = np.gradient(Y, t, axis=0, edge_order=2) if len(t) > 2 else np.zeros_like(Y)
    d2 = np.gradient(d1, t, axis=0, edge_order=2) if len(t) > 2 else np.zeros_like(Y)
    return d1, d2


# ================= mô phỏng thử: khung thông số + tối đa 3 khung hiển thị =================

NOI_DUNG = (("robot", "3D Robot"), ("quy_dao", "Quỹ đạo khâu cuối"), None,
            ("goc", "Vị trí góc"), ("van_toc_goc", "Vận tốc góc"), ("gia_toc_goc", "Gia tốc góc"), None,
            ("vi_tri_tool", "Vị trí tool"), ("van_toc_tool", "Vận tốc tool"), ("gia_toc_tool", "Gia tốc tool"))
TEN_NOI_DUNG = {m[0]: m[1] for m in NOI_DUNG if m}
VI_TRI_KHUNG = {1: [(0, 0)], 2: [(0, 0), (0, 1)], 3: [(0, 0), (0, 1), (0, 2)],
                4: [(0, 0), (0, 1), (1, 0), (1, 1)]}   # (hàng, cột) của khung 1..n


class MoPhongThu:
    """Cửa sổ mô phỏng theo thời gian thật. Khung 1 = thông số (bảng số, nút, thanh trượt); nút Chia khung mở thêm
    1..3 khung (2 ngang, 3 ngang, 2 trên 2 dưới, diện tích bằng nhau), mỗi khung chứa 1 nội dung: 3D Robot,
    Quỹ đạo khâu cuối hoặc 1 trong 6 biểu đồ."""

    def __init__(self, Q_do, t, master, ten_file=""):
        import tkinter as tk
        self.tk = tk
        self.t = np.asarray(t, float)
        self.Qd = np.asarray(Q_do, float)                      # độ
        self.Q = np.radians(self.Qd)
        self.N = len(self.Q)
        self.W, self.A = dao_ham(self.Qd, self.t)              # độ/s, độ/s²
        self.P = thuan.fk6_nhieu(self.Q)[:, :3, 3]   # mm
        self.V, self.Ac = dao_ham(self.P, self.t)              # mm/s, mm/s²
        self.pos = 0.0            # chỉ số điểm (số thực, nội suy giữa 2 điểm)
        self.dang_chay = self.tam_dung = self.dang_dat_tua = False
        self.t_truoc = None
        self.dich = False         # chuột trái ở khung 3D: xoay (False) / dịch (True)
        self.hien_he = True       # hệ trục 6 khớp ở khung 3D Robot
        self.goc_nhin = (*thuan.GOC_NHIN, 0.0)   # elev, azim, roll chung của các khung 3D
        self.khung = []           # khung 2..4: dict(frame, body, nhan, so, ma, nd)
        self.root = tk.Toplevel(master)
        self.root.title(f"Mô phỏng thử quỹ đạo - File đầu vào: {ten_file}")
        self.root.geometry("1360x800")
        try:
            self.root.state("zoomed")
        except tk.TclError:
            pass
        self.luoi = tk.Frame(self.root)
        self.luoi.pack(fill=tk.BOTH, expand=True)
        self.k1 = tk.Frame(self.luoi, bd=1, relief=tk.GROOVE)
        self._dung_thong_so(self.k1)
        self._bo_tri()
        self.root.protocol("WM_DELETE_WINDOW", self.dong)
        self.ve(0.0)

    # ---------- khung 1: thông số (co giãn theo kích thước khung) ----------
    def _dung_thong_so(self, k1):
        tk = self.tk
        import tkinter.font as tkfont
        self.co = 13   # cỡ chữ (px); mọi thứ trong khung 1 co giãn theo cỡ này
        self.f_so = tkfont.Font(family="Consolas", size=-self.co)
        self.f_dau = tkfont.Font(family="Segoe UI", size=-self.co, weight="bold")
        self.f_chu = tkfont.Font(family="Segoe UI", size=-self.co)
        self._dang_vua = False
        f = self.f_tt = tk.Frame(k1)   # nội dung đặt góc trên trái, kích thước tự nhiên (để đo)
        f.place(x=0, y=0)
        tk.Label(f, text="Khung 1: Thông số", font=self.f_dau, anchor="w").pack(fill=tk.X, padx=6, pady=(3, 0))

        b = self.bang = tk.Frame(f)   # bảng: tool ở trên, 6 khớp ở dưới, cùng cột
        b.pack(anchor="w", padx=8, pady=(6, 0))

        def o(r, c, chu="", dau=False, bien=None):
            tk.Label(b, text=chu, textvariable=bien, width=9 if c else 14, relief=tk.SOLID, bd=1,
                     bg="#eeeeee" if dau else "white", font=self.f_dau if dau else self.f_so,
                     anchor="e" if bien is not None else "center").grid(row=r, column=c, sticky="nsew")

        for c, chu in enumerate(("X (mm)", "Y (mm)", "Z (mm)", "Rx (độ)", "Ry (độ)", "Rz (độ)"), start=1):
            o(0, c, chu, dau=True)
        self.so_tool = [tk.StringVar() for _ in range(6)]
        for c, v in enumerate(self.so_tool, start=1):
            o(1, c, bien=v)
        b.grid_rowconfigure(2, minsize=8)   # khoảng cách giữa 2 bảng
        for c in range(1, 7):
            o(3, c, f"Khớp {c}", dau=True)
        self.so_khop = []
        for r, chu in enumerate(("Góc (độ)", "Vận tốc (độ/s)", "Gia tốc (độ/s²)"), start=4):
            o(r, 0, chu, dau=True)
            self.so_khop.append([tk.StringVar() for _ in range(6)])
            for c, v in enumerate(self.so_khop[-1], start=1):
                o(r, c, bien=v)

        h1 = tk.Frame(f)   # nút: 2 hàng cho vừa khi màn hình chia nhiều khung
        h1.pack(anchor="w", padx=8, pady=(8, 0))
        self.b_chay = tk.Button(h1, text="Bắt đầu", width=11, command=self.nhan_bat_dau)
        self.b_dung = tk.Button(h1, text="Tạm dừng", width=11, command=self.nhan_tam_dung, state=tk.DISABLED)
        self.b_reset = tk.Button(h1, text="Reset", width=11, command=self.nhan_reset)
        for w in (self.b_chay, self.b_dung, self.b_reset):
            w.pack(side=tk.LEFT, padx=(0, 6))
        h2 = tk.Frame(f)
        h2.pack(anchor="w", padx=8, pady=(4, 0))
        self.b_keo = tk.Button(h2, text="Chuột trái: Xoay", width=15, command=self.nhan_doi_keo)
        self.b_he = tk.Button(h2, text="Ẩn hệ trục khớp", width=15, command=self.nhan_an_hien_he)
        mb = tk.Menubutton(h2, text="Biểu đồ ▾", width=11, relief=tk.RAISED, bd=2)
        self.menu_bd = tk.Menu(mb, tearoff=0, postcommand=self._dung_menu_bieu_do)
        self._menu_con = []
        mb.config(menu=self.menu_bd)
        mk = tk.Menubutton(h2, text="Chia khung ▾", width=11, relief=tk.RAISED, bd=2)
        menu = tk.Menu(mk, tearoff=0)
        for tong, ten in ((2, "Mở thêm 1 khung (2 khung ngang)"), (3, "Mở thêm 2 khung (3 khung ngang)"),
                          (4, "Mở thêm 3 khung (2 trên, 2 dưới)")):
            menu.add_command(label=ten, command=lambda tong=tong: self.chia_khung(tong))
        mk.config(menu=menu)
        for w in (self.b_keo, self.b_he, mb, mk):
            w.pack(side=tk.LEFT, padx=(0, 6))
        for w in (self.b_chay, self.b_dung, self.b_reset, self.b_keo, self.b_he, mb, mk):
            w.config(font=self.f_chu)

        self.v_toc = tk.DoubleVar(value=1.0)   # 2 thanh trượt: 1 trên 1 dưới, dài bằng bảng (_dat_co)
        self.s_toc = tk.Scale(f, label="Tốc độ (x thời gian thật)", from_=0.1, to=5, resolution=0.1,
                              orient=tk.HORIZONTAL, variable=self.v_toc, font=self.f_chu)
        self.s_toc.pack(anchor="w", padx=8, pady=(8, 0))
        self.v_tua = tk.IntVar(value=1)
        self.s_tua = tk.Scale(f, label=f"Tua (điểm 1..{self.N})", from_=1, to=self.N, resolution=1,
                              orient=tk.HORIZONTAL, variable=self.v_tua, command=self.keo_tua, font=self.f_chu)
        self.s_tua.pack(anchor="w", padx=8, pady=(0, 8))
        self._dat_co(self.co)
        k1.bind("<Configure>", lambda _ev: self.root.after_idle(self._vua_khung_1))

    def _dat_co(self, px):
        """Đặt cỡ chữ khung 1 -> bảng, nút đổi theo; thanh trượt dài bằng bảng, dày theo cỡ chữ."""
        self.co = px
        for ft in (self.f_so, self.f_dau, self.f_chu):
            ft.configure(size=-px)
        self.bang.update_idletasks()
        for s in (self.s_toc, self.s_tua):
            s.config(length=self.bang.winfo_reqwidth() - 4, width=max(8, round(px * 1.1)),
                     sliderlength=max(16, round(px * 2.4)))

    def _vua_khung_1(self):
        """Co / giãn cỡ chữ để toàn bộ nội dung khung 1 vừa khít khung (không che mất khi chia 4 hay thu nhỏ)."""
        if self._dang_vua:
            return
        self._dang_vua = True
        try:
            W, H = self.k1.winfo_width() - 6, self.k1.winfo_height() - 6
            if W < 60 or H < 60:
                return
            for _ in range(4):   # cỡ chữ là số nguyên px: lặp vài lần cho sát
                self.f_tt.update_idletasks()
                ti_le = min(W / self.f_tt.winfo_reqwidth(), H / self.f_tt.winfo_reqheight())
                moi = max(6, min(22, int(self.co * ti_le)))
                if moi == self.co:
                    break
                self._dat_co(moi)
            self.f_tt.update_idletasks()
            while self.co > 6 and (self.f_tt.winfo_reqwidth() > W or self.f_tt.winfo_reqheight() > H):
                self._dat_co(self.co - 1)   # còn tràn: giảm thêm từng px
                self.f_tt.update_idletasks()
        finally:
            self._dang_vua = False

    def _dung_menu_bieu_do(self):
        """Mỗi mục của nút Biểu đồ -> menu con chọn khung để mở vào (khung 2..4; Khung mới nếu còn chỗ)."""
        m = self.menu_bd
        m.delete(0, "end")
        for con in self._menu_con:
            con.destroy()
        self._menu_con = []
        for muc in NOI_DUNG:
            if muc is None:
                m.add_separator()
                continue
            ma, ten = muc
            con = self.tk.Menu(m, tearoff=0)
            for k in self.khung:
                dang = TEN_NOI_DUNG[k["ma"]] if k["ma"] else "Trống"
                con.add_command(label=f"Khung {k['so']} ({dang})", command=lambda k=k, ma=ma: self.dat_noi_dung(k, ma))
            if len(self.khung) < 3:
                con.add_command(label="Khung mới", command=lambda ma=ma: self.dat_noi_dung(self.them_khung(), ma))
            m.add_cascade(label=ten, menu=con)
            self._menu_con.append(con)

    # ---------- chia khung ----------
    def _bo_tri(self):
        """Xếp khung 1 + các khung thêm theo VI_TRI_KHUNG, các ô cùng kích thước."""
        tat_ca = [self.k1] + [k["frame"] for k in self.khung]
        for fr in tat_ca:
            fr.grid_forget()
        for i in range(3):
            self.luoi.grid_rowconfigure(i, weight=0, uniform="")
            self.luoi.grid_columnconfigure(i, weight=0, uniform="")
        for fr, (r, c) in zip(tat_ca, VI_TRI_KHUNG[len(tat_ca)]):
            fr.grid(row=r, column=c, sticky="nsew", padx=2, pady=2)
            self.luoi.grid_rowconfigure(r, weight=1, uniform="hang")
            self.luoi.grid_columnconfigure(c, weight=1, uniform="cot")
        for so, k in enumerate(self.khung, start=2):
            k["so"] = so
            k["nhan"].config(text=f"Khung {so}: " + (TEN_NOI_DUNG[k["ma"]] if k["ma"] else "Trống"))

    def chia_khung(self, tong):
        """Đưa màn hình về tong khung (tính cả khung 1). Bớt khung thì bớt khung trống trước, rồi khung cuối."""
        while len(self.khung) + 1 < tong:
            self.them_khung()
        while len(self.khung) + 1 > tong:
            trong = [k for k in self.khung if k["nd"] is None]
            self.xoa_khung((trong or self.khung)[-1])

    def them_khung(self):
        """Mở 1 khung trống (chưa có nội dung) -> dict khung."""
        tk = self.tk
        fr = tk.Frame(self.luoi, bd=1, relief=tk.GROOVE)
        dau = tk.Frame(fr)
        dau.pack(fill=tk.X)
        nhan = tk.Label(dau, font=("Segoe UI", 10, "bold"), anchor="w")
        nhan.pack(side=tk.LEFT, padx=6, pady=2)
        k = {"frame": fr, "nhan": nhan, "so": 0, "ma": None, "nd": None}
        tk.Button(dau, text="Xóa khung", command=lambda: self.xoa_khung(k)).pack(side=tk.RIGHT, padx=4, pady=2)
        mb = tk.Menubutton(dau, text="Thêm ▾", width=8, relief=tk.RAISED, bd=2)
        menu = tk.Menu(mb, tearoff=0)
        for muc in NOI_DUNG:
            if muc is None:
                menu.add_separator()
            else:
                menu.add_command(label=muc[1], command=lambda ma=muc[0]: self.dat_noi_dung(k, ma))
        mb.config(menu=menu)
        mb.pack(side=tk.RIGHT, padx=4, pady=2)
        k["body"] = tk.Frame(fr)
        k["body"].pack(fill=tk.BOTH, expand=True)
        tk.Label(k["body"], text='Khung trống: Bấm "Thêm ▾" để chọn nội dung', fg="gray45").pack(expand=True)
        self.khung.append(k)
        self._bo_tri()
        return k

    def xoa_khung(self, k):
        k["frame"].destroy()
        self.khung.remove(k)
        self._bo_tri()

    def dat_noi_dung(self, k, ma):
        """Đặt (thay) nội dung của khung k."""
        for w in k["body"].winfo_children():
            w.destroy()
        k["ma"] = ma
        k["nd"] = (self._nd_robot(k["body"]) if ma == "robot" else
                   self._nd_quy_dao(k["body"]) if ma == "quy_dao" else self._nd_bieu_do(k["body"], ma))
        self._bo_tri()
        k["nd"]["cap_nhat"](self.pos)
        k["nd"]["canvas"].draw_idle()

    # ---------- nội dung: khung 3D ----------
    def _hinh_3d(self):
        from matplotlib.figure import Figure
        fig = Figure(figsize=(4, 3), dpi=100)
        ax = fig.add_subplot(1, 1, 1, projection="3d")
        fig.subplots_adjust(left=0.0, right=1.0, top=1.0, bottom=0.02)
        return fig, ax

    def _canvas_3d(self, body, fig, ax, cap_nhat):
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        cv = FigureCanvasTkAgg(fig, master=body)
        cv.get_tk_widget().pack(fill=self.tk.BOTH, expand=True)
        ax.view_init(*self.goc_nhin)
        self._chuot_3d(ax)
        cv.mpl_connect("motion_notify_event", self._dong_bo_goc_nhin)
        cv.mpl_connect("button_release_event", self._dong_bo_goc_nhin)
        cv.mpl_connect("scroll_event", self._cuon_zoom)
        nd = {"ax3": ax, "canvas": cv, "cap_nhat": cap_nhat, "kz": 1.0,
              "gioi_han": (ax.get_xlim3d(), ax.get_ylim3d(), ax.get_zlim3d())}
        cv.mpl_connect("resize_event", lambda ev: self._ty_le_3d(nd, ev.width, ev.height))   # cỡ mới (px)
        self._ty_le_3d(nd)
        return nd

    @staticmethod
    def _dat_hop(ax, lo, hi, it_nhat=40.0):
        """Hộp 3D ôm sát dữ liệu theo từng trục (không ép lập phương -> bớt chỗ trống); 1 mm như nhau trên 3 trục
        do _ty_le_3d đặt box_aspect theo độ dài từng trục."""
        for dat, a, b, ten in zip((ax.set_xlim3d, ax.set_ylim3d, ax.set_zlim3d), lo, hi, "XYZ"):
            c, r = (a + b) / 2.0, max((b - a) / 2.0, it_nhat / 2.0)
            dat(c - r, c + r)
        ax.set_xlabel("X (mm)")
        ax.set_ylabel("Y (mm)")
        ax.set_zlabel("Z (mm)")

    def _ty_le_3d(self, nd, w=None, h=None):
        """Theo hình dạng khung: khung đứng thì kéo dài trục Z cho hình lấp chiều cao; khung ngang giữ hộp sát dữ liệu
        (kéo dài X, Y làm hình chiếu cao thêm -> robot nhỏ đi). Giữ 1 mm như nhau trên 3 trục, giữ tâm và mức phóng to."""
        if w is None:
            tw = nd["canvas"].get_tk_widget()
            w, h = tw.winfo_width(), tw.winfo_height()
        ax = nd["ax3"]
        lims = [ax.get_xlim3d(), ax.get_ylim3d(), ax.get_zlim3d()]
        dai = [hi - lo for lo, hi in lims]
        dai[2] /= nd["kz"]   # độ dài Z khi chưa kéo
        kz = min(max(h / w, 1.0), 3.0) if w > 20 and h > 20 else nd["kz"]
        c = (lims[2][0] + lims[2][1]) / 2.0
        ax.set_zlim3d(c - dai[2] * kz / 2.0, c + dai[2] * kz / 2.0)
        ax.set_box_aspect((dai[0], dai[1], dai[2] * kz), zoom=1.0)
        nd["kz"] = kz
        if w > 20 and h > 20:   # chọn zoom để hộp 3D (kèm nhãn trục) vừa khít khung theo cả bề ngang và bề dọc
            from mpl_toolkits.mplot3d import proj3d
            ax.M = ax.get_proj()
            (x0, x1), (y0, y1), (z0, z1) = ax.get_xlim3d(), ax.get_ylim3d(), ax.get_zlim3d()
            g = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])
            px, py, _ = proj3d.proj_transform(*g.T, ax.M)
            p = ax.transData.transform(np.column_stack([px, py]))
            fw, fh = ax.figure.bbox.width, ax.figure.bbox.height
            s = min(0.80 * fw / max(np.ptp(p[:, 0]), 1e-9), 0.80 * fh / max(np.ptp(p[:, 1]), 1e-9))
            ax.set_box_aspect((dai[0], dai[1], dai[2] * kz), zoom=min(max(s, 0.3), 3.0))

    def _nd_robot(self, body):
        fig, ax = self._hinh_3d()
        if not hasattr(self, "_bao_robot"):
            pts = np.vstack([thuan.diem_robot(q)[0] for q in self.Q] + [np.zeros((1, 3))])
            lo, hi = pts.min(0), pts.max(0)
            lo[2] = min(lo[2], 0.0)
            self._bao_robot = (lo - 50, hi + 50)
        self._dat_hop(ax, *self._bao_robot)
        thuan.ve_ba_truc(ax, np.zeros(3), 200.0, "0")   # hệ 0: cố định tại (0, 0, 0)
        ax.plot(*self.P.T, color="0.7", linewidth=1, linestyle="--")
        l_than, = ax.plot([], [], [], color="tab:orange", linewidth=5, solid_capstyle="round")
        l_khop, = ax.plot([], [], [], "o", color="k", markersize=6)
        l_mui, = ax.plot([], [], [], "o", color="tab:red", markersize=7)
        # hệ trục khớp 1..6 theo bảng DH (X đỏ, Y xanh lá, Z xanh dương); khâu 6 dài và đậm hơn
        l_he = [[ax.plot([], [], [], color=m, linewidth=2.2 if i == 6 else 1.4)[0] for m in "rgb"]
                for i in range(1, 7)]
        t_he = [(ax.text(0, 0, 0, f"X{i}", color="r", fontsize=8), ax.text(0, 0, 0, f"Z{i}", color="b", fontsize=8))
                for i in range(1, 7)]

        def cap_nhat(pos):
            pts, F = thuan.diem_robot(self.q_tai(pos))
            l_than.set_data_3d(*pts.T)
            l_khop.set_data_3d(*pts[0::2][:-1].T)
            l_mui.set_data_3d([pts[-1, 0]], [pts[-1, 1]], [pts[-1, 2]])
            for i, (ls, (tx, tz)) in enumerate(zip(l_he, t_he), start=1):
                o, dai = F[i, :3, 3], (80.0 if i == 6 else 60.0)
                for j, l in enumerate(ls):
                    e = o + F[i, :3, j] * dai
                    l.set_data_3d([o[0], e[0]], [o[1], e[1]], [o[2], e[2]])
                tx.set_position_3d(o + F[i, :3, 0] * dai * 1.15)
                tz.set_position_3d(o + F[i, :3, 2] * dai * 1.15)

        nd = self._canvas_3d(body, fig, ax, cap_nhat)
        nd["he"] = [a for ls, ts in zip(l_he, t_he) for a in (*ls, *ts)]
        for a in nd["he"]:
            a.set_visible(self.hien_he)
        return nd

    def _nd_quy_dao(self, body):
        fig, ax = self._hinh_3d()
        lo, hi = np.minimum(self.P.min(0), 0.0), np.maximum(self.P.max(0), 0.0)   # luôn chứa gốc (0, 0, 0)
        self._dat_hop(ax, lo - 20, hi + 20)
        thuan.ve_ba_truc(ax, np.zeros(3), max((hi - lo).max(), 40.0) * 0.25, "0")
        ax.plot(*self.P.T, ".", color="0.8", markersize=3)
        l_qua, = ax.plot([], [], [], "-o", color="tab:blue", markersize=3, linewidth=1)
        l_hien, = ax.plot([], [], [], "o", color="tab:red", markersize=8)

        def cap_nhat(pos):
            p6 = thuan.fk_all(self.q_tai(pos))[6, :3, 3]
            l_qua.set_data_3d(*np.vstack([self.P[:int(pos) + 1], p6]).T)
            l_hien.set_data_3d([p6[0]], [p6[1]], [p6[2]])

        return self._canvas_3d(body, fig, ax, cap_nhat)

    def _cac_3d(self):
        return [k["nd"] for k in self.khung if k["nd"] and "ax3" in k["nd"]]

    def _chuot_3d(self, ax):
        ax.mouse_init(rotate_btn=[] if self.dich else 1, pan_btn=[1, 2] if self.dich else 2, zoom_btn=3)

    def _dong_bo_goc_nhin(self, ev):
        """Khung 3D đang kéo xoay -> các khung 3D khác cùng góc nhìn."""
        nds = self._cac_3d()
        src = next((nd for nd in nds if nd["ax3"] is ev.inaxes), None)
        if src is None or (ev.name == "motion_notify_event" and ev.button is None):
            return
        a = src["ax3"]
        self.goc_nhin = (a.elev, a.azim, getattr(a, "roll", 0.0))
        for nd in nds:
            if nd is not src:
                nd["ax3"].view_init(*self.goc_nhin)
                nd["canvas"].draw_idle()

    def _cuon_zoom(self, ev):
        """Lăn chuột trong khung 3D: lên = phóng to, xuống = thu nhỏ (quanh tâm khung)."""
        nd = next((nd for nd in self._cac_3d() if nd["ax3"] is ev.inaxes), None)
        if nd is None:
            return
        ax, k = nd["ax3"], (0.85 if ev.button == "up" else 1 / 0.85)
        for lay, dat in ((ax.get_xlim3d, ax.set_xlim3d), (ax.get_ylim3d, ax.set_ylim3d),
                         (ax.get_zlim3d, ax.set_zlim3d)):
            lo, hi = lay()
            c, r = (lo + hi) / 2.0, (hi - lo) / 2.0 * k
            dat(c - r, c + r)
        nd["canvas"].draw_idle()

    # ---------- nội dung: biểu đồ ----------
    def _nd_bieu_do(self, body, ma):
        tk = self.tk
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
        if ma in ("goc", "van_toc_goc", "gia_toc_goc"):
            Y = {"goc": self.Qd, "van_toc_goc": self.W, "gia_toc_goc": self.A}[ma]
            don_vi = {"goc": "Góc khớp (độ)", "van_toc_goc": "Vận tốc góc (độ/s)",
                      "gia_toc_goc": "Gia tốc góc (độ/s²)"}[ma]
            nhan = [f"Khớp {i}" for i in range(1, 7)]
        else:
            Y = {"vi_tri_tool": self.P, "van_toc_tool": self.V, "gia_toc_tool": self.Ac}[ma]
            don_vi = {"vi_tri_tool": "Vị trí tool (mm)", "van_toc_tool": "Vận tốc tool (mm/s)",
                      "gia_toc_tool": "Gia tốc tool (mm/s²)"}[ma]
            nhan = ["X", "Y", "Z"]
            if ma != "vi_tri_tool":
                Y = np.column_stack([Y, np.linalg.norm(Y, axis=1)])
                nhan.append("Độ lớn")
        fig = Figure(figsize=(4, 3), dpi=100, layout="tight")
        ax = fig.add_subplot(1, 1, 1)
        ax.set_xlim(self.t[0], self.t[-1])
        lo, hi = float(Y.min()), float(Y.max())
        du = max(hi - lo, 1e-6) * 0.08
        ax.set_ylim(lo - du, hi + du)
        ax.set_xlabel("Thời gian (s)")
        ax.set_ylabel(don_vi)
        ax.grid(True, alpha=0.3)
        lines = [ax.plot([], [], label=nh, linewidth=1.6)[0] for nh in nhan]
        con_tro = ax.axvline(self.t[0], color="0.4", linestyle="--", linewidth=1)
        leg = ax.legend(loc="upper right", ncol=3, fontsize=8)
        cv = FigureCanvasTkAgg(fig, master=body)
        tb = NavigationToolbar2Tk(cv, body, pack_toolbar=False)   # Home: về khung ban đầu, kính lúp: zoom vùng
        tb.pack(side=tk.BOTTOM, fill=tk.X)
        tk.Label(body, text="Lăn chuột: Phóng to / thu nhỏ   Kéo chuột trái: Dịch   "
                 "Nhấn tên đường ở chú thích: Ẩn / hiện   Home: Về ban đầu",
                 fg="gray25", font=("Segoe UI", 8)).pack(side=tk.BOTTOM, anchor="w", padx=6)
        cv.get_tk_widget().pack(fill=tk.BOTH, expand=True)   # pack sau cùng: khung nhỏ không mất thanh nút
        tb.push_current()
        self._gan_chuot(cv, ax, tb, leg)
        self._gan_chu_thich(cv, leg, lines)

        def cap_nhat(pos):
            k = min(int(pos), self.N - 1)
            tt = np.append(self.t[:k + 1], self._noi_suy(self.t, pos))
            for j, l in enumerate(lines):
                l.set_data(tt, np.append(Y[:k + 1, j], self._noi_suy(Y[:, j], pos)))
            con_tro.set_xdata([tt[-1], tt[-1]])

        return {"canvas": cv, "cap_nhat": cap_nhat}

    @staticmethod
    def _gan_chu_thich(canvas, leg, lines):
        """Nhấn vào nét hoặc tên của 1 đường trong chú thích: ẩn đường đó; nhấn lần nữa: hiện lại.
        Đường đang ẩn thì mục chú thích bị mờ."""
        muc = {}
        for net, chu, l in zip(leg.get_lines(), leg.get_texts(), lines):
            net.set_picker(6)
            chu.set_picker(True)
            muc[net] = muc[chu] = (net, chu, l)

        def chon(ev):
            if ev.artist not in muc or ev.mouseevent.button != 1:
                return
            net, chu, l = muc[ev.artist]
            l.set_visible(not l.get_visible())
            for a in (net, chu):
                a.set_alpha(1.0 if l.get_visible() else 0.25)
            canvas.draw_idle()

        canvas.mpl_connect("pick_event", chon)

    @staticmethod
    def _gan_chuot(canvas, ax, tb, leg):
        """Biểu đồ 2D: lăn chuột zoom quanh con trỏ, kéo chuột trái dịch khung (khi thanh công cụ không bật pan/zoom;
        nhấn trong ô chú thích thì không dịch, để bấm ẩn / hiện đường)."""
        keo = {}

        def cuon(ev):
            if ev.inaxes is not ax:
                return
            k = 0.8 if ev.button == "up" else 1 / 0.8
            (x0, x1), (y0, y1) = ax.get_xlim(), ax.get_ylim()
            ax.set_xlim(ev.xdata + (x0 - ev.xdata) * k, ev.xdata + (x1 - ev.xdata) * k)
            ax.set_ylim(ev.ydata + (y0 - ev.ydata) * k, ev.ydata + (y1 - ev.ydata) * k)
            canvas.draw_idle()

        def nhan(ev):
            if ev.button == 1 and ev.inaxes is ax and not tb.mode and not leg.contains(ev)[0]:
                keo.update(xy=(ev.x, ev.y), lim=(ax.get_xlim(), ax.get_ylim()))

        def di(ev):
            if not keo:
                return
            (x0, x1), (y0, y1) = keo["lim"]
            dx = (ev.x - keo["xy"][0]) * (x1 - x0) / ax.bbox.width
            dy = (ev.y - keo["xy"][1]) * (y1 - y0) / ax.bbox.height
            ax.set_xlim(x0 - dx, x1 - dx)
            ax.set_ylim(y0 - dy, y1 - dy)
            canvas.draw_idle()

        canvas.mpl_connect("scroll_event", cuon)
        canvas.mpl_connect("button_press_event", nhan)
        canvas.mpl_connect("motion_notify_event", di)
        canvas.mpl_connect("button_release_event", lambda ev: keo.clear())

    # ---------- vẽ ----------
    def q_tai(self, pos):
        if self.N == 1:
            return self.Q[0]
        k = min(int(pos), self.N - 2)
        s = pos - k
        return (1 - s) * self.Q[k] + s * self.Q[k + 1]

    def _noi_suy(self, Y, pos):
        k = min(int(pos), len(Y) - 2)
        s = pos - k
        return (1 - s) * Y[k] + s * Y[k + 1]

    def ve(self, pos):
        q = self.q_tai(pos)
        T6 = thuan.fk_all(q)[6]
        tool = np.concatenate([T6[:3, 3], np.degrees(thuan.R_sang_rpy(T6[:3, :3]))])
        chu = lambda x: f"{x:.2f}".replace("-0.00", "0.00")   # noqa: E731
        for v, x in zip(self.so_tool, tool):
            v.set(chu(x))
        for hang, Y in zip(self.so_khop, (np.degrees(q), self._noi_suy(self.W, pos), self._noi_suy(self.A, pos))):
            for v, x in zip(hang, Y):
                v.set(chu(x))
        for k in self.khung:
            if k["nd"]:
                k["nd"]["cap_nhat"](pos)
                k["nd"]["canvas"].draw_idle()
        self.dang_dat_tua = True
        self.v_tua.set(int(round(pos)) + 1)   # thanh tua chỉ hiện số nguyên; bên trong vẫn chạy mượt giữa 2 điểm
        self.dang_dat_tua = False

    # ---------- nút và thanh trượt ----------
    def nhan_bat_dau(self):
        if not self.dang_chay:
            if self.pos >= self.N - 1:
                self.pos = 0.0
            self.dang_chay, self.tam_dung = True, False
            self.t_truoc = time.perf_counter()
            self.b_chay.config(text="Kết thúc")
            self.b_dung.config(text="Tạm dừng", state=self.tk.NORMAL)
            self.root.after(thuan.NHIP_MS, self.nhip)
        else:
            self.ket_thuc()

    def ket_thuc(self):
        self.dang_chay, self.tam_dung = False, False
        self.b_chay.config(text="Bắt đầu")
        self.b_dung.config(text="Tạm dừng", state=self.tk.DISABLED)

    def nhan_tam_dung(self):
        if not self.dang_chay:
            return
        self.tam_dung = not self.tam_dung
        self.b_dung.config(text="Tiếp tục" if self.tam_dung else "Tạm dừng")
        self.t_truoc = time.perf_counter()

    def nhan_reset(self):
        """Về điểm đầu, tốc độ 1.0, góc nhìn và phóng to / dịch của các khung 3D như ban đầu."""
        self.ket_thuc()
        self.pos = 0.0
        self.v_toc.set(1.0)
        self.goc_nhin = (*thuan.GOC_NHIN, 0.0)
        for nd in self._cac_3d():
            ax = nd["ax3"]
            ax.view_init(*self.goc_nhin)
            xl, yl, zl = nd["gioi_han"]
            ax.set_xlim3d(xl)
            ax.set_ylim3d(yl)
            ax.set_zlim3d(zl)
            nd["kz"] = 1.0   # giới hạn gốc chưa kéo dài -> kéo lại theo khung
            self._ty_le_3d(nd)
        self.ve(0.0)

    def nhan_doi_keo(self):
        """Đổi việc của chuột trái ở các khung 3D: xoay góc nhìn <-> dịch hệ trục. Chuột giữa luôn dịch."""
        self.dich = not self.dich
        for nd in self._cac_3d():
            self._chuot_3d(nd["ax3"])
        self.b_keo.config(text="Chuột trái: Dịch" if self.dich else "Chuột trái: Xoay")

    def nhan_an_hien_he(self):
        """Ẩn / hiện hệ trục 6 khớp ở các khung 3D Robot (hệ 0 luôn hiện)."""
        self.hien_he = not self.hien_he
        for k in self.khung:
            if k["nd"] and "he" in k["nd"]:
                for a in k["nd"]["he"]:
                    a.set_visible(self.hien_he)
                k["nd"]["canvas"].draw_idle()
        self.b_he.config(text="Ẩn hệ trục khớp" if self.hien_he else "Hiện hệ trục khớp")

    def keo_tua(self, _v):
        if self.dang_dat_tua or int(self.v_tua.get()) == int(round(self.pos)) + 1:
            return   # giá trị do chính ve() đặt (Tk có thể gọi lại trễ): không kéo pos về số nguyên
        self.pos = min(max(float(self.v_tua.get()) - 1.0, 0.0), self.N - 1.0)
        self.t_truoc = time.perf_counter()
        self.ve(self.pos)

    def toc_diem_giay(self):
        """Bước thời gian lấy tại điểm hiện tại (đường d và quỹ đạo có thể khác bước)."""
        if len(self.t) < 2:
            return self.v_toc.get()
        k = min(int(self.pos), len(self.t) - 2)
        return self.v_toc.get() / (self.t[k + 1] - self.t[k])

    def nhip(self):
        if not self.dang_chay:
            return
        t = time.perf_counter()
        if not self.tam_dung:
            self.pos += self.toc_diem_giay() * (t - self.t_truoc)
            if self.pos >= self.N - 1:
                self.pos = self.N - 1.0
                self.ket_thuc()
            self.ve(self.pos)
        self.t_truoc = t
        if self.dang_chay:
            self.root.after(thuan.NHIP_MS, self.nhip)

    def dong(self):
        self.dang_chay = False
        self.root.destroy()


# ================= giao diện nhập =================

class GiaoDien:
    def __init__(self):
        import tkinter as tk
        self.tk = tk
        self.root = tk.Tk()
        self.root.title("Tạo quỹ đạo khâu 6 · XYZ+t 2026.11.21 · giữ thời gian")
        self.mo_phong = None
        tk.Label(self.root, text="Đơn vị: tọa độ mm, thời gian s, vận tốc mm/s, góc độ. "
                 "Góc quay khâu cuối: quanh trục cố định x, y, z của hệ gốc (R = Rz·Ry·Rx).",
                 fg="gray25").pack(anchor="w", padx=10, pady=(8, 0))

        self.root.geometry("1180x760")
        self.root.minsize(760, 520)
        self.vung_doc = tk.PanedWindow(self.root, orient=tk.VERTICAL, sashwidth=7)
        self.vung_doc.pack(fill=tk.BOTH, expand=True, padx=10, pady=6)
        vung = tk.PanedWindow(self.vung_doc, orient=tk.HORIZONTAL, sashwidth=6)
        self.vung_doc.add(vung, minsize=300, stretch="always")
        trai = tk.Frame(vung)
        phai = tk.Frame(vung)
        vung.add(trai, minsize=420, stretch="always")
        vung.add(phai, minsize=260, stretch="always")
        self.root.after_idle(lambda: vung.sash_place(0, int(vung.winfo_width() * .55), 0))

        f = tk.Frame(trai)
        f.pack(fill=tk.X, pady=6)
        tk.Label(f, text="Loại quỹ đạo:", font=("Segoe UI", 10, "bold")).pack(side=tk.LEFT)
        self.v_loai = tk.StringVar(value="pt")
        self.v_kieu = tk.StringVar(value="dd")
        for txt, val in (("Phương trình", "pt"), ("Theo điểm", "diem")):
            tk.Radiobutton(f, text=txt, value=val, variable=self.v_loai, indicatoron=0, pady=3,
                           command=self.doi_loai).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=4)
        self.f_kieu = tk.Frame(f)
        tk.Label(self.f_kieu, text="Kiểu:").pack(side=tk.LEFT)
        for txt, val in (("Từng đoạn", "dd"), ("Liên tục", "mach")):
            tk.Radiobutton(self.f_kieu, text=txt, value=val, variable=self.v_kieu, indicatoron=0, pady=3,
                           command=self.doi_loai).pack(side=tk.LEFT, padx=4)

        self._dung_minh_hoa(phai)
        self.f_than = tk.Frame(trai, bd=1, relief=tk.GROOVE)
        self.f_than.pack(fill=tk.BOTH, expand=True)
        self._dung_pt()
        self._dung_dd()
        self._dung_mach()

        f = tk.Frame(trai, bd=1, relief=tk.GROOVE)
        f.pack(fill=tk.X, pady=4)
        tk.Label(f, text=f"Đường d: q = {NHA_CHU}° → điểm đầu.", fg="gray25").grid(
            row=0, column=0, columnspan=8, sticky="w", padx=8, pady=(4, 0))
        self.e_d = self._hang_o(f, 1, 0, (("Tăng (s)", "1"), ("Giữ (s)", "2"),
                                          ("Giảm (s)", "1")))
        self.e_d_n, = self._hang_o(f, 2, 0, (("Số mẫu d", "50"),))
        tk.Label(f, text="Khoảng cách và tốc độ:",
                 fg="gray25").grid(row=3, column=0, columnspan=8, sticky="w", padx=8, pady=(6, 0))
        self.kq = {}
        for hang, ds in ((4, (("d_thang", "Thẳng (mm)"), ("d", "Đường d (mm)"))),
                         (5, (("d_v", "Tốc d (mm/s)"), ("d_w", "Khớp max (°/s)"))),
                         (6, (("dq", "Góc max (°)"), ("qd", "Quỹ đạo (mm)"))),
                         (7, (("qd_T", "Thời gian (s)"), ("qd_v", "Tốc TB (mm/s)")))):
            for (khoa, _), e in zip(ds, self._hang_o(f, hang, 0, [(nhan, "") for _, nhan in ds])):
                e.config(state="readonly", readonlybackground="#eef4ee")
                self.kq[khoa] = e
        tk.Button(f, text="Tính", bg="#f4ecd8", command=self.nhan_tinh_kc).grid(
            row=8, column=0, columnspan=2, sticky="w", padx=8, pady=(2, 6))
        self.so_lieu_kc = None
        for e in self.e_d:   # đổi thời gian đường d: tính lại tốc độ ngay, không cần bấm Tính
            e.bind("<KeyRelease>", lambda _ev: self._toc_do_d(), add="+")

        f = tk.Frame(trai)
        f.pack(fill=tk.X, pady=6)
        tk.Label(f, text="Số mẫu:").pack(side=tk.LEFT)
        self.e_n = tk.Entry(f, width=8)
        self.e_n.insert(0, str(N_DIEM))
        self.e_n.pack(side=tk.LEFT, padx=4)
        tk.Button(f, text="Tạo", bg="#d8f0d8", command=self.nhan_tao).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=8)
        tk.Button(f, text="Mô phỏng", bg="#d8e4f8", command=self.nhan_mo_phong).pack(side=tk.LEFT, fill=tk.X, expand=True)

        self.f_thong_bao = tk.Frame(self.vung_doc)
        self.vung_doc.add(self.f_thong_bao, minsize=45, stretch="never")
        thanh = tk.Frame(self.root)
        thanh.pack(fill=tk.X, padx=10, pady=(0, 4))
        tk.Label(thanh, text="Thông báo / lỗi").pack(side=tk.LEFT)
        self.nut_thong_bao = tk.Button(thanh, text="−", width=3, command=self._doi_thong_bao)
        self.nut_thong_bao.pack(side=tk.RIGHT)
        self.o_loi = tk.Text(self.f_thong_bao, height=6, wrap="word", state=tk.DISABLED, bg="#fbfbfb")
        self.o_loi.pack(fill=tk.BOTH, expand=True)
        self.o_loi.tag_config("loi", foreground="#b00000")
        self.o_loi.tag_config("ok", foreground="#006000")
        self.doi_loai()
        self.nhan_tinh_kc(bao=False)   # điền sẵn khoảng cách theo giá trị mặc định
        self._gan_xem_truoc()
        self.root.after_idle(lambda: self.vung_doc.sash_place(0, 0, max(300, self.vung_doc.winfo_height() - 120)))

    def _doi_thong_bao(self, mo=None):
        dang_mo = str(self.f_thong_bao) in self.vung_doc.panes()
        if mo is None:
            mo = not dang_mo
        if mo and not dang_mo:
            self.vung_doc.add(self.f_thong_bao, minsize=45, stretch="never")
            self.nut_thong_bao.config(text="−")
            self.root.after_idle(lambda: self.vung_doc.sash_place(
                0, 0, max(300, self.vung_doc.winfo_height() - 120)))
        elif not mo and dang_mo:
            self.vung_doc.forget(self.f_thong_bao)
            self.nut_thong_bao.config(text="+")

    # ---------- tiện ích ô nhập ----------
    def _o(self, cha, gia_tri, rong=9):
        e = self.tk.Entry(cha, width=rong)
        e.insert(0, gia_tri)
        return e

    def _dat(self, e, gia_tri=None, khoa=None):
        e.config(state=self.tk.NORMAL)
        if gia_tri is not None:
            e.delete(0, self.tk.END)
            e.insert(0, gia_tri)
        if khoa:
            e.config(state="readonly")

    def _hang_o(self, cha, hang, cot, nhan_gia_tri):
        """Một hàng nhãn + ô; trả list ô."""
        out = []
        for nhan, gt in nhan_gia_tri:
            self.tk.Label(cha, text=nhan).grid(row=hang, column=cot, sticky="e", padx=(4, 2), pady=2)
            e = self._o(cha, gt, 7)
            e.grid(row=hang, column=cot + 1, sticky="ew", pady=2)
            cha.grid_columnconfigure(cot + 1, weight=1)
            out.append(e)
            cot += 2
        return out

    def bao(self, chu, loi=True):
        o = self.o_loi
        o.config(state=self.tk.NORMAL)
        o.delete("1.0", self.tk.END)
        o.insert(self.tk.END, chu, "loi" if loi else "ok")
        o.config(state=self.tk.DISABLED)

    # ---------- loại 1 ----------
    def _dung_pt(self):
        tk = self.tk
        f = self.f_pt = tk.Frame(self.f_than)
        tk.Label(f, text="t: 0 → T; dùng T, sin, cos, tan, sqrt, exp, log, pi, abs.",
                 fg="gray25").grid(row=0, column=0, columnspan=8, sticky="w", padx=8, pady=4)
        self.e_pt = {}
        for i, (ten, gt) in enumerate((("x(t) =", "400 + 100*cos(2*pi*t/T)"), ("y(t) =", "100*sin(2*pi*t/T)"),
                                        ("z(t) =", "200"))):
            tk.Label(f, text=ten).grid(row=1 + i, column=0, sticky="e", padx=(8, 2), pady=2)
            e = self._o(f, gt, 20)
            e.grid(row=1 + i, column=1, columnspan=7, sticky="ew", pady=2)
            self.e_pt["xyz"[i]] = e
        self.e_pt["ta"], self.e_pt["tc"], self.e_pt["td"] = self._hang_o(
            f, 4, 0, (("Tăng ta (s)", "1"), ("Giữ tc (s)", "3"), ("Giảm td (s)", "1")))
        self.e_pt["rx"], self.e_pt["ry"], self.e_pt["rz"] = self._hang_o(
            f, 5, 0, (("Rx (°)", "180"), ("Ry (°)", "0"), ("Rz (°)", "0")))
        self._gan_goc([self.e_pt[k] for k in ("rx", "ry", "rz")], "Loại 1")

    # ---------- loại 2a: điểm - điểm ----------
    def _dung_dd(self):
        tk = self.tk
        f = self.f_dd = tk.Frame(self.f_than)
        tk.Label(f, text="Đi thẳng từng đoạn; v là tốc độ qua điểm.", fg="gray25").pack(anchor="w", padx=8, pady=4)
        self.f_dd_bang = tk.Frame(f)
        self.f_dd_bang.pack(anchor="w", padx=8)
        for c, ten in enumerate(("Điểm", "X", "Y", "Z", "V (mm/s)", "T (s)", "Rx", "Ry", "Rz")):
            tk.Label(self.f_dd_bang, text=ten).grid(row=0, column=c, padx=3)
        self.dd_hang = []
        for p, v, t, r in (((350, -100, 200), 0, 2, (180, 0, 0)), ((450, -100, 250), 50, 2, (180, 0, 0)),
                           ((450, 100, 250), 50, 2, (180, 0, 0)), ((350, 100, 200), 0, 2, (180, 0, 0))):
            self._them_dd(p, v, t, r)
        g = tk.Frame(f)
        g.pack(anchor="w", padx=8, pady=4)
        tk.Button(g, text="Thêm điểm", command=lambda: self._them_dd()).pack(side=tk.LEFT, padx=2)
        tk.Button(g, text="Bớt điểm", command=self._bot_dd).pack(side=tk.LEFT, padx=2)
        h = tk.Frame(f)
        h.pack(anchor="w", padx=0, pady=4)
        self.e_dd_ta, self.e_dd_tc, self.e_dd_td = self._hang_o(
            h, 0, 0, (("Tăng ta (s)", "0.5"), ("Giữ tc (s)", "2"),
                      ("Giảm td (s)", "0.5")))
        self._cap_nhat_dd()

    def _them_dd(self, p=None, v=50, t=2, r=None):
        if len(self.dd_hang) >= 50:
            return self.bao("Tối đa 50 điểm")
        if p is None:   # điểm mới: lệch 50 mm theo y so với điểm cuối, góc như đoạn trước
            truoc = self.dd_hang[-1]
            try:
                p = tuple(float(e.get()) + (50 if j == 1 else 0) for j, e in enumerate(truoc["xyz"]))
            except ValueError:
                p = (400, 0, 200)
            r = tuple(e.get() for e in self.dd_hang[-2]["rpy"]) if len(self.dd_hang) >= 2 else (180, 0, 0)
        i = len(self.dd_hang) + 1
        b = self.f_dd_bang
        row = {"nhan": self.tk.Label(b, text=str(i))}
        row["nhan"].grid(row=i, column=0)
        row["xyz"] = [self._o(b, f"{x:g}", 5) for x in p]
        row["v"] = self._o(b, f"{v:g}", 5)
        row["t"] = self._o(b, f"{t:g}", 5)
        row["rpy"] = [self._o(b, str(x), 5) for x in r]
        self._gan_goc(row["rpy"], f"Đoạn {i}->{i + 1}")
        for c, e in enumerate(row["xyz"] + [row["v"], row["t"]] + row["rpy"]):
            e.grid(row=i, column=c + 1, padx=2, pady=1)
        self.dd_hang.append(row)
        if hasattr(self, "e_dd_tc"):
            self._cap_nhat_dd()
        if hasattr(self, "_hen_xem"):
            self._hen_ve_quy_dao()

    def _bot_dd(self):
        if len(self.dd_hang) <= 2:
            return self.bao("Điểm - điểm cần ít nhất 2 điểm")
        row = self.dd_hang.pop()
        for w in [row["nhan"], row["v"], row["t"]] + row["xyz"] + row["rpy"]:
            w.destroy()
        self._cap_nhat_dd()
        self._cap_nhat_goc(self.dd_hang[0]["rpy"], "Đoạn 1→2")
        self._hen_ve_quy_dao()

    def _cap_nhat_dd(self):
        m = len(self.dd_hang)
        for i, row in enumerate(self.dd_hang):
            dau_cuoi = i in (0, m - 1)
            if dau_cuoi:
                self._dat(row["v"], "0", khoa=True)
            else:
                self._dat(row["v"], "50" if row["v"].get().strip() in ("", "0") and row["v"].cget("state") == "readonly"
                          else None)
            cuoi = i == m - 1
            if cuoi:
                for e in [row["t"]] + row["rpy"]:
                    self._dat(e, "", khoa=True)
            else:
                mau = self.dd_hang[i - 1]["rpy"] if i > 0 else None   # đoạn mới mở: chép góc đoạn trước
                for j, e in enumerate(row["rpy"]):
                    self._dat(e, (mau[j].get() if mau else ("180", "0", "0")[j]) if e.get() == "" else None)
                if m == 2:
                    self._dat(row["t"], "= ta+tc+td", khoa=True)
                else:
                    try:
                        float(row["t"].get())
                        self._dat(row["t"])
                    except ValueError:
                        self._dat(row["t"], "2")
        self._dat(self.e_dd_tc, None, khoa=(m != 2))

    # ---------- loại 2b: đi 1 mạch ----------
    def _dung_mach(self):
        tk = self.tk
        f = self.f_mach = tk.Frame(self.f_than)
        tk.Label(f, text="Đường cong đi qua các điểm theo thứ tự.", fg="gray25").pack(anchor="w", padx=8, pady=4)
        self.f_mach_bang = tk.Frame(f)
        self.f_mach_bang.pack(anchor="w", padx=8)
        for c, ten in enumerate(("Điểm", "X", "Y", "Z")):
            tk.Label(self.f_mach_bang, text=ten).grid(row=0, column=c, padx=3)
        self.mach_hang = []
        for p in ((350, -100, 200), (450, -50, 250), (450, 50, 250), (350, 100, 200)):
            self._them_mach(p)
        self.mach_times = None
        self.mach_input_info = None
        self.mach_file = None   # (n, 3) điểm nhập từ Excel; None: dùng các ô nhập tay
        self.f_mach_file = tk.Frame(f)   # thay chỗ bảng ô khi đang dùng điểm từ file
        self.l_mach_file = tk.Label(self.f_mach_file, fg="#1a5c1a", justify=tk.LEFT)
        self.l_mach_file.pack(side=tk.LEFT)
        tk.Button(self.f_mach_file, text="Bỏ file", command=self._bo_file_mach).pack(side=tk.LEFT, padx=8)
        g = self.f_mach_nut = tk.Frame(f)
        g.pack(anchor="w", padx=8, pady=4)
        self.b_them_mach = tk.Button(g, text="Thêm điểm", command=lambda: self._them_mach())
        self.b_bot_mach = tk.Button(g, text="Bớt điểm", command=self._bot_mach)
        for b in (self.b_them_mach, self.b_bot_mach):
            b.pack(side=tk.LEFT, padx=2)
        tk.Button(g, text="Nhập XYZ + thời gian", bg="#e8f0e0", command=self._nhap_excel_mach).pack(side=tk.LEFT, padx=(10, 2))
        h = tk.Frame(f)
        h.pack(anchor="w", pady=4)
        self.e_mach_T, self.e_mach_ta, self.e_mach_td = self._hang_o(
            h, 0, 0, (("Tổng T (s)", "6"), ("Tăng ta (s)", "1"), ("Giảm td (s)", "1")))
        self.e_mach_rpy = self._hang_o(h, 1, 0, (("Rx (°)", "180"), ("Ry (°)", "0"),
                                                 ("Rz (°)", "0")))
        self._gan_goc(self.e_mach_rpy, "Đi 1 mạch")

    def _them_mach(self, p=None):
        if len(self.mach_hang) >= 50:
            return self.bao("Tối đa 50 điểm")
        if p is None:
            try:
                p = tuple(float(e.get()) + (50 if j == 1 else 0) for j, e in enumerate(self.mach_hang[-1]["xyz"]))
            except ValueError:
                p = (400, 0, 200)
        i = len(self.mach_hang) + 1
        b = self.f_mach_bang
        row = {"nhan": self.tk.Label(b, text=str(i)), "xyz": [self._o(b, f"{x:g}", 7) for x in p]}
        row["nhan"].grid(row=i, column=0)
        for c, e in enumerate(row["xyz"]):
            e.grid(row=i, column=c + 1, padx=2, pady=1)
        self.mach_hang.append(row)
        if hasattr(self, "_hen_xem"):
            self._hen_ve_quy_dao()

    def _bot_mach(self):
        if len(self.mach_hang) <= 3:
            return self.bao("Đi 1 mạch cần ít nhất 3 điểm")
        row = self.mach_hang.pop()
        for w in [row["nhan"]] + row["xyz"]:
            w.destroy()
        self._hen_ve_quy_dao()

    def _nhap_excel_mach(self, duong=None):
        """Chọn file Excel (cột A, B, C = X, Y, Z mm, n hàng) -> dùng n điểm đó cho kiểu Liên tục."""
        from tkinter import filedialog
        if duong is None:
            duong = filedialog.askopenfilename(parent=self.root, title="Chọn XYZ có thời gian (Excel / CSV)",
                                           filetypes=[("XYZ Excel / CSV", "*.xlsx *.xlsm *.csv"), ("Tất cả", "*.*")])
        if not duong:
            return
        try:
            P, times, info = read_trajectory(duong)
            bo = []
        except (LoiNhap, TrajectoryInputError, OSError, ValueError) as e:
            return self.bao(f"Không nhập được {os.path.basename(duong)}:\n{e}")
        self.mach_file = P
        self.mach_times = times
        self.mach_input_info = info
        mode = "GIỮ XYZ + THỜI GIAN — không spline lại" if times is not None else "Hình học — gộp điểm lặp liên tiếp, không có thời gian video"
        self.l_mach_file.config(text=f"{len(P)} điểm · {mode}\n{os.path.basename(duong)}")
        self.f_mach_bang.pack_forget()
        self.f_mach_file.pack(anchor="w", padx=8, before=self.f_mach_nut)
        for b in (self.b_them_mach, self.b_bot_mach):
            b.config(state=self.tk.DISABLED)
        chu = (f"Đã nhập {len(P)} điểm từ {os.path.basename(duong)}.\n"
               f"X: {P[:, 0].min():.1f} .. {P[:, 0].max():.1f}   Y: {P[:, 1].min():.1f} .. {P[:, 1].max():.1f}   "
               f"Z: {P[:, 2].min():.1f} .. {P[:, 2].max():.1f} mm")
        if bo:
            chu += (f"\nBỏ qua {len(bo)} hàng không phải 3 số (vd. tiêu đề): hàng "
                    + ", ".join(map(str, bo[:8])) + (" ..." if len(bo) > 8 else ""))
        chu += f"\n{mode}. Điểm đứng yên/lặp liên tiếp: {info['stationary_pairs']}."
        if times is not None:
            chu += f"\nThời lượng gốc: {times[-1]:.6f}s; giữ mọi mẫu, kể cả giữ bút. Ô T/ta/td/số mẫu không áp dụng cho tệp này. Đường d được cộng riêng trước video."
        else:
            chu += "\nKhông có cột thời gian: chỉ tạo hình học, không cam kết đồng bộ video."
        self.bao(chu, loi=False)
        self._hen_ve_quy_dao()

    def _bo_file_mach(self):
        """Thôi dùng điểm từ file, quay lại các ô nhập tay."""
        self.mach_file = None
        self.mach_times = None
        self.mach_input_info = None
        self.f_mach_file.pack_forget()
        self.f_mach_bang.pack(anchor="w", padx=8, before=self.f_mach_nut)
        for b in (self.b_them_mach, self.b_bot_mach):
            b.config(state=self.tk.NORMAL)
        self._hen_ve_quy_dao()

    # ---------- chọn loại ----------
    def doi_loai(self):
        for f in (self.f_pt, self.f_dd, self.f_mach):
            f.pack_forget()
        if self.v_loai.get() == "pt":
            self.f_kieu.pack_forget()
            self.f_pt.pack(fill=self.tk.BOTH, expand=True, pady=4)
        else:
            self.f_kieu.pack(side=self.tk.LEFT)
            (self.f_dd if self.v_kieu.get() == "dd" else self.f_mach).pack(fill=self.tk.BOTH, expand=True, pady=4)
        if self.v_loai.get() == "pt":
            self._cap_nhat_goc([self.e_pt[k] for k in ("rx", "ry", "rz")], "Loại 1")
        elif self.v_kieu.get() == "dd":
            self._cap_nhat_goc(self.dd_hang[0]["rpy"], "Đoạn 1->2")
        else:
            self._cap_nhat_goc(self.e_mach_rpy, "Đi 1 mạch")
        if hasattr(self, "_hen_xem"):
            self._hen_ve_quy_dao()

    # ---------- minh họa góc quay khâu cuối ----------
    def _dung_minh_hoa(self, cha):
        tk = self.tk
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        f = tk.LabelFrame(cha, text="Xem trước quỹ đạo và hướng khâu cuối")
        f.pack(fill=tk.BOTH, expand=True, padx=(6, 0))
        self.l_xem = tk.Label(f, text="Quỹ đạo từ các ô đang nhập", fg="gray20")
        self.l_xem.pack(anchor="w", padx=6)
        fig_q = Figure(figsize=(4, 3), dpi=100)
        self.ax_quy_dao = fig_q.add_subplot(111, projection="3d")
        self.ax_quy_dao.view_init(*thuan.GOC_NHIN)
        self.cv_quy_dao = FigureCanvasTkAgg(fig_q, master=f)
        self.cv_quy_dao.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.l_goc = tk.Label(f, fg="gray20")
        self.l_goc.pack(anchor="w", padx=6)
        self.l_R = tk.Label(f, font=("Consolas", 9), justify=tk.LEFT, fg="gray20")
        self.l_R.pack(anchor="w", padx=6)
        tk.Label(f, text="Kéo chuột để xoay hình; z6 là hướng dụng cụ.",
                 fg="gray40", justify=tk.LEFT).pack(anchor="w", padx=6, pady=(2, 4))

    def _gan_xem_truoc(self):
        """Cập nhật hình sau khi người dùng sửa ô; không ghi file hay giải IK."""
        self._hen_xem = None
        self.root.bind_all("<KeyRelease>", lambda _ev: self._hen_ve_quy_dao(), add="+")
        self._ve_quy_dao()

    def _hen_ve_quy_dao(self):
        if self._hen_xem is not None:
            self.root.after_cancel(self._hen_xem)
        self._hen_xem = self.root.after(350, self._ve_quy_dao)

    def _ve_quy_dao(self):
        from mpl_toolkits.mplot3d.art3d import Poly3DCollection
        self._hen_xem = None
        ax = self.ax_quy_dao
        elev, azim = ax.elev, ax.azim
        ax.cla()
        try:
            _, P, _ = self.doc_quy_dao(n=300)
            P = np.asarray(P)
            if not np.all(np.isfinite(P)):
                raise LoiNhap("Tọa độ không hợp lệ")
            ax.plot(*P.T, color="#1776b6", linewidth=2)
            if self.v_loai.get() == "pt":
                diem = np.vstack((P[0], P[-1]))
            elif self.v_kieu.get() == "dd":
                diem = np.asarray([[float(e.get()) for e in row["xyz"]] for row in self.dd_hang])
            else:
                diem = np.asarray(self._diem_mach(), dtype=float)
            ax.scatter(*diem.T, color="#d35400", s=25 if len(diem) <= 50 else 6, depthshade=False)
            if len(diem) <= 50:   # nhiều điểm (file Excel): bỏ số thứ tự cho đỡ rối
                for i, p in enumerate(diem, 1):
                    ax.text(*p, str(i), fontsize=8)
            o_rpy, ten = getattr(self, "_goc_hien", ([self.e_pt[k] for k in ("rx", "ry", "rz")], "Phương trình"))
            if any(not e.get().strip() for e in o_rpy) and self.v_loai.get() != "pt" and self.v_kieu.get() == "dd":
                o_rpy, ten = self.dd_hang[0]["rpy"], "Đoạn 1→2"
            rpy = [so(e.get(), f"Góc {'xyz'[j]}") for j, e in enumerate(o_rpy)]
            R = nghich.rpy_sang_R(*np.radians(rpy))
            if self.v_loai.get() != "pt" and self.v_kieu.get() == "dd":
                vi_tri = next((i for i, row in enumerate(self.dd_hang) if row["rpy"] is o_rpy), 0)
                O6 = diem[min(vi_tri, len(diem) - 1)]
            else:
                O6 = P[-1]
            extent = max(float(np.ptp(np.vstack((P, np.zeros((1, 3)))), axis=0).max()), 1.0)
            dai = max(extent * .12, 20.0)
            for j, mau in enumerate("rgb"):
                huong = np.eye(3)[j] * dai
                ax.quiver(0, 0, 0, *huong, color=mau, arrow_length_ratio=.15)
                ax.text(*(huong * 1.15), f"{'XYZ'[j]}0", color=mau, fontsize=8)
                huong_6 = R[:, j] * dai
                ax.quiver(*O6, *huong_6, color=mau, linewidth=2.5, arrow_length_ratio=.15)
                ax.text(*(O6 + huong_6 * 1.15), f"{'xyz'[j]}6", color=mau, fontsize=8)
            g = np.linspace(0, 2 * np.pi, 30)
            dia = O6 + dai * .27 * (np.outer(np.cos(g), R[:, 0]) + np.outer(np.sin(g), R[:, 1]))
            ax.add_collection3d(Poly3DCollection([dia], facecolor="0.6", edgecolor="0.4", alpha=.3))
            ax.set_xlabel("X (mm)")
            ax.set_ylabel("Y (mm)")
            ax.set_zlabel("Z (mm)")
            tam = np.vstack((P, np.zeros((1, 3)), O6 + R.T * dai))
            lo, hi = tam.min(axis=0), tam.max(axis=0)
            canh = max(float((hi - lo).max()), 1.0) * .6
            giua = (lo + hi) / 2
            ax.set_xlim(giua[0] - canh, giua[0] + canh)
            ax.set_ylim(giua[1] - canh, giua[1] + canh)
            ax.set_zlim(giua[2] - canh, giua[2] + canh)
            ax.set_box_aspect((1, 1, 1))
            self.l_xem.config(text="Quỹ đạo và điểm nhập", fg="gray20")
            self.l_goc.config(text=f"{ten}: Rx {rpy[0]:g}°, Ry {rpy[1]:g}°, Rz {rpy[2]:g}°", fg="gray20")
            self.l_R.config(text="R = Rz·Ry·Rx\n" + "\n".join(
                "  ".join(f"{v:7.3f}" for v in hang) for hang in R))
        except (LoiNhap, ValueError, FloatingPointError) as e:
            self.l_xem.config(text=f"Quỹ đạo: {e}", fg="#b00000")
        ax.view_init(elev, azim)
        self.cv_quy_dao.draw_idle()

    def _gan_goc(self, o_rpy, ten):
        """Gõ hoặc bấm vào 1 trong 3 ô góc -> vẽ lại hình minh họa theo 3 ô đó."""
        for e in o_rpy:
            for su_kien in ("<KeyRelease>", "<FocusIn>"):
                e.bind(su_kien, lambda _ev, o=o_rpy, t=ten: self._cap_nhat_goc(o, t), add="+")

    def _cap_nhat_goc(self, o_rpy, ten):
        self._goc_hien = (o_rpy, ten)
        if hasattr(self, "_hen_xem"):
            self._hen_ve_quy_dao()

    # ---------- đọc ô nhập -> quỹ đạo ----------
    def _diem_mach(self):
        """Các điểm của kiểu Liên tục: từ file Excel nếu đã nhập, không thì từ các ô nhập tay."""
        if self.mach_file is not None:
            return self.mach_file
        return [[so(e.get(), f"Điểm {i + 1}: {'xyz'[j]}") for j, e in enumerate(r["xyz"])]
                for i, r in enumerate(self.mach_hang)]

    def doc_quy_dao(self, n=None):
        """n = None: lấy số điểm ở ô nhập; truyền n để lấy mẫu dày khi chỉ cần đo chiều dài."""
        if (self.v_loai.get() != "pt" and self.v_kieu.get() == "mach"
                and self.mach_file is not None and self.mach_times is not None):
            rpy = [so(e.get(), f"Góc {'xyz'[j]} (độ)") for j, e in enumerate(self.e_mach_rpy)]
            return self.mach_times.copy(), self.mach_file.copy(), np.tile(rpy, (len(self.mach_file), 1))
        if n is None:
            n = so(self.e_n.get(), "Số điểm lấy mẫu")
            if n != int(n) or not 2 <= n <= 100000:
                raise LoiNhap("Số điểm lấy mẫu phải là số nguyên từ 2 đến 100000")
            n = int(n)
        if self.v_loai.get() == "pt":
            e = self.e_pt
            rpy = [so(e[k].get(), f"Góc {k} (độ)") for k in ("rx", "ry", "rz")]
            return quy_dao_phuong_trinh(e["x"].get(), e["y"].get(), e["z"].get(),
                                        so(e["ta"].get(), "Thời gian tăng tốc ta"),
                                        so(e["tc"].get(), "Thời gian giữ tốc tc"),
                                        so(e["td"].get(), "Thời gian giảm tốc td"), rpy, n)
        if self.v_kieu.get() == "dd":
            m = len(self.dd_hang)
            P = [[so(e.get(), f"Điểm {i + 1}: {'xyz'[j]}") for j, e in enumerate(r["xyz"])]
                 for i, r in enumerate(self.dd_hang)]
            v = [0.0 if i in (0, m - 1) else so(r["v"].get(), f"Điểm {i + 1}: v", min_=0)
                 for i, r in enumerate(self.dd_hang)]
            T = [] if m == 2 else [so(r["t"].get(), f"Đoạn {i + 1}->{i + 2}: thời gian", duong=True)
                                   for i, r in enumerate(self.dd_hang[:-1])]
            rpy = [[so(e.get(), f"Đoạn {i + 1}->{i + 2}: góc {'xyz'[j]}") for j, e in enumerate(r["rpy"])]
                   for i, r in enumerate(self.dd_hang[:-1])]
            ta = so(self.e_dd_ta.get(), "Thời gian tăng tốc ta", min_=0)
            td = so(self.e_dd_td.get(), "Thời gian giảm tốc td", min_=0)
            tc = so(self.e_dd_tc.get(), "Thời gian giữ tốc tc") if m == 2 else None
            return quy_dao_diem_diem(P, v, T, rpy, ta, td, tc, n)
        P = self._diem_mach()
        rpy = [so(e.get(), f"Góc {'xyz'[j]} (độ)") for j, e in enumerate(self.e_mach_rpy)]
        if self.mach_file is not None and self.mach_times is not None:
            # Preserve source vertices, video Z, dwell and timestamps exactly.
            return self.mach_times.copy(), P.copy(), np.tile(rpy, (len(P), 1))
        return quy_dao_mot_mach(P, so(self.e_mach_T.get(), "Thời gian đi hết đường"),
                                so(self.e_mach_ta.get(), "Thời gian tăng tốc ta"),
                                so(self.e_mach_td.get(), "Thời gian giảm tốc td"), rpy, n)

    # ---------- khoảng cách để căn thời gian ----------
    def _doc_tg_d(self):
        return [so(e.get(), f"Đường d: thời gian {ten}", min_=0)
                for e, ten in zip(self.e_d, ("tăng tốc", "giữ tốc", "giảm tốc"))]

    def _ghi_kq(self, khoa, gia_tri):
        self._dat(self.kq[khoa], gia_tri, khoa=True)

    def nhan_tinh_kc(self, bao=True):
        """Đo quãng đường đường d + chiều dài quỹ đạo theo các ô đang nhập (chưa ghi file)."""
        try:
            t, P, RPY = self.doc_quy_dao(n=2000)   # lấy mẫu dày cho chiều dài chính xác
            kc = khoang_cach(P, RPY, t)
        except LoiNhap as e:
            for k in self.kq:
                self._ghi_kq(k, "")
            self.so_lieu_kc = None
            if bao:
                self.bao("Chưa tính được khoảng cách:\n" + str(e))
            return
        self.so_lieu_kc = kc
        self._ghi_kq("d_thang", f"{kc['thang']:.1f}")
        self._ghi_kq("d", f"{kc['d']:.1f}")
        self._ghi_kq("dq", f"{kc['dq']:.1f}")
        self._ghi_kq("qd", f"{kc['qd']:.1f}")
        self._ghi_kq("qd_T", f"{t[-1]:.3f}")
        self._ghi_kq("qd_v", f"{kc['qd'] / t[-1]:.1f}")
        self._toc_do_d()
        if bao:
            self.bao(f"Đường d: khâu cuối đi thực {kc['d']:.1f} mm (đường thẳng {kc['thang']:.1f} mm), "
                     f"khớp đổi nhiều nhất {kc['dq']:.1f} độ.\n"
                     f"Quỹ đạo: dài {kc['qd']:.1f} mm trong {t[-1]:.3f} s.", loi=False)

    def _toc_do_d(self):
        """Tốc độ TB của khâu cuối và tốc độ khớp đỉnh (hình thang) của đường d theo thời gian đang nhập."""
        if self.so_lieu_kc is None:
            return
        try:
            ta, tc, td = self._doc_tg_d()
        except LoiNhap:
            ta = tc = td = -1.0
        T = ta + tc + td
        if min(ta, tc, td) < 0 or T <= 0:
            self._ghi_kq("d_v", "")
            self._ghi_kq("d_w", "")
            return
        self._ghi_kq("d_v", f"{self.so_lieu_kc['d'] / T:.1f}")
        self._ghi_kq("d_w", f"{self.so_lieu_kc['dq'] / (T - ta / 2.0 - td / 2.0):.1f}")

    # ---------- nút ----------
    def nhan_tao(self):
        self._doi_thong_bao(mo=True)
        try:
            t, P, RPY = self.doc_quy_dao()
            d = self._doc_tg_d()
            n_d = so(self.e_d_n.get(), "Số điểm đường d")
            t_all, Q, n_d = tao_va_ghi(t, P, RPY, *d, n_d)
        except LoiNhap as e:
            return self.bao("KHÔNG TẠO ĐƯỢC QUỸ ĐẠO, chưa ghi file:\n" + str(e))
        except PermissionError as e:
            return self.bao(f"Không ghi được file (đang mở trong Excel?): {e.filename}")
        self.nhan_tinh_kc(bao=False)
        W, _ = dao_ham(Q, t_all)
        self.bao(f"Đường d ({NHA_CHU} -> điểm đầu): {n_d} điểm, {sum(d):.3f} s; "
                 f"quỹ đạo: {len(t)} điểm, {t[-1]:.3f} s.\n"
                 f"Tổng {len(t_all)} điểm, {t_all[-1]:.3f} s.\n"
                 f"Đã ghi: {os.path.basename(FILE_QUY_DAO)} (x y z rx ry rz t), "
                 f"{os.path.basename(FILE_GOC)} (q1..q6 t).\n"
                 f"Vận tốc khớp lớn nhất (độ/s): " + "  ".join(f"{x:.1f}" for x in np.abs(W).max(0)), loi=False)

    def nhan_mo_phong(self):
        if not os.path.exists(FILE_GOC):
            return self.bao(f"Chưa có {os.path.basename(FILE_GOC)}: nhấn Tạo trước")
        try:
            du_lieu = nghich.doc_excel(FILE_GOC, 7)
        except Exception as e:  # noqa: BLE001
            return self.bao(f"Không đọc được {os.path.basename(FILE_GOC)}: {e}")
        if len(du_lieu) < 2:
            return self.bao("File góc cần ít nhất 2 điểm")
        Q = du_lieu[:, :6]
        t = du_lieu[:, 6] if du_lieu.shape[1] == 7 else np.arange(len(Q)) / thuan.TOC_DO_MAC_DINH
        if np.any(np.diff(t) <= 0):
            return self.bao("Cột thời gian trong file góc không tăng dần")
        if self.mo_phong is not None:
            try:
                self.mo_phong.dong()
            except self.tk.TclError:
                pass
        self.mo_phong = MoPhongThu(Q, t, self.root, os.path.basename(FILE_GOC))
        self.bao(f"Đang mô phỏng {os.path.basename(FILE_GOC)}: {len(Q)} điểm, {t[-1]:.3f} s.", loi=False)

    def chay(self):
        self.root.mainloop()


if __name__ == "__main__":
    app = GiaoDien()
    if len(sys.argv) == 3 and sys.argv[1] == "--xyz":
        app.v_loai.set("diem")
        app.v_kieu.set("mach")
        app.doi_loai()
        app._nhap_excel_mach(sys.argv[2])
    app.chay()
