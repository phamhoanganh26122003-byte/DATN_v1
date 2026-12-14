"""File 2: động học nghịch chuoi_quy_dao.xlsx -> chuoi_goc_thuan.xlsx.

chuoi_goc.xlsx là đầu ra riêng của tinh_quy_dao.py.
Chạy file này riêng sẽ ghi chuoi_goc_thuan.xlsx để đối chiếu, không ghi đè file đó.

Chạy:  python dh_nghich.py            (đọc/ghi Excel cùng thư mục với file này)
Đầu ra: 100 hàng x 6 cột: góc khớp q1..q6 (độ, góc DH); thêm cột t (s) nếu file vào có cột t.
Thông số DH và giới hạn khớp lấy từ thong_so_robot.py; IK giải tích viết lại từ 01_dong_hoc/src/ik.py.
Chọn chuỗi nghiệm trong giới hạn khớp LIÊN TỤC trên cả quỹ đạo (quy hoạch động trên mọi nhánh nghiệm, ưu tiên
nhánh gần tư thế --q0); không nhảy nhánh giữa chừng khi nhánh đang đi chạm giới hạn khớp.
Có điểm không có nghiệm, hoặc không có chuỗi nghiệm liền mạch: báo từng điểm, không ghi file, mã thoát 1.
"""
import argparse
import itertools
import math
import os
import sys
import numpy as np
from openpyxl import Workbook, load_workbook
from .thong_so_robot import A_MM, D_MM, Q_MIN_DO, Q_MAX_DO

for _s in (sys.stdout, sys.stderr):   # console Windows mặc định cp1252 không in được tiếng Việt
    if hasattr(_s, "reconfigure"):
        _s.reconfigure(encoding="utf-8", errors="replace")

HERE = os.path.dirname(os.path.abspath(__file__))
FILE_QUY_DAO = os.path.join(HERE, "chuoi_quy_dao.xlsx")
FILE_GOC = os.path.join(HERE, "chuoi_goc_thuan.xlsx")
COT_GOC = [f"q{i} (độ)" for i in range(1, 7)]
Q0_MAC_DINH = "0,90,0,0,-90,0"   # tư thế ban đầu của robot (độ), dùng để chọn nhánh nghiệm cho điểm đầu

# DH chuẩn: A_i = Rz(q_i)·Tz(d_i)·Tx(a_i)·Rx(alpha_i), offset = 0.
# Hình học được công thức IK hỗ trợ được kiểm tra trong thong_so_robot.py.
A = A_MM
D = D_MM
Q_MIN = np.radians(Q_MIN_DO)
Q_MAX = np.radians(Q_MAX_DO)
E_VAI = D[1] + D[2]                       # lệch vai
L3 = math.hypot(A[2], D[3])               # cẳng tay
PHI = math.atan2(D[3], A[2])
TWO_PI = 2.0 * math.pi


def wrap(x):
    """Góc về (-π, π]."""
    y = x - TWO_PI * math.floor((x + math.pi) / TWO_PI)
    return y + TWO_PI if y <= -math.pi else y


def rpy_sang_R(rx, ry, rz):
    """Góc (rad) quanh trục cố định x, y, z -> R = Rz·Ry·Rx."""
    cx, sx, cy, sy, cz, sz = np.cos(rx), np.sin(rx), np.cos(ry), np.sin(ry), np.cos(rz), np.sin(rz)
    return np.array([[cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
                     [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
                     [-sy, cy * sx, cy * cx]])


def rpy_sang_R_nhieu(rpy_rad):
    """(n, 3) góc rx, ry, rz (rad) -> (n, 3, 3), cùng công thức rpy_sang_R nhưng tính cả mảng một lần."""
    rx, ry, rz = np.asarray(rpy_rad, dtype=np.float64).T
    cx, sx, cy, sy, cz, sz = np.cos(rx), np.sin(rx), np.cos(ry), np.sin(ry), np.cos(rz), np.sin(rz)
    R = np.empty((len(rx), 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 0, 2] = cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx
    R[:, 1, 0], R[:, 1, 1], R[:, 1, 2] = sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx
    R[:, 2, 0], R[:, 2, 1], R[:, 2, 2] = -sy, cy * sx, cy * cx
    return R


def doc_excel(duong_dan, so_cot=6):
    """Đọc bảng số (bỏ hàng tiêu đề) -> mảng (N, so_cot)."""
    if not os.path.exists(duong_dan):
        sys.exit(f"Không thấy file {duong_dan}: chạy file trước đó để tạo")
    ws = load_workbook(duong_dan, read_only=True, data_only=True).active
    hang = [r[:so_cot] for r in ws.iter_rows(min_row=2, values_only=True) if r and r[0] is not None]
    return np.array(hang, dtype=np.float64)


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


QMIN_L, QMAX_L = Q_MIN.tolist(), Q_MAX.tolist()   # list Python: truy cập nhanh hơn mảng numpy trong vòng lặp IK


def _vao_gioi_han(q, j, q_cur):
    """Trong q, q±2π chọn giá trị nằm trong giới hạn khớp j, gần q_cur nhất; None nếu không có."""
    tot = None
    lo, hi = QMIN_L[j], QMAX_L[j]
    for k in (-1, 0, 1):
        c = q + k * TWO_PI
        if lo <= c <= hi and (tot is None or abs(c - q_cur) < abs(tot - q_cur)):
            tot = c
    return tot


def _ik_8(R, p, q_cur):
    """Lõi IK, tính bằng số Python thuần. R: 3x3 (list hoặc mảng), p: (x, y, z) mm, q_cur: 6 góc rad.
    -> (danh sách nghiệm dạng list 6 số, lý do nếu rỗng)."""
    if isinstance(R, np.ndarray):
        R = R.tolist()
    a1, a2, d1, d6 = A[0], A[1], D[0], D[5]
    xc, yc, zc = p[0] - d6 * R[0][2], p[1] - d6 * R[1][2], p[2] - d6 * R[2][2]   # tâm cổ tay
    rho2 = xc * xc + yc * yc
    h2 = rho2 - E_VAI * E_VAI
    if h2 < -1e-12:
        return [], "ngoài tầm với"
    h = math.sqrt(max(h2, 0.0))
    nghiem, vuot = [], False
    for sg in (1.0, -1.0):                               # khớp 1: hai nhánh vai
        if rho2 < 1e-24:                                 # tâm cổ tay trên trục 1: giữ θ1 theo q_cur
            th1 = q_cur[0] + (0.0 if sg > 0 else math.pi)
            c1, s1 = math.cos(th1), math.sin(th1)
        else:
            c1 = (xc * sg * h - yc * E_VAI) / rho2
            s1 = (yc * sg * h + xc * E_VAI) / rho2
            th1 = math.atan2(s1, c1)
        u, v = xc * c1 + yc * s1 - a1, zc - d1           # khớp 2, 3: bài toán 2 khâu phẳng (a2, L3)
        cb = (u * u + v * v - a2 * a2 - L3 * L3) / (2.0 * a2 * L3)
        if abs(cb) > 1.0 + 1e-12:
            continue
        cb = max(-1.0, min(1.0, cb))
        for sb in (math.sqrt(1.0 - cb * cb), -math.sqrt(1.0 - cb * cb)):   # hai nhánh khuỷu
            th3 = math.atan2(sb, cb) + PHI
            K, Ls = a2 + L3 * cb, L3 * sb
            th2 = math.atan2(v * K - u * Ls, u * K + v * Ls)
            c23, s23 = math.cos(th2 + th3), math.sin(th2 + th3)
            # R36 = R03ᵀ·R06,  R03 = [[c1·c23, s1, c1·s23], [s1·c23, -c1, s1·s23], [s23, 0, -c23]]
            r11 = c1 * c23 * R[0][0] + s1 * c23 * R[1][0] + s23 * R[2][0]
            r12 = c1 * c23 * R[0][1] + s1 * c23 * R[1][1] + s23 * R[2][1]
            r13 = c1 * c23 * R[0][2] + s1 * c23 * R[1][2] + s23 * R[2][2]
            r21 = s1 * R[0][0] - c1 * R[1][0]
            r22 = s1 * R[0][1] - c1 * R[1][1]
            r23 = s1 * R[0][2] - c1 * R[1][2]
            r33 = c1 * s23 * R[0][2] + s1 * s23 * R[1][2] - c23 * R[2][2]
            s5 = math.hypot(r13, r23)
            for sw in (1.0, -1.0):                       # hai nhánh cổ tay
                if s5 < 1e-13:                           # kỳ dị cổ tay: giữ θ4 theo q_cur
                    th4 = q_cur[3] + (0.0 if sw > 0 else math.pi)
                    c4, s4 = math.cos(th4), math.sin(th4)
                else:
                    c4, s4 = sw * r13 / s5, sw * r23 / s5
                    th4 = math.atan2(s4, c4)
                th5 = math.atan2(c4 * r13 + s4 * r23, r33)
                th6 = math.atan2(-s4 * r11 + c4 * r21, -s4 * r12 + c4 * r22)
                q = [_vao_gioi_han(wrap(t), j, q_cur[j]) for j, t in enumerate((th1, th2, th3, th4, th5, th6))]
                if any(v_ is None for v_ in q):
                    vuot = True
                else:
                    nghiem.append(q)
    if nghiem:
        return nghiem, ""
    return [], "vượt giới hạn khớp" if vuot else "ngoài tầm với"


def ik_8(R, p, q_cur):
    """IK giải tích (cổ tay cầu): R 3x3, p (mm) -> (danh sách nghiệm trong giới hạn, lý do nếu rỗng)."""
    nghiem, ly_do = _ik_8(R, p, [float(v) for v in q_cur])
    return [np.array(q) for q in nghiem], ly_do


def ik_gan_nhat(R, p, q_cur):
    """Nghiệm gần q_cur nhất (tổng |Δq| đã chuẩn hóa góc) -> (q hoặc None, lý do)."""
    qc = [float(v) for v in q_cur]
    nghiem, ly_do = _ik_8(R, p, qc)
    if not nghiem:
        return None, ly_do
    return np.array(min(nghiem, key=lambda q: sum(abs(wrap(q[j] - qc[j])) for j in range(6)))), ""


NGUONG_NHAY = math.radians(30.0)   # 1 bước mà khớp đổi hơn mức này (và hơn hẳn các bước khác) = nhảy nghiệm
PHAT_NHAY = 1e6                    # phạt mỗi lần nhảy trong quy hoạch động: luôn nặng hơn mọi đường đi liên tục


def _ung_vien(R, p, q_ref):
    """Mọi nghiệm IK trong giới hạn (tối đa 8 nhánh vai/khuỷu/cổ tay) + biến thể q±2π của khớp quay hơn 1 vòng
    (khớp 6: -360..360) -> (mảng (m, 6) hoặc None, lý do)."""
    nghiem, ly_do = _ik_8(R, p, q_ref)
    if not nghiem:
        return None, ly_do
    out = []
    for q in nghiem:
        bien = [[v] + [v + k * TWO_PI for k in (-1, 1) if QMIN_L[j] <= v + k * TWO_PI <= QMAX_L[j]]
                for j, v in enumerate(q)]
        out.extend(itertools.product(*bien))
    return np.array(out), ""


def ik_lien_tuc(Rs, Ps, q0):
    """IK cả quỹ đạo, chọn chuỗi nghiệm LIÊN TỤC (không nhảy nhánh) bằng quy hoạch động trên mọi nghiệm của mọi điểm.
    Chi phí = tổng bình phương độ đổi góc giữa 2 điểm liền nhau + PHAT_NHAY mỗi bước nhảy > NGUONG_NHAY
    + bình phương khoảng cách từ q0 tới điểm đầu. Nhờ vậy khi nhánh gần q0 nhất phải vượt giới hạn khớp ở giữa
    quỹ đạo, bộ giải chọn ngay từ đầu nhánh đi được liền mạch tới cuối, thay vì nhảy nhánh giữa chừng.
    Rs: n ma trận 3x3, Ps: n điểm (mm), q0: 6 góc rad.
    -> (Q rad (n, 6), lỗi [(chỉ số, lý do)], nhảy [(chỉ số, khớp, góc trước rad, góc sau rad)])."""
    q0 = [float(v) for v in q0]
    n = len(Ps)
    ung, loi = [], []
    for k in range(n):
        c, ly_do = _ung_vien(Rs[k], Ps[k], q0)
        if c is None:
            loi.append((k, ly_do))
        ung.append(c)
    Q = np.zeros((n, 6))
    if loi or n == 0:
        return Q, loi, []
    chi_phi = np.sum((ung[0] - q0) ** 2, axis=1)
    truoc = []
    for k in range(1, n):
        d = ung[k - 1][:, None, :] - ung[k][None, :, :]                    # (m_truoc, m_sau, 6)
        tong = chi_phi[:, None] + np.sum(d * d, axis=2) + PHAT_NHAY * (np.abs(d).max(axis=2) > NGUONG_NHAY)
        tot = np.argmin(tong, axis=0)
        truoc.append(tot)
        chi_phi = tong[tot, np.arange(len(tot))]
    i = int(np.argmin(chi_phi))
    for k in range(n - 1, -1, -1):
        Q[k] = ung[k][i]
        if k:
            i = truoc[k - 1][i]
    # Giải lại từng điểm theo điểm trước: điểm kỳ dị (cổ tay thẳng, tâm cổ tay trên trục 1) lấy góc tự do theo
    # điểm trước thay vì theo q0; vẫn giữ đúng nhánh quy hoạch động đã chọn (nghiệm gần nó nhất).
    q_cur = q0
    for k in range(n):
        nghiem, _ = _ik_8(Rs[k], Ps[k], q_cur)
        Q[k] = min(nghiem, key=lambda q: sum((a - b) ** 2 for a, b in zip(q, Q[k])))
        q_cur = Q[k].tolist()
    nhay = []
    if n > 1:
        buoc = np.abs(np.diff(Q, axis=0))
        lon = buoc.max(axis=1)
        nguong = max(NGUONG_NHAY, 5.0 * float(np.median(lon)))   # lấy mẫu thưa: mọi bước đều lớn thì không coi là nhảy
        for k in np.nonzero(lon > nguong)[0]:
            j = int(np.argmax(buoc[k]))
            # nguyên nhân thường là 1 khớp KHÁC chạm giới hạn ngay trước bước nhảy -> ghi lại để báo
            cham = [(i, g) for i in range(6) for g in (QMIN_L[i], QMAX_L[i]) if abs(Q[k, i] - g) < math.radians(5)]
            nhay.append((int(k) + 1, j, float(Q[k, j]), float(Q[k + 1, j]), cham))
    return Q, loi, nhay


def mo_ta_nhay(nhay, t=None, toi_da=6):
    """Danh sách bước nhảy nghiệm -> các dòng chữ báo lỗi (độ), kèm khớp đang sát giới hạn (nguyên nhân)."""
    dong = []
    for k, j, a, b, cham in nhay[:toi_da]:
        moc = f"điểm {k + 1}" + (f" (t = {t[k]:.3f} s)" if t is not None else "")
        ly_do = ", ".join(f"khớp {i + 1} sát giới hạn {math.degrees(g):.0f}°" for i, g in cham)
        dong.append(f"  {moc}: khớp {j + 1} nhảy {math.degrees(a):.1f}° -> {math.degrees(b):.1f}°"
                    + (f" (do {ly_do})" if ly_do else " (gần điểm kỳ dị)"))
    if len(nhay) > toi_da:
        dong.append(f"  ... và {len(nhay) - toi_da} lần khác")
    return dong


def main():
    ap = argparse.ArgumentParser(description="IK chuỗi quỹ đạo -> chuoi_goc_thuan.xlsx")
    ap.add_argument("-i", "--inp", default=FILE_QUY_DAO)
    ap.add_argument("-o", "--out", default=FILE_GOC)
    ap.add_argument("--q0", default=Q0_MAC_DINH, help="tư thế bắt đầu q1..q6 (độ), ngăn cách dấu phẩy")
    a = ap.parse_args()
    qd = doc_excel(a.inp, 7)   # cột 7 (t, s) có khi file do giao diện tinh_quy_dao tạo
    q0 = np.radians([float(s) for s in a.q0.split(",")])
    Q, loi, nhay = ik_lien_tuc(rpy_sang_R_nhieu(np.radians(qd[:, 3:6])).tolist(), qd[:, :3].tolist(), q0)
    for k, ly_do in loi:
        print(f"  Điểm {k + 1}: {ly_do}")
    if loi:   # không ghi chuỗi góc có hàng giả (dh_thuan sẽ mô phỏng sai)
        sys.exit(f"LỖI: {len(loi)}/{len(Q)} điểm không giải được, KHÔNG ghi {a.out}. "
                 "Sửa phương trình quỹ đạo hoặc góc quay rồi chạy lại.")
    if nhay:   # không có chuỗi nghiệm liền mạch: robot phải "nhảy" tư thế -> không ghi
        print("\n".join(mo_ta_nhay(nhay, qd[:, 6] if qd.shape[1] == 7 else None)))
        sys.exit(f"LỖI: không có nghiệm IK liên tục ({len(nhay)} lần nhảy nghiệm), KHÔNG ghi {a.out}. "
                 "Quỹ đạo buộc khớp vượt giới hạn hoặc đi qua điểm kỳ dị: sửa quỹ đạo / góc quay rồi chạy lại.")
    if qd.shape[1] == 7:
        ghi_excel(a.out, COT_GOC + ["t (s)"], np.column_stack([np.degrees(Q), qd[:, 6]]), "chuoi_goc")
    else:
        ghi_excel(a.out, COT_GOC, np.degrees(Q), "chuoi_goc")
    print(f"Đã giải {len(Q)}/{len(Q)} điểm -> {a.out}")


if __name__ == "__main__":
    main()
