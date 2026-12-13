"""File 3: động học thuận chuoi_goc.xlsx -> chuoi_quy_dao_thuan.xlsx + giao diện mô phỏng robot.

Chạy:  python dh_thuan.py              (ghi Excel rồi mở giao diện)
       python dh_thuan.py --khong-gui  (chỉ ghi Excel)
Excel: 100 hàng x 6 cột: x, y, z khâu 6 (mm) và rx, ry, rz (độ, quanh trục cố định x, y, z hệ gốc, R = Rz·Ry·Rx).
Giao diện (Tkinter + Matplotlib):
  - Bắt đầu / Kết thúc: nhấn lần 1 chạy, lần 2 dừng mô phỏng.   - Tạm dừng / Tiếp tục.   - Reset: về điểm đầu.
  - Thanh Tốc độ (điểm/giây), thanh Tua (kéo tới/lui theo điểm).
  - Khung "3D Robot": robot vẽ theo bảng DH thật (mm, tỉ lệ 1:1 giữa các trục).
    Khung "Quỹ đạo khâu cuối": các điểm khâu 6 đã đi qua.
  - Khung 1 vẽ hệ 0 (gốc, mũi tên lớn X0 Y0 Z0, cố định tại 0 0 0, z0 = trục quay khớp 1) và hệ trục x y z
    (đỏ, xanh lá, xanh dương) của 6 khớp theo bảng DH, ghi nhãn x1..x6, z1..z6 (z_i là trục quay của khớp i+1);
    nút "Ẩn / Hiện hệ trục khớp" để bật tắt 6 hệ khớp (hệ 0 luôn hiện).
  - Kéo chuột trái trong một khung để xoay; khung kia xoay theo cùng góc nhìn.
  - Lăn chuột (hoặc kéo chuột phải) trong một khung để phóng to / thu nhỏ khung đó; Reset trả về như ban đầu.
  - Kéo chuột giữa (hoặc bấm nút "Chuột trái: Xoay" để chuyển sang "Dịch" rồi kéo chuột trái) để dịch hệ trục x y z
    trong khung đó, đổi chỗ nhìn; Reset trả về như ban đầu.
Thông số DH lấy từ thong_so_robot.py; FK viết lại từ 01_dong_hoc/src/fk.py.
"""
import argparse
import math
import os
import sys
import time
import numpy as np
from openpyxl import Workbook, load_workbook
from thong_so_robot import A_MM, D_MM, ALPHA_DO

for _s in (sys.stdout, sys.stderr):   # console Windows mặc định cp1252 không in được tiếng Việt
    if hasattr(_s, "reconfigure"):
        _s.reconfigure(encoding="utf-8", errors="replace")

HERE = os.path.dirname(os.path.abspath(__file__))
FILE_QUY_DAO = os.path.join(HERE, "chuoi_quy_dao.xlsx")
FILE_GOC = os.path.join(HERE, "chuoi_goc.xlsx")
FILE_THUAN = os.path.join(HERE, "chuoi_quy_dao_thuan.xlsx")
COT_QUY_DAO = ["x (mm)", "y (mm)", "z (mm)", "rx (độ)", "ry (độ)", "rz (độ)"]
NHIP_MS = 40          # chu kỳ vẽ lại (ms)
TOC_DO_MAC_DINH = 10  # điểm/giây
GOC_NHIN = (25.0, -60.0)   # elev, azim mặc định

# Bảng DH chung, mm và độ: A_i = Rz(q_i)·Tz(d_i)·Tx(a_i)·Rx(alpha_i), offset = 0
A = A_MM
ALPHA = np.radians(ALPHA_DO)
D = D_MM


def fk_all(q):
    """q[6] rad -> 7 khung T_0^0 .. T_0^6 (mảng (7, 4, 4), mm)."""
    F = np.empty((7, 4, 4))
    F[0] = np.eye(4)
    for i in range(6):
        c, s, ca, sa = math.cos(q[i]), math.sin(q[i]), math.cos(ALPHA[i]), math.sin(ALPHA[i])
        Ai = np.array([[c, -s * ca, s * sa, A[i] * c],
                       [s, c * ca, -c * sa, A[i] * s],
                       [0.0, sa, ca, D[i]],
                       [0.0, 0.0, 0.0, 1.0]])
        F[i + 1] = F[i] @ Ai
    return F


def fk6_nhieu(Q):
    """(n, 6) rad -> (n, 4, 4): khung T_0^6 của từng hàng; cùng phép nhân A_1..A_6 như fk_all nhưng tính cả mảng một lần."""
    Q = np.atleast_2d(np.asarray(Q, dtype=np.float64))
    T = np.broadcast_to(np.eye(4), (len(Q), 4, 4)).copy()
    Ai = np.zeros((len(Q), 4, 4))
    Ai[:, 3, 3] = 1.0
    for i in range(6):
        c, s, ca, sa = np.cos(Q[:, i]), np.sin(Q[:, i]), math.cos(ALPHA[i]), math.sin(ALPHA[i])
        Ai[:, 0, 0], Ai[:, 0, 1], Ai[:, 0, 2], Ai[:, 0, 3] = c, -s * ca, s * sa, A[i] * c
        Ai[:, 1, 0], Ai[:, 1, 1], Ai[:, 1, 2], Ai[:, 1, 3] = s, c * ca, -c * sa, A[i] * s
        Ai[:, 2, 1], Ai[:, 2, 2], Ai[:, 2, 3] = sa, ca, D[i]
        T = T @ Ai
    return T


def fk_tat_ca_nhieu(Q):
    """(n, 6) rad -> các khung T_0^0..T_0^6 (n, 7, 4, 4), đơn vị mm."""
    Q = np.atleast_2d(np.asarray(Q, dtype=np.float64))
    frames = np.empty((len(Q), 7, 4, 4))
    frames[:, 0] = np.eye(4)
    Ai = np.zeros((len(Q), 4, 4))
    Ai[:, 3, 3] = 1.0
    for i in range(6):
        c, s, ca, sa = np.cos(Q[:, i]), np.sin(Q[:, i]), math.cos(ALPHA[i]), math.sin(ALPHA[i])
        Ai[:, 0, 0], Ai[:, 0, 1], Ai[:, 0, 2], Ai[:, 0, 3] = c, -s * ca, s * sa, A[i] * c
        Ai[:, 1, 0], Ai[:, 1, 1], Ai[:, 1, 2], Ai[:, 1, 3] = s, c * ca, -c * sa, A[i] * s
        Ai[:, 2, 1], Ai[:, 2, 2], Ai[:, 2, 3] = sa, ca, D[i]
        frames[:, i + 1] = frames[:, i] @ Ai
    return frames


def diem_robot_nhieu(Q):
    """(n, 6) rad -> các điểm gấp khúc thân robot cho toàn bộ tư thế (n, 13, 3)."""
    frames = fk_tat_ca_nhieu(Q)
    origins = frames[:, :, :3, 3]
    points = np.empty((len(frames), 13, 3))
    points[:, 0] = origins[:, 0]
    points[:, 1::2] = origins[:, :6] + np.asarray(D)[None, :, None] * frames[:, :6, :3, 2]
    points[:, 2::2] = origins[:, 1:]
    return points


def rpy_sang_R(rx, ry, rz):
    """Góc (rad) quanh trục cố định x, y, z -> R = Rz·Ry·Rx."""
    cx, sx, cy, sy, cz, sz = np.cos(rx), np.sin(rx), np.cos(ry), np.sin(ry), np.cos(rz), np.sin(rz)
    return np.array([[cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
                     [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
                     [-sy, cy * sx, cy * cx]])


def R_sang_rpy(R):
    """Ngược của rpy_sang_R -> (rx, ry, rz) rad; ry trong [-90, 90] độ. Gần ry = ±90 độ: chọn rx = 0."""
    ry = np.arctan2(-R[2, 0], np.hypot(R[0, 0], R[1, 0]))
    if np.hypot(R[0, 0], R[1, 0]) < 1e-9:
        rx, rz = 0.0, np.arctan2(-R[0, 1], R[1, 1])
    else:
        rx, rz = np.arctan2(R[2, 1], R[2, 2]), np.arctan2(R[1, 0], R[0, 0])
    # Nhiễu số quanh ±180 độ: luôn ghi +180 (cùng một tư thế) để cột góc không nhảy 360 độ
    return tuple(np.pi if v < -np.pi + 1e-6 else v for v in (rx, ry, rz))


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
    for cot in "ABCDEF":
        ws.column_dimensions[cot].width = 13
    wb.save(duong_dan)


def tinh_thuan(Q_do):
    """(N, 6) độ -> (bảng (N, 6): x, y, z mm, rx, ry, rz độ; T (N, 4, 4) mm)."""
    T = fk6_nhieu(np.radians(Q_do))
    out = np.empty((len(T), 6))
    for k, Tk in enumerate(T):
        out[k, :3] = Tk[:3, 3]
        out[k, 3:] = np.degrees(R_sang_rpy(Tk[:3, :3]))
    return out, T


def so_voi_quy_dao(T, file_qd):
    """In sai số so với file quỹ đạo gốc (nếu có, cùng số điểm)."""
    if not file_qd or not os.path.exists(file_qd):
        return
    qd = doc_excel(file_qd)
    if len(qd) != len(T):
        return
    e_p = np.linalg.norm(T[:, :3, 3] - qd[:, :3], axis=1)
    e_R = np.array([np.abs(Tk[:3, :3] - rpy_sang_R(*np.radians(h[3:]))).max() for Tk, h in zip(T, qd)])
    print(f"So với {os.path.basename(file_qd)}: sai số vị trí max {e_p.max():.2e} mm, "
          f"sai số ma trận quay max {e_R.max():.2e}; điểm lệch > 0,01 mm: {int((e_p > 0.01).sum())}")


def diem_robot(q_rad):
    """Các điểm gấp khúc của thân robot (mm) theo bảng DH: O(i-1) -> +d_i·z(i-1) -> +a_i·x(i) = O(i)."""
    F = fk_all(q_rad)
    pts = [F[0, :3, 3]]
    for i in range(1, 7):
        pts.append(F[i - 1, :3, 3] + D[i - 1] * F[i - 1, :3, 2])
        pts.append(F[i, :3, 3])
    return np.array(pts), F


def dat_khung_deu(ax, lo, hi):
    """Cùng tỉ lệ cho 3 trục: khối lập phương bao [lo, hi]."""
    c = (lo + hi) / 2.0
    r = max((hi - lo).max() / 2.0, 1.0)
    ax.set_xlim(c[0] - r, c[0] + r)
    ax.set_ylim(c[1] - r, c[1] + r)
    ax.set_zlim(c[2] - r, c[2] + r)
    ax.set_box_aspect((1, 1, 1))
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm)")
    ax.set_zlabel("Z (mm)")


def ve_ba_truc(ax, goc, dai, duoi=""):
    """Mũi tên chiều X, Y, Z (đỏ, xanh lá, xanh dương) tại điểm goc; duoi = "0": ghi X0 Y0 Z0 (hệ gốc, cố định)."""
    for v, mau, ten in ((np.eye(3)[0], "r", "X"), (np.eye(3)[1], "g", "Y"), (np.eye(3)[2], "b", "Z")):
        ax.quiver(*goc, *(v * dai), color=mau, linewidth=2, arrow_length_ratio=0.2)
        ax.text(*(goc + v * dai * 1.15), ten + duoi, color=mau, fontsize=11, fontweight="bold")


class MoPhong:
    def __init__(self, Q_do, master=None):
        """master: cửa sổ cha (tinh_quy_dao.py mở mô phỏng thành cửa sổ con); None: cửa sổ chính."""
        import tkinter as tk
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

        self.tk = tk
        self.Q = np.radians(Q_do)
        self.N = len(self.Q)
        self.duong = fk6_nhieu(self.Q)[:, :3, 3]   # vị trí khâu 6 của từng điểm (mm)
        self.pos = 0.0            # chỉ số điểm (số thực, nội suy giữa 2 điểm)
        self.dang_chay = False
        self.tam_dung = False
        self.t_truoc = None
        self.dang_dat_tua = False

        self.master = master
        self.root = tk.Tk() if master is None else tk.Toplevel(master)
        self.root.title("Mô phỏng robot 6 bậc tự do theo chuỗi góc")
        self.root.geometry("1360x800")
        self.fig = Figure(figsize=(13, 6.6), dpi=100)
        self.ax1 = self.fig.add_subplot(1, 2, 1, projection="3d")
        self.ax2 = self.fig.add_subplot(1, 2, 2, projection="3d")
        self.fig.subplots_adjust(left=0.02, right=0.98, top=0.94, bottom=0.03, wspace=0.08)
        self._dung_khung()
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.root)
        self._background = None
        self.canvas.mpl_connect("draw_event", self._ve_lai_dong)
        for ax in (self.ax1, self.ax2):
            ax.mouse_init(rotate_btn=1, pan_btn=2, zoom_btn=3)
        self.canvas.mpl_connect("motion_notify_event", self._dong_bo_goc_nhin)
        self.canvas.mpl_connect("button_release_event", self._dong_bo_goc_nhin)
        self.canvas.mpl_connect("scroll_event", self._cuon_zoom)
        self.gioi_han = {ax: (ax.get_xlim3d(), ax.get_ylim3d(), ax.get_zlim3d()) for ax in (self.ax1, self.ax2)}
        self._dung_nut()   # pack nút/thanh trượt TRƯỚC khung 3D: khi thu nhỏ cửa sổ chỉ khung 3D co lại, nút không bị mất
        self.canvas.get_tk_widget().pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        self.root.minsize(760, 520)
        self.ve(0.0)

    # ---------- dựng giao diện ----------
    def _dung_khung(self):
        pts_all = np.vstack((diem_robot_nhieu(self.Q).reshape(-1, 3),
                             np.zeros((1, 3)), self.duong))
        lo, hi = pts_all.min(0), pts_all.max(0)
        lo[2] = min(lo[2], 0.0)
        ax = self.ax1
        ax.set_title("3D Robot")
        dat_khung_deu(ax, lo - 50, hi + 50)
        ve_ba_truc(ax, np.zeros(3), 200.0, "0")   # hệ 0 (gốc): cố định tại (0, 0, 0), z0 = trục quay khớp 1
        ax.plot(*self.duong.T, color="0.7", linewidth=1, linestyle="--")
        self.l_than, = ax.plot([], [], [], color="tab:orange", linewidth=5, solid_capstyle="round", animated=True)
        self.l_khop, = ax.plot([], [], [], "o", color="k", markersize=6, animated=True)
        self.l_mui, = ax.plot([], [], [], "o", color="tab:red", markersize=7, animated=True)
        # hệ trục khớp 1..6 theo bảng DH (x đỏ, y xanh lá, z xanh dương); khâu 6 dài và đậm hơn
        self.l_he = [[ax.plot([], [], [], color=m, linewidth=2.2 if i == 6 else 1.4, animated=True)[0] for m in ("r", "g", "b")]
                     for i in range(1, 7)]
        self.t_he = [(ax.text(0, 0, 0, f"x{i}", color="r", fontsize=8, animated=True),
                      ax.text(0, 0, 0, f"z{i}", color="b", fontsize=8, animated=True))
                     for i in range(1, 7)]

        ax = self.ax2
        ax.set_title("Quỹ đạo khâu cuối")
        lo2 = np.minimum(self.duong.min(0), 0.0)   # khung luôn chứa gốc tọa độ (0, 0, 0)
        hi2 = np.maximum(self.duong.max(0), 0.0)
        dat_khung_deu(ax, lo2 - 20, hi2 + 20)
        ve_ba_truc(ax, np.zeros(3), max((hi2 - lo2).max(), 40.0) * 0.25, "0")   # hệ 0 tại (0, 0, 0)
        ax.plot(*self.duong.T, ".", color="0.8", markersize=3)
        self.l_qua, = ax.plot([], [], [], "-o", color="tab:blue", markersize=3, linewidth=1, animated=True)
        self.l_hien, = ax.plot([], [], [], "o", color="tab:red", markersize=8, animated=True)
        for ax in (self.ax1, self.ax2):
            ax.view_init(*GOC_NHIN)

    def _artists_dong(self):
        return ([(self.ax1, artist) for artist in
                 (self.l_than, self.l_khop, self.l_mui,
                  *(artist for group in self.l_he for artist in group),
                  *(artist for group in self.t_he for artist in group))]
                + [(self.ax2, self.l_qua), (self.ax2, self.l_hien)])

    def _ve_lai_dong(self, _event):
        self._background = self.canvas.copy_from_bbox(self.fig.bbox)
        self._ve_lop_dong()

    def _ve_lop_dong(self):
        if self._background is None:
            return
        self.canvas.restore_region(self._background)
        for ax, artist in self._artists_dong():
            ax.draw_artist(artist)
        self.canvas.blit(self.fig.bbox)

    def _dung_nut(self):
        tk = self.tk
        g = tk.Frame(self.root)   # hàng dưới: 2 thanh trượt; hàng trên (f_nut): các nút
        g.pack(side=tk.BOTTOM, fill=tk.X, padx=8, pady=(0, 4))
        f = tk.Frame(self.root)
        f.pack(side=tk.BOTTOM, fill=tk.X, padx=8, pady=(6, 0))
        self.b_chay = tk.Button(f, text="Bắt đầu", width=11, command=self.nhan_bat_dau)
        self.b_dung = tk.Button(f, text="Tạm dừng", width=11, command=self.nhan_tam_dung, state=tk.DISABLED)
        self.b_reset = tk.Button(f, text="Reset", width=11, command=self.nhan_reset)
        self.b_keo = tk.Button(f, text="Chuột trái: Xoay", width=15, command=self.nhan_doi_keo)
        self.b_he = tk.Button(f, text="Ẩn hệ trục khớp", width=15, command=self.nhan_an_hien_he)
        for b in (self.b_chay, self.b_dung, self.b_reset, self.b_keo, self.b_he):
            b.pack(side=tk.LEFT, padx=4)
        self.toc_mac_dinh = TOC_DO_MAC_DINH
        self.v_toc = tk.DoubleVar(value=TOC_DO_MAC_DINH)
        self.s_toc = tk.Scale(g, label="Tốc độ (điểm/giây)", from_=1, to=50, resolution=1, orient=tk.HORIZONTAL,
                              length=200, variable=self.v_toc)
        self.f_nut = f
        self.v_tua = tk.IntVar(value=1)   # số thứ tự điểm: nguyên
        self.s_tua = tk.Scale(g, label=f"Tua (điểm 1..{self.N})", from_=1, to=self.N, resolution=1,
                              orient=tk.HORIZONTAL, length=200, variable=self.v_tua, command=self.keo_tua)
        for s in (self.s_toc, self.s_tua):   # 2 thanh song song, rộng bằng nhau, giãn theo cửa sổ
            s.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=12)
        self.l_tt = tk.Label(self.root, font=("Consolas", 10), anchor="w", justify=tk.LEFT)
        self.l_tt.pack(side=tk.BOTTOM, fill=tk.X, padx=10)
        self.root.protocol("WM_DELETE_WINDOW", self.dong)

    # ---------- vẽ ----------
    def q_tai(self, pos):
        k = min(int(pos), self.N - 2) if self.N > 1 else 0
        s = pos - k
        return self.Q[k] if self.N == 1 else (1 - s) * self.Q[k] + s * self.Q[k + 1]

    def ve(self, pos):
        q = self.q_tai(pos)
        pts, F = diem_robot(q)
        self.l_than.set_data_3d(*pts.T)
        khop = pts[0::2]
        self.l_khop.set_data_3d(*khop[:-1].T)
        p6 = pts[-1]
        self.l_mui.set_data_3d([p6[0]], [p6[1]], [p6[2]])
        for i, (ls, (tx, tz)) in enumerate(zip(self.l_he, self.t_he), start=1):   # hệ trục khớp 1..6
            o, dai = F[i, :3, 3], (80.0 if i == 6 else 60.0)
            for j, l in enumerate(ls):
                e = o + F[i, :3, j] * dai
                l.set_data_3d([o[0], e[0]], [o[1], e[1]], [o[2], e[2]])
            tx.set_position_3d(o + F[i, :3, 0] * dai * 1.15)
            tz.set_position_3d(o + F[i, :3, 2] * dai * 1.15)
        n_qua = int(pos) + 1
        qua = np.vstack([self.duong[:n_qua], p6])
        self.l_qua.set_data_3d(*qua.T)
        self.l_hien.set_data_3d([p6[0]], [p6[1]], [p6[2]])
        self.l_tt.config(text="q (độ) = " + "  ".join(f"{v:8.2f}" for v in np.degrees(q))
                         + f"   khâu 6 (mm) = ({p6[0]:.1f}, {p6[1]:.1f}, {p6[2]:.1f})")
        self.dang_dat_tua = True
        self.v_tua.set(int(round(pos)) + 1)   # thanh tua chỉ hiện số nguyên; bên trong vẫn chạy mượt giữa 2 điểm
        self.dang_dat_tua = False
        if self._background is None:
            self.canvas.draw_idle()
        else:
            self._ve_lop_dong()

    def _dong_bo_goc_nhin(self, ev):
        """Khung đang kéo xoay -> khung kia cùng elev, azim, roll."""
        if ev.inaxes not in (self.ax1, self.ax2) or (ev.name == "motion_notify_event" and ev.button is None):
            return
        src = ev.inaxes
        dst = self.ax2 if src is self.ax1 else self.ax1
        dst.view_init(elev=src.elev, azim=src.azim, roll=getattr(src, "roll", 0.0))
        self.canvas.draw_idle()

    def nhan_an_hien_he(self):
        """Ẩn / hiện 6 hệ trục khớp ở khung 1."""
        hien = self.b_he.cget("text").startswith("Hiện")
        for ls, ts in zip(self.l_he, self.t_he):
            for a in (*ls, *ts):
                a.set_visible(hien)
        self.b_he.config(text="Ẩn hệ trục khớp" if hien else "Hiện hệ trục khớp")
        self.canvas.draw_idle()

    def nhan_doi_keo(self):
        """Đổi việc của chuột trái: xoay góc nhìn <-> dịch (kéo) hệ trục. Chuột giữa luôn dịch."""
        dich = self.b_keo.cget("text").endswith("Xoay")
        for ax in (self.ax1, self.ax2):
            ax.mouse_init(rotate_btn=[] if dich else 1, pan_btn=[1, 2] if dich else 2, zoom_btn=3)
        self.b_keo.config(text="Chuột trái: Dịch" if dich else "Chuột trái: Xoay")

    def _cuon_zoom(self, ev):
        """Lăn chuột trong một khung: lên = phóng to, xuống = thu nhỏ (quanh tâm khung)."""
        ax = ev.inaxes
        if ax not in (self.ax1, self.ax2):
            return
        k = 0.85 if ev.button == "up" else 1 / 0.85
        for lay, dat in ((ax.get_xlim3d, ax.set_xlim3d), (ax.get_ylim3d, ax.set_ylim3d),
                         (ax.get_zlim3d, ax.set_zlim3d)):
            lo, hi = lay()
            c, r = (lo + hi) / 2.0, (hi - lo) / 2.0 * k
            dat(c - r, c + r)
        self.canvas.draw_idle()

    # ---------- nút và thanh trượt ----------
    def nhan_bat_dau(self):
        tk = self.tk
        if not self.dang_chay:
            if self.pos >= self.N - 1:
                self.pos = 0.0
            self.dang_chay, self.tam_dung = True, False
            self.t_truoc = time.perf_counter()
            self.b_chay.config(text="Kết thúc")
            self.b_dung.config(text="Tạm dừng", state=tk.NORMAL)
            self.root.after(NHIP_MS, self.nhip)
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
        self.ket_thuc()
        self.pos = 0.0
        self.v_toc.set(self.toc_mac_dinh)
        for ax in (self.ax1, self.ax2):
            ax.view_init(*GOC_NHIN, roll=0.0)
            xl, yl, zl = self.gioi_han[ax]   # bỏ phóng to / thu nhỏ
            ax.set_xlim3d(xl)
            ax.set_ylim3d(yl)
            ax.set_zlim3d(zl)
        self.ve(0.0)

    def keo_tua(self, _v):
        if self.dang_dat_tua or int(self.v_tua.get()) == int(round(self.pos)) + 1:
            return   # giá trị do chính ve() đặt (Tk có thể gọi lại trễ): không kéo pos về số nguyên
        self.pos = min(max(float(self.v_tua.get()) - 1.0, 0.0), self.N - 1.0)
        self.t_truoc = time.perf_counter()
        self.ve(self.pos)

    def toc_diem_giay(self):
        return self.v_toc.get()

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
            self.root.after(NHIP_MS, self.nhip)

    def dong(self):
        self.dang_chay = False
        if self.master is None:
            self.root.quit()
        self.root.destroy()

    def chay(self):
        self.root.mainloop()


def main():
    ap = argparse.ArgumentParser(description="FK chuỗi góc -> chuoi_quy_dao_thuan.xlsx + giao diện mô phỏng")
    ap.add_argument("-i", "--inp", default=FILE_GOC)
    ap.add_argument("-o", "--out", default=FILE_THUAN)
    ap.add_argument("--qd", default=None, help="file quỹ đạo gốc để in sai số (mặc định: chuoi_quy_dao.xlsx "
                    "khi -i là chuoi_goc.xlsx mặc định)")
    ap.add_argument("--khong-gui", action="store_true", help="chỉ ghi Excel, không mở giao diện")
    a = ap.parse_args()
    if a.qd is None and os.path.abspath(a.inp) == os.path.abspath(FILE_GOC):
        a.qd = FILE_QUY_DAO
    Q_do = doc_excel(a.inp)
    bang, T = tinh_thuan(Q_do)
    ghi_excel(a.out, COT_QUY_DAO, bang, "chuoi_quy_dao_thuan")
    print(f"Đã tính FK {len(bang)} điểm -> {a.out}")
    so_voi_quy_dao(T, a.qd)
    if not a.khong_gui:
        MoPhong(Q_do).chay()


if __name__ == "__main__":
    main()
