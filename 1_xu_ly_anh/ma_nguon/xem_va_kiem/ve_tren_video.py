"""Vẽ kết quả của các bước lên chính khung hình của video. Chỉ đọc file các bước đã ghi, không tính lại và không sửa file nào.

  Canh        cảnh đầy đủ sau khi xong các bước: ve(anh, so_khung, lop) → ảnh 1680 × 720 (video 1280 × 720 bên trái, bảng số bên phải)
  BangSong    cảnh trong lúc đang chạy bước 1 đến 3: khung hình đang đọc, tem và trục bút vừa đo, danh sách 12 bước

Chiếu điểm 3D lên ảnh bằng mô hình máy ảnh lỗ kim có méo ống kính [2], tức là ngược lại với phép đo ở bước 2. Hình vẽ trùng vật thật thì số đo đúng."""
from __future__ import annotations
from pathlib import Path
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation
from ma_nguon.dung_chung.chung import GIAY_MM, THONG_SO, doc_anh, doc_csv, doc_json
from ma_nguon.xem_va_kiem import tam_xoay as tx

RONG, CAO, BEN = 1280, 720, 400
LOP = {"giay": "Tờ giấy, hệ trục (bước 3)", "tem": "Khối mã, trục bút (bước 2)", "net": "Nét theo thứ tự viết (bước 4-6)", "muc": "Chỗ trục cán cắt giấy (bước 5)", "tam": "Tâm xoay và vệt mực tính được"}
MAU_NET = [(60, 60, 230), (230, 130, 30), (40, 160, 40), (200, 60, 200), (30, 170, 220)]      # BGR
LUC, VANG, DUONG, DO, TIM, CAM = (90, 220, 60), (0, 215, 255), (235, 160, 40), (50, 40, 220), (220, 60, 170), (0, 130, 255)


def _phong(co: int) -> ImageFont.FreeTypeFont:
    for t in ("segoeui.ttf", "arial.ttf", "DejaVuSans.ttf", "LiberationSans-Regular.ttf"):
        try:
            return ImageFont.truetype(t, co)
        except OSError:
            continue
    return ImageFont.load_default(co)


PHONG = {c: _phong(c) for c in (13, 15, 18)}


def chu_len(anh: np.ndarray, dong: list) -> None:
    """dong: [(x, y, chữ, cỡ, màu BGR)]. Vẽ bằng Pillow vì OpenCV không có dấu tiếng Việt."""
    if not dong:
        return
    x0, y0 = max(min(d[0] for d in dong) - 2, 0), max(min(d[1] for d in dong) - 2, 0); y1 = min(max(d[1] + d[3] + 8 for d in dong), anh.shape[0]); x1 = min(max(d[0] + int(PHONG[d[3]].getlength(d[2])) + 4 for d in dong), anh.shape[1])
    if x1 <= x0 or y1 <= y0:
        return
    im = Image.fromarray(anh[y0:y1, x0:x1, ::-1].copy()); v = ImageDraw.Draw(im)
    for x, y, t, c, m in dong:
        v.text((x - x0, y - y0), t, font=PHONG[c], fill=tuple(int(q) for q in m[::-1]))
    anh[y0:y1, x0:x1] = np.asarray(im)[:, :, ::-1]


def _nen(anh: np.ndarray) -> tuple[np.ndarray, float]:
    """Khung trống 1680 × 720, video thu vừa khít bên trái. Trả thêm tỉ lệ thu."""
    h, w = anh.shape[:2]; k = min(RONG / w, CAO / h); n = np.full((CAO, RONG + BEN, 3), 250, np.uint8); a = cv2.resize(anh, (round(w * k), round(h * k)), interpolation=cv2.INTER_AREA); n[:a.shape[0], :a.shape[1]] = a
    return n, k


def _i(p) -> tuple:
    return tuple(int(round(float(q) * 8)) for q in p)


def _duong(n, uv, mau, day=2, kin=False) -> None:
    uv = np.asarray(uv, float)
    if len(uv) > 1 and np.isfinite(uv).all() and np.abs(uv).max() < 1e5:
        cv2.polylines(n, [np.round(uv * 8).astype(np.int32)], kin, mau, day, cv2.LINE_AA, 3)


def _cham(n, p, mau, r=6, dac=True) -> None:
    if np.isfinite(p).all() and np.abs(p).max() < 1e5:
        cv2.circle(n, _i(p), r * 8, (255, 255, 255), 4 if not dac else -1, cv2.LINE_AA, 3); cv2.circle(n, _i(p), (r - (0 if not dac else 2)) * 8, mau, 2 if not dac else -1, cv2.LINE_AA, 3)


class Canh:
    def __init__(self, d: Path, chu: str):
        self.chu, self.d = chu, d; P, ts, g = doc_csv(d / "02_tu_the_but.csv"), doc_json(d / "02_thong_so.json"), doc_json(d / "03_giay.json")
        self.P, self.K, self.meo = P, np.array(ts["may_quay"]["K"], float), np.array(ts["may_quay"]["meo"], float).ravel(); self.G, self.O = np.array(g["truc_X_Y_Z_trong_he_may_quay"], float), np.array(g["tam_giay_trong_he_may_quay_mm"], float)
        self.n = len(P["khung"]); self.co = np.isfinite(P["qx"]) & np.isfinite(P["x_mm"]); self.Rc = np.full((self.n, 3, 3), np.nan); self.Rc[self.co] = Rotation.from_quat(np.column_stack([P[k][self.co] for k in ("qx", "qy", "qz", "qw")])).as_matrix()
        self.pc = np.column_stack([P[k] for k in ("x_mm", "y_mm", "z_mm")]); self.mui, self.cob, self.truot = ts["mui_but_trong_khoi_ma_mm"][2], ts["co_but_trong_khoi_ma_mm"][2], float(ts["khoi_ma_truot_mm"])
        m = doc_json(THONG_SO / "khoi_ma_24_mat.json"); self.tem = np.array([x["corners_3d_list_mm"] for x in m["markers"]], float); self.phap = np.array([x["normal"] for x in m["markers"]], float); self.giua = np.array([x["center_mm"] for x in m["markers"]], float)
        self.diem = {t: (self.pc + self.Rc[:, :, 2] * z - self.O) @ self.G.T for t, z in (("day_khoi", 0.0), ("co_but", self.cob), ("tam_xoay", tx.Z_TAM_MM + self.truot), ("mui_but", self.mui))}      # hệ giấy, mm
        B = doc_csv(d / "05_but_tren_giay.csv"); self.Rb = self.G @ self.Rc @ np.diag([1.0, -1.0, -1.0]); q = np.isfinite(B["roll_do"])      # khung chưa có góc thì chỉ lật trục Z của khối mã
        self.Rb[q] = Rotation.from_euler("ZYX", np.column_stack([B[k][q] for k in ("yaw_do", "pitch_do", "roll_do")]), degrees=True).as_matrix()
        w, h = GIAY_MM / 2; self.vien = self.anh_cua([[-w, -h, 0], [w, -h, 0], [w, h, 0], [-w, h, 0]]); self.truc = self.anh_cua([[0, 0, 0], [40, 0, 0], [0, 40, 0]])
        self.B = doc_csv(d / "05_but_tren_giay.csv"); self.cham = self.B["cham_giay"] > 0.5; self.net = [np.array(n, float)[:, :2] for n in doc_json(d / "06_thu_tu_net.json")["net"]]; self.net_uv = [self.anh_cua(np.column_stack([q, np.zeros(len(q))])) for q in self.net]
        # tâm xoay, vệt mực tính được, và bút đang ở đâu trên nét
        v = tx.nap(d); self.vet = np.full((self.n, 2), np.nan); self.tam = np.full((self.n, 2), np.nan); self.toi = np.full(self.n, -1)
        if v is not None:
            from ma_nguon.giai_doan_3_don_gian.b08_don_gian_goc import ghep_khung
            c = tx.hinh_chieu(v, tx.Z_TAM_MM + self.truot); m = tx.vet_keo(c, v["moi"]); self.tam[v["khung"]], self.vet[v["khung"]] = c, m; Q = np.vstack(self.net); b = np.zeros(2)
            buoc = max(1, len(Q) // 900); q = Q[::buoc]
            for _ in range(4):
                k = ghep_khung(m + b, q, 6.0); b = b + np.median(q[k] - m - b, axis=0)
            self.toi[v["khung"]] = np.minimum(k * buoc, len(Q) - 1)
        self.toi = np.maximum.accumulate(self.toi); het = np.flatnonzero(self.cham)
        if len(het):                                                    # nhấc bút lần cuối rồi thì vẽ trọn nét
            self.toi[het[-1] + 1:] = sum(map(len, self.net)) - 1
        f = d / "12_kiem_tra.json"; self.kt = doc_json(f) if f.is_file() else None; f = d / "12_truc_but.json"; self.tx = doc_json(f) if f.is_file() else {}
        # ảnh giấy đã nắn cho bảng bên phải, 1 mm = 1,45 điểm ảnh
        self.kg = 1.45; a = cv2.resize(doc_anh(d / "03_giay.png"), (round(GIAY_MM[0] * self.kg), round(GIAY_MM[1] * self.kg)), interpolation=cv2.INTER_AREA); self.giay = cv2.cvtColor((255 - (255 - a.astype(int)) * 2 // 5).astype(np.uint8), cv2.COLOR_GRAY2BGR)
        self.robot = []
        if (d / "08_goc_but.csv").is_file() and (d / "07_net_don_gian.json").is_file():
            N7, B8 = doc_json(d / "07_net_don_gian.json"), doc_csv(d / "08_goc_but.csv"); X = np.column_stack([B8["x_mm"], B8["y_mm"]]) / N7["ti_le"] + np.array(N7["tam_mm"], float); self.robot = [X[B8["net"] == n] for n in np.unique(B8["net"])]

    def ghi_diem(self, f: Path) -> None:
        """Bốn điểm trên trục cán, cùng một hệ giấy (X sang phải, Y lên trên, Z lên khỏi giấy, mm): tâm đáy khối mã, cổ bút, tâm xoay, mũi bút."""
        from ma_nguon.dung_chung.chung import ghi_csv
        cot = {"khung": self.P["khung"].astype(int), "t_s": self.P["t_s"], "do_duoc": self.P["do_duoc"] > .5, "cham_giay": self.cham}
        for t, X in self.diem.items():
            cot.update({f"{t}_{q}_mm": X[:, j] for j, q in enumerate("xyz")})
        ghi_csv(f, cot, 3)

    def anh_cua(self, X) -> np.ndarray:
        """Điểm trong hệ giấy (mm) → điểm ảnh của video."""
        return cv2.projectPoints(np.asarray(X, float).reshape(-1, 3) @ self.G + self.O, np.zeros(3), np.zeros(3), self.K, self.meo)[0].reshape(-1, 2)

    def anh_khoi(self, i: int, X) -> np.ndarray:
        """Điểm trong hệ khối mã ở khung hình i → điểm ảnh của video."""
        return cv2.projectPoints(np.asarray(X, float).reshape(-1, 3) @ self.Rc[i].T + self.pc[i], np.zeros(3), np.zeros(3), self.K, self.meo)[0].reshape(-1, 2)

    def o_giay(self, xy) -> np.ndarray:
        q = np.asarray(xy, float).reshape(-1, 2); return np.column_stack([(q[:, 0] + GIAY_MM[0] / 2) * self.kg, (GIAY_MM[1] / 2 - q[:, 1]) * self.kg])

    def ve(self, anh: np.ndarray, i: int, lop=None) -> np.ndarray:
        lop = set(LOP) if lop is None else set(lop); n, k = _nen(anh); i = min(max(i, 0), self.n - 1); chu = []; L = [len(q) for q in self.net]; dau = np.r_[0, np.cumsum(L)]
        if "giay" in lop:
            _duong(n, self.vien * k, DUONG, 2, True); o = self.truc * k
            for q, t in ((1, "X giấy"), (2, "Y giấy")):
                cv2.arrowedLine(n, tuple(np.round(o[0]).astype(int)), tuple(np.round(o[q]).astype(int)), DO, 2, cv2.LINE_AA, tipLength=.14); e = o[q] + (o[q] - o[0]) / max(np.linalg.norm(o[q] - o[0]), 1) * 14; chu.append((int(e[0]) - 22, int(e[1]) - 10, t, 13, DO))
        if "net" in lop:
            for j, uv in enumerate(self.net_uv):
                e = min(max(self.toi[i] - dau[j] + 1, 0), L[j])
                if e > 1:
                    _duong(n, uv[:e] * k, MAU_NET[j % 5], 3); _cham(n, uv[0] * k, MAU_NET[j % 5], 7); chu.append((int(uv[0][0] * k) + 9, int(uv[0][1] * k) - 20, str(j + 1), 18, MAU_NET[j % 5]))
        co = bool(self.co[i])
        if co and "tem" in lop:
            nhin = self.giua @ self.Rc[i].T + self.pc[i]; huong = -(nhin * (self.phap @ self.Rc[i].T)).sum(1) / np.linalg.norm(nhin, axis=1)
            for q in np.flatnonzero(huong > .25):
                _duong(n, self.anh_khoi(i, self.tem[q]) * k, LUC, 1, True)
            t = self.anh_khoi(i, [[0, 0, 0], [0, 0, self.cob], [0, 0, self.mui]]) * k; t = np.vstack([t, self.anh_cua(self.diem["day_khoi"][i] + 24 * self.Rb[i].T) * k]); _duong(n, t[:2], VANG, 2); _duong(n, t[1:3], CAM, 2); _cham(n, t[1], VANG, 5)
            for q, m, ten in ((3, DO, "X"), (4, LUC, "Y"), (5, DUONG, "Z")):      # hệ trục của bút đúng như Roll Pitch Yaw gửi robot: gốc O ở tâm đáy khối, Z hướng ra mũi bút
                _duong(n, [t[0], t[q]], (255, 255, 255), 5); _duong(n, [t[0], t[q]], m, 3); chu.append((int(t[q][0]) + 4, int(t[q][1]) - 9, ten, 13, m))
            _cham(n, t[0], (30, 30, 30), 6); chu.append((int(t[0][0]) + 9, int(t[0][1]) + 2, "O", 15, (30, 30, 30)))
        if self.cham[i] and "muc" in lop:
            _cham(n, self.anh_cua([[self.B["muc_x_mm"][i], self.B["muc_y_mm"][i], 0]])[0] * k, DO, 7, False)
        if co and "tam" in lop and np.isfinite(self.tam[i]).all():
            q = self.anh_cua([[*self.tam[i], 0], [*self.vet[i], 0]]) * k; c = self.anh_khoi(i, [[0, 0, tx.Z_TAM_MM + self.truot]])[0] * k; _duong(n, [c, q[0]], TIM, 1); _duong(n, q, TIM, 2); _cham(n, c, TIM, 5); cv2.drawMarker(n, tuple(np.round(q[1]).astype(int)), (255, 255, 255), cv2.MARKER_CROSS, 20, 4, cv2.LINE_AA); cv2.drawMarker(n, tuple(np.round(q[1]).astype(int)), TIM, cv2.MARKER_CROSS, 18, 2, cv2.LINE_AA)
        # chú thích màu ngay trên video
        ghi = [("giay", DUONG, "tờ giấy A4, trục X Y"), ("tem", LUC, "khối mã, gốc O ở tâm đáy, Z ra mũi"), ("tem", VANG, "trục cán, cổ bút"), ("muc", DO, "chỗ trục cán cắt giấy"), ("tam", TIM, "tâm xoay, + là vệt mực tính được"), ("net", MAU_NET[0], "nét đã viết, số thứ tự")]; ghi = [g for g in ghi if g[0] in lop]
        if ghi:
            cao = 22 * len(ghi) + 10; o = n[8:8 + cao, 8:330]; o[:] = cv2.addWeighted(o, .3, np.full_like(o, 255), .7, 0)
            for j, (_, m, t) in enumerate(ghi):
                cv2.line(n, (16, 24 + 22 * j), (40, 24 + 22 * j), m, 4, cv2.LINE_AA); chu.append((48, 14 + 22 * j, t, 15, (30, 30, 30)))
        self._ben(n, i, chu); chu_len_nhieu(n, chu); return n

    def _ben(self, n, i, chu) -> None:
        X = RONG + 14; den, xam = (30, 30, 30), (110, 110, 110); chu.append((X, 8, f"Chữ {self.chu}   khung {i}/{self.n - 1}   {self.P['t_s'][i]:.2f} s".replace(".", ","), 18, den)); g = self.giay.copy()
        for q in self.robot:
            _duong(g, self.o_giay(q), (40, 40, 40), 1)
        dau = np.r_[0, np.cumsum([len(q) for q in self.net])]
        for j, q in enumerate(self.net):
            e = min(max(self.toi[i] - dau[j] + 1, 0), len(q))
            if e > 1:
                _duong(g, self.o_giay(q[:e]), MAU_NET[j % 5], 2)
        if np.isfinite(self.vet[i]).all():
            _duong(g, self.o_giay([self.tam[i], self.vet[i]]), TIM, 1); _cham(g, self.o_giay(self.vet[i])[0], TIM, 4)
        h, w = g.shape[:2]; y0, x0 = 38, RONG + (BEN - w) // 2; n[y0:y0 + h, x0:x0 + w] = g; cv2.rectangle(n, (x0 - 1, y0 - 1), (x0 + w, y0 + h), (190, 190, 190), 1); y = y0 + h + 8; B, s = self.B, lambda x, c=1: "–" if not np.isfinite(x) else f"{x:.{c}f}".replace("-", "−").replace(".", ",")
        tt = "đang chạm giấy" if self.cham[i] else "nhấc bút"; do = self.P["do_duoc"][i] > .5
        for t, m in ((f"Tư thế bút: {'đo được' if do else 'không đo được'}, {int(self.P['so_ma'][i])} tem, sai số {s(self.P['sai_so_px'][i], 2)} px", den if do else DO),
                     ("Đáy khối O:  X {}  Y {}  Z {} mm".format(*(s(q) for q in self.diem["day_khoi"][i])), den), (f"Mũi bút:  X {s(B['x_mm'][i])}  Y {s(B['y_mm'][i])}  Z {s(B['z_mm'][i])} mm", den), (f"Roll {s(B['roll_do'][i])}  Pitch {s(B['pitch_do'][i])}  Yaw {s(B['yaw_do'][i])} độ", den), (f"Nghiêng {s(B['nghieng_do'][i])} độ, {tt}", den)):
            chu.append((X, y, t, 15, m)); y += 22
        y += 4
        if self.tx.get("du_tam_xoay_mm") is not None:
            chu.append((X, y, f"Lệch vết mực: trục cắt giấy {s(self.tx['du_truc_cat_giay_mm'], 1)}, tâm xoay {s(self.tx['du_tam_xoay_mm'], 1)} mm", 13, xam)); y += 19
        if self.kt:
            q = self.kt["thong_tin"]; dat = self.kt["ket_luan"] == "ĐẠT"; chu.append((X, y, f"Bước 12: {self.kt['ket_luan']}", 18, (60, 140, 40) if dat else DO)); y += 26
            chu.append((X, y, f"phủ mực {s(q['phu_muc_%'])} %, tràn {s(q['tran_%'])} %, robot viết {s(q['thoi_gian_s'])} s (tính)", 13, xam)); y += 19
        chu.append((X, y, "Đường đen mảnh: nét robot sẽ viết, phóng về cỡ trên giấy", 13, xam)); cv2.rectangle(n, (RONG, CAO - 8), (RONG + BEN, CAO), (225, 225, 225), -1); cv2.rectangle(n, (RONG, CAO - 8), (RONG + int(BEN * i / max(self.n - 1, 1)), CAO), DUONG, -1)


def chu_len_nhieu(n, chu) -> None:
    """Gom chữ theo vùng để mỗi khung hình chỉ chuyển ảnh vài lần."""
    chu_len(n, [c for c in chu if c[0] >= RONG])
    chu_len(n, [c for c in chu if c[0] < 333 and c[1] < 150])
    for c in chu:
        if c[0] < RONG and not (c[0] < 333 and c[1] < 150):
            chu_len(n, [c])


class BangSong:
    """Cảnh lúc các bước đang chạy."""
    def __init__(self, chu: str, ten_video: str, ten_buoc: dict):
        self.chu, self.ten_video, self.ten = chu, ten_video, ten_buoc; self.tt = {b: ("", "") for b in ten_buoc}; self.tin = ""; self.nen = np.full((CAO, RONG + BEN, 3), 250, np.uint8)

    def buoc(self, b: int, trang_thai: str, ghi: str = "") -> np.ndarray:
        self.tt[b] = (trang_thai, ghi); return self.ghep()

    def khung(self, anh: np.ndarray, tin: str = "", tem=None, uv=None) -> np.ndarray:
        n, k = _nen(anh); self.tin = tin
        for c in (tem or {}).values():
            _duong(n, np.asarray(c, float).reshape(-1, 2) * k, LUC, 2, True)
        if uv is not None:
            q = np.asarray(uv, float) * k; _duong(n, q[:2], VANG, 2); _duong(n, q[1:], CAM, 2); _cham(n, q[1], VANG, 5)
        self.nen = n; return self.ghep()

    def ghep(self) -> np.ndarray:
        n = self.nen.copy(); n[:, RONG:] = 250; X = RONG + 14; chu = [(X, 8, f"Chữ {self.chu}", 18, (30, 30, 30)), (X, 34, self.ten_video[:44], 13, (110, 110, 110)), (X, 62, "12 bước đang chạy:", 15, (30, 30, 30))]
        for j, (b, t) in enumerate(self.ten.items()):
            s, g = self.tt[b]; m = {"xong": (60, 140, 40), "chay": (200, 90, 20), "loi": DO}.get(s, (150, 150, 150)); y = 92 + 38 * j; cv2.circle(n, (X + 7, y + 10), 6, m, -1 if s else 1, cv2.LINE_AA); chu += [(X + 22, y, f"{b}. {t}", 15, m), (X + 22, y + 18, g[:58], 13, (110, 110, 110))]
        chu.append((X, CAO - 30, self.tin[:56], 13, (110, 110, 110))); chu_len(n, chu); return n
