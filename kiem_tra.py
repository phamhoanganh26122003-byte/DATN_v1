"""Kiểm cả thư mục theo đúng thứ tự xử lý: dữ liệu vào → xử lý ảnh → tool → LQG → log robot thật → STM32 → sắp xếp thư mục.

    python kiem_tra.py            kiểm nhanh, 6 chữ (khoảng 1 phút)
    python kiem_tra.py --het      cả 34 chữ và dấu (khoảng 3 phút)
    python kiem_tra.py --tu HOA   thử phần tool với từ khác

Mỗi dòng nói đã so cái gì với cái gì. Không mở cổng COM, không nạp firmware, không nối robot. File tạm nằm trong thư mục tạm của máy và tự xóa;
chỉ ghi một file nhỏ: KET_QUA_KIEM_TRA.txt."""
from __future__ import annotations
import argparse, hashlib, json, os, platform, re, shutil, subprocess, sys, tempfile, time
from pathlib import Path

sys.dont_write_bytecode = True
for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(k, "1")
os.environ.setdefault("MPLBACKEND", "Agg"); os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
G = Path(__file__).resolve().parent
VAO, ANH, TOOL, LQG, STM = (G / x for x in ("0_du_lieu_vao", "1_xu_ly_anh", "2_tool_dieu_khien", "3_lqg_moi", "4_stm32"))
FW = STM / "firmware_stm32_khu_gon"
sys.path[:0] = [str(ANH), str(TOOL), str(LQG / "code")]
LECH_LUU = {"thoi_gian_s": 0.3, "phu_muc_%": 1.0, "tran_%": 1.0}      # giây, %: lựa chọn. Cùng một máy thì trùng; giữa Windows và Linux đo được lệch nhiều nhất 0,06 giây và 0,63 % (34 chữ, 29/12/2026)
LECH_MAY = 0.3              # mm hoặc độ: lựa chọn. Lệch lớn nhất đo được giữa hai kiểu CPU là 0,12 (34 chữ)
DONG: list[str] = []; HONG: list[str] = []


def noi(s: str = "") -> None:
    print(s, flush=True); DONG.append(s)


def muc(ten: str) -> None:
    noi(); noi(ten); noi("-" * len(ten))


def ket(dk, ten: str, ct: str = "") -> bool:
    dk = bool(dk); noi(f"  {'ĐẠT ' if dk else 'HỎNG'}  {ten}" + (f": {ct}" if ct else ""))
    if not dk: HONG.append(ten)
    return dk


def lech_chu(a, b) -> float:
    """Độ lệch lớn nhất giữa hai bản của một chữ (mm; góc tính 1° như 1 mm). Đường nét so theo khoảng cách tới đường kia, độ ấn và góc so theo phần quãng đường,
    vì bước 6 là phép tối ưu: máy tính khác nhau ra lệch cỡ 0,1 mm và có thể hơn kém nhau một điểm."""
    import numpy as np
    A, B = (np.asarray(x["xy_read"], float) for x in (a, b))
    if abs(len(A) - len(B)) > 5: return 9e9
    def xa(P, Q):                                                   # từ từng điểm của P tới đường gấp khúc Q
        u, v = Q[:-1], np.diff(Q, axis=0); t = np.clip(((P[:, None] - u) * v).sum(2) / np.maximum((v ** 2).sum(1), 1e-12), 0, 1); return np.linalg.norm(P[:, None] - u - t[..., None] * v, axis=2).min(1).max()
    s = lambda P: np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))] / np.linalg.norm(np.diff(P, axis=0), axis=1).sum(); sa, sb = s(A), s(B); r = [xa(A, B), xa(B, A)]
    for k in ("z_abs", "rpy_deg"):
        x, y = (np.asarray(q[k], float).reshape(len(q[k]), -1) for q in (a, b)); y = np.degrees(np.unwrap(np.radians(y), axis=0)) if k == "rpy_deg" else y
        for i in range(x.shape[1]):
            d = x[:, i] - np.interp(sa, sb, y[:, i]); r.append(np.abs((d + 180) % 360 - 180 if k == "rpy_deg" else d).max())
    return float(max(r))


def bo_qua(ten: str, ly: str) -> None:
    noi(f"  BỎ QUA  {ten}: {ly}")


def sha(p: Path, chuan_dong: bool = False) -> str:
    b = p.read_bytes(); return hashlib.sha256(b.replace(b"\r\n", b"\n") if chuan_dong else b).hexdigest()


def so(x, n=2) -> str:
    return f"{x:.{n}f}".replace(".", ",")


# ---------------------------------------------------------------- 0
def buoc_0() -> None:
    from ma_nguon.dung_chung import chung as c, tim_video
    muc("0. DỮ LIỆU VÀO")
    v = tim_video.danh_sach(); ket(set(v) == set(c.CHU), "Danh sách video đủ 34 chữ và dấu", f"{len(v)} dòng, {so(sum(int(r['dung_luong_byte']) for r in v.values()) / 1e9)} GB")
    thieu = [str(f.relative_to(VAO)) for x in c.CHU for f in (c.file_thu_tu(x), VAO / "anh_tu_video" / f"{c.ten_tep(x)}.jpg") if not f.is_file()] + [f for f in ("may_quay", "khoi_ma_24_mat", "kich_thuoc_but", "nguong_do", "cach_dat_may_quay") if not (c.THONG_SO / f"{f}.json").is_file()]
    ket(not thieu, "Đủ thông số đo, thứ tự nét và ảnh của 34 video", "thiếu " + ", ".join(thieu[:4]) if thieu else "")
    co = tim_video.tim_het(); n = sum(p is not None for p in co.values())
    if n: ket(n == len(co), "Video gốc trên máy đúng dung lượng ghi trong danh sách", f"{n}/{len(co)}, ở {next(p for p in co.values() if p).parent}")
    else: bo_qua("Video gốc", "không thấy trên máy này; xem 0_du_lieu_vao/DOC_TRUOC.md. Các bước sau dùng số đo đã lấy từ video")


# ---------------------------------------------------------------- 1
def buoc_1(ds: list[str], tam: Path) -> None:
    import numpy as np
    from ma_nguon.dung_chung import chung as c, chuoi as cc
    muc(f"1. XỬ LÝ ẢNH: chạy lại bước 4 đến 12 cho {len(ds)} chữ")
    thieu = [c.ten_tep(x) for x in c.CHU if not all((c.KET_QUA / c.ten_tep(x) / f).is_file() for b in range(1, 13) for f in c.RA[b])]; ket(not thieu, "34 chữ và dấu có đủ file của 12 bước trong ket_qua", "thiếu ở " + ", ".join(thieu[:5]) if thieu else "")
    P = np.load(TOOL / "xu_ly_net_chu" / "data" / "chu_hoan_thien.npz"); J = json.loads((TOOL / "xu_ly_net_chu" / "data" / "chu_hoan_thien.json").read_text("utf-8")); vt = {c.chuan(t): i for i, t in enumerate(J["thu_tu"])}
    dat, lech_tool, lech_bang, lech_so, t0 = [], 0.0, [], dict.fromkeys(LECH_LUU, 0.0), time.time()
    for x in ds:
        k = cc.mot_chu(x, 4, 12, ra=tam, noi=lambda *a: None); d = tam / c.ten_tep(x); kq = c.doc_json(d / "12_kiem_tra.json"); tt = kq["thong_tin"]; mau = c.doc_json(c.KET_QUA / c.ten_tep(x) / "12_kiem_tra.json")["thong_tin"]; dat.append(kq["ket_luan"] == "ĐẠT")
        z = np.load(d / "10_du_lieu_tool.npz")
        lech_tool = max(lech_tool, lech_chu(z, {a: P[f"{vt[x]:02d}_{a}"] for a in z.files if f"{vt[x]:02d}_{a}" in P.files}))
        for cot, cho in LECH_LUU.items():
            e = abs(float(mau[cot]) - float(tt[cot])); lech_so[cot] = max(lech_so[cot], e)
            if e > cho: lech_bang.append(f"{x} {cot} {so(mau[cot], 2)} ≠ {so(tt[cot], 2)}")
        noi(f"        {x:6s} viết {so(tt['thoi_gian_s'], 1):>5s} s, phủ đúng mực {so(tt['phu_muc_%'], 1)} %, {len(kq['kiem'])} mục kiểm: {kq['ket_luan']}")
    ket(all(dat), "Mỗi chữ qua hết các mục kiểm của bước 12", f"{sum(dat)}/{len(dat)}, {time.time() - t0:.0f} s")
    ket(lech_tool < LECH_MAY, "Đầu ra bước 10 trùng dữ liệu chữ tool đang dùng", f"lệch lớn nhất {so(lech_tool, 3)} (mm hoặc độ), cho phép {so(LECH_MAY, 1)} do máy tính khác nhau" if lech_tool < LECH_MAY else "khác nhau; nếu vừa chạy lại từ video thì gõ  nap  trong CHAY.cmd để đưa bản mới vào tool")
    ket(not lech_bang, "Số tính lại trùng kết quả đã lưu trong ket_qua", ("; ".join(lech_bang[:4]) + ". Kết quả đã lưu là của lịch cũ: chạy  CHAY.cmd het" if lech_bang else f"lệch lớn nhất {so(lech_so['thoi_gian_s'], 2)} giây, {so(max(lech_so['phu_muc_%'], lech_so['tran_%']), 2)} % do máy tính khác nhau"))


# ---------------------------------------------------------------- 2, 3
def buoc_2(tu: str, co: float):
    import numpy as np
    muc(f"2. TOOL: ghép \"{tu}\" cỡ {co:g} mm, lập lịch, kiểm an toàn")
    from tich_hop.a_ghep_chu.ghep_chu import tao_quy_dao
    from tich_hop.b_lap_lich.dieu_khien import kiem_tra_quy_dao
    from tich_hop.dung_chung import duong_dan
    from tich_hop.dung_chung.nguon_dong_hoc import dang_dung_nguon_mo, lay_thong_so_nguon
    noi("        Động học: " + ("bản tự viết kèm tool (không thấy phần mềm robot v461, tab Điều khiển robot không nối được robot)" if dang_dung_nguon_mo() else f"phần mềm robot v461 ở {duong_dan.NGUON_V461}"))
    qd = tao_quy_dao(tu, co); kh = kiem_tra_quy_dao(qd)
    if not ket(kh.ok, "Lịch chạy được, trong giới hạn khớp, tốc độ, gia tốc", "; ".join(kh.issues[:2]) if not kh.ok else f"{so(kh.points_goc[-1, 0] - kh.points_goc[0, 0], 1)} s, {len(kh.points_goc)} nút 20 ms"): return None
    s = lay_thong_so_nguon("v461"); d = kh.pvt_q46_info["q46_dict"]; h = np.asarray(d["dt_slots"], float)[:, None] / 4e5; a, b = np.asarray(d["v0_raw"], float) / .16, np.asarray(d["v1_raw"], float) / .16; dp = np.asarray(d["dp"], float)
    A = np.maximum(np.abs(6 * dp / h**2 - (4 * a + 2 * b) / h), np.abs(-6 * dp / h**2 + (2 * a + 4 * b) / h)).max(0) / 4000; V = np.maximum(np.abs(dp / h), np.maximum(np.abs(a), np.abs(b))).max(0) / 4000; tv, ta = np.asarray(s.safe_motor_rps, float), np.asarray(s.safe_motor_accel_rps2, float)
    ket((V <= tv).all() and (A <= ta + 1e-9).all(), "Tính lại từ bảng số nguyên gửi STM32", f"khớp chạy gần trần nhất dùng {100 * (V / tv).max():.0f} % tốc độ, {100 * (A / ta).max():.0f} % gia tốc cho phép")
    if h[0, 0]: ket(np.asarray(d["dp"]).shape[0] <= 29000, "Số đoạn không quá 29000", str(np.asarray(d["dp"]).shape[0]))
    return kh


def buoc_3(kh, tu: str) -> None:
    import numpy as np
    muc("3. LQG: LQR nhìn trước cho cả bài (máy tính) + Kalman từ encoder (STM32)")
    from tich_hop.b_lap_lich import bu_san as bs
    t0 = time.time(); k2 = bs.lap_ke_hoach(kh, bs.chay_rieng(bs.dau_vao(kh))); tt = k2.info["bu_san"]; g, m = (np.asarray(k.pvt_q46_info["q46_dict"]["dp"], np.int64) for k in (kh, k2))
    ket(tt["bat"], f"Tính được phần LQR cho \"{tu}\"", f"{time.time() - t0:.0f} s, bộ thông số robot: {tt['bo_thong_so']}")
    noi("        Bù lớn nhất từng khớp (xung): " + ", ".join(f"K{i + 1} {so(x, 1)}" for i, x in enumerate(tt["bu_max_xung"])))
    ket((g.sum(0) == m.sum(0)).all() and (g != m).any(), "Điểm đầu, điểm cuối và thời gian giữ nguyên, chỉ đường ở giữa đổi", f"đường lệnh ở đầu bút đổi nhiều nhất {so(max(tt['lech_lenh_max_mm']))} mm")
    ket("bù hai lần" in bs.dung_duoc(k2) and "bù hai lần" in bs.kiem_truoc_khi_gui(k2, 3) and not bs.kiem_truoc_khi_gui(k2, 4), "Lịch đã cộng phần LQR chỉ chạy được ở chế độ 4 (LQG), tool chặn bù hai lần")
    if not shutil.which(os.environ.get("CC", "gcc")):
        bo_qua("Mô phỏng rung bằng mã C", "máy này không có gcc; kết quả đã chạy sẵn ở 3_lqg_moi/KET_QUA_MO_PHONG.md"); return
    import mo_phong_sat_log as S
    M = S.M; h = M.nap("A", "c62"); from tich_hop.b_lap_lich import lq_nhin_truoc as L; import ctypes
    ctypes.c_uint8.in_dll(M.LIB, "lqgrk_gon_khop1").value = 1; ts = dict(khop="nhan_dang"); b = L.tinh_bu(h["t"], h["q_lenh_do"], h["q_muon_do"], tham_so=ts); y = dict(M.doi_lenh(h, h["q_lenh_do"] + b)); y["pvt"] = L.lam_tron_nut(h["t"], h["q_lenh_do"] + b, h["q_muon_do"], tham_so=ts); y = M._dung(y)
    r = {x: M.chay(h, x)["rung"] for x in ("KHONG", "LQR")}; r["LQG"] = M.chay(y, "LQG_NHIN_TRUOC")["rung"]
    noi("        MÔ PHỎNG chữ A, robot đúng thông số, rung đầu bút 5-40 Hz (µm): " + ", ".join(f"{k.replace('KHONG', 'KHÔNG')} {so(v, 1)}" for k, v in r.items()))
    ket(r["LQG"] < r["LQR"] < r["KHONG"], "Trong mô phỏng, LQG rung ít hơn LQR, LQR ít hơn KHÔNG bù")


# ---------------------------------------------------------------- 4
def buoc_4() -> None:
    muc("4. ĐO THẬT: 12 lần chạy robot ngày 24/12 (chữ \"a\", firmware cũ)")
    log = sorted((LQG / "log_robot_that").glob("*.npz"))
    if not log: bo_qua("Rung đo thật", "log robot thật không kèm trong repo"); return
    from so_sanh_lan_chay import so_sanh
    B, _ = so_sanh(log); r = {b["cach"]: b for b in B}
    for b in B:
        noi(f"        {b['cach']:7s} {b['lan']} lần, rung đầu bút ước lượng từ encoder {so(b['rung'], 1)} µm" + ("" if b["giam"] is None else f", giảm {b['giam']:.0f} % (khoảng 90 %: {b['khoang_giam'][0]:.0f} đến {b['khoang_giam'][1]:.0f} %)"))
    ket(sum(b["lan"] for b in B) == 12 and all(r[x]["khoang_giam"][0] > 0 for x in ("LQR", "LQG cũ")), "Đọc đủ 12 log; LQR và LQG cũ đều giảm rung thật", "chưa có log nào của LQG mới")


# ---------------------------------------------------------------- 5
def buoc_5() -> None:
    muc("5. STM32"); b, co_main = FW / "build" / "ENCODER_KHU_GON.bin", (FW / "Core/Src/main.c").is_file()
    if b.is_file() and co_main: buoc_5_nap(b)
    else: bo_qua("File nạp và main.c", "thư mục này chưa có; giải nén 4_stm32/firmware_stm32_khu_gon.zip đè lên, xem README mục 7")
    buoc_5_chay_thu(co_main)


def buoc_5_nap(b: Path) -> None:
    bang = (FW / "build" / "SHA256.txt").read_text("utf-8"); s = sha(b); ket(s in bang, "File nạp đúng mã SHA-256 đã ghi", f"{b.name}, {b.stat().st_size} byte, {s[:12]}…")
    from tich_hop.e_robot_that import nap_firmware as nf
    from tich_hop.e_robot_that.du_lieu_robot import ma_thiet_ke_tool
    ket(not nf.nguon_da_doi(), "File nạp được biên dịch từ đúng mã nguồn đang có"); ket(nf.BIN_MAC_DINH == b, "Nút NẠP của tool trỏ tới đúng file này")
    m = ma_thiet_ke_tool(); ma = int(m["ma"]); ket(m.get("ok") and ma.to_bytes(4, "little") in b.read_bytes(), "Hệ số K, L trong tool và trong file nạp là một", f"mã 0x{ma:08X}")
    c = (FW / "Core/Src/main.c").read_text("utf-8"); n = len(re.findall(r"\(uint8_t\)\(dma_pvt_mode && dma_generating\)", c)); ket("CTRL_MODE_LQG 4u" in c and "payload[85] = 7u" in c and "pvt_dang_phat(void)" in c and n == 0, "main.c có LQG mới (chế độ 4) và đã sửa lỗi giật 25 Hz")


def buoc_5_chay_thu(co_main: bool) -> None:
    gcc = shutil.which(os.environ.get("CC", "gcc"))
    if not gcc: bo_qua("Chạy thử mã C trên máy tính", "máy này không có gcc; kết quả đã chạy sẵn ở 4_stm32/README.md"); return
    with tempfile.TemporaryDirectory() as d:
        e = Path(d) / ("thu.exe" if os.name == "nt" else "thu"); subprocess.run([gcc, "-O2", "-w", f"-I{FW / 'Core/Inc'}", str(STM / "chay_thu_tren_may_tinh/thu_khu_gon.c"), str(FW / "Core/Src/lqg_rung_khau_v461.c"), "-lm", "-o", str(e)], check=True)
        r = subprocess.run([str(e)], capture_output=True, text=True, encoding="utf-8", errors="replace"); [noi("        " + x) for x in r.stdout.splitlines() if x.startswith(("khop", "xung"))]; ket(r.returncode == 0 and "TAT CA DAT" in r.stdout, "Phần Kalman và khử gợn chạy đúng trên máy tính", f"{r.stdout.count('DAT  ')} mục")
    if platform.system() == "Linux" and co_main:
        r = subprocess.run([sys.executable, str(STM / "chay_thu_tren_may_tinh/thu_main.py"), "A"], capture_output=True, text=True); [noi("        " + x) for x in r.stdout.splitlines()]; ket(r.returncode == 0, "main.c chạy trọn một chữ ở cả bốn chế độ")


# ---------------------------------------------------------------- 6
def buoc_6() -> None:
    """Những lỗi từng gặp khi đưa lên GitHub: đường dẫn cũ, link hỏng, hai bản của một file lệch nhau, thông số mỗi nơi một kiểu."""
    muc("6. SẮP XẾP THƯ MỤC")
    BO = {".git", ".venv", "__pycache__", "nguon_v461", "Drivers", "Debug", "Release"}
    def tep(*duoi):
        for d, ds, fs in os.walk(G):
            ds[:] = [x for x in ds if x not in BO and not x.startswith(".cache") and not (x == "ket_qua" and Path(d).name in ("2_tool_dieu_khien", "matlab"))]
            yield from (Path(d) / f for f in fs if Path(f).suffix.lower() in duoi)
    hong = []
    for f in tep(".md"):
        for m in re.findall(r"\]\(([^)#\s]+)", f.read_text("utf-8-sig")):
            if not re.match(r"[a-z]+:", m) and not (f.parent / m).exists(): hong.append(f"{f.relative_to(G)} → {m}")
    ket(not hong, "Link trong các file hướng dẫn đều mở được", "; ".join(hong[:3]))
    co = {f"/{p.relative_to(G).as_posix()}" for p in G.rglob("*") if ".git" not in p.parts and ".venv" not in p.parts}; duoi = {x[i:] for x in co for i in range(len(x)) if x[i] == "/"}
    TAO_SAU = (".venv", "out/", "ket_qua", "Video_ảnh/", "video/noi_co_video.txt", "Core/Src/main.c", "build/ENCODER_KHU_GON.bin", "log_robot_that/")       # tạo khi chạy, hoặc cố ý không kèm trong repo (README gốc, mục Không kèm trong repo)
    la = [f"{f.relative_to(G)} → {m}" for f in tep(".md") for m in re.findall(r"`((?:\.\./)*[\w.\-]+/[\w./\-]*)`", f.read_text("utf-8-sig"))
          if "/" + re.sub(r"^(\.\./)+", "", m).rstrip("/") not in duoi and not any(k in m for k in TAO_SAU)]
    ket(not la, "File, thư mục nhắc trong các file hướng dẫn đều có thật", "; ".join(la[:3]))
    cay = set(re.findall(r"^(?:[├└]── )?(\d_\w+)/", (G / "README.md").read_text("utf-8-sig"), re.M)); that = {d.name for d in G.iterdir() if d.is_dir() and re.match(r"\d_", d.name)}
    ket(cay == that, "Cây thư mục trong README đúng với thư mục thật", ", ".join(sorted(cay ^ that)))
    la = [f"{f.relative_to(G)}" for f in tep(".py", ".cmd", ".bat", ".json", ".m") if f != Path(__file__).resolve() and re.search(r"[Ee]:(\\{1,2}|/)(datn|roll_p_y|GitHub)\b", f.read_text("utf-8-sig", errors="replace"))]
    la = [x for x in la if Path(x).name not in ("tim_video.py", "do_the_but.py", "stroke_reference.py", "CHAY_SIMULINK.m", "DUNG_MO_HINH.m", "DUNG_LQG_6_KHOP.m", "bang_stm32.json", "nap_firmware.json")]       # chỉ là nơi tìm thêm (không có thì tìm chỗ khác hoặc hỏi) hoặc câu chặn ghi; hai file .json là cấu hình riêng từng máy, không lên GitHub
    ket(not la, "Không còn đường dẫn riêng của một máy trong mã", ", ".join(la[:4]))
    H = TOOL / "tich_hop/d_lqr_lqg/he_so"; doi = [(H / n, FW / "Core/Inc" / n) for n in ("lqg_gains_v461.h", "lqr_gains_v461.h")] + [(TOOL / "du_lieu_chu/configs/tool_config.json", TOOL / "xu_ly_net_chu/configs/tool_config.json")]
    ket(all(sha(a, True) == sha(b, True) for a, b in doi), "Các file có hai bản đều giống nhau", f"{len(doi)} cặp")
    import numpy as np                      # quỹ đạo mẫu của MATLAB phải là quỹ đạo đang có trong ket_qua: từng bị bỏ lại bản của lịch cũ
    doc = lambda p: np.genfromtxt(p, delimiter=",", skip_header=1, encoding="utf-8-sig"); M_QD, KQ = LQG / "LQG_matlab/matlab/quy_dao", G / "1_xu_ly_anh/ket_qua"; cu = []
    for ten, chu, cot in (("A_xu_ly_anh", "A", slice(7, 13)), ("M", "M", slice(1, 7)), ("DAU_HOI", "DAU_HOI", slice(1, 7))):
        a, b = doc(M_QD / f"{ten}.csv"), doc(KQ / chu / "11_quy_dao_robot.csv")
        if len(a) != len(b) or np.abs(a[:, 0] - b[:, 0]).max() > 1e-3 or np.abs(a[:, cot] - b[:, 7:13]).max() > 0.01: cu.append(ten)
    ket(not cu, "Quỹ đạo mẫu của MATLAB là quỹ đạo hiện nay: A_xu_ly_anh, M, DAU_HOI", ", ".join(f"{x} là bản cũ" for x in cu))
    from tich_hop.d_lqr_lqg import mo_hinh as mh
    b1 = (LQG / "LQG_matlab/matlab/b1_tham_so_robot.m").read_text("utf-8"); so_m = lambda k: [float(x) for x in re.search(rf"p\.{k}\s*=\s*\[([^\]]+)\]", b1)[1].split()]
    ns: dict = {}; exec((G / "6_ban_ve/robot/thong_so_robot.py").read_text("utf-8"), ns); from tich_hop.dung_chung.nguon_dong_hoc import lay_thong_so_nguon
    dh = lay_thong_so_nguon("v461"); d_tool = [float(x) for x in dh.d_mm]
    ket(d_tool == [1000 * x for x in so_m("d")] == list(ns["D_MM"]) and so_m("m") == list(mh.V461_MASSES_KG), "d1, d4, d6 và khối lượng khâu ở tool, MATLAB và bản vẽ là một", f"d1 {d_tool[0]:g}, d4 {d_tool[3]:g}, d6 {d_tool[5]:g} mm")


def main() -> int:
    for s in (sys.stdout, sys.stderr):
        if hasattr(s, "reconfigure"): s.reconfigure(encoding="utf-8", errors="replace")
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); p.add_argument("--het", action="store_true"); p.add_argument("--tu", default="HOA"); p.add_argument("--co", type=float, default=40.0); a = p.parse_args()
    from ma_nguon.dung_chung import chung as c
    noi(f"KIỂM TRA THƯ MỤC TRỌN BỘ, {time.strftime('%d/%m/%Y %H:%M')}, Python {platform.python_version()}, {platform.system()}"); t0 = time.time(); kh = [None]
    with tempfile.TemporaryDirectory(prefix="datn_kiem_") as tam:
        def b2(): kh[0] = buoc_2(a.tu, a.co)
        def b3():
            if kh[0] is None: raise RuntimeError("bước 2 chưa có lịch")
            buoc_3(kh[0], a.tu)
        for ten, f in (("0", buoc_0), ("1", lambda: buoc_1(c.CHU if a.het else [c.chuan(x) for x in ("A", "K", "Đ", "Ư", "HỎI", "NẶNG")], Path(tam))), ("2", b2), ("3", b3), ("4", buoc_4), ("5", buoc_5), ("6", buoc_6)):
            try: f()
            except Exception as e: ket(False, f"Phần {ten}", f"{type(e).__name__}: {e}")      # một phần hỏng không làm mất kết quả các phần khác
    noi(); noi(f"KẾT QUẢ: {'ĐẠT TẤT CẢ' if not HONG else f'{len(HONG)} MỤC HỎNG: ' + '; '.join(HONG)}   ({time.time() - t0:.0f} s)")
    (G / "KET_QUA_KIEM_TRA.txt").write_text("\n".join(DONG) + "\n", encoding="utf-8-sig"); return 1 if HONG else 0


if __name__ == "__main__":
    raise SystemExit(main())
