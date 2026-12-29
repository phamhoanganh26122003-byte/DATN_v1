"""Sinh header C `lqg_rung_khau_v461.h` cho STM32 từ thiết kế C26 (đo góc + vận tốc encoder). 20/12.
python -m tich_hop.d_lqr_lqg.xuat_lqg_rung_khau [thu_muc_ra]      (mặc định 4_stm32/firmware_stm32_khu_gon/Core/Inc)

Tận dụng cấu trúc thưa: hàng 0..23 của A không phụ thuộc q_đc_trước (cột 30..35 = 0) và K cũng vậy (kiểm assert),
nên chỉ xuất AA[24][30], K[6][30]; L đủ [36][12]."""
import sys
import zlib
from datetime import datetime
from pathlib import Path

import numpy as np

from ..dung_chung.duong_dan import FIRMWARE
from .gains import DEFAULT_LQG_V461_HEADER, doc_he_so
from .lqg_rung_khau import CANH_BUOC, G_TRONG_LUC, N_VONG, NX, NY, Q_THIET_KE_DO, canh_he_so, gioi_han_u, thiet_ke_rung_khau
from .mo_hinh import bl_v461, friction_v461, mg_v461

ROOT = Path(__file__).resolve().parents[2]


def _arr(a):
    """Mảng số → hằng mảng C."""
    a = np.asarray(a)
    if a.ndim == 1:
        return "{" + ", ".join(f"{float(x):.9e}f" for x in a) + "}"
    return "{" + ",\n ".join(_arr(r) for r in a) + "}"


# C57: gợn động cơ đo trên robot thật 23–24/12 (chỉ khớp 4 có gợn lớn; các khớp khác ≤ 0,2 xung nên không bật)
GON_KHOP, GON_CHU_KY, GON_HS = (0, 0, 0, 1, 0, 0), 80, (0.002, 1.0 - float(np.exp(-2 * np.pi * 0.5e-3)), 0.06, 3.0, 6.0)

TIEN_TO_HE_SO = "static const"   # C29: các dòng hệ số dùng tính LQGRK_DESIGN_ID


def ma_thiet_ke_tu_dong(dong_he_so):
    """C29: mã thiết kế = CRC32 (zlib) của các dòng (trong file) bắt đầu bằng `static const`, nối bằng '\\n'.
    Firmware gửi mã này trong khung 0x97; tool tính lại từ header để xác nhận firmware đang chạy ĐÚNG bộ hệ số."""
    return zlib.crc32("\n".join(dong_he_so).encode("ascii")) & 0xFFFFFFFF


def ma_thiet_ke_header(path):
    """Đọc header đã sinh: trả (mã khai báo trong #define, mã tính lại từ các dòng hệ số). Hai số phải bằng nhau."""
    txt = Path(path).read_text("utf-8").splitlines()
    dong = [x for x in txt if x.startswith(TIEN_TO_HE_SO)]
    khai = None
    for x in txt:
        if x.startswith("#define LQGRK_DESIGN_ID"):
            khai = int(x.split()[2].rstrip("uU"), 16)
    return khai, ma_thiet_ke_tu_dong(dong)


def xuat(ra=None, **tk):
    g = doc_he_so(DEFAULT_LQG_V461_HEADER)
    qd = np.radians(Q_THIET_KE_DO)
    from .lqg_toi_uu import HYST, tham_so
    cfg = tham_so(); cfg.update(tk)   # 21/12 C28: ban toi uu duy nhat (w_luc 0,03)
    d = thiet_ke_rung_khau(qd, delta_enc=g["DELTA_ENC"], **cfg)
    assert np.max(np.abs(d["Aa"][:24, 30:])) == 0.0
    assert np.max(np.abs(d["K"][:, 30:])) < 1e-9 * max(1.0, np.max(np.abs(d["K"]))), "K phu thuoc q_dc_truoc?"
    assert np.max(np.abs(d["K2"][:, 30:])) < 1e-9 * max(1.0, np.max(np.abs(d["K2"]))), "K2 phu thuoc q_dc_truoc?"
    M0, _ = mg_v461(qd)
    u_buoc, u_max = gioi_han_u(g)
    L = [f"/* TU DONG SINH {datetime.now():%Y-%m-%d %H:%M} boi tich_hop/d_lqr_lqg/xuat_lqg_rung_khau.py - KHONG SUA TAY.",
         " * LQG giam rung khau v461 (C26): DAU VAO = goc + van toc 6 encoder dong co; Kalman 36 trang thai uoc luong rung",
         " * tung khau (lech goc khau, toc do khau, xoan truyen dong) -> LQR u = -K x. Khong IMU, khong cam bien khau.",
         " * C28: cung K cho che do 1 = LQR (lqgrk_hieu_chinh = 0, x du bao tu mo hinh) va che do 3 = LQG (= 1, co Kalman).",
         " * C40: driver HBS57 lam truc di sau lenh LQGRK_D_REF ms -> Kalman chay tren phan du encoder da canh tre (xe),",
         " *      u = -K*xh - K2*xe; che do 1 (LQR) giu xe = 0, khong dung encoder.",
         " * C54: them bu truc tiep mo-men cua quy dao:  u = -K*xh - K2*xe + KT*tau.",
         f" * Thiet ke: {', '.join(f'{k}={v}' for k, v in cfg.items())}; q_thiet_ke(do)={list(Q_THIET_KE_DO)}",
         f" * Mo phong: rho(A-BK)={d['rho_vong_kin']:.6f}, rho(A-ALC)={d['rho_kalman']:.6f} */",
         "#ifndef LQG_RUNG_KHAU_V461_H", "#define LQG_RUNG_KHAU_V461_H", "#include <stdint.h>",
         f"#define LQGRK_NX {NX}", f"#define LQGRK_NY {NY}", "#define LQGRK_NA 30   /* so cot cua AA, K (bo q_dc_truoc) */",
         f"#define LQGRK_TS {float(g['TS'])}f", f"static const float LQGRK_HYST = {HYST}f;   /* buoc: u lech qua muc nay moi doi xung bu (C54: 1,5 -> nac nho hon, em hon) */",
         f"static const float LQGRK_UMAX[6] = {_arr(u_max)};   /* C50 */", f"static const float LQGRK_RATE[6] = {_arr(u_buoc / float(g['TS']))};   /* C50: = toc do phat xung bu */",
         f"static const float LQGRK_DQ_STEP[6] = {_arr(g['DQ_STEP'])};",
         "static const uint8_t LQGRK_KHOP_TAT[6] = {0, 0, 0, 0, 0, 1};   /* J6: 1 buoc = 1,57 mrad, khong bu (nhu v461) */",
         f"#define LQGRK_N_VONG {N_VONG}   /* do dai bo dem tre (mau 1 ms) */",
         f"static const uint8_t LQGRK_D_REF[6] = {{{', '.join(str(int(x)) for x in d['d_ref'])}}};   /* tre lenh -> encoder (ms), do tu log robot that 23/12 */",
         f"static const uint8_t LQGRK_D_M[6] = {{{', '.join(str(int(x)) for x in d['d_m'])}}};   /* phan tre con lai sau khi tru tre da co trong mo hinh */",
         f"static const float LQGRK_LOC = {float(d['loc']):.9e}f;   /* bo loc bo phan troi cham cua phan du */",
         "/* C53: canh dao dong cua LQG - RMS truot phan du encoder (> 6 Hz, 80 ms) vuot nguong (buoc) -> tat dan phan theo encoder (50 ms), LQG ve LQR */",
         f"static const float LQGRK_CANH[6] = {_arr(np.asarray(CANH_BUOC))};",
         "static const float LQGRK_CANH_HS[3] = {" + ", ".join(f"{x:.9e}f" for x in canh_he_so(1e-3)) + "};   /* loc 6 Hz, tb 80 ms, tat 50 ms */",
         "/* Kalman: r = encoder - q_ref(k-D_REF) - q_m(k-D_M); xe += L * [r - qe ; (r - r_truoc)/Ts - (qe - qe_truoc)/Ts] */",
         f"static const float LQGRK_L[{NX}][{NY}] = {_arr(d['L'])};",
         f"static const float LQGRK_K[6][30] = {_arr(d['K'][:, :30])};",
         "/* K2 = he_so_hc * K * A^d_m: du bao tien phan hieu chinh qua khoang tre */",
         f"static const float LQGRK_K2[6][30] = {_arr(d['K2'][:, :30])};",
         f"static const float LQGRK_AA[24][30] = {_arr(d['Aa'][:24, :30])};",
         f"static const float LQGRK_BA[24][6] = {_arr(d['Ba'][:24])};",
         f"static const float LQGRK_EA[24][6] = {_arr(d['Ea'][:24])};",
         "/* mo-men tham chieu: tau = -(M0*a_ref + B*v_ref + G0*dq_ref + Fc*tanh(v_ref/0.02)) (dau nhu mo phong).",
         " * C54: G0 = ma tran day cung HOME -> vung viet (dq_ref tinh tu HOME), khong con la dao ham tai mot tu the. */",
         f"static const float LQGRK_M0[6][6] = {_arr(M0)};", f"static const float LQGRK_G0[6][6] = {_arr(G_TRONG_LUC)};",
         f"static const float LQGRK_B[6] = {_arr(bl_v461)};",
         f"static const float LQGRK_FC[6] = {_arr(np.asarray(friction_v461) * d['he_so_ma_sat'])};",
         "/* C54: bu truc tiep mo-men tham chieu (Nm -> rad), giu q_khau = 0 khi tau khong doi */",
         f"static const float LQGRK_KT[6][6] = {_arr(d['KT'])};",
         "/* C57 (24/12): u khu GON dong co. Log robot that: khop 4 lech lap lai dung moi 80 xung (1 chu ky dien), bien do ~3,3 xung.",
         " * u_gon = -(a1*cos t + b1*sin t + a2*cos 2t + b2*sin 2t), t = 2*pi*vi_tri/chu_ky; a, b tu hoc tu encoder.",
         " * HS = {toc do hoc, loc troi cham, toc do nho nhat va lon nhat duoc hoc (xung/ms), gioi han moi he so (xung)} */",
         f"static const uint8_t LQGRK_GON_KHOP[6] = {{{', '.join(str(int(x)) for x in GON_KHOP)}}};",
         f"static const float LQGRK_GON_CHU_KY = {float(GON_CHU_KY)}f;   /* 4000 xung/vong : 50 cap cuc */",
         f"static const float LQGRK_GON_HS[5] = {_arr(np.asarray(GON_HS))};",
         "@@DESIGN_ID@@",
         "typedef struct {",
         "    float xh[LQGRK_NX];      /* [q_dc 0..5, q_khau 6..11, w_dc 12..17, w_khau 18..23, u_tre 24..29, q_dc_truoc 30..35] */",
         "    float xe[LQGRK_NX];      /* C40: phan hieu chinh tu encoder (cung thu tu nhu xh) */",
         "    float q_ref[6], v_ref[LQGRK_N_VONG][6], v_m[LQGRK_N_VONG][6], cham[6], r_truoc[6];",
         "    float canh_loc[6], canh_nl[6], tat_hc;   /* C53: loc cham, nang luong phan du (buoc^2), phan da tat 0..1 */",
         "    uint8_t da_tat_hc;       /* C53: 1 = LQG da tu ve LQR vi encoder dao dong */",
         "    uint32_t vong;",
         "    float u[6], e_q[6], e_w[6];",
         "    float rung_khau[6];      /* lech goc khau j so voi tham chieu (rad) = xh[6+j] + xe[6+j] */",
         "    float toc_do_rung[6];    /* toc do khau j (rad/s) = xh[18+j] + xe[18+j] */",
         "    float xoan[6];           /* xoan truyen dong khau j (rad) */",
         "    int32_t hold[6];",
         "    float ms_z[6], ms_v[LQGRK_N_VONG][6];   /* C83: trang thai ma sat dao chieu -1..1 va bo dem tre cua no */",
         "    int32_t ms_x[6];",
         "} lqgrk_state_t;",
         "/* C57: bo khu gon. He so a, b giu lai giua cac lan chay; quen khi SET GOC (moc xung doi thi pha gon doi) */",
         "typedef struct {",
         "    float a[6][2], b[6][2], hp[6], v_ud[LQGRK_N_VONG][6], uap[6];",
         "    int32_t x[6], v_x[LQGRK_N_VONG][6];",
         "    uint32_t vong;",
         "} lqgrk_gon_t;",
         "extern lqgrk_gon_t lqgrk_gon;",
         "extern uint8_t lqgrk_bu_gon;   /* 1 = bat khu gon (main.c), 0 = nhu C54 */",
         "void lqgrk_gon_quen(void);",
         "void lqgrk_dat_vi_tri(const int32_t xung[6]);   /* vi tri lenh tuyet doi (xung, chua ke phan bu); goi truoc capnhat */",
         "/* C28: 1 = LQG (Kalman hieu chinh bang goc + van toc encoder, che do 3); 0 = LQR (trang thai du bao tu mo hinh, che do 1) */",
         "extern uint8_t lqgrk_hieu_chinh;",
         "/* C83 (26/12): 1 = LQG (che do 4). Phan LQR da tinh truoc tren may tinh cho CA BAI (LQR nhin truoc, lq_nhin_truoc.py) va nam san trong duong lenh,",
         " * nen o day khong tinh lai -K*x va K_tau*tau; con Kalman tu encoder: u = -G*(lech + TRE*van toc lech), cong phan khu gon khop 1, 4, 5. */",
         "extern uint8_t lqgrk_duong_da_bu;",
         "void lqgrk_reset(lqgrk_state_t *s);",
         "void lqgrk_dat_tham_chieu(lqgrk_state_t *s, const float dq_ref[6]);   /* goi truoc capnhat, moi 1 ms */",
         "void lqgrk_capnhat(lqgrk_state_t *s, const float yq[6], const float yw[6], const float tau[6], int32_t hold_out[6]);",
         "void lqgrk_du_doan(lqgrk_state_t *s, const int32_t inj_applied[6], const float tau[6], uint8_t apply);",
         "void lqgrk_tau_ref(const float a_ref[6], const float v_ref[6], const float dq_ref[6], float tau[6]);",
         "#endif", ""]
    ma = ma_thiet_ke_tu_dong([x for x in "\n".join(L).splitlines() if x.startswith(TIEN_TO_HE_SO)])
    L[L.index("@@DESIGN_ID@@")] = (f"#define LQGRK_DESIGN_ID 0x{ma:08X}u   /* C29: CRC32 cac dong he so; gui trong khung 0x97, "
                                   "tool doi chieu voi header */")
    p = Path(ra) if ra else FIRMWARE / "Core" / "Inc"   # C50: tim o ca hai bo cuc repo
    p.mkdir(parents=True, exist_ok=True)
    f = p / "lqg_rung_khau_v461.h"
    f.write_text("\n".join(L), encoding="utf-8")
    return f, d


if __name__ == "__main__":
    print(xuat(sys.argv[1] if len(sys.argv) > 1 else None)[0])
