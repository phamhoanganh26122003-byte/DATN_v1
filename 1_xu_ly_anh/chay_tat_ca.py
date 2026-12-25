"""Chạy đủ 8 bước xử lý ảnh:  python chay_tat_ca.py A        (một chữ)
                             python chay_tat_ca.py A Ư HỎI   (nhiều chữ / dấu)
                             python chay_tat_ca.py --het     (34 chữ và dấu)
Tùy chọn: --cao 40 (chiều cao chữ a, o tính bằng mm, như ô Cỡ chữ của tool)  --dt 0.02 (khoảng cách điểm, giây)  --khong-luu (chỉ in số)"""
import argparse
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent / "cac_buoc"))
from chung import CHU, KET_QUA, ghi_anh, ten_tep
from b1_doc_anh import doc_anh_giay
from b2_tach_muc import tach_muc
from b3_xuong_net import xuong_net
from b4_thu_tu_net import keo_ve_tim, net_goc
from b5_goc_but_do_an import do_an, gan_goc, khop_be_rong, nghieng_trong_video
from b6_quy_dao import be_rong_dich, do_giat, dung_quy_dao, tam_chu, ti_le_viet
from b7_xuat_excel import xuat
from b8_kiem_tra import kiem_tra, kiem_tra_chuoi, ve_tong_hop


def mot_chu(chu: str, cao=40.0, dt=0.02, luu=True) -> dict:
    anh, _ = doc_anh_giay(chu)                                     # 1. ảnh giấy
    m = tach_muc(anh)                                              # 2. mặt nạ mực
    tim, _, xuong = xuong_net(m)                                   # 3. đường tim + bề rộng
    S, nguon = net_goc(chu, tim)                                   # 4. thứ tự, chiều nét
    if S is None:
        raise ValueError(f"{chu}: {nguon}")
    net = khop_be_rong(keo_ve_tim(S, tim, m), m)                   #    + chỉnh bề rộng cho vừa vết mực
    video = nghieng_trong_video(chu)                               # 5. góc bút + độ ấn
    goc = [gan_goc(P, video) for P, _ in net]
    tl = ti_le_viet(chu, net, cao)
    an, k = do_an(net, tl, be_rong_dich(cao))
    D = dung_quy_dao(net, goc, an, tl, dt)                         # 6. chuỗi tọa độ êm + thời gian
    _, so = kiem_tra(m, net, tim)                                  # 8. kiểm tra nét, rồi kiểm tra đúng chuỗi sẽ gửi robot
    ve, so2 = kiem_tra_chuoi(m, D, tl, k, tam_chu(net))
    if luu:
        t = ten_tep(chu)
        xuat(KET_QUA / f"{t}.xlsx", chu, D)                        # 7. Excel
        ghi_anh(KET_QUA / f"{t}_tung_buoc.png", ve_tong_hop(anh, m, xuong, net, ve))
    viet = D[D[:, 2] < 0, :2]
    return dict(so, **so2, rong=float(np.ptp(viet[:, 0])), cao=float(np.ptp(viet[:, 1])), do_dam=k, **do_giat(D), t=float(D[-1, 6]), so_net=len(net), so_diem=len(D), ti_le=tl, nguon=nguon, an_max_mm=float(max(z.max() for z in an)))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("chu", nargs="*"); p.add_argument("--het", action="store_true"); p.add_argument("--khong-luu", action="store_true")
    p.add_argument("--cao", type=float, default=40.0); p.add_argument("--dt", type=float, default=0.02)
    a = p.parse_args()
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    print(f"{'Chữ':6}{'nét':>4}{'điểm':>6}{'phủ mực %':>11}{'tràn %':>8}{'chuỗi: phủ/tràn %':>19}{'rộng x cao mm':>15}{'lệch tim TB/max mm':>20}{'ấn max mm':>11}{'t s':>7}{'nhảy v mm/s':>13}{'a max mm/s²':>13}  nguồn thứ tự nét")
    for c in (CHU if a.het else (a.chu or ["A"])):
        try:
            k = mot_chu(c, a.cao, a.dt, not a.khong_luu)
            print(f"{c:6}{k['so_net']:4d}{k['so_diem']:6d}{k['phu_muc_%']:11.1f}{k['tran_ngoai_%']:8.1f}{k['chuoi_phu_%']:13.1f}/{k['chuoi_tran_%']:<5.1f}{k['rong']:9.0f} x{k['cao']:4.0f}{k['lech_tim_TB_mm']:12.2f}/{k['lech_tim_max_mm']:<7.2f}{k['an_max_mm']:11.2f}{k['t']:7.1f}{k['nhay_v_max']:13.1f}{k['a_max']:13.0f}  {k['nguon']}", flush=True)
        except Exception as e:                                     # noqa: BLE001 - báo từng chữ, chạy tiếp chữ sau
            print(f"{c:6} LỖI: {e}", flush=True)
    if not a.khong_luu:
        print("Kết quả:", KET_QUA)
