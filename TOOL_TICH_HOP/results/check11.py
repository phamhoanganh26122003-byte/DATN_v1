from pathlib import Path
from tich_hop.xuat_excel import xuat_bo_excel_theo_co_chu
r=xuat_bo_excel_theo_co_chu(out_dir=Path('ket_qua/bang_chu_excel_co60_v461_thoi_gian_thuc'),co_chu_mm=60,phien_ban='V42.5',nguon_datn='v461',che_do_lap_lich_cot_t='viet_nhanh_nhat',thoi_gian_thuc_10ms=True,progress_cb=lambda *x:print(x))
print(r['ok'],r['csv_path'])
