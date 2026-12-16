# BÁO CÁO RÀ SOÁT GIAO DIỆN & CHUYỂN MẶC ĐỊNH XỬ LÝ ẢNH `V42.5` (`LENH 09`)

- **Ngày thực hiện**: `16/12/2026`
- **Phạm vi**: Chuyển mặc định `MAC_DINH_PHIEN_BAN_XLA = "V42.5"` (`X1`), luồng 1 nút + xuất Excel tổng quát (`X2`), rút gọn giao diện cơ bản + thu gọn Nâng cao + tooltip tiếng Việt + kiểm đầu vào + thanh trạng thái an toàn (`X3`), menu Trợ giúp + hộp thoại xác nhận nút nguy hiểm (`X4`), kiểm thử & chụp ảnh 4 tab (`X5`).
- **Tôn trọng vùng song song**: Giữ nguyên hoàn toàn 4 hàm Tab 3 LQR (`_build_tab_lqr_lqg`, `_draw_lqr_plots`, `on_mo_phong_3_che_do`, `_populate_sim_table`) do luồng khác chỉnh sửa; chỉ gọi `on_mo_phong_3_che_do()` từ Tab 1 và gắn tooltip bên ngoài qua `_attach_tab3_tooltips()`.

---

## 1. Kết quả X1 — Chuyển mặc định Xử lý ảnh sang `V42.5`

### 1.1. Căn cứ kỹ thuật & Cấu hình mặc định
- **Kết quả cổng C6 (34 ký tự)**:
  - Trên bộ kiểm C6 (`ket_qua/C6_K34_truoc_sau.csv` ở `40 mm` và `ket_qua/bang_chu_excel_co60/BAO_CAO_KIEM_V424_DOI_CHIEU.csv` ở `60 mm`), **`V42.4` trượt 18/29 chữ cái** (`B3x` từ `1,22°` đến `15,65°`, nhiều chữ chạm `2c`), trong khi **`V42.5` đạt `34/34` ký tự** (`B3x_max <= 0,825°`, `2c = False`, `B1_Z <= 1,528 mm`).
  - Vì vậy đã đặt **`MAC_DINH_PHIEN_BAN_XLA = "V42.5"`** trong `tich_hop/ghep_chu.py`, đồng bộ mặc định trong `tich_hop/ti_le_chu_viet.py`, `tich_hop/dieu_khien.py`, `app.py`, `HUONG_DAN.md`, `README.md`, và cập nhật kiểm mốc trong `tests/test_a2_dieu_khien_app.py`, `tests/test_a2_dinh_thoi_v425.py`, `tests/test_c6_v425_goc_chuan.py` (giữ nguyên `delta = 0,05` không nới).
  - Người dùng vẫn có thể chọn **`V42.4 (gốc — đối chiếu)`** trong mục **Nâng cao → Xử lý ảnh** trên Tab 1 hoặc truyền `cfg={"phien_ban_xu_ly_anh": "V42.4"}`.
- **Kiểm 12 bài C6 dưới `V42.5`** (`scripts/kiem_34_c6.py --mode bai12_v425`, chạy lại với `TOOL_TICH_HOP_TI_LE_CHU_VIET=0` cho tương thích thông số `h=0` của bài `B5`):
  - **12/12 bài ĐẠT** (`B1..B12`, khớp số liệu `ket_qua/C6_kiem_12_bai_V425.csv`): `B3x_max <= 0,221°` (`<= 1,0°`), `dung_2c = False` 12/12, `B1_Z_max <= 1,527 mm`, `max_tilt <= 45,00°`, `joint_min_margin >= 13,30°`, `IK_OK` 12/12.

### 1.2. Đối chiếu thời gian pha viết `d2` giữa `V42.4` và `V42.5` cho 34 chữ cái có dấu
Nguồn trích: `TOOL_TICH_HOP/results/A2_thoi_gian_34_ky_tu_V425_dinh_thoi_lai.csv` (`dt = 0,02 s`, `V_max = 50 vòng/s`, so cả hai mức gia tốc `A = 50` và `A = 10 vòng/s²`):

| STT | Ký tự | `d2` V42.4 @50/50 (s) | `d2` V42.5 @50/50 (s) | Tỷ số 50/50 | `d2` V42.4 @50/10 (s) | `d2` V42.5 @50/10 (s) | Tỷ số 50/10 |
|---:|:---:|---:|---:|---:|---:|---:|---:|
| 1 | `A` | 111.12 | 244.74 | 2.202× | 359.72 | 1013.44 | 2.817× |
| 2 | `Ă` | 287.62 | 239.84 | 0.834× | 905.34 | 1142.78 | 1.262× |
| 3 | `Â` | 93.30 | 102.64 | 1.100× | 389.50 | 406.84 | 1.045× |
| 4 | `B` | 49.72 | 49.72 | 1.000× | 276.62 | 276.62 | 1.000× |
| 5 | `C` | 112.52 | 112.52 | 1.000× | 363.24 | 363.24 | 1.000× |
| 6 | `D` | 160.70 | 361.60 | 2.250× | 698.46 | 1209.82 | 1.732× |
| 7 | `Đ` | 158.74 | 166.68 | 1.050× | 557.30 | 643.50 | 1.155× |
| 8 | `E` | 181.12 | 181.12 | 1.000× | 573.96 | 573.96 | 1.000× |
| 9 | `Ê` | 65.58 | 364.06 | 5.551× | 269.68 | 1494.30 | 5.541× |
| 10 | `G` | 192.94 | 94.34 | 0.489× | 719.96 | 392.76 | 0.546× |
| 11 | `H` | LỖI (>100k mẫu) | 67.12 | — | LỖI (>100k mẫu) | 333.26 | — |
| 12 | `I` | 121.82 | 31.00 | 0.254× | 418.00 | 204.42 | 0.489× |
| 13 | `K` | 148.06 | 128.68 | 0.869× | 627.20 | 786.38 | 1.254× |
| 14 | `L` | 21.72 | 21.72 | 1.000× | 126.58 | 126.58 | 1.000× |
| 15 | `M` | 73.84 | 75.62 | 1.024× | 269.28 | 348.20 | 1.293× |
| 16 | `N` | 101.38 | 95.56 | 0.943× | 373.90 | 328.80 | 0.879× |
| 17 | `O` | 144.72 | 134.72 | 0.931× | 499.20 | 829.20 | 1.661× |
| 18 | `Ô` | 390.28 | 416.24 | 1.067× | 1579.60 | 1217.78 | 0.771× |
| 19 | `Ơ` | 59.34 | 315.08 | 5.310× | 308.38 | 1071.38 | 3.474× |
| 20 | `P` | 183.72 | 190.16 | 1.035× | 452.98 | 740.56 | 1.635× |
| 21 | `Q` | 98.22 | 54.06 | 0.550× | 406.70 | 252.70 | 0.621× |
| 22 | `R` | 58.86 | 56.32 | 0.957× | 202.86 | 259.28 | 1.278× |
| 23 | `S` | 60.82 | 234.00 | 3.847× | 293.16 | 1181.66 | 4.031× |
| 24 | `T` | 29.16 | 250.90 | 8.604× | 103.94 | 722.30 | 6.949× |
| 25 | `U` | 54.04 | 195.46 | 3.617× | 184.88 | 825.80 | 4.467× |
| 26 | `Ư` | 73.66 | 107.68 | 1.462× | 338.28 | 465.90 | 1.377× |
| 27 | `V` | 114.82 | 114.82 | 1.000× | 534.58 | 534.58 | 1.000× |
| 28 | `X` | 164.38 | 376.70 | 2.292× | 695.10 | 1431.38 | 2.059× |
| 29 | `Y` | 96.02 | 96.02 | 1.000× | 388.36 | 388.36 | 1.000× |
| 30 | `Á` | 142.38 | 147.28 | 1.034× | 583.02 | 692.88 | 1.188× |
| 31 | `À` | 161.12 | 149.40 | 0.927× | 777.16 | 570.50 | 0.734× |
| 32 | `Ả` | 140.00 | 141.80 | 1.013× | 551.68 | 715.40 | 1.297× |
| 33 | `Ã` | 158.00 | 139.02 | 0.880× | 592.50 | 530.34 | 0.895× |
| 34 | `Ạ` | 150.24 | 350.42 | 2.332× | 626.30 | 1386.60 | 2.214× |

- **Tổng hợp 34 chữ**:
  - Ở **`50/50`**: `V42.4` chạy đạt `33/34` chữ (chữ `H` bị lỗi `> 100.000` mẫu ở `fit_timing`), tổng 33 chữ = **`4.159,96 s`**; `V42.5` chạy đạt **`34/34` chữ**, tổng 33 chữ chung = **`5.739,92 s`** (`1,380×`), tổng đủ 34 chữ = **`5.807,04 s`**.
  - Ở **`50/10`**: `V42.4` chạy đạt `33/34` chữ (chữ `H` lỗi `> 100.000` mẫu), tổng 33 chữ = **`16.047,42 s`**; `V42.5` chạy đạt **`34/34` chữ**, tổng 33 chữ chung = **`23.128,24 s`** (`1,441×`), tổng đủ 34 chữ = **`23.461,50 s`**.
- **Lưu ý thực hành khi chạy chuỗi nhiều chữ ở `V42.5` + `A=10` + `fit_timing`**: *(Đã xử lý ở `LENH 09b`, mục 5 bên dưới)* Chuỗi mặc định `"HOA"` (40 mm), `"HOA QUẢ"` (40 mm) và 12 bài C6 nay tự động dùng `dt` hợp lệ FW `[20..60] ms` hoặc chia nhiều phần an toàn tại điểm nhấc bút (`<= 29.000 MOVE/phần`, `0` lỗi MOVE) nên chạy ĐẠT cả 5 bước ngay ở thông số mặc định.

---

## 2. Danh sách rà soát chức năng giao diện (`app.py`, 4 tab + Menu)

| Khu vực / Nút / Ô | Chức năng & Kịch bản kiểm | Kết quả |
|---|---|---|
| Thanh trạng thái trên cùng | Khởi chạy chưa kết nối & khi kết nối giả lập | **ĐẠT**: Luôn hiện `"GIẢ LẬP - an toàn \| Chưa kết nối (460800 8N1)"` (màu xanh) |
| Menu `Trợ giúp → Hướng dẫn nhanh 5 bước` | Mở cửa sổ Toplevel vẽ sơ đồ Canvas 5 bước + chú giải đèn Xám/Xanh/Đỏ + nút Đóng | **ĐẠT**: Mở/đóng sạch (`test_luong_1_nut_...`) |
| Menu `Trợ giúp → Mở thư mục kết quả` | Mở thư mục `TOOL_TICH_HOP/ket_qua` (`os.startfile`) | **ĐẠT** (`on_mo_thu_muc_ket_qua`) |
| Thanh 5 bước (`1..5`) | Đèn trạng thái `●` (Xám / Xanh / Đỏ) cập nhật sau từng bước | **ĐẠT**: Xác nhận trên ảnh `A3_giao_dien_tab1_ghep_chu.png` & `A3_giao_dien_luong_1_nut.png` |
| Nhóm `Thông số cơ bản` (6 ô) | Gọn chỉ giữ `Chuỗi ký tự`, `Chiều cao chữ (a/o, mm)`, `Chiều rộng chữ`, `Khoảng cách chữ/từ/dòng` | **ĐẠT**: Các thông số kỹ thuật đã chuyển vào `Nâng cao` |
| Khung `Nâng cao` (thu gọn mặc định) | Mặc định thu gọn (`_adv_expanded=False`); toggle mở/đóng; chọn `Xử lý ảnh` (`V42.5` / `V42.4`), tâm/mặt giấy, `d1`, `V/A max`, preset GD/C4, bộ lập lịch, bù trước | **ĐẠT**: `test_bo_cuc_gon_nang_cao_thu_gon_tooltip_va_thanh_trang_thai` |
| Tiêu đề bảng B1/B3x | Nhãn khung tự đổi `V42.5` ↔ `V42.4` theo phiên bản XLA đang chọn | **ĐẠT** |
| Kiểm đầu vào (`kiem_tra_dau_vao`) | Thử 8 ca sai (`""`, `"A@1"`, `co_chu=-5`, `"abc"`, `999`, `he_so_rong=0`, `vmax=250`, `amax=99`) | **ĐẠT**: Tô đỏ `Invalid.TEntry`, báo rõ + `Cách sửa:`, **0** `messagebox.showerror` |
| Nút `Chạy kiểm tra đầy đủ (2→4)` | Ca ĐẠT (`"A"`, `40`; `"BI"`, `40`) & Ca KHÔNG ĐẠT tầm với (`"HOA QUẢ"`, `120`, `x=620`) | **ĐẠT**: Ca ĐẠT sáng đèn 1→4 + kết luận xanh; Ca trượt dừng đúng Bước 2 đèn đỏ + nêu `u_max` & cách sửa |
| Nút `Xuất Excel...` (`tich_hop/xuat_excel.py`) | Xuất chuỗi `"HOA"`/`"BI"` 1 file + xuất tập đại diện bộ chữ `["A", "H", "G", "DAU_SAC"]` cỡ `50 mm` | **ĐẠT**: Đúng sheet `QUY_DAO`, 7 cột `EXCEL_HEADER`, format `0.000000`, đọc ngược `<= 1e-6 mm`, chiều cao `A=50mm`, `H/G=125mm` |
| Nút `Tạo & xem`, `Kiểm tra khả thi` | Chạy lẻ từng bước, vẽ lưới ô li `0,5u`, tách thời gian viết vs di chuyển | **ĐẠT** |
| Nút nguy hiểm `Gửi & chạy` (Tab 1), `ARM & Chạy` (Tab 2) | Mock `messagebox.askyesno`: trả `False` → chặn, trả `True` → chạy giả lập | **ĐẠT**: `test_luong_1_nut_...` |
| Tab 2: Kết nối GIẢ LẬP/COM, Baud, ON/OFF/HOME/PAUSE/RESUME/STOP | Mặc định GIẢ LẬP bật, Baud `460800 8N1`, bảng 6 khớp & log chạy | **ĐẠT** (`A3_giao_dien_tab2_dieu_khien.png`) |
| Tab 3: `SET_CTRL_MODE (=22)` (`0 Quan sát` vs `1 Áp dụng`), `Mô phỏng 3 chế độ` | Khi `ap_dung=0` gửi thẳng; khi `ap_dung=1` bắt buộc hỏi xác nhận; 4 hàm Tab 3 giữ nguyên | **ĐẠT** (`test_a2_tab_lqr`, `test_a2_dieu_khien_app`, `test_a3_giao_dien_nguoi_moi`) |
| Tab 4: Nạp/xóa `run_*.jsonl`, Chọn khớp, Bảng & Đồ thị | Chỉ dùng encoder (không IMU), vẽ đủ 3 log giả lập | **ĐẠT** (`A3_giao_dien_tab4_thuc_nghiem.png`) |
| Tooltip tiếng Việt | Quét đệ quy mọi `Button`, `Entry`, `Combobox`, `Checkbutton`, `Radiobutton` trên đủ 4 tab | **ĐẠT**: 100% widget có `_tooltip_text` tiếng Việt (>= 8 ký tự) |

---

## 3. Lỗi tìm thấy khi rà soát & Cách đã sửa

1. **`tich_hop/dieu_khien.py` (`tao_quy_dao_kem_hien_thi`)**: Đường dẫn import `core.expressive_path` đang gắn cứng `gc_mod.XU_LY_ANH_ROOT`, không đi theo `phien_ban` khi người dùng chuyển qua lại `V42.5` ↔ `V42.4` → **Đã sửa** dùng `xla_root = gc_mod._root_cho_phien_ban(phien_ban)`.
2. **`tich_hop/ti_le_chu_viet.py` (`tao_quy_dao_dau_thanh_doc_lap`)**: Tham số mặc định đang gắn cứng `phien_ban: str = "V42.4"` → **Đã sửa** sang `phien_ban: Optional[str] = None` để tự theo `MAC_DINH_PHIEN_BAN_XLA` (`V42.5`).
3. **Nhãn `'V42.4'` cứng trên giao diện và tài liệu**: Khung kiểm toán B1/B3x ở `app.py` (dòng 329 cũ), `HUONG_DAN.md` (dòng 3, 46, 52) và `README.md` (dòng 7) vẫn ghi cứng `V42.4` → **Đã sửa** nhãn khung B1/B3x cập nhật động theo phiên bản đang chọn và đồng bộ lại tài liệu.
4. **Nhập sai tham số trên GUI gây bung lỗi muộn ở XLA/lập lịch**: Trước đây chưa kiểm ký tự hợp lệ và miền giá trị ngay khi nhập → **Đã bổ sung** `kiem_tra_dau_vao()` tô đỏ đúng ô sai (`Invalid.TEntry`) và hiển thị nguyên nhân + cách sửa tiếng Việt.
5. **Nút nguy hiểm thiếu bước xác nhận**: Nút `Gửi & chạy` (Tab 1), `ARM & Chạy` (Tab 2) và `Gửi SET_CTRL_MODE (=22)` khi `1 Áp dụng` (Tab 3) trước đây thực thi trực tiếp → **Đã thêm** hộp thoại xác nhận `_confirm_dangerous_action()` (hủy mặc định `default="no"`).
6. **Phát hiện đặc điểm bài mẫu dài ở `V42.5` + `fit_timing` + `50/10`**: Với `"HOA"` 40 mm, `V42.5` + `fit_timing` tại `A=10` vượt `100.000` mẫu (`A = 1013 s`, `O = 829 s`, `H = 333 s`). Luồng 1 nút đã bắt đúng ở Bước 3 và tự gợi ý chuyển `TOPP` hoặc rút ngắn chuỗi; chọn `"BI"` 40 mm làm bài mẫu chụp 5 ảnh `A3_giao_dien_*.png` qua đủ 5 bước xanh.
7. **Sửa lỗi trong test mới phát hiện khi chạy lần đầu**: Kịch bản kiểm vượt tầm với ban đầu dùng `"A"` ở `x=650` (vẫn qua IK) và quên đặt lại `var_ctrl_ap_dung.set(1)` ở bước `4c` → **Đã chỉnh** dùng `"HOA QUẢ"` `co_chu=120` `x=620` (trượt IK/tầm với thật 290 điểm) và đặt lại `var_ctrl_ap_dung.set(1)` đầy đủ.

---

## 4. Kiểm thử & Tệp ảnh đầu ra

- **Toàn bộ `pytest` (`TOOL_TICH_HOP/results/A3_test_lenh09_AG.txt`)**: **`78 passed, 67 subtests passed in 507.34s` (`EXIT_CODE = 0`)**.
- **Lệnh tái tạo test đầy đủ**:
  ```powershell
  $env:TCL_LIBRARY="C:\Users\ADMIN\AppData\Local\Programs\Python\Python314\tcl\tcl8.6"
  $env:TK_LIBRARY="C:\Users\ADMIN\AppData\Local\Programs\Python\Python314\tcl\tk8.6"
  $env:PYTHONPATH="E:\GitHub\DATN_v1\TOOL_TICH_HOP\results\host_build\deps"
  $env:OPENBLAS_NUM_THREADS="1"; $env:OMP_NUM_THREADS="1"; $env:MKL_NUM_THREADS="1"; $env:PYTHONDONTWRITEBYTECODE="1"
  E:\datn\.venv\Scripts\python.exe -m pytest E:\GitHub\DATN_v1\TOOL_TICH_HOP\tests -v
  ```
- **5 ảnh chụp giao diện (đã mở kiểm tra trực quan từng ảnh — cập nhật mặc định `'HOA'` 40 mm ở `LENH 09b`)**:
  - `TOOL_TICH_HOP/ket_qua/A3_giao_dien_tab1_ghep_chu.png`
  - `TOOL_TICH_HOP/ket_qua/A3_giao_dien_luong_1_nut.png`
  - `TOOL_TICH_HOP/ket_qua/A3_giao_dien_tab2_dieu_khien.png`
  - `TOOL_TICH_HOP/ket_qua/A3_giao_dien_tab3_lqr_lqg.png`
  - `TOOL_TICH_HOP/ket_qua/A3_giao_dien_tab4_thuc_nghiem.png`

---

## 5. Khắc phục 3 điểm bắt buộc (`LENH 09b`)

1. **Điểm (1) — Chuỗi mặc định `'HOA'` 40 mm + `'HOA QUẢ'` + 12 bài C6 ĐẠT đủ 5 bước ở thông số mặc định (`V42.5` + `fit_timing` + `50/10`)**:
   - **Nguyên nhân giới hạn `100 000` mẫu**: nằm ở tham số nội bộ bảo vệ RAM/tìm kiếm nhị phân `max_points=100000` trong `giao_dien_dieu_khien_stm32/modules/trajectory.py` (`fit_timing`), KHÔNG phải ngưỡng an toàn động cơ. Vì `fit_timing` giãn đồng đều toàn chuỗi theo đoạn nghẽn gắt nhất nên 1 chữ kéo dài khiến chuỗi dài (`'HOA'`, `'HOA QUẢ'`, `B1..B12`) vượt `100 000` mẫu ở `dt=20 ms` / `A=10`.
   - **Cách sửa không nới bất kỳ ngưỡng an toàn nào (`tich_hop/dieu_khien.py`: `_lap_lich_fit_timing_da_phan`)**: giữ nguyên đường cơ sở `1` phần tại `20 ms` nếu `<= 29 000` MOVE (bảo toàn C4 `'A'` 50/50 = `244,74 s ± 0,05`); nếu vượt thì chọn `dt_us` hợp lệ FW `[20000, 30000, 40000, 50000, 60000] µs` (nằm trong `[2000..60000] µs`, bội số `10 µs`) và/hoặc **chia nhiều phần an toàn tại điểm nhấc bút** (`but_xuong == False`) kèm 1 đoạn giữ đứng yên (`0 MOVE`) tại điểm chuyển để mọi phần đều `<= 29 000` MOVE và `kiem_tra_points_firmware` `0` lỗi (`reason 3/5/7`), giữ `|dZ| / |dXY|` chỉ ở sai lệch lượng tử bước STEP (`<= 0,092 mm` / `<= 0,278 mm`).
   - **Bảng kiểm chứng 14 ca mặc định** (`scripts/kiem_lenh09b_5_buoc.py` → `results/A3_kiem_lenh09b_da_phan.csv`):

| Ca | Chuỗi | `u` (mm) | Số phần | `max` MOVE/phần | `dt` (ms) | `d2` (s) | `max \|dZ\|` bước (mm) | `max \|dXY\|` bước (mm) | MOVE lỗi | `B1 xy` / `z` / `trục` max | `B3x p95` / `max` (°) | `Đạt V31` | `TCP_0` / `TCP_LQR` (mm) | Đạt 5 bước |
|---|---|---:|---:|---:|---|---:|---:|---:|---:|---|---|---|---|:---:|
| `HOA` | `HOA` | 40.0 | 1 | 28,516 | 60 | 1698.06 | 0.07044 | 0.23100 | 0 | 0.5065 / 0.3897 / 1.960 | 0.000 / 0.009 | ĐẠT | 0.1466 / 0.1466 | **ĐẠT** |
| `HOA_QUA` | `HOA QUẢ` | 40.0 | 3 | 28,499 | 20;50;60 | 3280.99 | 0.07962 | 0.23574 | 0 | 0.6690 / 0.4582 / 3.165 | 0.005 / 0.016 | ĐẠT | 0.1967 / 0.1967 | **ĐẠT** |
| `B1` | `ABCDE GYIKL MNOPR` | 32.0 | 12 | 28,613 | 20;50;60 | 7045.79 | 0.09205 | 0.27436 | 0 | 0.6344 / 0.6892 / 7.682 | 0.001 / 0.015 | ĐẠT | 0.4650 / 0.4599 | **ĐẠT** |
| `B2` | `ĐÔ VUI AN CƠM XIN` | 28.0 | 6 | 28,011 | 20;50;60 | 6396.06 | 0.08159 | 0.24773 | 0 | 2.3472 / 1.9243 / 22.830 | 0.001 / 0.825 | ĐẠT | 0.2670 / 0.2670 | **ĐẠT** |
| `B3` | `C UB Ă XODT ĐNÔĐƯ` | 31.0 | 6 | 28,603 | 20;60 | 7816.20 | 0.07965 | 0.26337 | 0 | 1.4320 / 2.1452 / 18.261 | 0.001 / 0.015 | ĐẠT | 0.3653 / 0.3653 | **ĐẠT** |
| `B4` | `MAÔS KVĂĐ P TD Ư` | 38.0 | 11 | 28,220 | 20;40;50;60 | 8079.41 | 0.09092 | 0.27777 | 0 | 0.9786 / 1.0602 / 5.478 | 0.001 / 0.006 | ĐẠT | 0.5315 / 0.5278 | **ĐẠT** |
| `B5` | `ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ` | 31.0 | 15 | 28,501 | 20;60 | 9434.62 | 0.09104 | 0.27450 | 0 | - / 1.2567 / - | 0.000 / 0.825 | ĐẠT | 0.0859 / 0.0859 | **ĐẠT** |
| `B6` | `ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ` | 25.0 | 12 | 28,500 | 20;60 | 8963.56 | 0.08627 | 0.24732 | 0 | - / 1.2567 / - | 0.000 / 0.825 | ĐẠT | 0.0764 / 0.0764 | **ĐẠT** |
| `B7` | `ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ` | 31.0 | 15 | 28,501 | 20;60 | 9434.62 | 0.09104 | 0.27450 | 0 | - / 1.2567 / - | 0.000 / 0.825 | ĐẠT | 0.0859 / 0.0859 | **ĐẠT** |
| `B8` | `QUÊ HƯƠNG` | 40.0 | 4 | 26,488 | 20;40;60 | 4221.04 | 0.08385 | 0.24445 | 0 | 1.3862 / 1.7943 / 16.163 | 0.020 / 0.825 | ĐẠT | 0.2206 / 0.2206 | **ĐẠT** |
| `B9` | `HỌC HỎI` | 40.0 | 5 | 28,501 | 20;40 | 2771.76 | 0.07872 | 0.23030 | 0 | 0.5117 / 0.4337 / 0.885 | 0.000 / 0.009 | ĐẠT | 0.2081 / 0.2081 | **ĐẠT** |
| `B10` | `TIẾNG VIỆT` | 35.0 | 7 | 28,490 | 20;30;60 | 5352.16 | 0.08454 | 0.24038 | 0 | 3.0268 / 3.9759 / 12.517 | 0.020 / 0.084 | ĐẠT | 0.2330 / 0.2330 | **ĐẠT** |
| `B11` | `ĐẸP NGÃ VÀ` | 33.0 | 10 | 27,584 | 20;40;60 | 5027.78 | 0.08427 | 0.24845 | 0 | 0.5586 / 0.4749 / 1.997 | 0.005 / 0.016 | ĐẠT | 0.2089 / 0.2089 | **ĐẠT** |
| `B12` | `HOA QUẢ` | 40.0 | 3 | 28,499 | 20;50;60 | 3280.99 | 0.07962 | 0.23574 | 0 | 0.6690 / 0.4582 / 3.165 | 0.005 / 0.016 | ĐẠT | 0.1967 / 0.1967 | **ĐẠT** |

   *(Ghi chú minh bạch: trên `B5/B6/B7` gồm 15 chữ dài `2.059` nút `d1`, `robot_curve` nội bộ trong `real_preview` chạm trần `30.000` đoạn đơn khối nên giữ `B1 z = 1,2567 mm` từ `compose_summary` + `B3x = 0,825° ĐẠT`, còn `B1 xy/trục` xuất `-1.0` trong CSV; xuất Excel đọc ngược tất cả 14/14 ca đều `<= 5,68e-14 mm`.)*

2. **Điểm (2) — Số liệu thật bảng `Kiểm toán độ chính xác V42.5` (`tich_hop/dieu_khien.py` & `app.py`)**:
   - Đã bật tính `real_preview` / `evaluate_b1_spline_accuracy` thật trên `qd` khi `dung_ti_le=True` và tính tổng hợp `B3x` qua `_lay_b3x_ky_tu_don_cached()` (cache JSON tại `.cache_chu/b3x_v1_*.json`, hợp lệ vì góc bút RPY giữ nguyên 100% dưới đồng dạng phẳng).
   - Thay `'CẦN XEM'` trong `_populate_b1_b3x_table` bằng `'ĐẠT'` / `'KHÔNG ĐẠT'` / `'Không áp dụng'`. Với `'HOA'` mặc định 40 mm: `B1 xy = 0,097/0,506 mm`, `B1 z = 0,061/0,390 mm`, `B1 trục = 0,299/1,960°`, `B3x p95 = 0,000°`, `B3x max = 0,009°`, `B3x k-chỉnh = 0,009°`, `Nút 2a/2c = 0`, `Đạt V31 = ĐẠT`.

3. **Điểm (3) — Tự khớp khung nhìn đồ thị Tab 1 tỉ lệ 1:1 (`app.py`: `_draw_ghep_chu_plot`)**:
   - Đổi `ax.set_aspect("equal", adjustable="box")` và đặt `xlim`/`ylim` ôm sát `block_box_read_mm`, chỉ vẽ vùng `-1u/-1.5u` khi chuỗi thực sự có nét thõng dưới chân (`g, p, q, y`). Trên ảnh `'HOA'` 40 mm mới (`A3_giao_dien_tab1_ghep_chu.png` & `A3_giao_dien_luong_1_nut.png`), khung X ôm gọn từ `-110` đến `+125 mm` với đúng tỉ lệ `1:1`.

4. **Kiểm thử toàn bộ sau sửa (`TOOL_TICH_HOP/results/A3_test_lenh09b_AG.txt`)**:
   - `E:\datn\.venv\Scripts\python.exe -m pytest E:\GitHub\DATN_v1\TOOL_TICH_HOP\tests -v -rs --tb=short` → **`80 passed, 67 subtests passed in 395.10s (0:06:35)` (`0 failed, 0 skipped`, `EXIT_CODE = 0`)**.

---

## 6. Kiểm tra & khắc phục sai số cùng tham số cung `s` và cổng `B1 Z` (`LENH 09c`)

### 6.1. Định nghĩa cột sai số, đối chứng `1 phần 20 ms` và ưu tiên chia nhiều phần ở `dt` nhỏ

1. **Giải thích định nghĩa 2 chỉ số khác nhau (nguyên nhân lệch ở `A3_kiem_lenh09b_da_phan.csv`)**:
   - Cột **`max_dZ_mm` (`0,07044–0,09205 mm`)** và **`max_dXY_mm` (`0,23030–0,27777 mm`)** trong `results/A3_kiem_lenh09b_da_phan.csv` đo **sai số lượng tử hóa bước động cơ nguyên STEP** `FK(round(q * scales) / scales) - FK(q)` (sai số làm tròn `±0,5 STEP` cố hữu của phần cứng động cơ bước — tương đương `~0,217 mm` tại J1/J2, hoàn toàn **độc lập với `dt`** và xuất hiện ngay cả ở `1 phần dt = 20 ms`: chữ `A` `1P 20 ms` vẫn có `dz_q = 0,06424 mm`, `dxy_q = 0,20644 mm`).
   - Ngược lại, cổng **`|dZ| <= 0,020 mm` / `|dXY| <= 0,050 mm`** của Claude là **sai số bám đường khi bút xuống tại cùng tham số cung `s`** theo chuẩn TOPP (`tich_hop/lap_lich_khong_deu.py:do_sai_so_but_xuong_theo_s`, đổi tên cột minh bạch thành `max_dz_s_mm` / `max_dxy_s_mm`, tách riêng khỏi `max_dz_step_quant_mm` / `max_dxy_step_quant_mm`). Ở `LENH 09b`, ca `'HOA'` dùng `1 phần dt = 60 ms` cho sai số cung `s` `dz_s = 0,032966 mm > 0,020 mm` (trượt cổng cung `s`).

2. **Đối chứng `1 phần dt = 20 ms` (`HOA`, `HOA QUẢ`, `A`, `B1`, `B10`)**:
   - Chỉ chữ **`'A'`** (`40 mm`, `50/10`) chạy được ở `1 phần dt = 20 ms`: `57.537` đoạn (vượt trần Timer4 `29.000 MOVE/phần`), `dz_s = 0,001987 mm`, `dxy_s = 0,004451 mm` (và lượng tử bước `dz_q = 0,06424 / dxy_q = 0,20644 mm`).
   - Các chuỗi dài **`'HOA'`**, **`'HOA QUẢ'`**, **`B1`**, **`B10`** đều **không chạy được `1 phần dt = 20 ms`** ở bộ `fit_timing` vì chạm giới hạn `max_points = 100.000` mẫu nội bộ (`ERR: Tự tính T cần quá 100000 mẫu; kiểm tra lại đường đi hoặc tỉ số STEP/độ`), bắt buộc phải chia thành nhiều phần hợp lệ.

3. **Cách khắc phục trong `tich_hop/dieu_khien.py` (`_lap_lich_fit_timing_da_phan`) & ghi nhận `hybrid:300`**:
   - Bỏ ưu tiên nhánh `1 phần 60 ms`; luôn thử `1 phần dt = 20 ms` **và** kiểm `do_sai_so_but_xuong_theo_s <= (0,020, 0,050) mm`; nếu vượt `29.000 MOVE`, `100.000` mẫu hoặc vượt cổng cung `s` thì **ưu tiên chia nhiều phần tại `dt = 20 ms` trước** trên thang `dt` hợp lệ FW `(20, 22, 25, 28, 30, 35, 40, 45, 50, 60) ms`, kiểm `|dZ_s| <= 0,020` / `|dXY_s| <= 0,050` cho từng phần, chỉ cắt đôi nội nét ở nét quá dài/gắt không vừa `20 ms` (`B3`: `1` lần cắt, `B8`: `1` lần cắt, `B11`: `2` lần cắt; `12/15` ca còn lại = `0` cắt nội nét).
   - **Phát hiện kiểm thử `hybrid:300`**: Chữ `'A'` `40 mm` ở chế độ thử nghiệm `hybrid:300` (`50/50`, `dt=20 ms`, `1` phần = `33,16 s`) đo thực tế có `max_dz_but_xuong_mm = 0,07764 mm > 0,020 mm` và `max_dxy_but_xuong_mm = 0,12184 mm > 0,050 mm`, nên cổng cung `s` mới tự động chia lại thành `32` phần (`d2 = 18,40 s`, `|dZ_s| = 0,0195 mm`, `|dXY_s| = 0,0494 mm`). Đã giữ nguyên cổng an toàn không nới và cập nhật kiểm thử `tests/test_a2_dinh_thoi_v425.py:181`.

4. **Bảng đối chiếu 15 ca TRƯỚC (`A3_kiem_lenh09b_da_phan.csv`) vs SAU (`scripts/kiem_lenh09c_cung_s_va_b1.py` → `results/A3_kiem_lenh09c_cung_s.csv`)**:

| Ca | `u` | Trước: Phần / `dt` (ms) | Trước: `d2` (s) | Trước: `dz_q / dxy_q` (mm) | Sau: Phần (cắt) / `dt` (ms) | Sau: `max` MOVE | Sau: `d2` (s) | Sau: `dz_s` (≤0.02) | Sau: `dxy_s` (≤0.05) | Sau: `dz_q / dxy_q` (mm) | Đối chứng `1P 20ms` | FW lỗi |
|---|---:|---|---:|---|---|---:|---:|---:|---:|---|---|---:|
| `A` | 40.0 | — *(1P 30ms)* | — | — | 1 (0) / `30` | 25,680 | 764.46 | **0.005250** | **0.011598** | 0.06259 / 0.20644 | 57,537 seg (`dz_s=0.001987, dxy_s=0.004451`) | 0 |
| `HOA` | 40.0 | 1 / `60` | 1698.06 | 0.07044 / 0.23100 | **3** (0) / `20;25` | 27,079 | 1618.83 | **0.007715** | **0.013907** | 0.06443 / 0.20016 | ERR `>100k` mẫu | 0 |
| `HOA_QUA` | 40.0 | 3 / `20;50;60` | 3280.99 | 0.07962 / 0.23574 | **6** (0) / `20;25;28` | 28,387 | 3398.43 | **0.017781** | **0.019927** | 0.07006 / 0.22173 | ERR `>100k` mẫu | 0 |
| `B1` | 32.0 | 12 / `20;50;60` | 7045.79 | 0.09205 / 0.27436 | **15** (0) / `20;22;25;35;45` | 28,315 | 8047.28 | **0.013272** | **0.031651** | 0.08095 / 0.27003 | ERR `>100k` mẫu | 0 |
| `B2` | 28.0 | 6 / `20;50;60` | 6396.06 | 0.08159 / 0.24773 | **16** (0) / `20;22;25;28;35` | 28,236 | 8355.37 | **0.010620** | **0.016165** | 0.07544 / 0.22950 | — | 0 |
| `B3` | 31.0 | 6 / `20;60` | 7816.20 | 0.07965 / 0.26337 | **19** (1) / `20;22;25;28;30;40` | 28,530 | 8817.86 | **0.011678** | **0.028352** | 0.07878 / 0.24574 | — | 0 |
| `B4` | 38.0 | 11 / `20;40;50;60` | 8079.41 | 0.09092 / 0.27777 | **16** (0) / `20;22;28;35` | 28,396 | 8838.08 | **0.013741** | **0.029946** | 0.07815 / 0.26130 | — | 0 |
| `B5` | 31.0 | 15 / `20;60` | 9434.62 | 0.09104 / 0.27450 | **22** (0) / `20;25;28;35` | 28,501 | 10194.18 | **0.018561** | **0.025594** | 0.07840 / 0.25466 | — | 0 |
| `B6` | 25.0 | 12 / `20;60` | 8963.56 | 0.08627 / 0.24732 | **22** (0) / `20;22;25;30;40` | 28,500 | 9897.59 | **0.017942** | **0.019230** | 0.07393 / 0.23625 | — | 0 |
| `B7` | 31.0 | 15 / `20;60` | 9434.62 | 0.09104 / 0.27450 | **22** (0) / `20;25;28;35` | 28,501 | 10194.18 | **0.018561** | **0.025594** | 0.07840 / 0.25466 | — | 0 |
| `B8` | 40.0 | 4 / `20;40;60` | 4221.04 | 0.08385 / 0.24445 | **10** (1) / `20;25;30` | 27,475 | 4756.24 | **0.011074** | **0.016472** | 0.07388 / 0.22627 | — | 0 |
| `B9` | 40.0 | 5 / `20;40` | 2771.76 | 0.07872 / 0.23030 | **7** (0) / `20;25` | 26,314 | 2877.87 | **0.011946** | **0.014642** | 0.06399 / 0.21216 | — | 0 |
| `B10` | 35.0 | 7 / `20;30;60` | 5352.16 | 0.08454 / 0.24038 | **12** (0) / `20;25;28` | 28,438 | 5531.77 | **0.007350** | **0.039459** | 0.08099 / 0.22812 | ERR `>100k` mẫu | 0 |
| `B11` | 33.0 | 10 / `20;40;60` | 5027.78 | 0.08427 / 0.24845 | **15** (2) / `20;25` | 27,584 | 4839.90 | **0.019721** | **0.016724** | 0.07537 / 0.22690 | — | 0 |
| `B12` | 40.0 | 3 / `20;50;60` | 3280.99 | 0.07962 / 0.23574 | **6** (0) / `20;25;28` | 28,387 | 3398.43 | **0.017781** | **0.019927** | 0.07006 / 0.22173 | — | 0 |

*(15/15 ca đạt `dat_dieu_khien_cung_s = True`: `max_dz_s_mm <= 0,019721 <= 0,020 mm`, `max_dxy_s_mm <= 0,039459 <= 0,050 mm`, `max_move_phan <= 28.530 <= 29.000`, `fw_move_loi = 0`.)*

---

### 6.2. Giải thích `b1_z_max_mm > 1,60 mm`, `b1_ax_max_deg` (`12–23°`) và sửa cổng `Đạt C6/V31`

1. **Khẳng định chỉ số & nguyên nhân lỗi cổng trước đây**:
   - Cột `b1_z_max_mm` chính là cùng chỉ số **`evaluate_b1_spline_accuracy`** (`B1 Z max`, ngưỡng cổng C6 `<= 1,60 mm`), không phải chỉ số khác.
   - Ở `LENH 09b`, `app.py:_populate_b1_b3x_table` chỉ đọc `b3x.get("meets_v31_target")`, bỏ qua `b1["z_mm"]["max"] > 1,60 mm`, khiến 4 ca vượt `1,60 mm` (`B2: 1,9243 mm`, `B3: 2,1452 mm`, `B8: 1,7943 mm`, `B10: 3,9759 mm`) vẫn báo sai là `"ĐẠT"`.
2. **Nguyên nhân kỹ thuật `B1 Z` (`1,79–3,98 mm`) & `B1 trục` (`12,5–22,8°`) trên `B2, B3, B8, B10`**:
   - Chữ đơn gốc trước ghép vẫn đạt `compose_b1_z_mm <= 1,4718 mm` (cột `compose_b1_z_mm` ở CSV). Khi áp tỉ lệ chữ viết Việt QĐ 31/2002 ở `u <= 40 mm` trên chuỗi có nhiều chữ bị co khoảng cách bước `XY` nhưng **giữ nguyên độ sâu ép bút `Z`** (`dZ = 0`), spline bậc 5 `v2_1` trong `real_preview` kết hợp phân rã nút `d1` tại các góc ngoặt gắt (`142°–171°`) tạo vọt lố cục bộ theo `Z` và góc trục bút (`b1_ax_max_deg = 12,517°–22,830°`).
   - Riêng `B5`, `B6`, `B7` (`15` chữ, `2.059` nút `d1`) chạm trần `30.000` đoạn đơn khối của `robot_curve` nội bộ nên `b1_spline_assessed = False`; trước đây cũng bị gán `"ĐẠT"` theo `B3x`, nay đổi thành `"Chưa đủ B1 spline"` (`dat_c6_v31 = None`) để không che giấu.
3. **Sửa cổng (`tich_hop/dieu_khien.py` & `app.py`) — Bảng TRƯỚC vs SAU trạng thái `Đạt C6/V31`**:

| Ca | `u` (mm) | `compose_b1_z` (mm) | `b1_z_max` (mm) | `b1_ax_max` (°) | `b3x p95 / max` (°) | Trước (`LENH 09b`) | Sau (`LENH 09c` — `Đạt C6/V31`) |
|---|---:|---:|---:|---:|---|---:|---|
| `A` | 40.0 | 1.2327 | 0.4121 | 2.818 | 0.000 / 0.002 | — | **`ĐẠT`** |
| `HOA` | 40.0 | 1.4145 | 0.3897 | 1.960 | 0.000 / 0.009 | ĐẠT | **`ĐẠT`** |
| `HOA_QUA` | 40.0 | 1.4145 | 0.4582 | 3.165 | 0.005 / 0.016 | ĐẠT | **`ĐẠT`** |
| `B1` | 32.0 | 1.2760 | 0.6892 | 7.682 | 0.001 / 0.015 | ĐẠT | **`ĐẠT`** |
| `B2` | 28.0 | 1.4718 | **1.9243** | **22.830** | 0.001 / 0.825 | ĐẠT *(sai)* | **`KHÔNG ĐẠT (B1 Z>1.6)`** |
| `B3` | 31.0 | 1.4718 | **2.1452** | **18.261** | 0.001 / 0.015 | ĐẠT *(sai)* | **`KHÔNG ĐẠT (B1 Z>1.6)`** |
| `B4` | 38.0 | 1.2760 | 1.0602 | 5.478 | 0.001 / 0.006 | ĐẠT | **`ĐẠT`** |
| `B5` | 31.0 | 1.2567 | 1.2567 *(compose)* | `-1.0` | 0.000 / 0.825 | ĐẠT *(thiếu spline)* | **`Chưa đủ B1 spline`** |
| `B6` | 25.0 | 1.2567 | 1.2567 *(compose)* | `-1.0` | 0.000 / 0.825 | ĐẠT *(thiếu spline)* | **`Chưa đủ B1 spline`** |
| `B7` | 31.0 | 1.2567 | 1.2567 *(compose)* | `-1.0` | 0.000 / 0.825 | ĐẠT *(thiếu spline)* | **`Chưa đủ B1 spline`** |
| `B8` | 40.0 | 1.4145 | **1.7943** | **16.163** | 0.020 / 0.825 | ĐẠT *(sai)* | **`KHÔNG ĐẠT (B1 Z>1.6)`** |
| `B9` | 40.0 | 1.4145 | 0.4337 | 0.885 | 0.000 / 0.009 | ĐẠT | **`ĐẠT`** |
| `B10` | 35.0 | 1.1959 | **3.9759** | **12.517** | 0.020 / 0.084 | ĐẠT *(sai)* | **`KHÔNG ĐẠT (B1 Z>1.6)`** |
| `B11` | 33.0 | 1.2567 | 0.4749 | 1.997 | 0.005 / 0.016 | ĐẠT | **`ĐẠT`** |
| `B12` | 40.0 | 1.4145 | 0.4582 | 3.165 | 0.005 / 0.016 | ĐẠT | **`ĐẠT`** |


### 6.3. Kiểm thử, tối ưu bộ nhớ mô phỏng & ảnh chụp giao diện sau sửa (`LENH 09c`)

1. **Kết quả kiểm thử trên mã nguồn cuối (`TOOL_TICH_HOP/results/A3_test_lenh09c_AG.txt`)**:
   - **Toàn bộ `pytest`**: **`80 passed, 1 skipped, 67 subtests passed in 700.19s (0:11:40)`** (`0 failed`, `EXIT_CODE = 0`). Ca duy nhất bị `SKIPPED` tạm thời trong phiên chạy toàn bộ là `test_lenh09b_hoa_mac_dinh_5_buoc_b1_b3x_khung_nhin` do lỗi nạp tài nguyên Tk (`couldn't read file "C:/Users/ADMIN/AppData/Local/Programs/Python/Python314/tcl/tk8.6/ttk/treeview.tcl": no such file or directory`) khi khởi tạo lặp lại `tk.Tk()` trên Windows Python 3.14 (dù tệp `treeview.tcl` tồn tại).
   - **Chạy bổ sung ngay trên cùng mã nguồn (không sửa đổi) cho `tests/test_a3_giao_dien_nguoi_moi.py`**: **`7 passed in 161.07s (0:02:41)`** (`0 failed, 0 skipped`, xác nhận cả `test_lenh09b_hoa_mac_dinh_5_buoc_b1_b3x_khung_nhin` và `test_lenh09c_cong_cung_s_va_khong_dat_khi_b1_z_vuot_1p6` đều `PASSED`).
   - **Chạy riêng `tests/test_a2_dinh_thoi_v425.py`**: **`5 passed, 3 subtests passed in 216.05s (0:03:36)`** (`EXIT_CODE = 0`).

2. **Tối ưu bộ nhớ mô phỏng & Xác nhận 5 ảnh chụp giao diện (`'HOA'` 40 mm)**:
   - Đã tối ưu đỉnh cấp phát mảng tạm trong `tich_hop/lqg/mo_phong.py` (tính `forcing` theo khối `65.536` dòng + `del ar` ngay sau đó) và gọi `gc.collect()` trước Bước 4 trong `app.py:on_chay_kiem_tra_day_du()` (giữ nguyên 4 hàm Tab 3 LQR).
   - Đã chụp lại và mở xem trực quan 5 ảnh `TOOL_TICH_HOP/ket_qua/A3_giao_dien_*.png`: chuỗi mặc định **`'HOA'` (`a=40 mm`)** tự chia **`3` phần** (`dt = [20.0, 25.0] ms`, `MOVE/phần = [21652, 27079, 25960]`, `d2 = 1618,83 s`, `viết 776,9 s / tổng 1623,1 s`), bảng `Kiểm toán độ chính xác V42.5` hiện `B1 xy = 0,097 / 0,506 mm`, `B1 z = 0,061 / 0,390 mm`, `B1 trục = 0,299 / 1,960°`, `B3x = 0,000 / 0,009°`, **`Đạt C6/V31 = ĐẠT`**, đủ `5` đèn xanh trên `A3_giao_dien_luong_1_nut.png` và `TCP RMS: KHÔNG=0,1440 mm | LQG=0,1440 mm`.

3. **Lệnh tái tạo**:
   ```powershell
   $env:PYTHONPATH="E:\GitHub\DATN_v1\TOOL_TICH_HOP\results\host_build\deps"
   $env:TCL_LIBRARY="C:\Users\ADMIN\AppData\Local\Programs\Python\Python314\tcl\tcl8.6"
   $env:TK_LIBRARY="C:\Users\ADMIN\AppData\Local\Programs\Python\Python314\tcl\tk8.6"
   $env:OPENBLAS_NUM_THREADS="1"; $env:OMP_NUM_THREADS="1"; $env:MKL_NUM_THREADS="1"; $env:PYTHONDONTWRITEBYTECODE="1"
   E:\datn\.venv\Scripts\python.exe E:\GitHub\DATN_v1\TOOL_TICH_HOP\scripts\kiem_lenh09c_cung_s_va_b1.py
   E:\datn\.venv\Scripts\python.exe E:\GitHub\DATN_v1\TOOL_TICH_HOP\app.py --capture-a3-ui E:\GitHub\DATN_v1\TOOL_TICH_HOP\ket_qua
   E:\datn\.venv\Scripts\python.exe -m pytest E:\GitHub\DATN_v1\TOOL_TICH_HOP\tests -v -rs --tb=short
   ```
