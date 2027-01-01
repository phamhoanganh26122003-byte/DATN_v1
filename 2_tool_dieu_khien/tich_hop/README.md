# tich_hop: phần tính toán của tool

Mã tính toán của tool, chia thư mục theo đúng thứ tự một chữ đi qua. Giao diện nằm ở `app.py` bên ngoài; cách dùng tool: [`../README.md`](../README.md).

```text
a_ghep_chu/        chữ gõ vào → các điểm trên giấy
   ▼
b_lap_lich/        các điểm → lịch chạy của 6 khớp
   ▼
c_kiem_an_toan/    kiểm trước khi cho chạy
   ▼
d_lqr_lqg/         thiết kế bộ điều khiển LQG
   ▼
e_robot_that/      nối robot, đo và báo cáo

dung_chung/        động học, hệ trục, đường dẫn: cả năm phần trên đều dùng
```

---

## a_ghep_chu: từ chữ gõ vào tới các điểm trên giấy
| File | Việc |
|---|---|
| `ghep_chu.py` | Cửa vào: `tao_quy_dao("HOA", 40)` trả về cả chuỗi điểm |
| `ti_le_chu_viet.py` | Cỡ từng chữ theo mẫu chữ Việt, đặt dấu, khoảng cách |
| `chu_hoan_thien.py` | Đọc gói 34 chữ và dấu đã hoàn thiện |
| `goc_but.py` | Quy tắc góc bút: chỉ đổi khi đang kéo nét |
| `do_dam_net.py` | Mọi chữ đậm như nhau |
| `chuan_xu_ly_anh.py` | Cỡ thật của 34 chữ lúc xử lý ảnh, dùng để suy tỉ lệ phóng và bề rộng nét |
| `ngoi_that.py` | Số đo bút lông thật: độ ấn Z ra bề rộng nét theo cỡ chữ |
| `vung_viet.py` | Vùng robot viết được, tự xuống dòng |
| `lam_min_quy_dao.py`, `lam_tron_net.py` | Cách làm trơn cũ, chỉ dùng khi không dựng được đường liền mạch |
| `xuat_excel.py`, `thoi_gian_thuc.py` | Xuất Excel, chia điểm mỗi 10 ms |

## b_lap_lich: từ điểm tới lịch chạy của 6 khớp
| File | Việc |
|---|---|
| `dieu_khien.py` | Cửa vào: `kiem_tra_quy_dao(...)` lập lịch rồi kiểm, trả lịch gửi STM32 |
| **`bu_san.py`, `lq_nhin_truoc.py`** | Phần LQR của LQG: tính bù rung cho cả bài rồi cộng vào quỹ đạo |
| `duong_lien_mach.py` | Nối các nét thành một đường trơn, tốc độ kéo đều, không dừng để hạ, nhấc hay xoay bút |
| `thoi_gian_chu.py` | Dò tốc độ viết nhanh nhất theo v/s, v/s², không nhanh hơn 5 giây mỗi chữ |
| `lap_lich_khong_deu.py` | Tìm tốc độ nhanh nhất mà không khớp nào vượt trần |
| `loc_quy_dao.py` | Lọc êm đúng tần số riêng của tay, phát sớm khớp trễ; đặt d1, d3 cố định 2 giây |
| `pvt_q46.py` | Đổi lịch ra số nguyên gửi STM32 và kiểm lại |
| `dinh_thoi_v425.py`, `dinh_hinh_dau_vao.py` | Cách chia thời gian khác, mặc định tắt |

## c_kiem_an_toan: trước khi cho chạy
| File | Việc |
|---|---|
| `kiem_move_firmware.py` | Lịch có đúng luật và giới hạn của firmware không |
| `kiem_duong_dau_but.py` | Đầu bút lệch vị trí, hướng bao nhiêu dọc đường |
| `kiem_rpy_dau_but.py` | Góc Roll, Pitch, Yaw trong file Excel có đúng không |

## d_lqr_lqg: thiết kế bộ điều khiển
| File | Việc |
|---|---|
| `mo_hinh.py` | Mô hình robot: động cơ, lò xo, khâu; quán tính, trọng lực |
| `lqg_rung_khau.py` | Tính K, L, K_τ |
| `lqg_toi_uu.py` | Trọng số của LQR (và LQG trước 26/12). Đổi ở đây |
| **`lqg_phan_lech.py`** | Bộ LQG đang chạy trong STM32: tính K, L từ Q, R, W, V; đọc, ghi file `.h`; tính vòng kín đúng như mã C |
| `gains.py`, `bo_dieu_khien.py` | Đọc hệ số từ `he_so/` |
| `xuat_lqg_rung_khau.py` | Ghi hệ số ra file `.h` cho STM32 |
| `he_so_lqr.py` | Tính u cho file Excel tự NHẬP và chạy tay; đọc log |

## e_robot_that: nối robot, đo và báo cáo
| File | Việc |
|---|---|
| `tab_robot_that.py`, `bang_stm32_day_du.py`, `bang_nhung.py` | Màn hình tab Điều khiển robot, gắn giao diện điều khiển của robot |
| `giao_dien_lqr.py` | Tab Điều khiển LQR: thông số, số liệu và đồ thị 6 khớp |
| `gui_doan.py` | Gửi quỹ đạo xuống STM32, giữ sẵn tới 62 đoạn |
| **`rung_sau_lqg.py`** | Rung đầu bút trước và sau LQG, tính từ log robot thật; dò từng số |
| `cua_so_he_so.py` | Cửa sổ K, L và rung |
| `noi_u_excel.py` | u cho file Excel tự NHẬP; trần 7,8 vòng/s; tự dừng khi mất bước |
| `chay_tay_co_bu.py` | Chọn Chạy thường / Chạy LQG và hộp xác nhận; chạy tay có bù: đổi lệnh chạy tay của bảng từ MOVE sang PVT êm có u, chạy xong tắt bù |
| `stm32_link.py`, `du_lieu_robot.py` | Khung truyền với STM32; ghi và tính số đo 1000 mẫu mỗi giây |
| `nap_firmware.py` | Nạp firmware qua ST-LINK, kiểm ngược sau khi nạp |
| `ve_rung.py`, `xem_rung.py` | Đồ thị rung từ encoder |
| `ho_so.py`, `ho_so_hinh.py`, `mau_ho_so/` | Xuất hồ sơ kết quả để người khác kiểm lại |

## dung_chung: phần dùng chung
| File | Việc |
|---|---|
| `nguon_mo/` | Động học thuận, nghịch, kích thước robot, đổi quỹ đạo sang lệnh. Do đồ án tự viết |
| `nguon_dong_hoc.py` | Chọn `nguon_mo` hay phần mềm robot nếu có |
| `he_truc.py`, `chuan_he_truc.py`, `quy_dao.py` | Quy ước hệ trục, kiểu dữ liệu quỹ đạo |
| `duong_dan.py`, `don_ban_cu.py`, `tu_kiem.py` | Chỗ để thư mục, dọn file cũ do tool tạo, tự kiểm |
