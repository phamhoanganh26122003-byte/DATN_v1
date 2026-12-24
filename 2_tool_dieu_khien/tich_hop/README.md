# tich_hop: phần tính toán của tool

Đọc theo chữ cái đầu tên thư mục: đó cũng là thứ tự một chữ đi qua.

## a_ghep_chu: từ chữ gõ vào tới các điểm trên giấy
| File | Việc |
|---|---|
| `ghep_chu.py` | Cửa vào: `tao_quy_dao("HOA", 40)` trả về cả chuỗi điểm |
| `ti_le_chu_viet.py` | Cỡ từng chữ theo mẫu chữ Việt, đặt dấu, khoảng cách |
| `chu_hoan_thien.py` | Đọc gói 34 chữ và dấu đã hoàn thiện |
| `goc_but.py` | Góc bút chỉ đổi khi đang kéo nét, tối đa 1° mỗi mm |
| `do_dam_net.py` | Mọi chữ đậm như nhau |
| `lam_min_quy_dao.py`, `lam_tron_net.py` | Thêm điểm giữa, làm tròn góc gãy |
| `xuat_excel.py`, `thoi_gian_thuc.py` | Xuất Excel, chia điểm mỗi 10 ms |

## b_lap_lich: từ điểm tới lịch chạy của 6 khớp
| File | Việc |
|---|---|
| `dieu_khien.py` | Cửa vào: `kiem_tra_quy_dao(...)` lập lịch rồi kiểm, trả lịch gửi STM32 |
| `lap_lich_khong_deu.py` | Tìm tốc độ nhanh nhất mà không khớp nào vượt trần |
| `loc_quy_dao.py` | Lọc êm đúng tần số riêng của tay, phát sớm khớp trễ |
| `pvt_q46.py` | Đổi lịch ra số nguyên gửi STM32 và kiểm lại |
| `dinh_thoi_v425.py`, `dinh_hinh_dau_vao.py` | Cách chia thời gian khác, mặc định tắt |

## c_kiem_an_toan: trước khi cho chạy
| File | Việc |
|---|---|
| `kiem_move_firmware.py` | Lịch có đúng luật và giới hạn của firmware không |
| `kiem_duong_dau_but.py` | Đầu bút lệch vị trí, hướng bao nhiêu dọc đường |
| `kiem_rpy_dau_but.py` | Góc Roll, Pitch, Yaw trong file Excel có đúng không |

## d_lqr_lqg: thiết kế và mô phỏng bộ điều khiển
| File | Việc |
|---|---|
| `mo_hinh.py` | Mô hình robot: động cơ, lò xo, khâu; quán tính, trọng lực |
| `lqg_rung_khau.py` | Tính K, L, K_τ |
| `lqg_toi_uu.py` | Trọng số đang dùng. Đổi ở đây |
| `mo_phong.py` (`_sim_fast.c` để chạy nhanh khi máy có gcc) | Mô phỏng KHÔNG / LQR / LQG |
| `so_sanh_rung.py`, `mo_phong_34_chu.py` | Bảng, đồ thị so rung một chữ hoặc cả 34 chữ |
| `gains.py`, `bo_dieu_khien.py` | Đọc hệ số từ `he_so/` |
| `xuat_lqg_rung_khau.py` | Ghi hệ số ra file `.h` cho STM32 |

## e_robot_that: nối robot, đo và báo cáo
| File | Việc |
|---|---|
| `tab_robot_that.py`, `bang_stm32_day_du.py`, `bang_nhung.py` | Màn hình Tab 5, gắn giao diện điều khiển của robot |
| `stm32_link.py`, `du_lieu_robot.py` | Khung truyền với STM32; ghi và tính số đo 1000 mẫu mỗi giây |
| `nap_firmware.py` | Nạp firmware qua ST-LINK, kiểm ngược sau khi nạp |
| `ve_rung.py`, `xem_rung.py` | Đồ thị rung từ encoder |
| `ho_so.py`, `ho_so_hinh.py`, `mau_ho_so/` | Xuất hồ sơ kết quả để người khác kiểm lại |

## dung_chung
| File | Việc |
|---|---|
| `nguon_mo/` | Động học thuận, nghịch, kích thước robot, đổi quỹ đạo sang lệnh. Do đồ án tự viết |
| `nguon_dong_hoc.py` | Chọn `nguon_mo` hay phần mềm robot nếu có |
| `he_truc.py`, `chuan_he_truc.py`, `quy_dao.py` | Quy ước hệ trục, kiểu dữ liệu quỹ đạo |
| `duong_dan.py`, `don_ban_cu.py`, `tu_kiem.py` | Chỗ để thư mục, dọn file cũ do tool tạo, tự kiểm |
