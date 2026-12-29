# he_so: hệ số và số liệu cơ khí của mô hình

Các file mà mô hình robot đọc vào, kèm nguồn của từng file.

| File | Nguồn | Tạo lại |
|---|---|---|
| `physics_M2026.mat` | khối lượng cân thật từng chi tiết (`6_ban_ve/robot/Bang_Can_Khoi_Luong_Chi_Tiet_Robot.xlsx`), trọng tâm và quán tính từ CAD SolidWorks | chương trình tạo file không kèm trong repo |
| `lqg_gains_v461.h`, `lqr_gains_v461.h` | hệ số LQG bản 17/12, giờ chỉ còn dùng hằng số bước và encoder | chương trình tạo file không kèm trong repo; **phải giống từng byte** với bản trong `4_stm32/firmware_stm32_khu_gon/Core/Inc` |

**K, L đang chạy trong STM32 không nằm ở đây**: xem `../lqg_phan_lech.py` và `lqg_phan_lech_he_so.h` của firmware.
