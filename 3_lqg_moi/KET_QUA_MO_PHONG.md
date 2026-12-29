# Kết quả mô phỏng, chạy lại 29/12/2026

**Đây là mô phỏng, không phải số đo robot.** Lệnh: `python cham_sat_log.py` trong `code/`, 10 chữ (A, B, E, M, O, S, V, Ê, Đ, dấu huyền) × 6 robot có thông số lệch ngẫu nhiên, cỡ chữ 40 mm. Mô hình đã chỉnh cho khớp 12 log thật ngày 24/12 và chạy đúng mã C sẽ nạp xuống STM32. Số trong bảng: lúc bút trên giấy, RMS, trung bình 60 lượt. Quỹ đạo thử là bộ cố định `lich/c62`, lập trước khi đổi sang chạy êm ngày 28/12 (chữ A 14,6 giây, hiện nay 19,1 giây), giữ nguyên để so các bản điều khiển trên cùng một bài. Kết quả với lịch hiện nay: bảng C105 trong `../4_stm32/README.md`.

Hai bản LQG khác nhau ở phần chạy trong STM32, chọn bằng `LQG_PHAN_LECH_BAT` trong `lenh17_config.h`:
- **C105** (đang nạp): Kalman + LQR riêng cho khớp 2 và 4, khử gợn khớp 1, 5.
- **C104**: Kalman khớp 2 với u = −0,5·(d + 3 ms·v), khử gợn khớp 1, 4, 5.

## Có nhiễu động cơ đo thật
Nhiễu là phần lệch của encoder khớp 2 đến 5 trong log ngày 24/12 mà gợn và ma sát chưa giải thích được, đặt vào chỗ ngẫu nhiên của bài. Đây là bảng nên dùng để đoán robot thật.

| Cách chạy | Rung 5–40 Hz (µm) | Giảm | Robot xấu nhất (µm) | Sai số đầu bút (µm) | Giảm |
|---|---|---|---|---|---|
| KHÔNG | 56,4 | mốc | 60,2 | 387 | mốc |
| LQR | 37,1 | 34 % | 40,0 | 171 | 56 % |
| **LQG, C105 (đang nạp)** | **30,4** | **46 %** | 33,5 | 114 | 71 % |
| LQG, C104 | 22,9 | 59 % | 23,7 | 112 | 71 % |
| Bỏ phần Kalman, còn LQR nhìn trước và khử gợn | 30,1 | 47 % | 31,5 | 113 | 71 % |
| LQG cũ (trước 26/12) | 49,5 | 12 % | 54,1 | 177 | 54 % |

## Bỏ nhiễu đo thật, chỉ mô hình
| Cách chạy | Rung 5–40 Hz (µm) | Giảm | Robot xấu nhất (µm) | Sai số đầu bút (µm) | Giảm |
|---|---|---|---|---|---|
| KHÔNG | 49,4 | mốc | 53,2 | 386 | mốc |
| LQR | 25,4 | 49 % | 28,6 | 169 | 56 % |
| **LQG, C105 (đang nạp)** | 15,6 | 68 % | 16,4 | 110 | 71 % |
| LQG, C104 | 14,3 | 71 % | 15,6 | 110 | 72 % |
| Bỏ phần Kalman, còn LQR nhìn trước và khử gợn | 12,9 | 74 % | 13,8 | 110 | 72 % |
| LQG cũ (trước 26/12) | 39,9 | 19 % | 43,6 | 174 | 55 % |

## Đọc hai bảng này
- Phần lớn mức giảm đến từ LQR nhìn trước và khử gợn.
- Có nhiễu đo thật thì Kalman của C104 bớt thêm 7,2 µm, còn vòng khớp 2 của C105 với K, L hiện nay không bớt thêm. Thử thay riêng khớp 2 bằng luật C104, giữ khớp 4 của C105 (3 chữ × 3 robot): 29,7 còn 22,7 µm, nên chỗ kém nằm ở khớp 2.
- C105 thắng hay thua trên robot thật thì chưa biết: phải chạy cùng một chữ với cả hai bản rồi so.

## Chọn hệ số Kalman của bản C83 thế nào (26/12, trước C104)
Số trong mục này là của bản ngày 26/12, Kalman ở khớp 2 và 3. Khớp 3 đã tắt từ C104 vì tự dao động trên robot thật.
- Nối thẳng Kalman 36 trạng thái của LQG cũ vào quỹ đạo đã có phần LQR làm rung tăng từ 12,3 lên 22,8 µm (5 chữ × 4 robot): nó coi cả phần ma sát đã bù là lệch và bù thêm lần nữa. Vì vậy phải trừ ma sát đã biết và thiết kế lại phần phản hồi.
- Dò trên A, M, S, Ê, Đ, V × 5 robot. Kiểm trên B, E, I, K, O, HOA × 5 robot khác, nhiễu tính lại từ cả 5 log KHÔNG: LQG giảm 62 %, bỏ Kalman giảm 48 %, Kalman có lợi ở cả 30 lượt.
- Trễ xung bù dài thêm 4 ms: LQG vẫn giảm 56 %. Dài thêm 8 ms: phản hồi mất ổn định, phần canh dao động tắt nó ở cả 30 lượt, LQG còn giảm 26 %, bằng lúc không có Kalman.

## Đối chiếu với đo thật
12 log ngày 24/12, chữ "a", firmware cũ, `python so_sanh_lan_chay.py ../log_robot_that/*.npz` trong `code/`: LQR giảm 16 %, LQG cũ giảm 14 %.
