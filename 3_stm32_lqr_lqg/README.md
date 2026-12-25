# Bộ điều khiển LQR/LQG cho STM32H723

Viết bằng C thuần, không phụ thuộc HAL, nên thêm được vào dự án STM32 khác và chạy thử được trên máy tính.

| File trong `Core/` | Nội dung |
|---|---|
| `Src/lqg_rung_khau_v461.c` | Luật điều khiển, gọi mỗi 1 ms: encoder → Kalman → u → số xung bù; khử gợn khớp 4 |
| `Inc/lqg_rung_khau_v461.h` | K, K₂, K_τ, L, mô hình robot, giới hạn u. File tự sinh, không sửa tay. Mã hệ số `0xDE7C2A6B` |
| `Src/lqr_lqg_ghep.c`, `Inc/lqr_lqg_ghep.h` | Lớp bọc để gắn vào firmware đã có bộ bù encoder: chỉ gọi một hàm `ghep_step_1khz()` |

## Chạy thử trên máy tính
Mở cửa sổ lệnh tại thư mục này:
```bash
gcc -ICore/Inc chay_thu_tren_may_tinh/chay_thu.c Core/Src/lqr_lqg_ghep.c Core/Src/lqg_rung_khau_v461.c -lm -o chay_thu
chay_thu
```
(Linux, macOS gõ `./chay_thu`.) Dòng cuối phải là `TAT CA DAT`. Windows chưa có gcc thì cài [MSYS2](https://www.msys2.org/) hoặc dùng gcc của STM32CubeIDE.

## Chế độ
| Chế độ | Lệnh bù |
|---|---|
| LQR | u = −K·x_m + K_τ·τ, với x_m do mô hình tính, τ là mô-men của quỹ đạo |
| LQG | như trên, trừ thêm K₂·x_e do Kalman ước lượng từ encoder |

## Gắn vào firmware của bạn
1. Chép `Core/Inc` và `Core/Src` vào dự án STM32CubeIDE.
2. Mỗi 1 ms, sau khi chụp vị trí lệnh, encoder và số xung bù đã phát, gọi `ghep_step_1khz()`; lấy `trim_q46` làm tốc độ xung bù duy nhất.
3. Hết quỹ đạo, giữ bộ phát chạy tới khi `ghep_con_du()` bằng 0. Khi dừng, về HOME hoặc đổi chế độ, gọi `ghep_reset()`.
4. Chỉ đổi chế độ khi robot đứng yên. Dùng cho robot có cả 6 trục 4000 xung mỗi vòng và encoder 4000 đếm mỗi vòng.

Hai bộ điều khiển không được cùng sửa một sai số:

| Nguy cơ | Cách xử lý |
|---|---|
| Hai bộ cùng phát xung bù | Khi bật LQR/LQG, bộ bù cũ, bộ lọc notch, shaper phải trả về 0 |
| Tranh việc với vòng vị trí của driver | Bỏ phần sai lệch chậm hơn 1 Hz, để driver tự lo |
| Encoder trễ hơn lệnh | So encoder với lệnh của đúng thời điểm trước đó: K1 18 ms, K2–K5 3 ms, K6 19 ms |
| u nhanh hơn khả năng phát xung | Tốc độ đổi u tối đa 2/4/5/4/4/1 bước mỗi ms; mô hình dùng số xung thực phát |
| Encoder mất hoặc đếm nhiễu | Lệch quá ngưỡng thì bỏ phần encoder, chạy tiếp như LQR |

## Đổi hệ số
Sửa trọng số trong `2_tool_dieu_khien/tich_hop/d_lqr_lqg/lqg_toi_uu.py`, rồi ở thư mục `2_tool_dieu_khien` chạy `.venv\Scripts\python -m tich_hop.d_lqr_lqg.xuat_lqg_rung_khau`. Đối chiếu lại bằng `4_matlab_lqr_lqg/CHAY_TAT_CA.m`.

Phần còn lại của firmware (phát xung, UART, an toàn) là mã của tác giả khác nên không kèm.

