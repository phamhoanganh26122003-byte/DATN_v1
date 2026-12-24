# Lõi LQR/LQG trên STM32H723

| File | Nội dung |
|---|---|
| `Core/Src/lqg_rung_khau_v461.c` | Luật điều khiển, gọi mỗi 1 ms: đọc góc encoder → Kalman → u → số xung bù |
| `Core/Inc/lqg_rung_khau_v461.h` | Ma trận K, K₂, K_τ, L, mô hình robot, giới hạn u. File này tự sinh, không sửa tay |

- Chế độ 1 = LQR: u = −K·x (mô hình) + K_τ·τ. Chế độ 3 = LQG: thêm phần Kalman từ encoder.
- Đổi hệ số: sửa `code/TOOL_TICH_HOP/tich_hop/lqg/lqg_toi_uu.py` rồi chạy `python -m tich_hop.lqg.xuat_lqg_rung_khau`.
- Đối chiếu với MATLAB: `LQR/matlab/CHAY_TAT_CA.m`.

Phần còn lại của firmware (phát xung, UART, an toàn) có mã của tác giả khác nên không kèm.
