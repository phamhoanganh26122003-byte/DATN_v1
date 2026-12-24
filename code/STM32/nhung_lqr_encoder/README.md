# Nhúng LQR / LQG ghép 6 khớp vào firmware có sẵn bộ bù encoder

Module C độc lập, không phụ thuộc HAL. Dùng chung lõi `lqg_rung_khau_v461.c/.h` với firmware `lqr_lqg_v461`.

- `Inc/lqr_lqg_ghep.h`, `Src/lqr_lqg_ghep.c`: gọi `ghep_step_1khz()` mỗi 1 ms.
- `kiem_thu/test_ghep.c`: kiểm trên máy tính (7 mục, đều đạt 23/12/2026).

## Chống chồng tín hiệu
Robot có hai vòng đã khép sẵn: vòng vị trí trong driver HBS57 và (ở firmware khác) bộ bù encoder + chống rung. Nếu cộng thêm u mà không tách thì hai bộ cùng sửa một sai số.

| Nguy cơ | Cách xử lý |
|---|---|
| Hai bộ cùng phát xung bù | Khi chọn chế độ 5/6, bộ bù cũ, bộ lọc notch, shaper và giới hạn tốc độ cộng hưởng phải trả về 0. Chỉ `ghep_step_1khz` được ghi vào đường xung bù |
| Tranh việc với vòng vị trí của driver | Bỏ phần sai lệch chậm hơn 1 Hz; u chỉ xử lý rung, sai số tĩnh để driver lo |
| Encoder trễ hơn lệnh | So encoder với lệnh của đúng thời điểm trước đó: K1 18 ms, K2–K5 3 ms, K6 19 ms |
| u nhanh hơn khả năng phát xung | Tốc độ đổi u = giới hạn bộ phát (2/4/5/4/4/1 bước/ms); mô hình dùng số xung thực phát |
| Encoder mất hoặc đếm nhiễu | Lệch quá ngưỡng thì bỏ phần encoder, chạy tiếp như LQR |
| Còn dư bù khi dừng | Hết quỹ đạo kéo u về 0, vị trí cuối đúng lệnh gốc |

## Điểm nối trong firmware chính
1. Thêm chế độ 5 (LQR ghép) và 6 (LQG ghép); chỉ đổi khi robot đứng yên.
2. Mỗi 1 ms, sau khi chụp vị trí lệnh gốc, encoder và số xung bù đã phát: gọi `ghep_step_1khz()`, lấy `trim_q46` làm tốc độ xung bù duy nhất.
3. Sau quỹ đạo, giữ bộ phát chạy tới khi `ghep_con_du()` = 0.
4. Khi STOP, HOME hoặc đổi chế độ: `ghep_reset()`.
5. Chỉ dùng khi cả 6 trục là 4000 xung/vòng và 4000 đếm/vòng.

## C54 (23/12 tối)
u = −K·x_m − K₂·x_e + K_τ·τ. Hàm `lqgrk_capnhat()` nay nhận thêm τ; dùng header và `lqg_rung_khau_v461.c` cùng bản. Đã chạy lại `kiem_thu/test_ghep.c`: 7/7 đạt.

## Kiểm bằng mô phỏng (hệ số C51, mã C thật nối với mô hình robot có trễ đo được)
Giảm rung đầu bút LQR / LQG: chữ A 82,4 / 82,2 %, M 76,3 / 76,3 %, dấu hỏi 67,9 / 67,7 %. LQG với encoder đứng im 5 s giữa chữ, hoặc K2 đếm nhiễu ngẫu nhiên tới 50 đếm/ms trong 0,2 s: rung 0,057 và 0,106 mm so với 0,296 mm khi không bù; u cuối bằng 0. **Chưa chạy trên robot thật.**
