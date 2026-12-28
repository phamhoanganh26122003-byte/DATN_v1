# firmware_stm32_lqr_lqg — code nhúng STM32H723 duy nhất: điều khiển robot + giảm rung LQR / LQG

Đây là **một bản firmware duy nhất** để chạy robot 6 trục thật. LQR và LQG chạy ngay trên STM32 ở 1 kHz, đọc 6 encoder,
tính lệnh bù và **phát xung bù thật vào động cơ** khi tool bật vòng kín. Không có bản mô phỏng hay bản "chỉ quan sát" riêng:
mô phỏng nằm ở giao diện Python (`../../2_tool_dieu_khien`, Tab 3), dùng **cùng bộ hệ số** với firmware.

Thư mục này chính là **dự án STM32CubeIDE** (`.project`, `.cproject`, `ENCODER.ioc`, `Core/`, `Drivers/`).

## File để nạp
- **`build/ENCODER_LQR_LQG.bin`**, SHA256 `a0ba315595dce151f3c16f2e58b5e8e689cf143967a9a8dfe526b265799b445c` (xem `build/SHA256.txt`).
- Nạp từ tool: Tab 5, nút **⬇ NẠP BẢN MỚI NHẤT**. Nếu mã trong `Core/` khác `build/NGUON.txt`, tool tự biên dịch lại rồi mới nạp, nên không còn cảnh sửa mã mà nạp nhầm file cũ. Hoặc dùng STM32CubeProgrammer qua ST-Link, địa chỉ `0x08000000`. Hoặc Import dự án vào CubeIDE, build Debug, rồi Run.
- Build bằng dòng lệnh ra đúng file trên: `bash build/build_arm_gcc.sh out` (arm-none-eabi-gcc 13.2.1, cờ như CubeIDE Debug −O2, 0 cảnh báo).

## Hoạt động
| Chế độ (lệnh 0x30 từ tool) | Ý nghĩa |
|---|---|
| 0 KHÔNG | không bù; vẫn gửi dữ liệu encoder 1 kHz để đo rung gốc |
| 1 LQR | u = −K·x̂ + K_τ·τ, x̂ dự báo từ mô hình (τ tham chiếu + xung bù đã phát) |
| 3 LQG | LQR ở trên + Kalman 36 trạng thái trên phần dư encoder **đã canh trễ driver** (C40): u = −K·x_m − K₂·x_e + K_τ·τ |

- **Trễ driver (C50, 23/12):** đo từ log robot thật: K1 18 ms, K2–K5 3 ms, K6 19 ms (`LQGRK_D_REF`). Bản C40 khai 19 ms cho cả 6 khớp nên LQG làm K2, K3 tự dao động 15–24 Hz. Tốc độ đổi u nay bằng đúng giới hạn bộ phát xung bù. C51: hệ số tin encoder của LQG còn 0,25 (trước 0,5) để chịu trễ lệch tốt hơn; K không đổi. Đo lại trễ thì sửa `TRE_LENH_MS` trong `tich_hop/d_lqr_lqg/lqg_toi_uu.py`, chạy `xuat_lqg_rung_khau`, build lại.
- **Canh dao động (C53):** ở chế độ LQG, RMS trượt 80 ms của phần dư encoder trên 6 Hz vượt 12/15/20/12/10 bước (K1–K5) thì phần bù theo encoder tắt dần trong 50 ms và giữ tắt tới lần đặt chế độ sau; LQG lúc đó bằng LQR. Báo bằng cờ b4 của khung 0x97.
- **Bù trực tiếp mô-men (C54):** K_τ·τ dùng mô-men của quỹ đạo đã biết trước, nên bù đi trước thay vì đợi lệch rồi kéo lại. Trọng lực trong τ tính theo ma trận HOME → vùng viết: **đặt chế độ khi robot đang ở HOME** thì τ đúng nhất. Xung bù đổi từng nấc 0,55 bước (trước 1,5).
- **Khởi động luôn ở chế độ 0, không bù.** Chỉ bù khi người dùng bấm chạy LQR hoặc LQG ở Tab 5 và đồng ý trong hộp xác nhận.
- Bù chỉ khi đang chạy quỹ đạo PVT. Giới hạn an toàn: tối đa 2/4/5/4/4/1 bước/ms; tự ngắt khi tổng bù vượt ngưỡng (cả hai chế độ) hoặc khi sai số encoder vượt ngưỡng (**chỉ LQG**; từ C49 LQR không ngắt theo encoder vì không dùng encoder để tính bù); trạng thái ước lượng bị NaN/Inf → xóa bộ ước lượng, ngắt bù và bật cờ TRIP; kéo bù về 0 ở cuối quỹ đạo; ALARM, E-STOP, IWDG 2 s, mất liên lạc → giảm tốc rồi dừng.
- Bộ hệ số `Core/Inc/lqg_rung_khau_v461.h` sinh từ tool (`python -m tich_hop.d_lqr_lqg.xuat_lqg_rung_khau`), **không sửa tay**. Mã hệ số `0xDE7C2A6B` gửi về tool để đối chiếu KHỚP / KHÔNG KHỚP.
- Muốn khóa hẳn vòng kín (chỉ đo): đặt `ROBOT_CTRL_ALLOW_APPLY 0` trong `Core/Inc/lenh17_config.h` rồi build lại.

## File chính
- `Core/Src/main.c`: toàn bộ chương trình trong một file, chú thích tiếng Việt. Đầu file có sơ đồ chân, bảng lệnh UART, bảng điều kiện tự dừng và mục lục 20 mục.
- `Core/Src/lqg_rung_khau_v461.c`, `Core/Inc/lqg_rung_khau_v461.h`: LQR / LQG và bộ hệ số.
- `Core/Inc/lenh17_config.h`: cấu hình vòng kín và cờ an toàn.
- `Core/Inc/ctrl_runtime_v461.h`, `safety_v461.h`, `lqg_gains_v461.h`, `lqr_gains_v461.h`: trạng thái, an toàn, hằng số encoder/bước.

## Thứ tự chạy robot (người dùng tự làm, có người đứng cạnh nút dừng khẩn)
Làm trong tool, Tab 5 "Robot thật"; dòng chữ cam "Bước tiếp" nhắc việc cần bấm:
1. Cắm ST-LINK, KẾT NỐI trong tool rồi bấm **NẠP LQR/LQG (mới nhất)**: tool tự khóa PHANH, không cần tắt nguồn động lực. Chưa kết nối được thì tắt nguồn động lực và đỡ cánh tay trước.
2. KẾT NỐI → PHANH → EN1…EN6 → ON → SÉT GỐC. Nếu mở `realtime_gon.py` ngoài tool thì không bấm "NẠP FW (v461)": nút đó nạp firmware gốc, mất LQR/LQG.
3. Gõ chữ → **Tạo chữ và đưa vào**.
4. Chạy **KHÔNG bù** để có mức rung gốc, rồi **LQR**, rồi **LQG** (có hộp xác nhận). Lần đầu nên dùng chữ nhỏ, tốc độ thấp.
5. Xem % giảm rung ở bảng So sánh.
