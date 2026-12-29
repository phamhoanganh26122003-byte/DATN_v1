# firmware_stm32_khu_gon: mã STM32H723, LQG và khử gợn

Dự án STM32CubeIDE của bộ điều khiển, phát triển từ firmware LQR/LQG bản 25/12. Bản đang nằm trong `build/` là **C105 (29/12)**, đã chạy trên robot cùng ngày. Tổng quan, cách nạp và kết quả: [`../README.md`](../README.md).

---

## 1. Cấu trúc thư mục

```text
firmware_stm32_khu_gon/
├── ENCODER.ioc              # Cấu hình chân và ngoại vi (STM32CubeMX)
├── Core/
│   ├── Inc/                     # File .h: hệ số, cấu hình, an toàn
│   ├── Src/                     # File .c: vòng điều khiển, LQG, khử gợn
│   └── Startup/
├── Drivers/                 # Thư viện của ST
├── build/                   # build_arm_gcc.sh, file nạp và mã SHA-256
└── STM32H723ZGTX_FLASH.ld
```

| File chính | Việc |
| :--- | :--- |
| `Core/Src/main.c` | vòng điều khiển 1 kHz, giao thức UART (0x30 / 0x31 / 0x96 / 0x97), phát xung PVT, an toàn |
| `Core/Inc/lqg_phan_lech_v461.h`, `lqg_phan_lech_he_so.h` | LQG phần lệch khớp 2, 4, đang dùng (C105), và hệ số K, L của nó |
| `Core/Src/lqg_rung_khau_v461.c`, `Core/Inc/lqg_rung_khau_v461.h` | khử gợn, LQR, LQG các bản trước và bộ hệ số |
| `Core/Inc/canh_rung_v461.h` | canh rung trên 60 Hz |
| `Core/Inc/lenh17_config.h` | cấu hình vòng kín, chọn C105 hay C104 |
| `Core/Inc/ctrl_runtime_v461.h`, `safety_v461.h`, `lqg_gains_v461.h`, `lqr_gains_v461.h` | trạng thái, an toàn, hằng số encoder và bước |

---

## 2. Biên dịch và nạp

Thư mục này trên GitHub thiếu `main.c`, 5 file của tác giả firmware gốc và file nạp. Giải nén `../firmware_stm32_khu_gon.zip` chép đè lên trước khi biên dịch.

- **STM32CubeIDE:** File → Import → Existing Projects into Workspace → chọn thư mục này → Build Debug. Tên dự án là `ENCODER_KHU_GON` nên mở song song với bản cũ được.
- **Dòng lệnh** (arm-none-eabi-gcc 13.2.1, −O2, 0 cảnh báo), kết quả nằm trong `out/`, trùng từng byte với `build/ENCODER_KHU_GON.bin`:
  ```bash
  bash build/build_arm_gcc.sh out
  ```
- **Nạp:** nút **NẠP** của tool, hoặc STM32CubeProgrammer qua ST-Link tại địa chỉ `0x08000000`.

SHA-256 của file nạp: `cbd21051444a6365a37c51ed8680d4cae28aafb810f40462eb0fcb085e5a1f77`.

---

## 3. Các chế độ điều khiển

| Chế độ (lệnh 0x30 từ tool) | Ý nghĩa |
|---|---|
| 0 KHÔNG | không bù; vẫn gửi dữ liệu encoder 1 kHz để đo rung gốc |
| 1 LQR | u = −K·x̂ + K_τ·τ, x̂ dự báo từ mô hình (τ tham chiếu + xung bù đã phát) |
| 3 LQG cũ | bản trước 26/12, tool không còn dùng: LQR ở trên + Kalman 36 trạng thái trên phần dư encoder **đã canh trễ driver** (C40): u = −K·x_m − K₂·x_e + K_τ·τ |
| **4 LQG** | quỹ đạo đã có phần LQR tính cho cả bài trên máy tính; STM32 thêm LQG phần lệch ở khớp 2, 4 và khử gợn khớp 1, 5 (C105). Đặt `LQG_PHAN_LECH_BAT 0` thì là C104: u = −0,5·(lệch + 3 ms·vận tốc lệch) ở khớp 2, khử gợn khớp 1, 4, 5 |

### LQG và hệ số

- **Trễ driver (C50, 23/12):** đo từ log robot thật: K1 18 ms, K2–K5 3 ms, K6 19 ms (`LQGRK_D_REF`). Bản C40 khai 19 ms cho cả 6 khớp nên LQG làm K2, K3 tự dao động 15–24 Hz. Tốc độ đổi u nay bằng đúng giới hạn bộ phát xung bù. C51: hệ số tin encoder của LQG còn 0,25 (trước 0,5) để chịu trễ lệch tốt hơn; K không đổi. Đo lại trễ thì sửa `TRE_LENH_MS` trong `tich_hop/d_lqr_lqg/lqg_toi_uu.py`, chạy `xuat_lqg_rung_khau`, build lại.
- **Khớp 3 thôi bù theo encoder ở chế độ 4 (C104, 29/12).** Sáng 29/12, chữ abc, c, n 70 mm: encoder khớp 3 rung trên 60 Hz 9,4–10,1 xung RMS khi chạy LQG (5 log), 0,6–0,7 xung khi KHÔNG (4 log), đỉnh phổ 118–121 Hz. Đó là vòng bù tự dao động; ngưỡng canh C53 của khớp 3 là 20 xung nên không ngắt. Nay `KL_G[2] = 0`, và `canh_rung_v461.h` khóa bù khớp 3 bằng 0 ở chế độ 4.
- **Kết quả C104 trên robot:** chữ y 70 mm, LQG, rung encoder khớp 3 trên 60 Hz: 8,3 xung (10:36, bản cũ) → 0,6 xung (10:42, bản C104), xung bù khớp 3 bằng 0.
- **C105 (29/12): bộ LQG phần lệch**, từ gói `LQG_cho_STM32`. `lqg_phan_lech_v461.h` chạy Kalman và LQR riêng ở khớp 2 và khớp 4 (khớp 4 gồm cả gợn 80 xung); khớp 1, 5 giữ khử gợn cũ; khớp 3, 6 không bù. Kalman ước lượng riêng rung quanh 110 Hz và không bù theo nó. Hệ số ở `lqg_phan_lech_he_so.h`.
  - Khác gói gốc một chỗ: khớp 2 trừ phần ma sát đảo chiều mà quỹ đạo đã bù sẵn (`lqgrk_da_bu_san`), không thì bù hai lần.
  - **Đổi bộ:** `LQG_PHAN_LECH_BAT` trong `Core/Inc/lenh17_config.h`, 1 là bộ này, 0 là bản C104; đổi rồi bấm NẠP, tool tự biên dịch.
  - Mô phỏng mã C, 10 chữ, 4 cách lập lịch và độ cứng khớp: xem bảng trong `../README.md`. Trong mô phỏng bộ này **chưa hơn** C104.
- **Bù trực tiếp mô-men (C54):** K_τ·τ dùng mô-men của quỹ đạo đã biết trước, nên bù đi trước thay vì đợi lệch rồi kéo lại. Trọng lực trong τ tính theo ma trận HOME → vùng viết: **đặt chế độ khi robot đang ở HOME** thì τ đúng nhất. Xung bù đổi từng nấc 0,55 bước (trước 1,5).
- Bộ hệ số `Core/Inc/lqg_rung_khau_v461.h` sinh từ tool (`python -m tich_hop.d_lqr_lqg.xuat_lqg_rung_khau`), **không sửa tay**. Mã hệ số giữ như bản cũ (`0xDE7C2A6B`), gửi về tool để đối chiếu KHỚP / KHÔNG KHỚP.

---

## 4. An toàn

- **Canh dao động (C53):** ở chế độ 3 và 4, RMS trượt 80 ms của phần dư encoder trên 6 Hz vượt 12/15/20/12/10 bước (K1–K5) thì phần bù theo encoder tắt dần trong 50 ms và giữ tắt tới lần đặt chế độ sau; LQG lúc đó chỉ còn phần LQR và khử gợn. Báo bằng cờ b4 của khung 0x97.
- **Canh rung trên 60 Hz (C104):** khớp 2 (chế độ 3, 4) và khớp 3 (chế độ 3): RMS 50 ms vượt 6 xung liền 60 ms thì kéo bù của khớp đó về 0 trong 50 ms, giữ tới lần đặt chế độ sau, báo bằng cờ b4 khung 0x97. Chạy hàm C này trên 10 log LQG 28–29/12: khớp 2 cao nhất 3,4 xung, không cắt lần nào.
- **Khởi động luôn ở chế độ 0, không bù.** Chỉ bù khi người dùng bấm chạy LQR hoặc LQG ở tab Điều khiển robot và đồng ý trong hộp xác nhận.
- Bù chỉ khi đang chạy quỹ đạo PVT. Giới hạn an toàn: tối đa 2/4/5/4/4/1 bước/ms; tự ngắt khi tổng bù vượt ngưỡng (cả hai chế độ) hoặc khi sai số encoder vượt ngưỡng (**chỉ LQG**; từ C49 LQR không ngắt theo encoder vì không dùng encoder để tính bù); trạng thái ước lượng bị NaN/Inf → xóa bộ ước lượng, ngắt bù và bật cờ TRIP; kéo bù về 0 ở cuối quỹ đạo; ALARM, E-STOP, IWDG 2 s, mất liên lạc → giảm tốc rồi dừng.
- Muốn khóa hẳn vòng kín (chỉ đo): đặt `ROBOT_CTRL_ALLOW_APPLY 0` trong `Core/Inc/lenh17_config.h` rồi build lại.

---

## 5. Khác với firmware bản 25/12

- `Core/Inc/lqg_phan_lech_v461.h`, `lqg_phan_lech_he_so.h`: LQG phần lệch khớp 2, 4, đang dùng (C105).
- `Core/Src/lqg_rung_khau_v461.c`: khử gợn khớp 1 (chu kỳ 40 và 20 xung) và khớp 5; khớp 4 giữ nguyên từng dòng của bản cũ. `lqgrk_gon_khop1 = 0` tắt phần khớp 1 và 5.
- `Core/Src/lqg_rung_khau_v461.c`, các hằng `KL_…`: Kalman lệch động cơ của chế độ 4 bản C104, chỉ dùng khi `LQG_PHAN_LECH_BAT 0`. `KL_G` là độ mạnh từng khớp, từ C104 chỉ còn khớp 2; đặt cả sáu bằng 0 thì chỉ còn LQR nhìn trước và khử gợn.
- `Core/Src/main.c`: chế độ 4 (LQG: phần LQR nằm trong quỹ đạo, STM32 chạy Kalman và khử gợn); vị trí xung dùng để khử gợn tính cả xung bù đang nằm trong bộ đệm DMA, trước đây lệch tối đa một nấc xung trong 0,64 ms.
- `Core/Inc/ctrl_runtime_v461.h`: file bản trên GitHub bị thiếu, viết lại từ bản 20/12; với bản cũ biên dịch ra `.bin` trùng từng byte. Ở đây nhận thêm chế độ 4.
- `Core/Src/main.c`, hàm `pvt_dang_phat()`: sửa lỗi giật 25 Hz (gói `6_stm32_khu_gon` chưa có), xem `../README.md`. Khung 0x96 byte 85: bit 1 là đã sửa lỗi này, bit 2 là chế độ 4 có Kalman (LQG).
- Số phiên bản gửi về tool vẫn là 461.

Cách chạy robot: [`2_tool_dieu_khien/README.md`](../../2_tool_dieu_khien/README.md), mục 4.
