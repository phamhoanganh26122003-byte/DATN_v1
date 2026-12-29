# 4. Bộ điều khiển STM32H723

Firmware nhận quỹ đạo từ tool, phát xung cho 6 động cơ và bù rung theo encoder mỗi 1 ms. Bản đang dùng là **C105 (29/12/2026)**.

---

## 1. Tổng quan

```text
Tool trên máy tính
   │  từng đoạn quỹ đạo, đã cộng phần LQR nhìn trước (UART, CRC16)
   ▼
STM32H723
   │  nội suy đa thức bậc 3 trong mỗi đoạn, phát xung 6 trục
   │  mỗi 1 ms: đọc 6 encoder → LQG phần lệch khớp 2, 4; khử gợn khớp 1, 5 → cộng xung bù
   │  canh rung, giới hạn xung bù, dừng khẩn
   ▼
6 driver HBS57 → động cơ
```

| Hạng mục | Thông số |
| :--- | :--- |
| Vi điều khiển | STM32H723ZGT6, vòng điều khiển 1 kHz |
| File nạp | `ENCODER_KHU_GON.bin`, 105.280 byte, địa chỉ `0x08000000` |
| SHA-256 | `cbd21051444a6365a37c51ed8680d4cae28aafb810f40462eb0fcb085e5a1f77` |
| Mã hệ số | `0xDE7C2A6B` |
| Chế độ dùng từ tool | 0: Chạy thường (không bù); 4: Chạy LQG |

---

## 2. Cấu trúc thư mục

```text
4_stm32/
├── firmware_stm32_khu_gon/      # Dự án STM32CubeIDE
├── firmware_stm32_khu_gon.zip   # Dự án trên, đủ file để biên dịch và nạp
└── chay_thu_tren_may_tinh/      # Chạy thử mã C trên máy tính, không cần mạch
```

**Thư mục `firmware_stm32_khu_gon` trên GitHub thiếu `main.c`, 5 file đi cùng và file nạp.** Muốn biên dịch thì giải nén file zip ngay tại `4_stm32`, chép đè lên thư mục cùng tên. Lý do: xem mục *Không kèm trong repo* ở [README gốc](../README.md). Chi tiết mã nguồn: [`firmware_stm32_khu_gon/README.md`](firmware_stm32_khu_gon/README.md).

---

## 3. Hướng dẫn sử dụng

### Nạp firmware
1. Giải nén `firmware_stm32_khu_gon.zip` như trên.
2. Nối ST-Link, rồi chọn một trong hai cách:
   - bấm nút **NẠP** ở tab Điều khiển robot của tool;
   - dùng STM32CubeProgrammer, nạp file `.bin` tại địa chỉ `0x08000000`.
3. Mở lại tool và nối COM. Firmware cũ thì nút **Chạy LQG** từ chối.

### Chạy thử trên máy tính

Cần gcc, không cần mạch:

| File trong `chay_thu_tren_may_tinh/` | Việc | Cần `main.c` |
| :--- | :--- | :--- |
| `thu_khu_gon.c` | thử LQG phần lệch và khử gợn; `KIEM_TRA.cmd` tự chạy khi máy có gcc | không |
| `thu_main.py` | chạy `main.c` thật với phần cứng giả, ở cả bốn chế độ (Linux) | có |

---

## 4. Kết quả

### Rung đầu bút (mô phỏng)

Mô phỏng mã C, trung bình 10 chữ, rung 5–40 Hz (µm), **chưa có nhiễu động cơ đo thật**:

| Lịch, độ cứng khớp | KHÔNG | C104 | C105 |
|---|---|---|---|
| 15 mm/s, cứng | 44,2 | 15,0 | 16,3 |
| 15 mm/s, mềm | 31,1 | 14,5 | 15,8 |
| tự động 10–15 s, cứng | 52,1 | 21,4 | 24,0 |
| tự động 10–15 s, mềm | 38,4 | 18,9 | 22,0 |

Có nhiễu đo thật thì C105 kém C104 rõ hơn, xem [`3_lqg_moi/KET_QUA_MO_PHONG.md`](../3_lqg_moi/KET_QUA_MO_PHONG.md). C105 đã nạp và chạy trên robot ngày 29/12, nhưng chưa có lần nào đo C104 và C105 trên cùng một chữ.

### Chạy `main.c` trên máy tính (phần cứng giả lập)

15 lịch chữ ở cả bốn chế độ, 350 443 vòng 1 ms mỗi chế độ: số vòng tưởng robot đã nghỉ, số lần ngắt bù nhầm, số lần sai vị trí cuối đều bằng 0.

---

## 5. Các bản firmware

| Bản | Thay đổi chính |
| :--- | :--- |
| **C105** ( đang dùng) | Chế độ LQG chạy bộ LQG phần lệch ở khớp 2 và 4. Muốn về C104: đặt `LQG_PHAN_LECH_BAT 0` trong `Core/Inc/lenh17_config.h` rồi bấm NẠP |
| C104  | Tắt bù theo encoder ở khớp 3 vì trên robot thật vòng này tự dao động khoảng 120 Hz; thêm canh rung khớp 2. Đo trên robot : rung khớp 3 trên 60 Hz còn 0,6 xung (trước 8,3 xung) |
| 26/12 | Thêm chế độ 4 (LQG); sửa lỗi giật 25 Hz |

**Lỗi giật 25 Hz đã sửa thế nào:** gói `6_stm32_khu_gon` xác định "đang chạy" bằng cờ `dma_generating`. Cờ này về 0 trong khe giữa hai đoạn quỹ đạo, mỗi 40 ms một lần. Vòng 1 ms đọc trúng khe thì coi xung bù bằng 0, tay máy giật 25 lần mỗi giây. Nay hàm `pvt_dang_phat()` tính cả đoạn còn chờ trong hàng đợi; không đổi giới hạn an toàn, luật điều khiển hay hệ số nào. Thử 38 lịch chữ × 3 pha đồng hồ, 2 136 680 vòng mỗi chế độ (trước khi thêm Kalman): số vòng tưởng robot đã nghỉ từ 17 026 còn **0**.

---

## 6. Lưu ý

- **Khởi động luôn ở chế độ 0, không bù.** Chỉ bù khi chọn Chạy LQG trong tool.
- Tool nhận ra bản này qua khung trạng thái `0x96`, byte 85 bit 2.
- Chế độ 3 là LQG, giữ lại để chạy lại số liệu cũ; tool không còn nút cho nó.
- Khi chạy robot phải có người đứng cạnh nút dừng khẩn.
