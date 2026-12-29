# 3. Thuật toán LQG giảm rung

Tính phần bù rung cho robot và mô phỏng thử trước khi chạy thật. Chỉ dùng góc và vận tốc từ encoder động cơ, không dùng IMU. Thuật toán chạy ở hai nơi: phần LQR nhìn trước nằm trong tool, phần theo encoder nằm trong STM32; thư mục này giữ mô phỏng, phân tích log và bản MATLAB.

---

## 1. Tổng quan

**Lệnh động cơ = quỹ đạo gốc + LQR nhìn trước + LQG phần lệch + khử gợn**

```text
Quỹ đạo 6 khớp của cả bài
   │
   ▼
LQR nhìn trước  (máy tính, một lần trước khi chạy)
   │  tính sẵn phần bù khớp 1 đến 5, cộng vào quỹ đạo
   ▼
STM32, mỗi 1 ms, đọc encoder
   ├── khớp 2, 4: LQG phần lệch (Kalman + LQR)
   ├── khớp 1, 5: khử gợn
   └── khớp 3, 6: không bù theo encoder
   ▼
Xung tới 6 driver
```

| Phần | Làm gì |
| :--- | :--- |
| **LQR nhìn trước** | Quỹ đạo của cả bài đã biết trước, nên giải một lần cho cả bài: tìm phần bù b(t) từng khớp sao cho rung đầu bút 5–40 Hz nhỏ nhất, trong giới hạn gia tốc động cơ. Lời giải là đệ quy Riccati đi từ cuối bài về đầu bài |
| **LQG phần lệch** | Kalman (L) ước lượng độ lệch của động cơ từ encoder, khớp 4 thêm gợn bước 80 xung; LQR (K) đẩy ngược lại. Sửa những gì mô hình không biết trước |
| **Khử gợn** | Học phần lệch lặp lại theo vị trí động cơ rồi trừ đi |

Công thức: [`5_tai_lieu/NGUYEN_LY_HOAT_DONG.md`](../5_tai_lieu/NGUYEN_LY_HOAT_DONG.md), mục 4.

Bản trước, C104, dùng u = −0,5·(d + 3 ms·v) ở khớp 2 và khử gợn khớp 1, 4, 5; cách đổi giữa hai bản ở mục 3.

### Vì sao chia như vậy
- **LQR tính trên máy tính, không tính trong STM32:** STM32 chỉ biết hiện tại nên luôn bù chậm, còn máy tính thấy cả bài nên bù đúng lúc.
- **Khớp 1 và 5 chỉ khử gợn:** khớp 1 trễ 18 ms nên phản hồi luôn chậm; trong mô phỏng, thêm phản hồi ở hai khớp này không giảm được rung, có khi còn tăng.
- **Khớp 3 không bù theo encoder :** trên robot thật vòng này tự dao động khoảng 120 Hz.
- **Khớp 6 không bù:** một xung đã là 1,57 mrad (0,09°).
- **Tự bảo vệ:** xung bù dao động trên 60 Hz thì phần theo encoder tự tắt, robot vẫn chạy tiếp bằng phần LQR nhìn trước.

---

## 2. Cấu trúc thư mục

```text
3_lqg_moi/
├── CHAY_MO_PHONG.cmd        # Chạy bảng mô phỏng (cần gcc)
├── KET_QUA_MO_PHONG.md      # Bảng kết quả và điều kiện tính
├── code/                    # Mô phỏng Python, phân tích log robot
├── LQG_matlab/matlab/       # Bản MATLAB và mô hình Simulink
├── lich/                    # Quỹ đạo thử cố định của mô phỏng
└── robot_24_12.json         # Robot nhận dạng từ log 
```

---

## 3. Hướng dẫn sử dụng

| Muốn | Mở |
| :--- | :--- |
| Mô phỏng bằng Python, chạy đúng mã C của STM32 | [`code/README.md`](code/README.md) |
| Mô phỏng bằng MATLAB với quỹ đạo bất kỳ | [`LQG_matlab/matlab/README.md`](LQG_matlab/matlab/README.md) |
| Chỉnh K, L và xem rung từ log robot | nút **K, L và rung…** trong tool, xem [`2_tool_dieu_khien/README.md`](../2_tool_dieu_khien/README.md) |
| Đổi giữa hai bản C105 và C104 | `LQG_PHAN_LECH_BAT` trong `4_stm32/firmware_stm32_khu_gon/Core/Inc/lenh17_config.h`, rồi nạp lại |

---

## 4. Kết quả

**Mô phỏng**, có nhiễu động cơ đo thật; 10 chữ × 6 robot lệch thông số, cỡ chữ 40 mm:

| Cách chạy | Rung đầu bút 5–40 Hz (µm) | Giảm |
| :--- | :--- | :--- |
| KHÔNG bù | 56,4 | mốc |
| LQR | 37,1 | 34 % |
| **LQG, C105 (đang nạp)** | **30,4** | **46 %** |
| LQG, C104 (bản trước) | 22,9 | 59 % |

**Trong mô phỏng C104 giảm rung nhiều hơn C105.** Trên robot thật chưa biết bản nào hơn, vì chưa có lần nào chạy cả hai bản trên cùng một chữ. Bảng đầy đủ: [`KET_QUA_MO_PHONG.md`](KET_QUA_MO_PHONG.md).

---

## 5. Lưu ý

- `lich/c62`, `lich/a15` là quỹ đạo thử cố định, giữ nguyên để so các bản điều khiển trên cùng một bài. Quỹ đạo hiện nay của 34 chữ: `1_xu_ly_anh/ket_qua/<chữ>/11_quy_dao_robot.csv`.
- Log robot thật (`log_robot_that/`, `nhieu_do_that_chu_a.npz`) không kèm trong repo.
