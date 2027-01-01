# 3. Thuật toán LQG giảm rung

Tính phần bù rung cho robot và mô phỏng thử trước khi chạy thật. Chỉ dùng góc và vận tốc từ encoder động cơ. Thuật toán chạy ở hai nơi: phần LQR nhìn trước nằm trong tool, phần theo encoder nằm trong STM32; thư mục này giữ mô phỏng, phân tích log và bản MATLAB.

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
   ├── khớp 1 đến 6: LQG phần lệch (Kalman + LQR)
   ├── khớp 2, 4: bù thêm gợn bước do Kalman ước lượng
   └── khớp 1, 5: khử gợn
   ▼
Xung tới 6 driver
```

| Phần | Làm gì |
| :--- | :--- |
| **LQR nhìn trước** | Quỹ đạo của cả bài đã biết trước, nên giải một lần cho cả bài: tìm phần bù b(t) từng khớp sao cho rung đầu bút 5–40 Hz nhỏ nhất, trong giới hạn gia tốc động cơ. Lời giải là đệ quy Riccati đi từ cuối bài về đầu bài |
| **LQG phần lệch** | Kalman (L) ước lượng độ lệch của động cơ từ encoder, khớp 2, 4 thêm gợn bước 80, 40, 20 xung; LQR (K) đẩy ngược lại. Sửa những gì mô hình không biết trước |
| **Khử gợn** | Học phần lệch lặp lại theo vị trí động cơ rồi trừ đi |

Công thức: [`5_tai_lieu/NGUYEN_LY_HOAT_DONG.md`](../5_tai_lieu/NGUYEN_LY_HOAT_DONG.md), mục 4.

Đang dùng bản C116 (31/12/2026), đủ 6 khớp. `LQG_PHAN_LECH_BAT = 0` thì chỉ còn Kalman khớp 2 và khử gợn khớp 1, 4, 5; cách đổi ở mục 3.

### Vì sao chia như vậy
- **LQR tính trên máy tính, không tính trong STM32:** STM32 chỉ biết hiện tại nên luôn bù chậm, còn máy tính thấy cả bài nên bù đúng lúc.
- **Khớp 1, 6:** driver làm mượt lệnh nên chậm khoảng 20 ms. Độ chậm này là bình thường, phải trừ ra trước khi đưa vào Kalman. Khớp 1 thêm bộ chặn dải quanh 2,6 Hz: tăng độ lợi mà không có nó thì vòng kín tự lắc 4,4 Hz (bản C114, 31/12).
- **Khớp 3:** bản đầu đuổi theo phần lệch quanh 110–120 Hz nên tự dao động. Nay Kalman ước lượng riêng phần đó và không đưa vào lệnh bù.
- **Khớp 6:** một xung đã là 1,57 mrad (0,09°) nên chỉ bù tối đa 3 xung.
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
| Tắt LQG 6 khớp, về bản Kalman khớp 2 | `LQG_PHAN_LECH_BAT` trong `4_stm32/firmware_stm32_khu_gon/Core/Inc/lenh17_config.h`, rồi nạp lại |

---

## 4. Kết quả

**Mô phỏng**, có nhiễu động cơ đo thật; 10 chữ × 6 robot lệch thông số, cỡ chữ 40 mm:

| Cách chạy | Rung đầu bút  | Giảm |
| :--- | :--- | :--- |
| KHÔNG bù | 56,4 | mốc |
| LQR | 38,2 | 32 % |
| Bỏ phần Kalman, còn LQR nhìn trước và khử gợn | 31,2 | 45 % |
| **LQG, C116 (đang dùng)** | **35,5** | **37 %** |
| LQG, C105 (29/12) | 30,4 | 46 % |
| LQG, C104 | 22,9 | 59 % |

**Trong mô phỏng này C116 giảm rung ít hơn các bản trước.** Robot mô phỏng chỉnh theo log ngày 24/12; C116 chỉnh theo log robot ngày 28–31/12, nhắm vào phần lệch chậm khỏi quỹ đạo. Trên robot thật ngày 31/12, "hello" 70 mm: lệch chậm 76,9 còn 37,1 µm, rung 5–40 Hz 31,6 còn 24,5 µm (số chưa bù tính từ cùng log). Bảng đầy đủ: [`KET_QUA_MO_PHONG.md`](KET_QUA_MO_PHONG.md).

---

## 5. Lưu ý

- `lich/c62`, `lich/a15` là quỹ đạo thử cố định, giữ nguyên để so các bản điều khiển trên cùng một bài. Quỹ đạo hiện nay của 34 chữ: `1_xu_ly_anh/ket_qua/<chữ>/11_quy_dao_robot.csv`.
- Log robot thật (`log_robot_that/`, `nhieu_do_that_chu_a.npz`) không kèm trong repo.
