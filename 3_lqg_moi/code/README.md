# code: mô phỏng LQG và phân tích log bằng Python

Mô phỏng robot bằng đúng mã C sẽ nạp xuống STM32, và tính rung từ log của robot thật. Thuật toán và kết quả: [`../README.md`](../README.md).

---

## 1. Cấu trúc thư mục

| File | Việc |
| :--- | :--- |
| `cham_sat_log.py` | bảng so các cách bù, mô phỏng sát log thật |
| `mo_phong_sat_log.py` | robot mô phỏng đã chỉnh theo 12 log thật  |
| `mo_phong_v4.py`, `mo_phong_v4.c` | robot mô phỏng bản đầu, kiểm giới hạn gia tốc và tốc độ |
| `so_sanh_lan_chay.py`, `uoc_luong_dau_but.py` | tính rung đầu bút từ log robot thật, so các lần chạy |
| `nhan_dang_log.py`, `chinh_theo_log.py` | nhận dạng robot từ log, chỉnh phần bù theo robot đó |
| `kiem_lq_nhin_truoc.py` | kiểm phần LQR nhìn trước (pytest) |
| `noi_tool.py` | nối thư mục này với tool và firmware |

### Phần điều khiển nằm ở đâu

Các file trên gọi thẳng mã đang dùng, không giữ bản sao:

| File | Việc |
| :--- | :--- |
| `../../2_tool_dieu_khien/tich_hop/d_lqr_lqg/mo_hinh.py` | mô hình tay máy: động cơ, lò xo, khâu |
| `../../2_tool_dieu_khien/tich_hop/d_lqr_lqg/lqg_rung_khau.py`, `lqg_toi_uu.py` | tính K, K_τ cho LQR (và L của LQG cũ) |
| `../../2_tool_dieu_khien/tich_hop/d_lqr_lqg/lqg_phan_lech.py` | LQG đang chạy trong STM32: K, L từ trọng số, vòng kín để xem trước rung |
| `../../2_tool_dieu_khien/tich_hop/b_lap_lich/lq_nhin_truoc.py` | **phần LQR nhìn trước**: `tinh_bu` (phần bù trơn), `lam_tron_nut` (tròn xung sao cho ít rung) |
| `../../2_tool_dieu_khien/tich_hop/b_lap_lich/bu_san.py` | gắn vào lịch của tool, kiểm giới hạn, chặn bù hai lần |
| `../../4_stm32/firmware_stm32_khu_gon/Core/Src/lqg_rung_khau_v461.c` | luật chạy trên STM32: khử gợn, LQR, và Kalman của bản C104 |
| `../../4_stm32/firmware_stm32_khu_gon/Core/Inc/lqg_phan_lech_v461.h` | LQG phần lệch chạy trên STM32 (C105) |

---

## 2. Cài đặt

- Dùng Python của tool: chạy `2_tool_dieu_khien/CAI_DAT.cmd` một lần.
- Các lệnh ghi "có" ở cột gcc cần trình biên dịch C. Windows: giải nén [w64devkit](https://github.com/skeeto/w64devkit/releases) vào gốc ổ đĩa đang chứa repo, ví dụ `E:\w64devkit`; `CHAY_MO_PHONG.cmd` tự tìm thấy. Gõ lệnh trực tiếp thì gcc phải có trong PATH.

---

## 3. Hướng dẫn sử dụng

Bấm đúp `CHAY_MO_PHONG.cmd` ở thư mục trên để ra bảng so sánh. Từ cửa sổ lệnh, tại thư mục này:

### Chạy được ngay với bản tải từ GitHub

| Lệnh | Việc | Cần gcc |
| :--- | :--- | :--- |
| `python cham_sat_log.py` | bảng mô phỏng sát log thật (2–10 phút tùy máy) | có |
| `python mo_phong_v4.py bang c62` | bảng mô phỏng bản đầu, 15 chữ × 9 cách | có |
| `python mo_phong_v4.py gioi_han` | mọi đường lệnh có trong giới hạn gia tốc, tốc độ động cơ không | có |
| `python -m pytest -q kiem_lq_nhin_truoc.py` | kiểm phần LQR nhìn trước trên 15 chữ (cần pytest) | không |

### Cần log robot của bạn

| Lệnh | Việc |
| :--- | :--- |
| `python so_sanh_lan_chay.py ../../2_tool_dieu_khien/ket_qua/robot_that/*.jsonl` | rung của các lần chạy do tool ghi, có cả LQG |
| `python so_sanh_lan_chay.py ../log_robot_that/*.npz` | rung đo thật của 12 lần chạy (log không kèm trong repo) |
| `python chinh_theo_log.py <log KHÔNG bù> --stm32_moi -o ../../2_tool_dieu_khien/configs/bu_san_robot.json` | chỉnh phần bù theo đúng robot của bạn |

---

## 4. Lưu ý

- `../../2_tool_dieu_khien/configs/bu_san_robot.json` đang để `{"khop": "nhan_dang"}`: bù theo robot nhận dạng từ 12 log .
- Thiếu `nhieu_do_that_chu_a.npz` thì `cham_sat_log.py` chỉ ra bảng không có nhiễu đo thật.
- Mọi số của mô phỏng không thay được số đo trên robot.
