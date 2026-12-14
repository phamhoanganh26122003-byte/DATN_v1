# DATN_v1 — Hệ thống Robot 6-DOF Viết Thư Pháp & Điều Khiển LQG 1 kHz

Kho lưu trữ tổng hợp toàn bộ mã nguồn thiết kế cơ khí, xử lý ảnh trích xuất quỹ đạo, điều khiển tối ưu LQR/LQG 1 kHz, giao diện điều khiển thời gian thực STM32 và tài liệu thực nghiệm.

---

## Cấu trúc thư mục

| Thư mục | Nội dung chính |
| :--- | :--- |
| **`xu_ly_anh/`** | Hệ thống xử lý ảnh thư pháp (`GOI_THU_PHAP_V42_4_20261213`): trích xuất nét chữ, tối ưu quỹ đạo đầu bút, sinh dữ liệu 34 chữ và tài liệu tham khảo PDF. |
| **`LQR_LQG_Robot_6DOF_v2/`** | Gói mô phỏng Simscape Multibody + thiết kế Kalman/LQR 1 kHz + firmware STM32H723 (`v461`, `N = [18, 70, 100, 33, 21, 1]`), kiểm tra Python 72/72 và bộ quỹ đạo mẫu 29 chữ. |
| **`giao_dien_dieu_khien_stm32/`** | Giao diện Python điều khiển robot thời gian thực qua UART 460800 baud (`realtime.py`, giải động học thuận/nghịch, phát quỹ đạo, ghi telemetry `.jsonl`). |
| **`co_khi_solidworks_cad/`** | Bộ lắp ghép SolidWorks 3D (`canh_tay_robot_6dof.SLDASM`), các khâu/động cơ/hộp số, bản vẽ kỹ thuật 2D (`PDF`/`SLDDRW`), bảng cân khối lượng thực tế (`18,1066 kg`) và công cụ cập nhật khối lượng vào SolidWorks. |
| **`cam_bien_imu/`** | Mã đọc cảm biến IMU ICM20602 và script ghi log UDP dùng cho đo kiểm nghiệm quỹ đạo/rung động đầu bút. |
| **`bo_in_29_chu_A4_thuc_nghiem/`** | Bộ bản in 29 chữ cái khổ A4 tỷ lệ 1:1 dùng để căn chỉnh mặt phẳng giấy và đối chiếu sai số viết thực nghiệm. |
| **`bao_cao_hang_tuan/`** | Báo cáo tiến độ đồ án tốt nghiệp từ tuần 1 đến tuần 7. |

---

## Luồng làm việc tổng quát
1. **Xử lý ảnh → Quỹ đạo khớp:** `xu_ly_anh/` tạo quỹ đạo Excel/CSV (`time_s`, `q1_deg..q6_deg`).
2. **Mô phỏng & Tinh chỉnh LQG:** `LQR_LQG_Robot_6DOF_v2/` chạy kiểm chứng Simscape, tự tính `(K, L)` và xuất `lqg_gains.h` + biên dịch firmware STM32 `v461`.
3. **Chạy robot thật & Phân tích:** `giao_dien_dieu_khien_stm32/` truyền quỹ đạo xuống STM32 và ghi `run_*.jsonl`, sau đó đưa lại vào `LQR_LQG_Robot_6DOF_v2/02_XU_LY_STM32.cmd` để đối chiếu.
