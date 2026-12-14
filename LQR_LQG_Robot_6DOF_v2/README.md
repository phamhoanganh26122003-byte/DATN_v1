# LQR / LQG Robot 6-DOF (v2 — Portable Package)

Gói mã nguồn chuẩn hoá và di động cho hệ thống điều khiển **Kalman + LQR 1 kHz** (robot 6 bậc tự do viết thư pháp, mô phỏng Simscape Multibody + kiểm chứng Python + firmware STM32H723).  
Tất cả đường dẫn đều dùng đường dẫn tương đối theo vị trí thư mục này — có thể sao chép hoặc giải nén sang bất kỳ máy tính Windows nào để chạy.

---

## 1. Cấu trúc thư mục

| Thành phần | Vai trò |
| :--- | :--- |
| `01_MO_PHONG_LQG.cmd` | **Chạy mô phỏng MATLAB/Simulink (1 ca LQG)**: nhấp đúp để chạy quỹ đạo chữ `c` mặc định, hoặc **kéo-thả** file Excel/CSV quỹ đạo (vd. `sim\mau_chuoi_ac.xlsx`) vào biểu tượng file này. |
| `01b_SO_SANH_LQG.cmd` | **Mô phỏng & so sánh (Có LQG vs Không bù)**: nhấp đúp để so sánh chữ `c` mặc định, hoặc **kéo-thả** file Excel/CSV chữ bất kỳ vào đây. |
| `02_XU_LY_STM32.cmd` | **Phân tích log STM32**: nhấp đúp chạy file mẫu `stm32\mau_encoder.csv`, hoặc kéo-thả file `.jsonl` / `.csv` thu từ robot thật. |
| `03_KIEM_TRA_PYTHON.cmd` | **Kiểm tra ổn định 72 trường hợp** bằng Python/SciPy độc lập (không cần mở MATLAB). |
| `04_BUILD_FIRMWARE_STM32.cmd` | **Biên dịch firmware STM32** ra file `.elf` (tự động tìm STM32CubeIDE / GNU ARM toolchain). |
| `chay_test.m` | **Chạy nhanh trong MATLAB đang mở**: gõ `chay_test` vào Command Window để bật hộp thoại chọn chế độ (`1 / 2 / 4 ca`) và chọn file Excel/CSV bất kỳ. |
| `requirements.txt` | Danh sách thư viện Python cần thiết (`numpy`, `scipy`). |
| `cad/` | File vật lý `physics_M2026.mat`, dữ liệu CAD `robot_v2_DataFile.m`, XML và toàn bộ 26 file `.STEP`. |
| `controller/` | Thiết kế Kalman + LQR 1 kHz, tham số robot `robot_params_v2.m`, kiểm tra 72 ca (`audit_72_v2.m`, `kiem_tra_python_v2.py`); tự động tạo `thiet_ke_v2.mat` đồng bộ `N6 = 1` ở lần chạy MATLAB đầu tiên. |
| `model/` | Mô hình Simscape/Simulink (`robot_v2_co_cau.slx`, `robot_v2_lqg.slx`), mô hình ma sát/độ rơ `params_losses_M2026.json`, script dựng lại mô hình. |
| `sim/` | Quỹ đạo mẫu (`kin_chu_c.mat`, `mau_chuoi_ac.xlsx`), bộ nạp quỹ đạo Excel `nap_quy_dao_v2.m`, script chạy và xuất đồ thị (`chay_chu_c_v2.m`). |
| `stm32/` | Script MATLAB sinh `lqg_gains.h`, phân tích telemetry `.jsonl`/`.csv`, và project firmware `firmware_lqg\ENCODER\`. |
| `results/` | Thư mục trống mặc định; mọi kết quả chạy mới sẽ tự động lưu vào đây theo từng lần chạy. |

---

## 2. Yêu cầu phần mềm

1. **MATLAB & Simulink** (khuyến nghị **R2021b – R2024b**):
   - Cần các toolbox: **Simulink**, **Simscape**, **Simscape Multibody**, **Control System Toolbox**.
   - Launcher tự tìm `matlab.exe` qua `PATH`, Windows Registry hoặc các ổ đĩa. Nếu máy cài ở đường dẫn riêng, đặt biến môi trường `MATLAB_EXE=C:\duong_dan\bin\matlab.exe`.
2. **Python 3.9+** (để chạy kiểm tra độc lập hoặc hỗ trợ build STM32):
   ```bat
   pip install -r requirements.txt
   ```
3. **STM32CubeIDE** (tùy chọn — chỉ cần khi biên dịch lại firmware `04_BUILD_FIRMWARE_STM32.cmd`):
   - Tự động tìm STM32CubeIDE trong các thư mục cài đặt chuẩn trên mọi ổ đĩa hoặc `arm-none-eabi-gcc` + `make` trên `PATH` (hoặc đặt biến môi trường `STM32CUBEIDE_DIR`).

---

## 3. Hướng dẫn chạy nhanh

### A. Kiểm tra toán học 72 trường hợp (Python, ~5 giây)
1. Cài đặt thư viện: `pip install -r requirements.txt`
2. Nhấp đúp `03_KIEM_TRA_PYTHON.cmd`.
3. Kết quả chuẩn phải đạt **`Stable 72 /72`** (`max rho ~ 0.9908`) và lưu tại `results\python_crosscheck_R6400\`.

### B. Mô phỏng Simscape + LQG (MATLAB GUI)
1. Đảm bảo không có phiên MATLAB khác đang mở nếu chạy từ Windows (hoặc nếu MATLAB đang mở sẵn tại thư mục này, chỉ cần gõ **`chay_test`** vào Command Window để chọn chế độ và file chữ bất kỳ).
2. Nhấp đúp **`01_MO_PHONG_LQG.cmd`** (chạy 1 ca LQG) hoặc **`01b_SO_SANH_LQG.cmd`** (so sánh LQG vs Không bù), hoặc kéo-thả file Excel chữ (vd. `sim\mau_chuoi_ac.xlsx`) thẳng vào 1 trong 2 file `.cmd` đó.
3. MATLAB tự nạp thông số, tự động thiết kế lại LQG (`thiet_ke_v2.mat`) và sinh `lqg_gains.h` ở lần chạy đầu tiên (để luôn đồng bộ với `N = [18, 70, 100, 33, 21, 1]`), chạy mô phỏng Simscape 6-DOF và xuất đồ thị/CSV vào `results\<timestamp>_...\`.
4. Nếu muốn chạy đủ 4 ca (`Không bù / LQG / LQG+FF vật lý / LQG+FF nhận dạng`), chọn mục `4 ca` trong `chay_test` hoặc đặt `V2_SO_SANH=3` trước khi gọi file `.cmd`.

### C. Xử lý log & biên dịch firmware STM32
1. Sửa chế độ hoạt động nếu cần tại `stm32\firmware_lqg\cau_hinh_lqg.txt` (`che_do = quan_sat` hoặc `ap_dung`, `dau_encoder = ...`).
2. Chạy `01_MO_PHONG_LQG.cmd` hoặc `02_XU_LY_STM32.cmd` ít nhất một lần để MATLAB xuất đồng bộ `lqg_gains.h`.
3. Nhấp đúp `04_BUILD_FIRMWARE_STM32.cmd` để biên dịch ra `stm32\firmware_lqg\ENCODER\Debug\ENCODER.elf`.

---

## 4. Thông số cấu hình v2 hiện tại & lưu ý an toàn

- **Tỉ số truyền trong mô hình:** `N = [18, 70, 100, 33, 21, 1]` (khớp **J4 = 33, J5 = 21** đồng bộ với giao diện Python; **J6 truyền trực tiếp N = 1**, độ rơ hộp số J6 = `0`, ma sát Coulomb J6 giả định `0.02 N·m`, hiệu suất `η = 1`).
- **Tổng khối lượng cơ cấu:** `18.1066 kg` (theo cân thực tế M2026).
- **Thiết kế bộ điều khiển:** Kalman 6 trạng thái + LQR 1 kHz (`Ts = 0.001 s`), giữ cố định `R = 6400`, hysteresis lượng tử xung `0.75`.
- **Cảnh báo an toàn trước khi chạy phần cứng thật:**
  - Luôn giữ `che_do = quan_sat` trong `stm32\firmware_lqg\cau_hinh_lqg.txt` ở lần chạy đầu để kiểm tra tương quan chiều encoder (`02_XU_LY_STM32.cmd`).
  - Xác nhận cả MATLAB, firmware (`lqg_gains.h`) và giao diện Python đều dùng đúng `N = [18, 70, 100, 33, 21, 1]` trước khi chuyển sang `che_do = ap_dung`.
  - Các chỉ số sai số trong mô phỏng Simscape **không** thay thế cho kiểm chứng đo đạc trên robot thật.
