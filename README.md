# Robot 6 bậc viết thư pháp chữ Việt

Đồ án thiết kế, chế tạo và điều khiển tay máy khớp quay 6 bậc tự do viết chữ thư pháp tiếng Việt. Đầu vào là video nhóm tự quay cảnh viết tay 34 chữ và dấu. Xử lý ảnh biến mỗi video thành quỹ đạo bút của một chữ, tool ghép các chữ thành từ, tính toán tạo chuỗi quỹ đạo 6 khớp rồi gửi xuống mạch STM32H723 để robot viết lại. Bộ điều khiển LQG giảm rung đầu bút, chỉ dùng phản hồi từ encoder động cơ.

![Chữ A: từ video viết tay tới chữ robot viết (mô phỏng)](1_xu_ly_anh/ket_qua/A/00_12_buoc.png)

---

## 1. Tổng quan kiến trúc hệ thống

Dữ liệu đi qua 5 chặng, đánh số trùng với tên thư mục:

```text
Video viết tay 34 chữ và dấu  (0_du_lieu_vao)
   │
   ▼
Xử lý ảnh, 12 bước  (1_xu_ly_anh)
   │  đo tư thế bút từ khối mã ArUco, nắn phẳng tờ A4, tìm nét và thứ tự nét,
   │  đổi bề rộng nét thành độ ấn → X Y Z, Roll Pitch Yaw của từng chữ
   ▼
Tool trên máy tính  (2_tool_dieu_khien)
   │  ghép chữ → động học ngược → lập lịch 6 khớp, mỗi 20 ms một nút → kiểm an toàn
   ▼
LQR nhìn trước  (3_lqg_moi, chạy trong tool)
   │  tính sẵn phần bù rung cho cả bài rồi cộng vào quỹ đạo
   │  [UART 460800 baud, khung có CRC16]
   ▼
STM32H723  (4_stm32)
   │  phát xung 6 trục, đọc 6 encoder; mỗi 1 ms: LQG phần lệch khớp 2, 4 và khử gợn khớp 1, 5
   ▼
6 driver HBS57 + động cơ bước vòng kín → tay máy → bút
```

### Thông số kỹ thuật chính

| Hạng mục | Thông số |
| :--- | :--- |
| Cấu trúc cơ khí | Tay máy khớp quay 6 bậc, tư thế gốc `HOME = (0, 90, 0, 0, −90, 0)°` |
| Kích thước (bảng DH) | a1 = 55, a2 = 330; d1 = 134, d4 = 373, d6 = 258 mm (d6 tính tới mũi bút, đổi được trong tool) |
| Tỉ số truyền 6 khớp | 18 : 70 : 100 : 33 : 21 : 1 |
| Truyền động | Driver HBS57, 4000 xung/vòng; encoder 4000 đếm/vòng, 1 xung lệnh = 1 đếm encoder |
| Động học | Thuận theo bảng DH; ngược giải tích, tối đa 8 nghiệm, chọn nghiệm gần điểm trước nhất |
| Dữ liệu chữ | 29 chữ cái tiếng Việt và 5 dấu thanh; chưa có F, J, W, Z và chữ số |
| Tỉ lệ chữ | Theo mẫu chữ viết tay của Quyết định 31/2002/QĐ-BGDĐT |
| Quỹ đạo | Đường liền mạch, bút không dừng để xoay; độ ấn tối đa 8 mm, nghiêng bút tối đa 45° |
| Vi điều khiển | STM32H723ZGT6, vòng điều khiển 1 kHz, tối đa 50 kHz xung mỗi trục |
| Truyền thông | UART 460800 baud (chọn được 921600, 2000000), kiểm lỗi CRC16 |
| Nguồn cấp | 54 V cho 6 driver; 24 V qua nút dừng khẩn cho 2 phanh từ (khâu 2, 3); 5 V cho mạch điều khiển |
| Giảm rung | LQG = LQR + Kalman từ encoder; hai chế độ: **Chạy thường** và **Chạy LQG** |

### LQG gồm những gì

| Phần | Chạy ở đâu | Làm gì |
| :--- | :--- | :--- |
| LQR nhìn trước, khớp 1 đến 5 | máy tính, một lần trước khi chạy | biết trước cả quỹ đạo nên tính sẵn phần bù rung rồi cộng vào quỹ đạo |
| LQG phần lệch, khớp 2 và 4 | STM32, mỗi 1 ms | Kalman (L) ước lượng độ lệch của động cơ từ encoder, LQR (K) đẩy ngược lại |
| Khử gợn, khớp 1 và 5 | STM32, mỗi 1 ms | học phần lệch lặp lại theo vị trí của động cơ rồi trừ đi |

Khớp 6 không bù, vì 1 xung đã là 0,09°.

---

## 2. Cấu trúc thư mục

```text
DATN_v1/
├── 0_du_lieu_vao/           # Danh sách 34 video có hình, thông số máy quay, khối mã, thứ tự nét
├── 1_xu_ly_anh/             # 12 bước: video → góc bút, nét, độ ấn → quỹ đạo từng chữ
│   ├── ma_nguon/                # Mã nguồn theo 4 giai đoạn
│   ├── ket_qua/                 # Kết quả từng bước của 34 chữ và dấu
│   └── du_lieu/data_input/      # 34 video gốc (Git LFS, 2,9 GB)
├── 2_tool_dieu_khien/       # Tool: ghép chữ, lập lịch, kiểm an toàn, gửi robot, xem rung
│   ├── tich_hop/                # Phần tính toán, chia theo thứ tự làm việc
│   ├── xu_ly_net_chu/           # Dữ liệu 34 chữ tool đang dùng và mã ghép nét
│   └── configs/                 # Tỉ lệ chữ, tốc độ viết
├── 3_lqg_moi/               # Thuật toán LQG và mô phỏng
│   ├── code/                    # Mô phỏng Python, phân tích log
│   └── LQG_matlab/matlab/       # Bản MATLAB và Simulink
├── 4_stm32/                 # Bộ điều khiển viết bằng C cho STM32H723
│   ├── firmware_stm32_khu_gon/  # Dự án STM32CubeIDE
│   ├── firmware_stm32_khu_gon.zip   # Dự án trên, đủ file để biên dịch và nạp
│   └── chay_thu_tren_may_tinh/  # Chạy thử mã C trên máy tính
├── 5_tai_lieu/              # Nguyên lý hoạt động, tài liệu tham khảo
├── 6_ban_ve/                # Bản vẽ robot SolidWorks và PDF, bản in 29 chữ A4
├── 7_bao_cao/               # Báo cáo tiến độ tuần 1 đến 9
├── KIEM_TRA.cmd             # Kiểm cả bộ một lượt
└── README.md
```

Mỗi thư mục từ `0_du_lieu_vao` đến `7_bao_cao` có `README.md` riêng: phần đó làm gì, gồm file nào, chạy thế nào.

---

## 3. Cài đặt môi trường

1. **Tải về:** bấm **Code → Download ZIP**, giải nén **cả thư mục**. ZIP không kèm 34 video gốc; tool và số đo vẫn chạy đủ. Muốn có video thì lấy repo bằng [GitHub Desktop](https://desktop.github.com/).
2. **Cài [Python 3.11 trở lên](https://www.python.org/downloads/)**, tích **Add python.exe to PATH** và giữ mặc định *tcl/tk*.
3. **Cài thư viện:** chạy `2_tool_dieu_khien/CAI_DAT.cmd` một lần. Thư viện nằm trong `2_tool_dieu_khien/.venv`, khoảng 500 MB.

Linux, macOS: xem [`2_tool_dieu_khien/README.md`](2_tool_dieu_khien/README.md). Bản MATLAB cần R2016b trở lên, không cần toolbox.

---

## 4. Hướng dẫn sử dụng

### Bước 1: Ghép chữ
1. Mở `2_tool_dieu_khien/CHAY_TOOL.cmd`.
2. Tab **Ghép chữ**: gõ chuỗi, ví dụ `HOA`, và chiều cao chữ (chiều cao chữ a, o, tính bằng mm).
3. Bấm **Tạo & xem** để xem đường bút và góc bút. Muốn lưu thì bấm **Xuất Excel...**.

### Bước 2: Làm chữ mới từ video *(bỏ qua nếu dùng 34 chữ có sẵn)*
1. Kéo file video thả vào `1_xu_ly_anh/CHAY.cmd`. Video phải quay bút có gắn khối mã.
2. Xem hình 12 bước trong `1_xu_ly_anh/ket_qua`. Bảng của cả 34 chữ: `1_xu_ly_anh/ket_qua/DANH_MUC.xlsx`.
3. Gõ `NAP` để đưa chữ vào tool, rồi bấm **Tạo & xem**.

### Bước 3: Chạy robot *(cần phần không kèm trong repo, xem mục 7)*
1. Kiểm tra đủ nguồn, vùng làm việc trống, có người đứng cạnh nút dừng khẩn.
2. Giải nén `4_stm32/firmware_stm32_khu_gon.zip` ngay tại `4_stm32`, chép đè. Nạp firmware bằng nút **NẠP** trong mục *Nạp firmware, chi tiết* của tab **Điều khiển robot**.
3. Ở tab **Ghép chữ** bấm **Sang điều khiển robot**. Tool tự lập lịch và kiểm; chữ không đạt thì báo lý do và không cho chạy.
4. Kết nối cổng COM, đưa robot về HOME.
5. Chọn **Chạy thường** cho lần đầu, rồi bấm **Chạy quỹ đạo**. Chạy ổn mới chọn **Chạy LQG**.
6. Xem rung và chỉnh K, L bằng nút **K, L và rung…**; so hai lần chạy bằng nút **So sánh hai chế độ**.

---

## 5. Mô phỏng, kiểm thử và bản vẽ

- **Kiểm cả bộ:** bấm đúp `KIEM_TRA.cmd`. Dòng cuối phải là **ĐẠT TẤT CẢ**. Không cần robot.
- **Mô phỏng bằng MATLAB:** mở MATLAB tại `3_lqg_moi/LQG_matlab/matlab`, rồi gõ:
  ```matlab
  CHAY_QUY_DAO('quy_dao/A_xu_ly_anh.csv')
  ```
- **Mô phỏng bằng Python, chạy đúng mã C của STM32:** xem [`3_lqg_moi/code/README.md`](3_lqg_moi/code/README.md). Thuật toán: [`3_lqg_moi/README.md`](3_lqg_moi/README.md).
- **Bản vẽ robot:** `6_ban_ve/robot/ban_ve_2D` (PDF để xem, SLDDRW để sửa), bản lắp `6_ban_ve/robot/canh_tay_robot_6dof.SLDASM`.
- **Công thức và cách hoạt động:** [`5_tai_lieu/NGUYEN_LY_HOAT_DONG.md`](5_tai_lieu/NGUYEN_LY_HOAT_DONG.md).

### Kết quả hiện nay

| Mục | Kết quả | Loại số |
| :--- | :--- | :--- |
| Chữ và dấu qua hết các mục kiểm, cỡ 40 mm | 34/34 | mô phỏng |
| Chữ robot viết phủ đúng vết mực viết tay, trung bình 34 chữ | 92,4 % | mô phỏng |
| Rung đầu bút 5–40 Hz: KHÔNG bù → LQG | 56,4 → 30,4 µm (giảm 46 %) | mô phỏng, có nhiễu động cơ đo thật |
| Sai số đầu bút: KHÔNG bù → LQG | 387 → 114 µm (giảm 71 %) | mô phỏng, có nhiễu động cơ đo thật |

Hai dòng rung và sai số là trung bình 10 chữ × 6 robot lệch thông số; bảng đầy đủ và điều kiện tính ở [`3_lqg_moi/KET_QUA_MO_PHONG.md`](3_lqg_moi/KET_QUA_MO_PHONG.md). Đây chưa phải số đo trên robot.

---

## 6. Một số lưu ý khi vận hành

- **Tool báo không có Python 3.11+ kèm tkinter:** cài lại Python từ python.org, tích *Add python.exe to PATH* và *tcl/tk*.
- **`KIEM_TRA.cmd` hỏi cài thư viện:** gõ `C` rồi Enter để cài, hoặc chỉ Enter để thôi.
- **Đường dẫn quá dài khi giải nén:** giải nén gần gốc ổ, ví dụ `D:\DATN`.
- **Tab Điều khiển robot báo không kèm giao diện robot:** đúng với bản tải từ GitHub, xem mục 7. Tab Ghép chữ vẫn dùng được.
- **Không chọn được Chạy LQG:** firmware trên mạch là bản cũ, nạp lại bản trong `4_stm32`.
- **Đổi bút dài, ngắn khác nhau:** sửa **d6** trong tool trước khi chạy, lần đầu chạy Feed 25 %.
- **Luôn có người cạnh nút dừng khẩn khi robot chạy.** Nút DỪNG trên màn hình không thay được nút dừng khẩn.

---

## 7. Bản quyền và phần không kèm

Đồ án của **Phạm Hoàng Anh** ([@phamhoanganh26122003-byte](https://github.com/phamhoanganh26122003-byte)) và **Nguyễn Văn Tuấn** ([@Nvtalibaba](https://github.com/Nvtalibaba)). Repo để xem, tham khảo và đánh giá học thuật; muốn dùng lại mã nguồn, dữ liệu chữ hoặc bản vẽ thì hỏi tác giả trước. Thư viện của ST trong `4_stm32/firmware_stm32_khu_gon/Drivers` và các bài báo trong `5_tai_lieu/tham_khao/pdf` theo giấy phép riêng của chúng.

### Không kèm trong repo
- **Giao diện nối robot** là mã của [Nvtalibaba](https://github.com/Nvtalibaba/DATN), giấy phép giữ mọi quyền. Bản tải về chạy được xử lý ảnh, ghép chữ, lập lịch và mô phỏng; muốn nối robot thì cần bản cài trên máy của nhóm.
- **`main.c`, 5 file đi cùng và file nạp** không có trong thư mục `4_stm32/firmware_stm32_khu_gon`, chỉ có trong `4_stm32/firmware_stm32_khu_gon.zip`. Các file này phát triển trên mã của Nvtalibaba, bản quyền vẫn của tác giả đó. Chưa giải nén thì `KIEM_TRA.cmd` ghi BỎ QUA ở phần này.
- **Log robot thật.**
- **Mô hình CAD cho Simulink (`matlab_lqg_v2`):** `simulink/DUNG_MO_HINH.m` cần thư mục này cùng Simulink, Simscape, Simscape Multibody. Bản MATLAB `CHAY_QUY_DAO.m` không cần.
