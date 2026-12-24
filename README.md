# Robot 6 bậc viết thư pháp chữ Việt

Đồ án biến ảnh chữ viết tay thành quỹ đạo bút cho robot, rồi giảm rung khi viết bằng bộ điều khiển LQR/LQG chạy trên STM32 (chỉ dùng encoder, không dùng IMU).

```mermaid
flowchart LR
  A["Ảnh, video<br/>chữ viết tay"] --> B["1. Xử lý ảnh<br/>tách mực, tim nét, thứ tự nét, góc bút"]
  B --> C["2. Tool điều khiển<br/>ghép chữ, lập lịch, kiểm an toàn"]
  C --> D["3. STM32<br/>LQR/LQG mỗi 1 ms"]
  D --> E["Robot viết"]
  E -. "góc encoder" .-> D
```

## Bản đồ thư mục
```text
DATN_v1/
├── code/
│   ├── xu_ly_anh/                   (1) Xử lý ảnh, 8 bước b1…b8. ĐỌC PHẦN NÀY TRƯỚC, chạy độc lập được
│   ├── TOOL_TICH_HOP/               (2) Tool điều khiển robot, mở bằng CHAY_TOOL_TICH_HOP.cmd
│   │   ├── app.py                       giao diện 5 tab
│   │   ├── tich_hop/                    ghép chữ, lập lịch, kiểm an toàn, nói chuyện với STM32
│   │   │   └── lqg/                     mô hình robot, tính K, mô phỏng (Python)
│   │   ├── xu_ly_anh_v425/              bản xử lý ảnh đầy đủ mà tool dùng (video, ArUco, góc bút)
│   │   ├── du_lieu_chu/                 ảnh và số đo của 34 chữ, dấu; có README giải thích từng file
│   │   ├── configs/  results/           bảng cỡ chữ; hằng số xung, encoder
│   │   └── scripts/  tests/             mô phỏng 34 chữ; phép thử
│   └── STM32/nhung_lqr_encoder/         module C để nhúng LQR/LQG vào firmware khác
├── firmware_stm32_lqr_lqg/          (3) Lõi LQR/LQG chạy trên STM32 (1 file .c, 1 file .h chứa K, L, giới hạn u)
├── LQR/matlab/                          Tính lại K, L từ đầu và đối chiếu với STM32: gõ CHAY_TAT_CA
└── tai_lieu_tham_khao/                  Danh mục 34 bài theo chủ đề, kèm PDF của 8 bài được phép chia sẻ
```

## Muốn xem gì thì mở đâu
| Muốn hiểu | Mở |
|---|---|
| Ảnh chữ thành quỹ đạo bút như thế nào | `code/xu_ly_anh/README.md`, có ảnh từng bước |
| Mô hình robot và cách tính K | `LQR/matlab/README.md`, hoặc `code/TOOL_TICH_HOP/tich_hop/lqg/mo_hinh.py` |
| Luật điều khiển u chạy trên STM32 | `firmware_stm32_lqr_lqg/Core/Src/lqg_rung_khau_v461.c` |
| Mới dùng lần đầu | `HUONG_DAN_SU_DUNG.txt` trong `code/xu_ly_anh` và `LQR/matlab` |

## Tải về và chạy
Bấm **Code → Download ZIP** (hoặc `git clone`), giải nén cả repo rồi mở thư mục cần dùng. Giữ nguyên cách xếp thư mục, vì các phần dùng chung dữ liệu.

| Phần | Cách chạy | Cần | Đã thử ở bản vừa tải |
|---|---|---|---|
| Xử lý ảnh | bấm đúp `code\xu_ly_anh\CHAY_XU_LY_ANH.cmd`, gõ chữ | Python 3.11+; lần đầu tự cài thư viện | 34/34 chữ |
| Tool: ghép chữ, kiểm khả thi, mô phỏng LQR/LQG (Tab 1–4) | bấm đúp `code\TOOL_TICH_HOP\CHAY_TOOL_TICH_HOP.cmd` | Python 3.11+ có tcl/tk; lần đầu tự cài thư viện | tự kiểm đạt |
| Tính K, L và mô phỏng trên MATLAB | mở `LQR\matlab`, gõ `CHAY_TAT_CA` | MATLAB R2016b+ hoặc GNU Octave, không cần toolbox | khớp mã STM32 |
| Lõi LQR/LQG cho STM32 | thêm 2 file trong `firmware_stm32_lqr_lqg/Core` vào dự án của bạn; kiểm trên máy tính theo dòng đầu `code/STM32/nhung_lqr_encoder/kiem_thu/test_ghep.c` | trình biên dịch C | 7/7 phép kiểm |

Không có Python thì cài từ [python.org](https://www.python.org/downloads/), nhớ tích **Add python.exe to PATH**. Lần đầu chạy tool tải khoảng 120 MB thư viện vào `.venv` trong chính thư mục đó; xóa `.venv` là gỡ sạch.

## Tình trạng (24/12/2026)
- Xử lý ảnh: 34/34 chữ và dấu chạy được; tô lại từ chuỗi tọa độ cuối phủ đúng mực trung bình 95,2 %.
- LQR/LQG: bản C55, mã hệ số `A9C779F9`. Các số phần trăm giảm rung trong repo là **mô phỏng**; số đo trên robot thật sẽ bổ sung sau.

## Phần không kèm theo
Điều khiển **robot thật** (Tab 5) và nạp STM32 cần mã của [Nvtalibaba/DATN](https://github.com/Nvtalibaba/DATN). LICENSE ở đó giữ mọi quyền nên không đưa lên đây; ai cần thì hỏi phép tác giả:
- `code/TOOL_TICH_HOP/nguon_v461/`: động học, giao thức và giao diện robot. Thiếu thư mục này, tool dùng `tich_hop/nguon_mo/` (tự viết): góc khớp trùng với bản gốc, chỉ ghép chữ và mô phỏng, không mở cổng COM.
- phần còn lại của `firmware_stm32_lqr_lqg/`: phát xung, UART, an toàn.
