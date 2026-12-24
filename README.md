# Robot 6 bậc viết thư pháp: xử lý ảnh, LQR/LQG và tool điều khiển

Nhánh này có ba phần của đồ án: xử lý ảnh chữ viết tay ra quỹ đạo bút, bộ điều khiển LQR/LQG giảm rung, và tool điều khiển (ghép chữ, lập lịch, mô phỏng, chạy robot).

```text
code/
├── xu_ly_anh/                       # Xử lý ảnh 8 bước, đọc và chạy độc lập: b1_doc_anh … b8_kiem_tra
├── TOOL_TICH_HOP/                   # Tool điều khiển: app.py, CHAY_TOOL_TICH_HOP.cmd
│   ├── xu_ly_anh_v425/              # Bộ xử lý ảnh, video mà tool đang dùng (ArUco, tư thế bút, nét, quỹ đạo)
│   ├── du_lieu_chu/                 # Ảnh và số đo của 34 chữ, dấu; bộ lập lịch V2.2
│   ├── tich_hop/                    # Lõi của tool: ghép chữ, lập lịch PVT, kiểm an toàn, kênh STM32
│   ├── tich_hop/lqg/                # Mô hình robot, thiết kế và mô phỏng LQR/LQG (Python)
│   ├── configs/, results/           # Bảng cỡ chữ; hằng số xung, encoder
│   ├── scripts/, tests/             # Mô phỏng 34 chữ; kiểm thử
└── STM32/nhung_lqr_encoder/         # Module C để nhúng LQR/LQG vào firmware có sẵn bộ bù encoder
firmware_stm32_lqr_lqg/Core/         # Chỉ lõi LQR/LQG: lqg_rung_khau_v461.c và .h (K, L, giới hạn u)
LQR/matlab/                          # Thiết kế, mô phỏng, đối chiếu với mã STM32: CHAY_TAT_CA.m
```

## Chạy
| Phần | Cách chạy | Cần |
|---|---|---|
| Xử lý ảnh | `code\xu_ly_anh\CHAY_XU_LY_ANH.cmd`, hoặc `python chay_tat_ca.py --het` | Python 3.11+, `pip install numpy scipy opencv-python openpyxl` |
| LQR/LQG trên MATLAB | mở `LQR\matlab`, gõ `CHAY_TAT_CA` | MATLAB R2016b+, không cần toolbox |
| Tool điều khiển | `code\TOOL_TICH_HOP\CHAY_TOOL_TICH_HOP.cmd` | Python 3.11+ có tcl/tk, và thư mục `nguon_v461` (xem dưới) |

## Phần không kèm theo
Tool cần thêm hai phần có mã của [Nvtalibaba/DATN](https://github.com/Nvtalibaba/DATN) (LICENSE giữ mọi quyền), nên không đưa lên đây. Chép chúng từ máy đang chạy tool:
- `code/TOOL_TICH_HOP/nguon_v461/`: động học, giao thức của robot. Thiếu thì tool không mở được.
- `firmware_stm32_lqr_lqg/` đầy đủ: chỉ cần khi nạp STM32.

Hướng dẫn cho người mới: `HUONG_DAN_SU_DUNG.txt` trong từng thư mục. Các số giảm rung là kết quả **mô phỏng**, chưa đo trên robot thật.
