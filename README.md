# Robot 6 bậc viết thư pháp: xử lý ảnh và LQR/LQG

Nhánh này chỉ có hai phần của đồ án: xử lý ảnh chữ viết tay ra quỹ đạo bút, và bộ điều khiển LQR/LQG giảm rung.

```text
code/
├── xu_ly_anh/                       # Xử lý ảnh 8 bước, đọc và chạy độc lập: b1_doc_anh … b8_kiem_tra
├── TOOL_TICH_HOP/
│   ├── xu_ly_anh_v425/              # Bộ xử lý ảnh, video mà tool đang dùng (ArUco, tư thế bút, nét, quỹ đạo)
│   ├── du_lieu_chu/CHUONG_TRINH/    # Ảnh và số đo của 34 chữ, dấu
│   ├── tich_hop/lqg/                # Mô hình robot, thiết kế và mô phỏng LQR/LQG (Python)
│   ├── tich_hop/so_sanh_rung.py     # So rung KHÔNG bù / LQR / LQG
│   ├── configs/, results/           # Bảng cỡ chữ; hằng số xung, encoder
└── STM32/nhung_lqr_encoder/         # Module C để nhúng LQR/LQG vào firmware có sẵn bộ bù encoder
firmware_stm32_lqr_lqg/Core/         # Chỉ lõi LQR/LQG: lqg_rung_khau_v461.c và .h (K, L, giới hạn u)
LQR/matlab/                          # Thiết kế, mô phỏng, đối chiếu với mã STM32: CHAY_TAT_CA.m
```

## Chạy
| Phần | Cách chạy | Cần |
|---|---|---|
| Xử lý ảnh | `code\xu_ly_anh\CHAY_XU_LY_ANH.cmd`, hoặc `python chay_tat_ca.py --het` | Python 3.11+, `pip install numpy scipy opencv-python openpyxl` |
| LQR/LQG trên MATLAB | mở `LQR\matlab`, gõ `CHAY_TAT_CA` | MATLAB R2016b+, không cần toolbox |
| LQR/LQG bằng Python | trong `code\TOOL_TICH_HOP`: `from tich_hop.so_sanh_rung import tinh_so_sanh` | thêm `matplotlib` |

Hướng dẫn cho người mới: `HUONG_DAN_SU_DUNG.txt` trong từng thư mục. Các số giảm rung là kết quả **mô phỏng**, chưa đo trên robot thật.
