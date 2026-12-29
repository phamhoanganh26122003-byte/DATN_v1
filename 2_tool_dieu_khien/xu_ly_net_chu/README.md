# xu_ly_net_chu: dữ liệu 34 chữ và mã ghép nét của tool

Tool ghép chữ từ `data/chu_hoan_thien.npz`: 34 chữ và dấu đã xử lý xong, do [`1_xu_ly_anh`](../../1_xu_ly_anh/README.md) tạo ra. **Cập nhật dữ liệu:** chạy `python chay.py nap` trong `1_xu_ly_anh`, đừng sửa file này bằng tay.

## Cấu trúc

| File trong `data/` | Nội dung |
| :--- | :--- |
| `chu_hoan_thien.npz`, `.json` | đường bút, góc bút, độ ấn của 34 chữ và dấu |
| `net_tay_video.json`, `net_but_mau.json` | thứ tự nét lấy từ video và nét mẫu của bản cũ; dữ liệu gốc, repo không có chương trình tạo lại |

| Thư mục trong `core/` | Nội dung |
| :--- | :--- |
| `ghep_va_sua_net/` | nối nét, làm thẳng, làm sạch điểm, ghép nhiều chữ |
| `kiem_quy_dao/` | đường đầu bút giữa hai điểm lệch bao nhiêu so với đường mong muốn |
| `tach_net_muc/`, `do_the_but_tu_video/` | nét mẫu và số đo cũ của 5 dấu thanh, dùng khi viết riêng một dấu |
| `dung_chung/` | danh mục chữ, đọc ảnh có tên tiếng Việt, vài hàm nhỏ |

`configs/tool_config.json` giữ các ngưỡng ghép nét. Mã đo từ video nằm ở `1_xu_ly_anh/ma_nguon/giai_doan_1_do_tu_video`, không để ở đây.
