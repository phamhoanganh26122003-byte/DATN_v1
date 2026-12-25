# xu_ly_net_chu: bộ xử lý nét đầy đủ

`data/chu_hoan_thien.npz` là 34 chữ và dấu đã xử lý xong; tool ghép chữ từ đây. Mã trong `core/` là đường đi từ video, ảnh tới bộ dữ liệu đó. Muốn đọc bản ngắn, mỗi bước một file, xem `1_xu_ly_anh`.

| Thư mục trong `core/` | Nội dung | Tool gọi khi chạy |
|---|---|---|
| `do_the_but_tu_video/` | Đo vị trí, góc bút từ khối 24 mặt ArUco trong video (`polyhedral24.py`, `causal24.py`), làm mượt (`se3_refinement.py`). Muốn chạy cần video riêng và `pip install av` | một phần |
| `tach_net_muc/` | Tách mực, tìm tim nét, dựng lại nét, thứ tự nét theo tay người viết | có |
| `ghep_va_sua_net/` | Nối nét, làm thẳng, làm sạch điểm, ghép nhiều chữ | có |
| `kiem_quy_dao/` | Đường đầu bút giữa hai điểm lệch bao nhiêu so với đường mong muốn | có |
| `dung_chung/` | Danh mục chữ, đọc ghi Excel và ảnh có tên tiếng Việt, động học để đối chiếu | có |

| File trong `data/` | Nội dung |
|---|---|
| `chu_hoan_thien.npz`, `.json` | Đường bút, góc bút, độ ấn của 34 chữ và dấu |
| `net_tay_video.json` | Thứ tự và chiều nét của 22 chữ và dấu nặng, lấy từ tay người viết trong video |
| `net_but_mau.json` | Nét mẫu của các chữ còn lại |

`configs/` giữ thông số camera, khối ArUco, kích thước bút và các ngưỡng xử lý. Hiệu chuẩn camera đang ở mức tạm (`PROVISIONAL`).
