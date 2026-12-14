# A2 — sửa HIỂN THỊ đường chữ (người dùng 00:00: "đường đi chữ A không giống đường đã xử lý")
Nguyên nhân (Claude): tab Ghép chữ vẽ (1) các nút d1 nối thẳng (106 điểm, bước 2–3 mm) — không phải đường đã xử lý dày; (2) trong HỆ ROBOT (đầu chữ hướng +X, viết theo −Y) nên chữ bị XOAY 90°.
Sửa (chỉ app.py/dieu_khien.py):
- Mặc định vẽ theo HƯỚNG ĐỌC TRÊN GIẤY (đúng chiều chữ), có tùy chọn "hệ robot".
- Vẽ chồng: đường ĐÃ XỬ LÝ dày (processed_true_dense, k=1,0) — nét liền; đường robot (spline/nút d1) — nét mảnh + chấm nút; bề rộng mực mô phỏng (nếu có).
- Thêm đồ thị roll/pitch/yaw theo cung: xuất vs đã xử lý; tô nút bị chỉnh 2a/2c.
- Hiện bảng B1 (xy/z/trục) + B3x (p95/max, nút chỉnh/không chỉnh) lấy từ feasibility của compose — giống ket_qua/K34_goc_V424.csv.
