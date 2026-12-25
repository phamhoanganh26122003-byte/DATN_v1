# Xử lý ảnh: từ ảnh chữ viết tay ra quỹ đạo bút

**Mới dùng lần đầu: đọc [`HUONG_DAN_SU_DUNG.txt`](HUONG_DAN_SU_DUNG.txt) trước.** File này là phần kỹ thuật.

Mỗi bước là một file trong `cac_buoc/`, đọc theo số thứ tự. Đầu vào là ảnh tờ giấy đã nắn phẳng (4 điểm ảnh = 1 mm) của 34 chữ và dấu, nằm sẵn trong `du_lieu/34_chu`.

| Bước | File | Làm gì | Ra |
|---|---|---|---|
| 1 | `b1_doc_anh.py` | Đọc ảnh giấy nhìn thẳng từ trên xuống, xoay 180° cho chữ đứng đúng chiều (máy quay đặt đối diện người viết) | ảnh xám |
| 2 | `b2_tach_muc.py` | Trừ nền sáng không đều, ngưỡng Otsu, bỏ vụn, lấp lỗ nhỏ | mặt nạ mực |
| 3 | `b3_xuong_net.py` | Làm mảnh Zhang–Suen, biến đổi khoảng cách | đường tim nét, bề rộng |
| 4 | `b4_thu_tu_net.py` | Lấy thứ tự và chiều nét từ đường tay trong video (22 chữ và dấu nặng) hoặc nét mẫu khớp Viterbi, kéo về đúng tim mực | các nét theo thứ tự |
| 5 | `b5_goc_but_do_an.py` | Góc bút đo từ khối 24 mặt ArUco, đổi tối đa 1°/mm; bề rộng nét, chỉnh cho vừa vết mực, đưa độ đậm về 0,14u như tool → độ ấn Z (≤ 8 mm) | góc, Z |
| 6 | `b6_quy_dao.py` | Thu về cỡ viết (cỡ chữ u = chiều cao chữ a, o; cùng bảng tỉ lệ với tool), làm tròn góc gãy, thêm cung nhấc bút 15 mm, tính thời gian với gia tốc đổi từ từ, điểm cách đều 0,02 s | chuỗi tọa độ êm |
| 7 | `b7_xuat_excel.py` | X, Y, Z, Roll, Pitch, Yaw, t, v | `.xlsx` |
| 8 | `b8_kiem_tra.py` | Tô lại chữ hai lần: theo nét vừa tìm, và theo **đúng chuỗi tọa độ cuối** sẽ gửi robot; so với mực thật | số đo, ảnh từng bước |

`chung.py` giữ đường dẫn và hàm đọc/ghi dùng chung.

## Dữ liệu một chữ
Mỗi thư mục trong `du_lieu/34_chu` là một chữ. Chữ có dấu đặt tên không dấu: `A_TRANG` = Ă, `A_MU` = Â, `D_GACH` = Đ, `E_MU` = Ê, `O_MU` = Ô, `O_MOC` = Ơ, `U_MOC` = Ư.

| File | Nội dung |
|---|---|
| `anh_giay.png` | Ảnh tờ giấy đã nắn phẳng, nhìn thẳng từ trên xuống |
| `but_trong_video.csv` | Bút trong từng khung hình: có chạm giấy không, vị trí (mm), độ nghiêng và hướng nghiêng (độ) |
| `thu_tu_net.json` | Các nét theo thứ tự viết, và nguồn: đường tay trong video hay nét mẫu |

## Chạy
Windows: bấm đúp `CHAY_XU_LY_ANH.cmd`. Hoặc mở cửa sổ lệnh tại đây (Linux, macOS cũng vậy):
```bat
python -m pip install -r requirements.txt     (chỉ lần đầu)
python chay_tat_ca.py A              (một chữ)
python chay_tat_ca.py A Ư HỎI        (nhiều chữ, dấu)
python chay_tat_ca.py --het          (34 chữ và dấu, khoảng 20 giây)
```
Kết quả vào `ket_qua/`: mỗi chữ một file Excel và một ảnh 4 ô như dưới đây.

![Chữ A](anh_minh_hoa/A_tung_buoc.png)
![Chữ D](anh_minh_hoa/D_tung_buoc.png)

## Kết quả kiểm tra (23/12/2026)
34/34 chữ chạy được, cỡ chữ 40 mm.

| Tô lại chữ theo | Phủ đúng mực | Tràn ra ngoài |
|---|---|---|
| nét tìm được (bước 4–5) | trung bình 97,3 %, thấp nhất 95,2 % (Ư) | trung bình 2,1 %, lớn nhất 7,2 % (I) |
| chuỗi tọa độ cuối (bước 6) | trung bình 95,2 %, thấp nhất 88,8 % (P) | trung bình 4,5 %, lớn nhất 8,0 % (E) |

Chỗ chuỗi cuối còn kém nét gốc là do ngòi chỉ viết được nét rộng 3–10 mm: đầu nét rất to thì hụt, đuôi nét nhọn thì dày hơn mẫu. Đường bút lệch tim nét trung bình 0,05–0,12 mm; riêng chỗ đặt bút của C và E lệch tới 8,9 và 4,7 mm vì đầu nét to, khung xương không chạy tới đó.

Vận tốc đổi giữa hai điểm liền nhau (0,02 s) nhiều nhất 9,5 mm/s; tốc độ viết 30 mm/s, nhấc bút 80 mm/s; thời gian trung bình 10,6 s mỗi chữ.

Trước đợt sửa này: chữ xuất ra bị ngược 180°, mọi chữ đều bị ép về cao 40 mm (tool viết b, h, g cao 100 mm khi chữ a cao 40 mm), và bước kiểm chỉ xem nét chứ chưa xem chuỗi cuối nên không thấy dấu nặng gần như không chạm giấy.

## Giới hạn
- Quỹ đạo robot đang viết lấy từ `2_tool_dieu_khien` (`xu_ly_net_chu`, đã qua nối thẳng, làm mịn, kiểm khả thi). Thư mục này trình bày đúng chuỗi xử lý bằng code ngắn để đọc và thuyết minh, không thay thế tool.
- Đo tư thế bút từ video (giải PnP 24 mặt) nằm ở `2_tool_dieu_khien/xu_ly_net_chu/core/do_the_but_tu_video/polyhedral24.py` và `se3_refinement.py`; ở đây dùng kết quả đã đo.
- Hiệu chuẩn camera đang ghi `PROVISIONAL_CALIBRATION`.

