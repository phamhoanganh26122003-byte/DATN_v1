# 1. Xử lý ảnh: từ video viết chữ ra dữ liệu cho tool

Đưa vào video quay tay viết một chữ, lấy ra quỹ đạo của bút cho robot: X Y Z, Roll Pitch Yaw và sáu góc khớp. Việc này chia thành 12 bước, mỗi bước ghi kết quả ra file để xem lại được. 34 chữ và dấu đã xử lý sẵn trong `ket_qua`.

**Mới dùng lần đầu:** đọc [`HUONG_DAN_SU_DUNG.txt`](HUONG_DAN_SU_DUNG.txt) trước. File này là phần kỹ thuật.

![Chữ A: đầu ra của từng bước](ket_qua/A/00_12_buoc.png)

---

## 1. Tổng quan

```text
../0_du_lieu_vao    video, thông số máy quay và khối mã, thứ tự nét
   │
   ▼
Giai đoạn 1: đo từ video      (bước 1, 2, 3)
   │  vị trí, góc bút từng khung hình; tờ giấy nắn phẳng
   ▼
Giai đoạn 2: tìm nét          (bước 4, 5, 6)
   │  vết mực, đường giữa nét, thứ tự nét
   ▼
Giai đoạn 3: đơn giản hóa     (bước 7, 8, 9)
   │  nét trơn, góc bút đổi chậm, độ ấn
   ▼
Giai đoạn 4: ra robot         (bước 10, 11, 12)
   │  dữ liệu tool, quỹ đạo sáu khớp, kiểm tra
   ▼
ket_qua/<chữ>/      file 01_… tới 12_…, số đầu tên file là số của bước
```

### Đầu vào, đầu ra từng bước

| Bước | File code | Đầu vào | Đầu ra trong `ket_qua/<chữ>/` | Trong file đầu ra có gì |
|---|---|---|---|---|
| | **`giai_doan_1_do_tu_video/`** | | | |
| 1 | `b01_khung_hinh.py` | video | `01_khung_hinh.csv` | số khung hình, thời điểm; chạy từ video thì kèm mỗi giây một ảnh |
| 2 | `b02_tu_the_but.py` | video, `thong_so_do/` | `02_tu_the_but.csv`, `02_thong_so.json` | vị trí x y z và hướng của khối mã trên bút, hệ máy quay; khối mã đang kẹp ở đâu trên cán |
| 3 | `b03_nan_giay.py` | video, bước 2 | `03_giay.png`, `03_giay.json` | tờ A4 nhìn thẳng, 4 điểm ảnh = 1 mm; tâm và ba trục của tờ giấy |
| | **`giai_doan_2_tim_net/`** | | | |
| 4 | `b04_tim_net.py` | 03 | `04_muc.png`, `04_tim_net.csv` | vết mực; đường giữa nét và bề rộng (mm) |
| 5 | `b05_but_tren_giay.py` | 02, 03, 04 | `05_but_tren_giay.csv` | từng khung hình: mũi bút X Y Z, điểm mực, Roll Pitch Yaw, nghiêng, có chạm giấy không |
| 6 | `b06_thu_tu_net.py` | 04, 05, `thu_tu_net/` | `06_thu_tu_net.json` | các nét theo thứ tự và chiều viết; đường đi dựng theo tay trong video rồi chỉnh cho khít vết mực |
| | **`giai_doan_3_don_gian/`** | | | |
| 7 | `b07_don_gian_net.py` | 06 | `07_net_don_gian.json` | mỗi nét là một đường cong trơn (spline bậc 5) với ít điểm điều khiển |
| 8 | `b08_don_gian_goc.py` | 05, 07 | `08_goc_but.csv` | góc bút theo quãng đường kéo, kèm góc đo trong video để so |
| 9 | `b09_luc_an.py` | 06, 07 | `09_luc_an.csv` | độ ấn Z (mm) dọc nét |
| | **`giai_doan_4_ra_robot/`** | | | |
| 10 | `b10_du_lieu_tool.py` | 07, 08, 09 | `10_du_lieu_tool.npz`, `.json` | X Y Z Roll Pitch Yaw đúng dạng và đúng hệ trục tool đọc |
| 11 | `b11_quy_dao_robot.py` | 10 | `11_quy_dao_robot.csv`, `.xlsx`, `11_ke_hoach.json` | chuỗi robot sẽ chạy, cách đều 20 ms: X Y Z, Roll Pitch Yaw, sáu góc khớp, tốc độ |
| 12 | `b12_kiem_tra.py` | 04, 07, 08, 09, 11 | `12_kiem_tra.json`, `.png`, `12_chu_robot_viet.png` | từng mục kiểm: giá trị, yêu cầu, ĐẠT hay KHÔNG ĐẠT |

Chạy từ video thì có thêm `00_video_da_xu_ly.mp4` (video đã vẽ kết quả), `05_bon_diem_tren_but.csv` (tâm đáy khối mã, cổ bút, tâm xoay, mũi bút) và `12_truc_but.json` (trục bút so với cán trên ảnh, tâm xoay so với vết mực).

---

## 2. Cấu trúc thư mục

```text
1_xu_ly_anh/
├── CHAY.cmd                 # Nút chạy duy nhất: bấm đúp hiện thực đơn, hoặc kéo video thả vào
├── chay.py                  # Chương trình mà CHAY.cmd gọi
├── HUONG_DAN_SU_DUNG.txt    # Hướng dẫn cho người mới
├── ma_nguon/                # Mã nguồn, chia theo bốn giai đoạn
│   ├── giai_doan_1_do_tu_video/
│   ├── giai_doan_2_tim_net/
│   ├── giai_doan_3_don_gian/
│   ├── giai_doan_4_ra_robot/
│   ├── dung_chung/              # Hệ tọa độ, đọc ghi file, gọi 12 bước theo thứ tự
│   └── xem_va_kiem/             # Vẽ kết quả lên video, hình 12 ô, file Excel
├── ket_qua/                 # Kết quả 34 chữ
│   ├── DANH_MUC.xlsx            # Mỗi chữ một dòng
│   └── <chữ>/                   # 00_12_buoc.png, 00_tat_ca_buoc.xlsx và file của từng bước
├── tai_lieu/                # Tài liệu dẫn chứng từng phương pháp, cách sửa nét bằng chuột
└── du_lieu/data_input/      # 34 video gốc (Git LFS)
```

### Các file mã khác

| Thư mục | File | Việc |
|---|---|---|
| `dung_chung/` | `chung.py` | hệ tọa độ, tên file từng bước, đọc và ghi file |
| | `chuoi.py` | gọi 12 bước theo thứ tự |
| | `tim_video.py` | tìm 34 video gốc trên máy |
| `giai_doan_2_tim_net/` | `tim_thu_tu.py` | tự tìm thứ tự nét của chữ mới (bước 6 gọi) |
| | `duong_tay.py` | đường nét theo tay trong video: đi vòng ở đầu nét to, đi thẳng qua chỗ hai nét gặp nhau (bước 6 gọi) |
| | `sua_thu_tu.py` | cửa sổ sửa thứ tự nét bằng chuột |
| `xem_va_kiem/` | `cua_so_video.py`, `ve_tren_video.py` | vẽ kết quả lên chính video |
| | `ve_tung_buoc.py`, `gom_excel.py` | hình 12 ô, file Excel |
| | `kiem_tam_xoay.py`, `tam_xoay.py` | kiểm trục bút và tâm xoay |
| `giai_doan_1_do_tu_video/thu_vien/doc_video/` | `doc_video.py`; `tieu_cu_*.py`, `ghi_nguon_tieu_cu.py` | đọc khung hình kèm thời điểm; tính lại tiêu cự từng video từ tờ A4 |
| `…/thu_vien/tu_the_but/` | `do_the_but.py` → `xu_ly_tung_khung.py` → `tim_tem_giai_pnp.py` | đo cả video → từng khung hình → tìm tem, giải tư thế |
| | `loc_kalman_se3.py`, `toi_uu_nhieu_khung.py`, `lam_muot_rts_se3.py` | lọc và làm mượt tư thế theo thời gian |
| | `goc_va_kich_thuoc_but.py`, `kiem_hinh_hoc_khoi.py`, `tu_chinh_vi_tri_tem.py`, `goi_y_do_sau.py` | kích thước bút, kiểm file khối mã, phần phụ của phép giải tư thế |
| `…/thu_vien/to_giay_va_muc/` | `nan_phang_to_giay.py` | tìm tờ A4, nắn phẳng |
| | `tach_muc_trong_video.py`, `muc_nhin_thang.py`, `ngoi_but_cham_giay.py`, `doc_ghi_anh.py` | tách mực, che phần bút và tay, lúc nào ngòi chạm giấy |

Bốn file lớn nhất trong `thu_vien/` là bộ đo V42.5 cũ, chỉ đổi tên và bỏ phần không dùng; phép tính giữ nguyên.

---

## 3. Cài đặt

Dùng chung Python và thư viện với tool: chạy `2_tool_dieu_khien/CAI_DAT.cmd` một lần. Xử lý video mới cần thêm thư viện `av` (khoảng 30 MB), chương trình tự hỏi khi cần. Linux, macOS: `python -m pip install -r requirements.txt`.

Giữ nguyên cả repo, vì bước 11 dùng mã của `2_tool_dieu_khien`.

---

## 4. Hướng dẫn sử dụng

Windows: bấm đúp `CHAY.cmd` rồi gõ phần sau chữ `chay.py`. Từ cửa sổ lệnh:

```bat
python chay.py D:\quay\A.MP4 A      video mới: 12 bước, vẽ kết quả lên chính video trong lúc chạy
python chay.py video L              như trên, dùng video gốc của chữ L có trên máy
python chay.py video T NẶNG         nhiều chữ, hoặc cả 34 (video het): chạy lần lượt, không mở cửa sổ
python chay.py xem L                mở lại video đã xử lý
python chay.py A Ư HỎI              tính lại bước 4 tới 12 từ số đo đang có, khoảng 5 giây mỗi chữ
python chay.py het                  như trên, cả 34 chữ và dấu
python chay.py A --tu 7 --den 9     chỉ chạy lại vài bước
python chay.py sua K                sửa thứ tự nét bằng chuột
python chay.py nap                  đưa các chữ ĐẠT vào tool; trong tool bấm Tạo & xem là dùng chữ mới
python chay.py kiem                 xem máy đã đủ thư viện, video, ổ đĩa chưa
```
Chạy từ video thì kết quả ghi vào `ket_qua/_dang_chay/` trước, xong bước 12 mới thay kết quả cũ. Bỏ dở giữa chừng thì kết quả cũ còn nguyên. Dữ liệu của tool chỉ đổi khi gõ `nap`.

---

## 5. Kết quả

Chạy lại 29/12/2026, **mô phỏng**. 34/34 chữ và dấu ĐẠT, cỡ chữ 40 mm. Số từng chữ ở `ket_qua/DANH_MUC.xlsx`.

| Mục kiểm | Kết quả | Yêu cầu |
|---|---|---|
| Góc khớp tính ngược ra X Y Z | lệch ≤ 0,001 mm | ≤ 0,01 mm |
| Chữ bị xoay so với tờ giấy | ≤ 0,54° | ≤ 1° |
| Hướng nghiêng bút so với video | lệch lớn nhất 4,0° | ≤ 15° |
| Điểm mực (tâm xoay) lệch nét | ≤ 0,54 mm | ≤ 0,8 mm |
| Số lần dừng giữa nét, xoay khi bút đứng yên | 0 | 0 |
| Độ ấn lớn nhất | 7,9 mm | ≤ 8 mm |
| Phủ đúng mực | trung bình 92,4 %, thấp nhất 83,5 % (NGÃ) | để theo dõi |
| Tràn ra ngoài mực | trung bình 6,7 %, lớn nhất 11,6 % (HUYỀN) | để theo dõi |

### Chạy êm (từ 28/12/2026, đang dùng)

Bút đi 15 mm/s, đổi tốc độ từ từ, nhấc bút và đi, về HOME cũng chậm lại. Trước đó bút tụt xuống 6 mm/s ở mỗi chỗ khớp đổi chiều nên nhìn như khựng. Trung bình 34 chữ, 40 mm, mô phỏng trên 4 robot lệch thông số:

| `chay_em` trong `../2_tool_dieu_khien/configs/ti_le_chu_viet.json` | `false` (trước) | `{"v_viet_mm_s": 15}` (đang dùng) |
|---|---|---|
| Số lần tốc độ tụt dưới 70 % mỗi chữ | 4,1 | 1,5 |
| Độ lệch tốc độ kéo bút | 35,5 % | 11,7 % |
| Độ giật đầu bút lúc viết, 95 % dưới | 713 mm/s³ | 345 mm/s³ |
| Gia tốc đầu bút lớn nhất cả bài | 603 mm/s² | 260 mm/s² |
| Rung đầu bút 5–40 Hz, KHÔNG bù / LQG (bản 28/12, trước C105) | 41,8 / 10,9 µm | 39,2 / 9,7 µm |
| Thời gian một chữ | 14,0 s | 18,7 s |

Muốn viết nhanh hay chậm hơn thì đổi số 15; muốn như trước thì đổi `chay_em` thành `false`. Các số còn lại nằm ở `CHAY_EM` trong `../2_tool_dieu_khien/tich_hop/b_lap_lich/duong_lien_mach.py`; đó là lựa chọn dò bằng mô phỏng, chưa thử trên robot.

---

## 6. Quy ước và cách làm

### Hệ tọa độ, góc và tâm xoay

| | Quy ước |
|---|---|
| Hệ giấy (bước 3 tới 9) | nhìn tờ giấy đúng chiều đọc: X sang phải, Y lên trên, Z lên khỏi giấy; gốc giữa tờ A4; mm |
| Hệ robot (bước 10 trở đi, trùng tool) | X robot = Y giấy + 400, Y robot = −X giấy, Z giữ nguyên |
| Góc bút | R = Rz(Yaw)·Ry(Pitch)·Rx(Roll), độ. Trục Z của bút hướng ra mũi. Bút đứng thẳng: Roll 180, Pitch 0, Yaw 0 |
| X Y Z trong mọi file | tọa độ **mũi bút** |
| Tâm xoay gửi robot | đang khai là **điểm mực**: chỗ trục bút cắt mặt giấy. Đúng với bút cứng; với bút lông mềm xem mục Giới hạn |
| Gốc khối mã (bước 2) | tâm đáy khối mã. File `05_bon_diem_tren_but.csv` ghi điểm này trong hệ giấy, cùng cổ bút, tâm xoay và mũi bút |
| Ba trục Z | khối mã ở bước 2: Z về đuôi bút. Góc bút từ bước 5: Z ra mũi. Tờ giấy và robot: Z lên trên |

Bước 12 tính ngược từ sáu góc khớp ra X Y Z Roll Pitch Yaw rồi so với bước 8, với tờ giấy thật và với video. Sai chiều trục hay sai tâm xoay sẽ hiện ra ở đây.

### Ba phần được đơn giản hóa để tay máy chạy êm

- **Nét (bước 7)**: khoảng 800 điểm mỗi chữ thay bằng 6 tới 47 điểm điều khiển. Đường mới là đường ít đổi độ cong nhất, lệch đường ở bước 6 trung bình 0,2 mm ở cỡ chữ 40 mm. Chỗ bút quay đầu đi ngược lại thành một vòng nhỏ bán kính 0,9 mm, nằm lọt trong nét mực, nên bút không phải dừng ở mũi nhọn.
- **Góc xoay (bước 8)**: góc là hàm của quãng đường kéo, đổi tối đa 0,5° mỗi mm. Bút không dừng lại để xoay, không xoắn quanh thân. Dấu nhỏ giữ một góc.
- **Lực ấn (bước 9)**: robot không đo lực, nên lực được điều khiển bằng độ ấn Z: ấn sâu thì nét rộng. Dao động ngắn hơn 40 mm bị san phẳng, đổi tối đa 0,35 mm mỗi mm kéo.

Sau đó tool (`../2_tool_dieu_khien/tich_hop/b_lap_lich/duong_lien_mach.py`) nối các nét thành một đường liền: vừa kéo vừa ấn ở đầu nét, vừa kéo vừa nhấc ở cuối nét, nhấc bút theo cung trơn. Tốc độ kéo khoảng 15 mm/s, chậm lại vừa phải ở chỗ cong gắt và ở chỗ một khớp đổi chiều quay (để khớp 2 bớt giật).

---

## 7. Giới hạn

- Đường nét theo tay (bước 6) lấy hình dáng từ đường bút trong video. Quãng video mất đo thì mượn đường giữa vết mực; tỉ lệ ghép được của từng nét ở mục `theo_video_%` trong `06_thu_tu_net.json` (thấp nhất 66 %, nét 2 của Ư). Dấu chấm (NẶNG, chấm của I) giữ đường cũ. Các hằng số trong `duong_tay.py` là lựa chọn thử trên 34 chữ này.
- Bước 6 là phép tối ưu: máy khác nhau cho nét lệch nhau cỡ 0,1 mm. Chạy lại trên cùng một máy thì ra đúng từng số.
- Góc bút của cả 34 chữ đo từ video gốc. Có khung hình không thấy mã nên không đo được; tỉ lệ từng chữ ở `ket_qua/DANH_MUC.xlsx`.
- Chữ mới chưa có mẫu thứ tự nét: bước 6 tự tìm từ chuyển động của bút (`giai_doan_2_tim_net/tim_thu_tu.py`, bản gói 6) và tự nói có tin kết quả hay không. Theo báo cáo gói 6: đúng cả 28 chữ có đáp án, 27 chữ báo chắc. Vẫn nên nhìn ô 6 của ảnh 12 bước. Sửa bằng chuột: `python chay.py sua K`, cách dùng ở `tai_lieu/HUONG_DAN_SUA_NET.md`.
- Độ ấn trong video sâu hơn 15 mm vì lông bút mềm; robot giới hạn 8 mm. Vì vậy bước 9 lấy độ ấn từ bề rộng mực chứ không lấy Z của tay.
- Khối mã kẹp trên cán nên trượt được: 11 video ngày 7/12 kẹp gần mũi hơn khoảng 6 mm. Bước 2 tự dò vòng gờ trên cán và bù cho từng video.
- Z đo trong video cao hơn thật khoảng 5 mm (cuối video chữ A, khối mã nằm trên giấy: tâm khối đo 23,0 mm, phải là 17,7 mm). Cạnh tem mã suy từ kích thước thiết kế, cần đo lại bằng thước kẹp.
- **Tâm xoay cho robot phải đo trên robot.** Trục cán bút đúng (lệch 0,24° và 0,24 mm so với cán trên ảnh, 34 video). Vết mực của 33 video cho thấy tâm xoay nằm trên trục cán, cách đáy khối mã 72 mm (95 %: 68 đến 78), giữa cổ bút (54 mm) và mặt giấy (khoảng 78 mm), và vệt mực trễ sau tâm 18 mm (16 đến 24). Cách tính này lệch vết mực thật 2,19 mm; cách đang khai cho robot (chỗ trục cắt giấy, không trễ) lệch 4,77 mm. Robot ấn nông hơn tay nên không lấy thẳng hai số này; cách đo trên robot: viết hai vạch với bút nghiêng +20° và −20° rồi viết một đường gấp khúc, đo độ lệch vệt mực. Số 46 mm ghi trong bản ngày 27/12 bỏ qua độ trễ nên không dùng nữa.
