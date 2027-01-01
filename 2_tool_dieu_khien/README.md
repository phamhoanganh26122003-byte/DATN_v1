# 2. Tool điều khiển robot viết thư pháp

Gõ chữ → xem đường bút → lập lịch và kiểm có chạy được không → điều khiển robot → xem rung đầu bút, chỉnh K, L. Tab **Ghép chữ** chạy được trên mọi máy; tab **Điều khiển robot** cần thêm giao diện nối robot, không kèm trong repo (xem mục 6).

---

## 1. Tổng quan

```text
Chuỗi chữ gõ vào, ví dụ HOA
   │
   ▼
a_ghep_chu          ghép chữ theo tỉ lệ chữ Việt → các điểm X Y Z, Roll Pitch Yaw
   ▼
b_lap_lich          đường liền mạch, lọc êm, động học ngược → 6 góc khớp, mỗi 20 ms một nút
   ▼
c_kiem_an_toan      giới hạn góc, tốc độ, gia tốc; nghiêng bút, độ ấn; đúng luật của firmware
   ▼
d_lqr_lqg           cộng phần LQR nhìn trước vào quỹ đạo (khi chọn Chạy LQG)
   ▼
e_robot_that        gửi STM32, ghi encoder 1 kHz, tính rung, nạp firmware
```

| Hạng mục | Thông số |
| :--- | :--- |
| Dữ liệu chữ | 34 chữ và dấu: A Ă Â B C D Đ E Ê G H I K L M N O Ô Ơ P Q R S T U Ư V X Y và năm dấu thanh. Chưa có F, J, W, Z và chữ số. |
| Cỡ chữ | chiều cao chữ a, o, tính bằng mm; đã kiểm 10 đến 120 mm |
| Tốc độ viết | nhanh nhất theo v/s, v/s² đang đặt, không nhanh hơn 5 giây mỗi chữ |
| Trần tốc độ động cơ | 4,5; 11,7; 13,9; 11,9; 11,7; 1,5 vòng/s (khớp 1 đến 6) |
| Trần gia tốc động cơ | 6; 25; 30; 30; 29; 4 vòng/s² (khớp 1 đến 6) |
| Đoạn vào d1, đoạn về HOME d3 | 2 giây mỗi đoạn |

| Tab | Để làm gì |
| :--- | :--- |
| 1. Ghép chữ | nhập chữ, xem đường bút và góc bút, xuất Excel |
| 2. Điều khiển robot | mọi thông số chạy (v/s, v/s² từng khớp, Lót đế, Đầu bút d6), tự lập và kiểm lịch, nối STM32, chạy thường hoặc chạy LQG, nạp firmware |
| 3. Điều khiển LQR | thông số và số liệu của 6 khớp, đồ thị 10 giây gần nhất hoặc cả lần chạy vừa ghi; mở cửa sổ K, L |

---

## 2. Cấu trúc thư mục

```text
2_tool_dieu_khien/
├── CAI_DAT.cmd              # Cài thư viện vào .venv, chạy một lần
├── CHAY_TOOL.cmd            # Mở tool
├── app.py                   # Giao diện 3 tab
├── tich_hop/                # Phần tính toán, chia theo thứ tự ở mục 1
├── xu_ly_net_chu/           # Dữ liệu 34 chữ tool đang dùng và mã ghép nét
├── du_lieu_chu/             # Danh mục 34 chữ và dấu
├── configs/                 # Tỉ lệ cỡ chữ, khoảng cách, độ đậm nét, tốc độ kéo bút, lọc êm
├── thu_tool.py              # Thử tool bằng âm tiết ngẫu nhiên
└── kiem_bu_san.py           # Kiểm phần LQR của LQG (cần pytest)
```

Mô tả từng file: [`tich_hop/README.md`](tich_hop/README.md), [`xu_ly_net_chu/README.md`](xu_ly_net_chu/README.md), [`du_lieu_chu/README.md`](du_lieu_chu/README.md). File bạn xuất ra nằm trong `ket_qua/`, tool tự tạo.

---

## 3. Cài đặt

**Windows:** cài [Python 3.11 trở lên](https://www.python.org/downloads/), chạy `CAI_DAT.cmd` một lần, rồi mở `CHAY_TOOL.cmd`.

**Linux, macOS:** mở cửa sổ lệnh tại thư mục này (Linux cần thêm gói `python3-tk`):

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python app.py
```

**Tự kiểm**, không cần robot, khoảng nửa phút. Dòng cuối phải là `KẾT QUẢ: ĐẠT`:

```bat
.venv\Scripts\python -m tich_hop.dung_chung.tu_kiem
```

---

## 4. Hướng dẫn sử dụng

### Bước 1: Ghép chữ
1. Tab **Ghép chữ**: gõ chuỗi ở ô *Chuỗi ký tự*, ví dụ `HOA`, và chiều cao chữ.
2. Bấm **Tạo & xem** để xem đường bút và góc bút. Tab này không tính gì về robot.
3. Muốn lưu thì bấm **Xuất Excel...**. Muốn làm chữ mới từ video thì bấm **Xử lý ảnh từ video...**, xong gõ `NAP`, quay lại bấm **Tạo & xem**.

### Bước 2: Chạy robot thật
**Hai chế độ, chọn một lần ở dải trên cùng: Chạy thường hoặc Chạy LQG.** Lựa chọn dùng chung cho nút **CHẠY QĐ** và chạy tay (−/+, CHẠY, jog đầu bút). HOME luôn chạy thường. LQG đã gồm LQR nên không còn nút LQR riêng.
1. Nạp firmware ở `../4_stm32` bằng nút NẠP trong 'Nạp firmware, chi tiết'. Firmware cũ chưa có LQG này, tool sẽ từ chối.
2. Đưa chữ vào tab Điều khiển robot thì tool tự tính phần bù cho cả bài, 2–15 giây. Lúc đang tính nút chạy tạm khóa.
3. Chạy thường thì robot chạy quỹ đạo gốc, Chạy LQG thì chạy quỹ đạo đã cộng phần bù. Tool tự đổi, không bù hai lần. Lần chạy LQG đầu tiên sau khi chọn (hoặc sau khi nối lại COM) có một hộp xác nhận.
   Ô **bù tay lắc** (đặt sẵn, chỉ có tác dụng khi Chạy LQG): cả cánh tay lắc quanh trục đế 3,3–6 Hz mỗi khi khớp 1 tăng giảm tốc, encoder ở động cơ không thấy. Đánh dấu thì động cơ khớp 1 đi thêm một chút để cây bút đi đúng nét; thời gian viết và giới hạn v/s, v/s² không đổi. Mức lợi mới tính trên mô hình, chưa đo trên giấy: viết cùng một chữ có và không đánh dấu rồi so.
4. Muốn biết LQG giảm bao nhiêu: chạy mỗi chế độ một lần, mở **Nạp firmware, chi tiết**, bấm **File cũ…** và chọn hai file vừa ghi. Tool dựng lại chuyển động đầu bút từ encoder, mất vài phút.

### Tab Điều khiển LQR
Bố cục theo trang cùng tên trong giao diện v12 của [Nvtalibaba](https://github.com/Nvtalibaba/DATN). Mã viết riêng cho bộ LQG của tool này, trong `tich_hop/e_robot_that/giao_dien_lqr.py`.
- Kết nối COM, chọn Chạy thường hoặc Chạy LQG và bấm chạy đều ở tab Điều khiển robot. Chỉ DỪNG ROBOT có ở cả hai tab, để đang xem đồ thị vẫn dừng được ngay.
- **Đọc 4 Hz**: vẽ lại 4 lần mỗi giây từ số liệu STM32 gửi về, chỉ đọc, giữ 10 giây trong RAM, không ghi đĩa.
- **Lần chạy gần nhất**: mở log mới nhất trong `ket_qua/robot_that`, không cần robot.
- Thông số K, L, Q, R, W, V, trễ và dự trữ chỉ để xem, vì chúng nằm trong firmware. Muốn đổi thì bấm **K, L và rung…**, ghi rồi nạp lại STM32.
- **Lệch còn lại**: phần khớp thật sự còn sai sau khi LQG bù, bằng *Lệch khi chưa bù* cộng *Xung bù*. Muốn biết khớp chạy có sát không thì xem kênh này.
- *Lệch khi chưa bù* là phần Kalman ước lượng để LQG bù đi, không phải sai số còn lại; khớp 2 thường khoảng 20 xung. Hai kênh này chỉ có khi robot đang chạy LQG, và STM32 không gửi cho khớp 6.

### Bước 3: Xem rung và chỉnh K, L
Nút **K, L và rung…** ở tab Điều khiển LQR. Cửa sổ chỉ có các số sinh ra K và L của bộ LQG đang nằm trong STM32, cho cả 6 khớp (C116):

| Ô | Sinh ra | Lớn hơn thì |
|---|---|---|
| Q, R | K (LQR) | Q lớn: sửa lệch nhanh hơn, kém chắc hơn. R lớn: êm và chắc hơn, giảm rung ít hơn |
| W | L (Kalman) | tin encoder hơn, kém chắc hơn |
| Wn | L (Kalman) | gạt phần rung nhanh quanh 110 Hz ra khỏi u nhiều hơn |
| Wg | L (Kalman), khớp 2 và 4 | học gợn bước động cơ nhanh hơn |
| V | L (Kalman) | ít tin encoder hơn |

1. Chọn một lần chạy robot (Chạy thường hoặc Chạy LQG), bấm **Tính rung**. Rung tính từ encoder 1 kHz ghi trong log đó, không phải tín hiệu tự tạo:
   - *chưa bù*: log Chạy thường thì là số đo; log Chạy LQG thì lấy số đo trừ phần xung bù robot đã phát.
   - *sau LQG, tính*: đưa phần chưa bù qua đúng phép tính của STM32 với K, L đang thử.
   - *sau LQG, đo*: số robot đo được, có khi log là Chạy LQG hoặc có lần Chạy LQG cùng chữ, cùng cỡ.
2. Bấm vào một ô rồi bấm **Dò ô đang chọn**: tool thử 1/8 đến 8 lần giá trị đó, vẽ rung và dự trữ ổn định. Bấm vào một điểm để lấy giá trị.
   Hai đồ thị cột ở dưới cùng cho từng khớp: *lệch khỏi quỹ đạo* (dưới 5 Hz) và *rung nhanh* (5–40 Hz). K, L của khớp 1 chủ yếu giảm cột thứ nhất.
3. **GHI VÀO FIRMWARE** sửa `lqg_phan_lech_he_so.h` trong mã STM32. Robot chỉ đổi sau khi bấm NẠP (tool tự biên dịch lại), rồi chạy lại chữ đó để đo. Dự trữ ổn định dưới 2 lần thì tool không cho ghi.

Kiểm: phép tính vòng kín trùng từng xung với mã C của STM32 trên 3 log thật (107 058 mẫu khớp 2 và 4). Tính lại 4 lần Chạy LQG ngày 29/12 với đúng bộ đã nạp: rung đầu bút lệch số đo 2–7 %. Encoder ở động cơ nên không thấy phần rung của riêng khâu và bút. Phần rung còn lại nằm nhiều ở khớp 1.

File Excel tự NHẬP: chạy LQG thì chạy lịch đã cộng u (tool tính bằng `he_so_lqr.py`), Feed phải 100 %.

---

## 5. Cách tool lập lịch

**Chữ ghép luôn chạy lịch êm.** Tool không hỏi và không chạy lịch khác thay vào: T(s), Chống rung, TOPP-RA, Bo góc G2, Bù trễ bút, Bù đàn hồi của bảng tự được tắt, có ghi trong nhật ký. Chỉ Vi bước khác 4000 xung/vòng là không chạy, vì số xung sẽ sai.

**Đầu bút d6**: bấm *Sửa d6*, gõ số mm, nhấn Enter. Tool tính lại góc khớp và lịch êm theo chiều dài bút đó, chữ vẫn nằm đúng chỗ trên giấy. d6 ngắn hơn thì cổ tay hạ thấp hơn đúng bấy nhiêu, nên lần đầu sau khi đổi hãy chạy với Feed 25 % và sẵn tay ở nút dừng. Số khác 258 mm quá 60 mm thì tool coi là gõ nhầm và không nhận. Mở lại tool thì d6 về 258 mm. Phần bù LQG cũng tính theo d6 này; hệ số trong STM32 không phụ thuộc d6 (khối lượng khâu bút khai theo cổ tay) nên không phải nạp lại firmware. Log ghi `d6_mm` để tính rung đầu bút đúng bút của lần chạy đó.

**Đoạn đi vào (d1) và về HOME (d3) luôn dài 2 giây**, với chữ ghép, file Excel, và cả file Excel có tick ô T(s) (khi đó chỉ d2 theo số bạn gõ). Chỉ khi v/s, v/s² đặt quá thấp, 2 giây không đủ, thì hai đoạn này mới dài hơn và nhật ký có ghi. Đổi số 2 trong `configs/ti_le_chu_viet.json`: `"loc_quy_dao": {..., "d1_d3_s": 2.0}`; `null` là tự tính như trước. Chạy tay không có d1, d3.

**Đổi v/s, v/s², d6, Lót đế, Vi bước**: rời ô (hoặc để yên 2 giây) là tool tự tính, không cần bấm TÍNH. Với file Excel thì thêm d, T(s) và các tùy chọn nâng cao; với chữ ghép, ô d và Chu kỳ PVT không có tác dụng vì lịch êm tự chia nút 20 ms. Tool lập lại cả lịch (và phần bù LQG) theo số mới. Tốc độ viết tự đổi theo, đường chữ giữ nguyên. Tốc độ viết thật và độ lệch nét lớn nhất của lịch vừa tính ghi trong ô THÔNG BÁO, cùng mọi thông báo khác của tool.
- Bấm chạy trước khi tool kịp tự tính cũng không sao: tool thấy số đã đổi thì tính lại trước (cả chữ ghép và file Excel).
- Gõ cao hơn mức an toàn của động cơ thì tool dùng mức an toàn (4,5; 11,7; 13,9; 11,9; 11,7; 1,5 vòng/s và 6; 25; 30; 30; 29; 4 vòng/s²).
- **Tốc độ viết.** Tool luôn viết nhanh nhất theo v/s, v/s²: v/s và v/s² trong khung THÔNG SỐ là trần, tốc độ của mọi chữ tính theo trần đó. Hạ v/s² thì chữ viết chậm lại. Không viết nhanh hơn 5 giây mỗi chữ. Quá 8 giây thì tool dùng nốt phần gia tốc còn lại, vẫn quá thì ghi rõ lý do. Hình nét không đổi, nét lệch tối đa 0,30 mm. Cỡ 40 mm: 23 trong 29 chữ viết trong 5–8 giây; K, X, Y, Ă, Đ, Â mất 8,1–9,1 giây. Thời gian chưa kể 2 giây đi vào và 2 giây về HOME.
- **Vùng viết và tự xuống dòng** (`tich_hop/a_ghep_chu/vung_viet.py`, 30/12): đầu bút phải cách robot 230–600 mm, tay duỗi không quá 85 %, mỗi khớp còn cách giới hạn ít nhất 10°. Chuỗi dài quá thì tool tự ngắt ở khoảng trắng thành ít dòng nhất; mỗi dòng tự căn giữa trước robot (31/12); vẫn không vừa thì báo cỡ chữ lớn nhất còn viết được, không tự thu nhỏ. Tab Ghép chữ có bản đồ nhỏ vẽ vùng này.
- **Gửi quỹ đạo xuống STM32** (`tich_hop/e_robot_that/gui_doan.py`, 30/12): tool giữ sẵn tới 62 đoạn, tức 1,24 giây, trong STM32, trước đây chỉ 0,32 giây. Máy tính khựng dưới khoảng 1,2 giây thì nét viết không bị ngắt và không còn lỗi NACK 4 QUEUE_FULL. Khựng lâu hơn thì robot dừng giữa nét rồi viết tiếp, nhật ký của bảng có ghi. Có luồng canh gửi PING để STM32 không tự ngắt sau 200 ms, và log được ghi ra đĩa ở luồng riêng. Chạy xong nhật ký của bảng có dòng "Đường truyền: …"; log có dòng `"loai": "khung"` cho mỗi lần khựng quá 0,1 giây.

**Chạy tay khi chọn LQG**: tool gửi quỹ đạo PVT êm đã cộng u. Mỗi lệnh mất ít nhất khoảng 1,8 giây. Feed khác 100 % thì lần đó chạy không bù và có báo. Mới kiểm bằng mô phỏng (21 lệnh × 3 độ cứng × 4 robot), chưa đo trên robot thật.

---

## 6. Lưu ý

- Tool không kèm giao diện điều khiển Python của tác giả [Nvtalibaba](https://github.com/Nvtalibaba/DATN), vì giấy phép của họ giữ mọi quyền. Tool tự tìm bản có sẵn trên máy: `nguon_v461` cạnh file này, `DATN_code_goc` cạnh thư mục `DATN_v1`, rồi `E:\STM32\STM32\python`. Không thấy thì tab Điều khiển robot báo thiếu, tab Ghép chữ vẫn chạy.
- Hai bảo vệ luôn bật, với mọi quỹ đạo: bảng không lập lịch nhanh hơn 7,8 vòng/s; đang chạy mà encoder một khớp bỗng lệch quá 1500 xung (mất bước) thì tool gửi STOP. STOP này không thay nút dừng khẩn.
- **Khi chạy thật phải có người đứng cạnh nút dừng khẩn.**

### Lỗi thường gặp

| Hiện tượng | Cách xử lý |
|---|---|
| "Không có Python 3.11+ kèm tkinter" | Cài lại Python từ python.org, tích *Add python.exe to PATH* và *tcl/tk*. Bản Python từ Microsoft Store cũng dùng được |
| "pip install thất bại" | Kiểm tra Internet, tường lửa của trường hoặc công ty, rồi chạy lại `CAI_DAT.cmd` |
| "Thiếu file của repo" | Giữ nguyên cả thư mục trọn bộ, đừng kéo riêng thư mục này ra ngoài |
| Đường dẫn quá dài khi giải nén | Giải nén vào chỗ gần gốc ổ, ví dụ `D:\DATN` |
| Tab Điều khiển robot báo không kèm giao diện robot | Không thấy `nguon_v461`, `DATN_code_goc` hay `E:\STM32`, xem đầu mục 6 |
