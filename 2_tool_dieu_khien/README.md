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
| Tốc độ viết | tự chọn để mỗi chữ viết 10–15 giây |
| Trần tốc độ động cơ | 4,5; 11,7; 13,9; 11,9; 11,7; 1,5 vòng/s (khớp 1 đến 6) |
| Trần gia tốc động cơ | 6; 25; 30; 30; 29; 4 vòng/s² (khớp 1 đến 6) |
| Đoạn vào d1, đoạn về HOME d3 | 2 giây mỗi đoạn |

| Tab | Để làm gì |
| :--- | :--- |
| 1. Ghép chữ | nhập chữ, xem đường bút và góc bút, xuất Excel |
| 2. Điều khiển robot | mọi thông số chạy (v/s, v/s² từng khớp, Lót đế, Đầu bút d6), tự lập và kiểm lịch, nối STM32, chạy thường hoặc chạy LQG, nạp firmware, xem rung và chỉnh K, L |

---

## 2. Cấu trúc thư mục

```text
2_tool_dieu_khien/
├── CAI_DAT.cmd              # Cài thư viện vào .venv, chạy một lần
├── CHAY_TOOL.cmd            # Mở tool
├── app.py                   # Giao diện 2 tab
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
1. Nạp firmware ở `../4_stm32` bằng nút **NẠP** trong mục *Nạp firmware, chi tiết*. Firmware cũ chưa có LQG này, tool sẽ từ chối.
2. Bấm **Sang điều khiển robot**. Tool tự lập lịch và kiểm; chữ không đạt thì báo lý do và không cho chạy. Phần bù cho cả bài tính mất 2–15 giây, lúc đó nút chạy tạm khóa.
3. Chọn chế độ ở dải trên cùng. Lần đầu **Chạy thường**, sau đó mới **Chạy LQG**.
4. Bấm **Chạy quỹ đạo**. Phải có người đứng cạnh nút dừng khẩn.
5. Muốn biết LQG giảm bao nhiêu: chạy mỗi chế độ một lần rồi bấm **So sánh hai chế độ**. Tool dựng lại chuyển động đầu bút từ encoder, mất vài phút.

**Hai chế độ, chọn một lần ở dải trên cùng: Chạy thường hoặc Chạy LQG.** Lựa chọn dùng chung cho nút **Chạy quỹ đạo**, nút CHẠY QĐ của bảng và chạy tay (−/+, CHẠY, jog đầu bút). HOME luôn chạy thường. LQG đã gồm LQR nên không còn nút LQR riêng. Chạy thường thì robot chạy quỹ đạo gốc, Chạy LQG thì chạy quỹ đạo đã cộng phần bù; tool tự đổi, không bù hai lần. Lần chạy LQG đầu tiên sau khi chọn (hoặc sau khi nối lại COM) có một hộp xác nhận.

### Bước 3: Xem rung và chỉnh K, L

Nút **K, L và rung…** ở tab Điều khiển robot và trên thanh menu. Cửa sổ chỉ có các số sinh ra K và L của bộ LQG đang nằm trong STM32, cho hai khớp dùng nó là khớp 2 và 4:

| Ô | Sinh ra | Lớn hơn thì |
|---|---|---|
| Q, R | K (LQR) | Q lớn: sửa lệch nhanh hơn, kém chắc hơn. R lớn: êm và chắc hơn, giảm rung ít hơn |
| W | L (Kalman) | tin encoder hơn, kém chắc hơn |
| Wn | L (Kalman) | gạt phần rung nhanh quanh 110 Hz ra khỏi u nhiều hơn |
| Wg | L (Kalman), khớp 4 | học gợn bước động cơ nhanh hơn |
| V | L (Kalman) | ít tin encoder hơn |

1. Chọn một lần chạy robot (Chạy thường hoặc Chạy LQG), bấm **Tính rung**. Rung tính từ encoder 1 kHz ghi trong log đó, không phải tín hiệu tự tạo:
   - *chưa bù*: log Chạy thường thì là số đo; log Chạy LQG thì lấy số đo trừ phần xung bù robot đã phát.
   - *sau LQG, tính*: đưa phần chưa bù qua đúng phép tính của STM32 với K, L đang thử.
   - *sau LQG, đo*: số robot đo được, có khi log là Chạy LQG hoặc có lần Chạy LQG cùng chữ, cùng cỡ.
2. Bấm vào một ô rồi bấm **Dò ô đang chọn**: tool thử 1/8 đến 8 lần giá trị đó, vẽ rung và dự trữ ổn định. Bấm vào một điểm để lấy giá trị.
3. **GHI VÀO FIRMWARE** sửa `lqg_phan_lech_he_so.h` trong mã STM32. Robot chỉ đổi sau khi bấm NẠP (tool tự biên dịch lại), rồi chạy lại chữ đó để đo. Dự trữ ổn định dưới 2 lần thì tool không cho ghi.

Kiểm: phép tính vòng kín trùng từng xung với mã C của STM32 trên 3 log thật (107 058 mẫu khớp 2 và 4). Tính lại 4 lần Chạy LQG ngày 29/12 với đúng bộ đã nạp: rung đầu bút lệch số đo 2–7 %. Encoder ở động cơ nên không thấy phần rung của riêng khâu và bút. Khớp 1, 3, 5 không dùng K, L này; phần rung còn lại nằm nhiều ở khớp 1.

---

## 5. Cách tool lập lịch

**Chữ ghép luôn chạy lịch êm.** Tool không hỏi và không chạy lịch khác thay vào: T(s), Chống rung, TOPP-RA, Bo góc G2, Bù trễ bút, Bù đàn hồi của bảng tự được tắt, có ghi trong nhật ký. Chỉ Vi bước khác 4000 xung/vòng là không chạy, vì số xung sẽ sai.

**Đổi v/s, v/s², d6, Lót đế, Vi bước**: rời ô (hoặc để yên 2 giây) là tool tự tính, không cần bấm TÍNH. Với file Excel thì thêm d, T(s) và các tùy chọn nâng cao; với chữ ghép, ô d và Chu kỳ PVT không có tác dụng vì lịch êm tự chia nút 20 ms. Tool lập lại cả lịch (và phần bù LQG) theo số mới. Tốc độ viết tự đổi theo, đường chữ giữ nguyên. Ở tab Điều khiển robot, chữ ghép hiện tốc độ viết thật và độ lệch nét lớn nhất của lịch vừa tính.
- Bấm chạy trước khi tool kịp tự tính cũng không sao: tool thấy số đã đổi thì tính lại trước (cả chữ ghép và file Excel).
- Gõ cao hơn mức an toàn của động cơ thì tool dùng mức an toàn (4,5; 11,7; 13,9; 11,9; 11,7; 1,5 vòng/s và 6; 25; 30; 30; 29; 4 vòng/s²).
- **Tốc độ viết đặt sẵn theo từng chữ: mỗi chữ viết 10–15 giây ở mọi cỡ**, chạy thường và chạy LQG như nhau. Tool dò tốc độ riêng cho từng chữ, từng cỡ, đích khoảng 10,5 giây (cả đi vào 2 giây và về 2 giây là khoảng 14,5 giây); chuỗi nhiều chữ thì nhân theo số chữ. Đổi v/s, v/s², d6, Lót đế thì dò lại, vẫn trong giới hạn đang đặt; không đạt được 10–15 giây thì ghi rõ. Lịch làm nét lệch quá 0,30 mm hoặc vượt giới hạn động cơ thì không dùng. Kiểm 29 chữ × 10 cỡ (10–120 mm): 289/290 lịch viết trong 10–15 giây; chữ Đ 120 mm là 15,5 giây. Từ cỡ 70 mm, vài chữ nhiều nét viết 11–14 giây nên cả bài quá 15 giây.

**Đoạn đi vào (d1) và về HOME (d3) luôn dài 2 giây**, với chữ ghép, file Excel, và cả file Excel có tick ô T(s) (khi đó chỉ d2 theo số bạn gõ). Chỉ khi v/s, v/s² đặt quá thấp, 2 giây không đủ, thì hai đoạn này mới dài hơn và nhật ký có ghi. Đổi số 2 trong `configs/ti_le_chu_viet.json`: `"loc_quy_dao": {..., "d1_d3_s": 2.0}`; `null` là tự tính như trước. Chạy tay không có d1, d3.

**Đầu bút d6**: bấm *Sửa d6*, gõ số mm, nhấn Enter. Tool tính lại góc khớp và lịch êm theo chiều dài bút đó, chữ vẫn nằm đúng chỗ trên giấy. d6 ngắn hơn thì cổ tay hạ thấp hơn đúng bấy nhiêu, nên lần đầu sau khi đổi hãy chạy với Feed 25 % và sẵn tay ở nút dừng. Số khác 258 mm quá 60 mm thì tool coi là gõ nhầm và không nhận. Mở lại tool thì d6 về 258 mm. Phần bù LQG cũng tính theo d6 này; hệ số trong STM32 không phụ thuộc d6 (khối lượng khâu bút khai theo cổ tay) nên không phải nạp lại firmware. Log ghi `d6_mm` để tính rung đầu bút đúng bút của lần chạy đó.

**Chạy tay khi chọn LQG**: tool gửi quỹ đạo PVT êm đã cộng u. Mỗi lệnh mất ít nhất khoảng 1,8 giây. Feed khác 100 % thì lần đó chạy không bù và có báo. Mới kiểm bằng mô phỏng (21 lệnh × 3 độ cứng × 4 robot), chưa đo trên robot thật.

File Excel tự NHẬP: chạy LQG thì chạy lịch đã cộng u (tool tính bằng `he_so_lqr.py`), Feed phải 100 %.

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
