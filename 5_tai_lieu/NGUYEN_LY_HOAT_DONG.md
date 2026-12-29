# Nguyên lý hoạt động

Robot viết một chữ qua năm chặng. Mỗi chặng ghi rõ vào gì, ra gì, làm thế nào và nằm ở file nào. Đường dẫn tính từ thư mục gốc của repo.

| Chặng | Vào | Ra |
|---|---|---|
| 1. Xử lý ảnh | video người viết | các nét theo thứ tự, góc bút, độ ấn |
| 2. Ghép chữ | chuỗi chữ gõ vào, cỡ chữ | điểm (X, Y, Z, Roll, Pitch, Yaw) của cả dòng |
| 3. Lập lịch và kiểm | các điểm trên | góc 6 khớp theo thời gian, mỗi 20 ms một nút |
| 4. LQG, phần trên máy tính | lịch ở chặng 3 | lịch đã cộng sẵn phần bù rung |
| 5. STM32 | lịch, encoder | xung tới 6 driver, xung bù thêm mỗi 1 ms |

## 1. Xử lý ảnh: từ video ra nét bút
Thư mục `1_xu_ly_anh`, 12 bước chia bốn giai đoạn. Bảng vào, ra từng bước: [`1_xu_ly_anh/README.md`](../1_xu_ly_anh/README.md). Nguồn của từng phương pháp: [`TAI_LIEU_DAN_CHUNG.md`](../1_xu_ly_anh/tai_lieu/TAI_LIEU_DAN_CHUNG.md).

1. **Đo từ video (bước 1–3).** Tư thế bút đo từ khối 24 mặt dán mã ArUco kẹp trên cán, giải bài toán PnP cho từng khung hình rồi lọc theo thời gian. Tờ A4 được nắn phẳng, 4 điểm ảnh = 1 mm.
2. **Tìm nét (bước 4–6).** Tách vết mực, tìm đường giữa nét và bề rộng nét. Thứ tự và chiều nét lấy từ chuyển động của bút trong video, vì ảnh tĩnh không cho biết nét nào viết trước.
3. **Đơn giản hóa cho robot (bước 7–9).** Mỗi nét thành một đường cong trơn (spline bậc 5) ít điểm. Góc bút là hàm của quãng đường kéo, đổi tối đa 0,5° mỗi mm. Bề rộng nét đổi ra độ ấn: ấn sâu thì nét rộng.
4. **Ra robot (bước 10–12).** Đóng gói dữ liệu cho tool, tính thử quỹ đạo sáu khớp, kiểm từng mục.

Kết quả của 34 chữ và dấu đóng gói trong `2_tool_dieu_khien/xu_ly_net_chu/data/chu_hoan_thien.npz`.

## 2. Ghép chữ
Thư mục `2_tool_dieu_khien/tich_hop/a_ghep_chu`.

- **Cỡ chữ** `u` là chiều cao chữ a, o. Tỉ lệ các chữ khác theo mẫu chữ viết tay của Quyết định 31/2002/QĐ-BGDĐT: b, h, g, k, l, y cao 2,5u; d, đ, p, q cao 2u; dấu thanh nằm trong ô 0,5u.
- **Độ đậm**: mọi chữ có bề rộng nét trung bình 0,14u, như viết bằng cùng một cây bút.
- **Góc bút** chỉ đổi trong lúc đang kéo nét. Bút không xoay tại chỗ vì sẽ làm nhòe mực.

## 3. Từ điểm trên giấy tới góc 6 khớp
Thư mục `b_lap_lich`, `c_kiem_an_toan`, `dung_chung` trong `2_tool_dieu_khien/tich_hop`.

**Động học thuận** (bảng DH chuẩn) cho vị trí và hướng đầu bút từ 6 góc khớp:

$$ {}^{j-1}T_j = R_z(\theta_j) T_z(d_j) T_x(a_j) R_x(\alpha_j), \qquad {}^0T_6 = {}^0T_1 {}^1T_2\cdots{}^5T_6 $$

**Động học ngược** tách cổ tay: ba trục cuối cắt nhau tại một điểm nên tâm cổ tay $p_w = p - d_6 z_6$ cho $\theta_1,\theta_2,\theta_3$, hướng bút cho $\theta_4,\theta_5,\theta_6$. Có tối đa 8 nghiệm, tool chọn nghiệm gần điểm trước nhất để tay không giật.

| Khớp | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| a (mm) | 55 | 330 | 0 | 0 | 0 | 0 |
| d (mm) | 134 | 0 | 0 | 373 | 0 | 258 |
| α (độ) | 90 | 0 | 90 | −90 | 90 | 0 |
| Tỉ số truyền | 18 | 70 | 100 | 33 | 21 | 1 |
| Giới hạn góc (độ) | ±170 | 30…130 | −60…90 | ±180 | ±120 | ±360 |

Một vòng động cơ là 4000 xung, encoder cũng 4000 đếm mỗi vòng, nên 1 xung lệnh bằng 1 đếm encoder. d6 đổi được trong tool khi thay bút.

**Đường liền mạch** (`duong_lien_mach.py`): các nét nối thành một đường trơn, tốc độ kéo gần đều, vừa chạy vừa ấn ở đầu nét, vừa chạy vừa nhấc ở cuối nét. Chỗ cong gắt và chỗ khớp đổi chiều thì chậm lại vừa phải.

**Lọc êm** (`loc_quy_dao.py`): trung bình trượt trên hai cửa sổ 109 ms và 84 ms. Cửa sổ dài $T$ triệt đúng tần số $1/T$, tức 9,2 Hz và 11,9 Hz, là hai tần số riêng thấp nhất của mô hình tay máy:

$$ |H(f)| = \left|\frac{\sin \pi f T_1}{\pi f T_1}\cdot\frac{\sin \pi f T_2}{\pi f T_2}\right| $$

Khớp 1 và khớp 6 đáp ứng chậm hơn lệnh 18–19 ms, bốn khớp còn lại khoảng 3 ms, nên hai khớp này được phát sớm để cả tay tới cùng lúc.

**Kiểm an toàn** trước khi cho chạy: giới hạn góc, tốc độ, gia tốc từng khớp; độ nghiêng bút tối đa 45°; độ ấn tối đa 8 mm; lệch vị trí và hướng đầu bút dọc cả đường.

## 4. LQG giảm rung
LQG = LQR + Kalman, chỉ dùng encoder động cơ, không dùng IMU. LQR tính một lần trên máy tính cho cả bài; Kalman chạy trong STM32. Cách chạy và bảng mô phỏng: [`3_lqg_moi/README.md`](../3_lqg_moi/README.md).

### Vì sao cần
Động cơ nối với khâu qua hộp số và trục, coi như một lò xo. Khi tăng giảm tốc, lò xo bị xoắn, đầu bút lệch và rung dù động cơ đi đúng lệnh. Bộ điều khiển cộng thêm vài chục xung vào lệnh để động cơ cố ý lệch một chút, giữ cho **khâu** đi đúng.

### Mô hình
Mọi biến là độ lệch so với quỹ đạo mong muốn; $\theta_m$ là góc động cơ quy về khớp, $\theta_l$ là góc khâu, $u$ là lệnh bù:

$$ \ddot\theta_m = \omega_n^2(u-\theta_m) - 2\zeta\omega_n\dot\theta_m + \frac{k(\theta_l-\theta_m)+c(\dot\theta_l-\dot\theta_m)}{J_m} $$

$$ M\ddot\theta_l = k(\theta_m-\theta_l) + c(\dot\theta_m-\dot\theta_l) - B\dot\theta_l - G\theta_l + \tau $$

$\tau$ là mô-men của chính quỹ đạo (quán tính, trọng lực, ma sát), biết trước. Mã: `2_tool_dieu_khien/tich_hop/d_lqr_lqg/mo_hinh.py`.

### LQR nhìn trước, trên máy tính
Cả quỹ đạo đã biết trước khi chạy, nên tìm luôn phần bù $b_k$ (khớp 1 đến 5, mỗi nút 20 ms) cho cả bài. $e(t)$ là sai số đầu bút, $e_f$ là phần 5–40 Hz của nó, $e_\perp$ là phần vuông góc nét, $w$ lớn khi bút trên giấy:

$$ \min_b\ \overline{\int w^2\left(|e_f|^2+\lambda e_\perp^2+\mu|e|^2\right)dt}\ +\ \rho\sum_k|b_k|^2+\rho_d\sum_k|b_{k+1}-2b_k+b_{k-1}|^2 $$

Gạch ngang là trung bình trên 16 robot lệch thông số quanh bản nhận dạng từ log thật, để phần bù không chỉ đúng với một robot. Ràng buộc: gia tốc động cơ và không khớp nào đổi chiều thêm. Lời giải là đệ quy Riccati từ nút cuối về nút đầu. Sau đó chọn số xung nguyên ở từng nút sao cho đầu bút rung ít nhất. Mã: `2_tool_dieu_khien/tich_hop/b_lap_lich/lq_nhin_truoc.py`.

### LQG phần lệch, khớp 2 và 4, trong STM32
Phần lệch là encoder trừ lệnh. Mỗi khớp, tính bằng xung, nhịp 1 ms:

$$ y_k = d_k + g_k + n_k + u_{k-T} + \text{nhiễu đọc} $$

$d$ là lệch chậm (ma sát, võng tải), $g$ là gợn bước động cơ chu kỳ 80 xung (chỉ khớp 4), $n$ là rung riêng của động cơ quanh 110 Hz, $T$ là trễ từ lúc yêu cầu xung bù tới lúc encoder thấy.

$$ \text{Kalman:}\quad \hat x \leftarrow \hat x + L\,(y_k - C\hat x - u_{k-T}) $$

$$ \text{LQR:}\quad u^d_k = u^d_{k-1} - K\,[\hat d,\ u^d_{k-1},\ \ldots]^T,\qquad u_k = u^d_k - \hat g $$

$K$ sinh từ trọng số Q, R; $L$ sinh từ W, Wn, Wg, V, đều qua phương trình Riccati. $n$ được ước lượng riêng để **không** đưa vào $u$: đuổi theo rung 110 Hz là chỗ từng làm khớp 3 tự dao động, nên khớp 3 nay không bù theo encoder. Mã: `2_tool_dieu_khien/tich_hop/d_lqr_lqg/lqg_phan_lech.py` (tính K, L), `4_stm32/firmware_stm32_khu_gon/Core/Inc/lqg_phan_lech_v461.h` (chạy).

### Khử gợn, khớp 1 và 5, trong STM32
Động cơ bước đi không đều, lệch lặp lại mỗi 40 và 20 xung. STM32 học biên độ và pha của phần lặp này theo vị trí động cơ rồi phát sớm hay muộn từng xung để trừ đi.

### Giới hạn để an toàn
Xung bù bị chặn biên độ và tốc độ đổi ở từng khớp, về 0 khi hết quỹ đạo để robot dừng đúng chỗ. Xung bù dao động nhanh trên 60 Hz thì STM32 tự rút nó về 0 trong 50 ms, robot chạy tiếp bằng phần LQR. Khớp 6 không bù vì một xung đã là 1,57 mrad.

## 5. STM32 phát xung
Tool gửi từng đoạn gồm thời gian $T$, số xung $\Delta p$, tốc độ đầu $v_0$, tốc độ cuối $v_1$. Trong mỗi đoạn vị trí là đa thức bậc 3:

$$ p(t) = v_0 t + b t^2 + a t^3,\qquad a = \frac{v_0+v_1}{T^2}-\frac{2\Delta p}{T^3},\qquad b = \frac{3\Delta p}{T^2}-\frac{2v_0+v_1}{T} $$

Vị trí và tốc độ liền nhau giữa các đoạn. Số xung cộng dồn bằng số nguyên nên không trôi. Phần phát xung nằm trong `main.c`, không kèm repo; cách tính hệ số ở `2_tool_dieu_khien/tich_hop/dung_chung/nguon_mo/trajectory.py`.

## 6. Đọc số liệu cho đúng
- **Sai số đầu bút**: đầu bút lệch khỏi đường mong muốn, gồm cả phần lệch chậm do trọng lực, quán tính.
- **Rung đầu bút**: chỉ phần 5–40 Hz, lúc bút trên giấy.
- **Mô phỏng** và **đo thật** là hai loại số khác nhau. Bảng trong [`KET_QUA_MO_PHONG.md`](../3_lqg_moi/KET_QUA_MO_PHONG.md) là mô phỏng.
- Encoder nằm ở động cơ nên không thấy trực tiếp khâu rung. Khi có bù, động cơ cố ý đi lệch nên số đo ở encoder có thể tăng dù khâu êm hơn.

## 7. Tra nhanh: muốn đổi gì thì mở đâu
| Muốn đổi | Mở |
|---|---|
| Tốc độ, gia tốc từng khớp, d6, lót đế | tab Điều khiển robot của tool |
| K, L của LQG phần lệch | tab Điều khiển robot, nút **K, L và rung…** |
| Tỉ lệ cỡ chữ, khoảng cách, độ đậm nét, tốc độ kéo bút, cửa sổ lọc êm | `2_tool_dieu_khien/configs/ti_le_chu_viet.json` |
| Trọng số của LQR nhìn trước | `2_tool_dieu_khien/tich_hop/b_lap_lich/lq_nhin_truoc.py` |
| Thử trên MATLAB | `3_lqg_moi/LQG_matlab/matlab/CHAY_QUY_DAO.m`; thông số robot ở `b1_tham_so_robot.m` cùng thư mục |
| Kích thước robot, giới hạn khớp | `2_tool_dieu_khien/tich_hop/dung_chung/nguon_mo/thong_so_robot.py` |
