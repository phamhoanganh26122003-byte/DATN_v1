# V42.4 – Chuẩn hóa một đường + ĐIỂM SẠCH (13/12/2026)

Yêu cầu (13/12, 00:55): "chấp nhận nới để làm sạch đường đi cho H và D nhưng yêu cầu điểm khi tạo tọa độ cũng phải sạch".

## 1. Đã làm
1. **Nới cổng IoU riêng cho H và D, tối đa 0,002** (`v42_md_iou_relax = {"H": 0.002, "D": 0.002}` trong `tool_config.json`; audit dùng cùng mức). Các chữ khác giữ nguyên cổng.
2. **Thước đo "điểm sạch"** (mới, `core/v42_diem_sach.py`) cho từng đoạn hạ bút:
   - điểm trùng liên tiếp (cùng XYZ trong 0,02/0,01 mm và cùng trục bút trong 0,1°) = 0;
   - ria vi mô (quay đầu > 150°, nhánh chồi ra 0,3–3 mm) = 0;
   - vòng nhỏ tự cắt (≤ 20 mm, có bề rộng thật ≥ 0,15 mm) = 0;
   - thời gian tăng nghiêm ngặt.
   Không tính là bẩn: (a) bút đứng tại chỗ nhưng Z/trục thay đổi (ấn/nhấc thật); (b) góc nhọn; (c) điểm quay lại của đoạn đi–về trên CÙNG một đường (≥ 3 mm), vì đó là một đường duy nhất.
3. **Bước làm sạch mới** trong `v42_noi_thang.apply` (sau nối nét + cắt zigzag + chuẩn hóa 1 đường):
   - bỏ vòng nhỏ còn lại **từng vòng một** (vòng nào qua cổng thì bỏ, không thì thử chiếu lên dây cung);
   - bỏ điểm trùng;
   - cắt **cả đoạn đi–về vi mô** của mỗi ria (nắn thẳng các điểm, giữ Z/trục/thời gian);
   - gộp 2 đường song song: thêm phương án đưa đường chung về **trục giữa vết mực**.
4. **Cổng cho mỗi bước làm sạch** (bước nào rớt cổng thì giữ nguyên quỹ đạo trước bước đó):
   - IoU ≥ max(sàn V38 − nới, trước − 0,004 − nới);
   - tâm bút ra ngoài mực ≤ 0,3 mm; bước ≤ 1 mm; gai không tăng quá 0,1;
   - đầu/cuối nét dịch ≤ 1 mm;
   - không sinh vòng (đếm cả bằng bộ đếm vòng của audit);
   - **p95 so với đường mẫu đã đăng ký ≤ 5,97 mm** (mới, để không làm hở nhánh);
   - bước làm sạch phải thật sự giảm số điểm bẩn, nếu không thì không nhận (tránh mất IoU mà không sạch hơn).
5. **Sửa lỗi cache chữ** (`robot_compose.py`): khóa cache trước đây KHÔNG gồm công tắc V42, nên máy có thể dùng lại kết quả cũ sau khi đổi thuật toán. Nay khóa gồm mọi tham số V42 và `V42_PHIEN_BAN = "V42.4"`. Đã kiểm: kết quả bài 9 và bài 12 trùng với lần chạy có cache sạch; đổi cấu hình nới thì cache tự tính lại.

## 2. Kết quả 34 chữ (audit Mục 4, `--v41 --v42`)
| Chỉ số | V42.3 | V42.4 |
|---|---|---|
| Chữ ĐẠT Mục 4 | 27/34 | **27/34** (không chữ nào rớt) |
| Chữ đạt cổng gai | 21 | **22** |
| Chữ có chuỗi điểm sạch (thước mới) | – | **28/34** |
| IoU trung bình | 0,9711 | 0,9707 |
| Hạ bút | 49 | 49 |

- **H:** gộp được hai đường song song thành 1 đường (IoU 0,9737 → 0,9721, cổng đã nới 0,9718). Sạch.
- **D:** hết vòng/ria (IoU 0,9703 → 0,9683, cổng đã nới 0,96825). Sạch.
- **B:** sạch (IoU 0,9735 → 0,9732). **Ơ:** sạch (0,9720 → 0,9717).
- **Còn 6 chữ chưa sạch hoàn toàn** (vì làm sạch sẽ đẩy IoU xuống dưới cổng, các chữ này không được nới): A (1 ria + 1 vòng), dấu ngã, S, Â, Ê, Ă (mỗi chữ 1 ria vi mô).
- IoU giảm nhiều nhất ở dấu hỏi (−0,0031), E (−0,0023), H, D, Ô (−0,0017), vì gộp đường song song thành 1. Cả 3 chữ vẫn trên cổng.
- Đi–về trên cùng 1 đường tăng ở H (22,5 → 33 mm), S (3,5 → 13), Ă (4,5 → 9,5). Lý do: hai đường song song trước đây nay đã thành một đường đi rồi quay lại trên chính nó. Đây là đúng yêu cầu "chỉ 1 đường", nhưng cổng gai (đi–về ≤ 2 mm) của các chữ này vẫn chưa đạt, như trước.

## 3. Kết quả 12 bài (v2_2, 30k)
12/12 ĐẠT. Tổng **4.806,9 s** (V42.3: 4.839,3 s, −0,67 %; V40D2: 5.056,9 s, −4,94 %). b1_z lớn nhất 1,552 mm (B8) ≤ 1,60. IK 0 lỗi, D1_KNOTS, TIMER4_OK.

| Bài | V42.3 (s) | V42.4 (s) | Số file | b1_z max |
|---|---|---|---|---|
| B1 | 454,6 | 455,0 | 1 | 1,157 |
| B2 | 357,8 | 360,3 | 2 | 1,416 |
| B3 | 471,9 | 466,5 | 2 | 1,284 |
| B4 | 560,0 | 547,1 | 1 | 1,186 |
| B5 | 610,7 | 613,6 | 2 | 1,339 |
| B6 | 487,0 | 486,7 | 1 | 1,330 |
| B7 | 646,5 | 647,0 | 2 | 1,234 |
| B8 | 266,0 | 260,3 | 1 | 1,552 |
| B9 | 196,4 | 199,3 | 1 | 1,029 |
| B10 | 271,7 | 259,9 | 1 | 0,721 |
| B11 | 316,8 | 314,2 | 1 | 1,516 |
| B12 | 199,9 | 197,0 | 1 | 0,940 |

Ghi chú: lần thử trung gian (chỉ bỏ vòng "có bề rộng") làm B2 phải hạ bước d1 xuống 2 mm (+79 s). Nguyên nhân là chữ Ơ: các giao điểm nhỏ còn lại làm spline vọt Z. Đã sửa bằng cách giữ cách cắt vòng như V42.3 ở bước gộp; B2 trở lại 3 mm.

## 4. Chưa làm
- 3 bài 55k với V42.4 chưa chạy.
- 6 chữ còn 1 ria/vòng (xem mục 2). Muốn sạch hết cần nới thêm IoU cho các chữ này.
- Các nhánh đi–về ngắn ≥ 3 mm để tô thùy mực (ví dụ ở chỗ giao của D, Ơ, đuôi B) vẫn giữ. Bỏ chúng sẽ hở mực.

## 5. File
`core/v42_noi_thang.py`, `core/v42_diem_sach.py` (mới), `core/expressive_path.py`, `core/robot_compose.py`, `tools/audit_v40.py`, `configs/tool_config.json`. Sao lưu V42.3 trong `_backups`; SHA-1 trước/sau trong `SHA1_V42_4.txt`. Bằng chứng: `v40_V424_a/b.json`, `res12_V424c/d/e.json`, `V424_truoc_sau_H_D_B_O.png`.
