BỘ FILE EXCEL QUỸ ĐẠO 34 KÝ TỰ — CỠ CHỮ THƯỜNG a = 60 MM (TỈ LỆ QĐ 31/2002)
==========================================================================

1. PHIÊN BẢN XỬ LÝ ẢNH ĐƯỢC CHỌN LÀM BẢN CHÍNH: V42.5 (ĐẠT 34/34 KÝ TỰ)
   - Nguồn tạo: TOOL_TICH_HOP/xu_ly_anh_v425 (dùng dữ liệu ký tự gốc V42.4 đã khóa SHA-1).
   - Lý do KHÔNG dùng V42.4 để xuất bộ chính:
     Khi đối chiếu bằng đúng bộ kiểm C6 chính thức (ket_qua/C6_K34_truoc_sau.csv ở cỡ 40 mm)
     và kiểm ở cỡ 60 mm, V42.4 chỉ đạt 16/34 ký tự (trượt đúng 18/29 chữ cái do B3x > 1.0°
     hoặc phải dùng 2c nén góc; giá trị B3x ở 40 mm và 60 mm trùng nhau 0.000°):
  - A  : C6 chính thức 40mm B3x= 1.373° (2c=False) | 60mm B3x= 1.373° (2c=False)
  - D  : C6 chính thức 40mm B3x=12.744° (2c=True ) | 60mm B3x=12.744° (2c=True )
  - G  : C6 chính thức 40mm B3x= 6.102° (2c=True ) | 60mm B3x= 6.102° (2c=True )
  - I  : C6 chính thức 40mm B3x= 2.538° (2c=False) | 60mm B3x= 2.538° (2c=False)
  - K  : C6 chính thức 40mm B3x= 1.220° (2c=False) | 60mm B3x= 1.220° (2c=False)
  - M  : C6 chính thức 40mm B3x=11.144° (2c=False) | 60mm B3x=11.144° (2c=False)
  - P  : C6 chính thức 40mm B3x= 1.848° (2c=False) | 60mm B3x= 1.848° (2c=False)
  - Q  : C6 chính thức 40mm B3x= 2.583° (2c=False) | 60mm B3x= 2.583° (2c=False)
  - R  : C6 chính thức 40mm B3x=12.279° (2c=True ) | 60mm B3x=12.279° (2c=True )
  - S  : C6 chính thức 40mm B3x=11.364° (2c=True ) | 60mm B3x=11.364° (2c=True )
  - T  : C6 chính thức 40mm B3x= 2.446° (2c=False) | 60mm B3x= 2.446° (2c=False)
  - U  : C6 chính thức 40mm B3x=11.059° (2c=True ) | 60mm B3x=11.059° (2c=True )
  - X  : C6 chính thức 40mm B3x=15.653° (2c=True ) | 60mm B3x=15.653° (2c=True )
  - Ê  : C6 chính thức 40mm B3x=12.547° (2c=True ) | 60mm B3x=12.547° (2c=True )
  - Ô  : C6 chính thức 40mm B3x= 1.848° (2c=False) | 60mm B3x= 1.848° (2c=False)
  - Ă  : C6 chính thức 40mm B3x= 2.039° (2c=False) | 60mm B3x= 2.039° (2c=False)
  - Đ  : C6 chính thức 40mm B3x= 8.993° (2c=False) | 60mm B3x= 8.993° (2c=False)
  - Ơ  : C6 chính thức 40mm B3x=11.172° (2c=True ) | 60mm B3x=11.172° (2c=True )
   - Bản V42.5 đạt 34/34 đủ tất cả cổng: B3x_max <= 0.825° (<= 1.0°), 2c = False (0 điểm),
     B1_Z_raw <= 1.4718 mm, B1_Z_scaled <= 1.4979 mm (<= 1.60 mm), IK_OK 34/34, trong tầm với 34/34,
     tilt <= 42.864° (<= 45°), đồng dạng Procrustes <= 1.4e-5 mm, khe hở >= 0.3014u (>= 0.30u),
     đọc ngược từ Excel <= 5.68e-14 mm (<= 1e-6 mm).
   - Lưu ý: mặc định trên tool GUI/CLI vẫn giữ nguyên V42.4 (theo quy định dự án); chỉ riêng
     bộ Excel 34 ký tự cỡ 60 mm này dùng V42.5 để bảo đảm cả 34/34 ký tự đạt chuẩn C6.

2. QUY CÁCH TỈ LỆ CHỮ TIẾNG VIỆT (QĐ 31/2002/QĐ-BGDĐT, he_so_rong = 1.0 đồng dạng)
   - Đơn vị cơ sở: 1u = a/o = 60.0 mm | 1 ô li = 0.5u = 30.0 mm | baseline = 0.
   - Nhóm 1u (60.0 mm): A, Ă, Â, C, E, Ê, I, M, N, O, Ô, Ơ, U, Ư, V, X.
   - Nhóm 1.25u (75.0 mm): R, S.
   - Nhóm 1.5u (90.0 mm): T.
   - Nhóm 2u (120.0 mm): D, Đ (lên 2u); P, Q (trên 1u, xuống 1u).
   - Nhóm he_so_chu_cao_u = 2.5u (150.0 mm, đọc từ configs/ti_le_chu_viet.json):
     B, H, K, L (lên 2.5u); G, Y (trên 1u, xuống 1.5u).
   - Dấu thanh độc lập: DAU_HOI, DAU_HUYEN, DAU_NGA, DAU_SAC trong ô 0.5u x 0.5u (<= 30.0 mm);
     DAU_NANG <= 0.22u (13.2 mm).

3. THÀNH PHẦN GÓI
   - file_excel_bang_chu/*.xlsx       : 34 file quỹ đạo (sheet 'QUY_DAO', 7 cột, format 0.000000).
   - preview_png/*.png                : 34 ảnh xem trước trên lưới ô li 0.5u (30 mm).
   - BAO_CAO_KIEM.csv                 : Báo cáo kiểm đủ 34/34 cổng của bản chính V42.5.
   - BAO_CAO_KIEM_V424_DOI_CHIEU.csv  : Báo cáo đối chiếu V42.4 (16/34 đạt, 18/34 trượt C6).
   - BAO_CAO_CAU_TRUC.txt             : Bảng so sánh cấu trúc 34/34 file với E:\file_excel_bang_chu.zip.
   - README_BO_EXCEL.txt              : Tài liệu giải trình phiên bản & thông số.
