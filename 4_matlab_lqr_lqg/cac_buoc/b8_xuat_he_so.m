function b8_xuat_he_so(p, tk, tep)
% BUOC 8 - Ghi he so ra .h de doi chieu voi firmware (file .h nap that do Python xuat_lqg_rung_khau sinh, cung cong thuc)
f = fopen(tep, 'w'); g = @(ten, A) in_mt(f, ten, A);
fprintf(f, '/* Sinh boi MATLAB b8_xuat_he_so.m - doi chieu voi Core/Inc/lqg_rung_khau_v461.h */\n');
g('K', tk.K(:,1:30)); g('K2', tk.K2(:,1:30)); g('KT', tk.KT); g('L', tk.L); g('AA', tk.s.Aa(1:24,1:30)); g('BA', tk.s.Ba(1:24,:)); g('EA', tk.s.Ea(1:24,:));
fprintf(f, 'static const unsigned char MAT_D_REF[6] = {%d, %d, %d, %d, %d, %d};\n', tk.d_ref);
fprintf(f, 'static const unsigned char MAT_D_M[6] = {%d, %d, %d, %d, %d, %d};\n', tk.d_m);
fprintf(f, 'static const float MAT_UMAX_BUOC[6] = {%g, %g, %g, %g, %g, %g};\n', p.u_max); fclose(f);
end
function in_mt(f, ten, A)
fprintf(f, 'static const float MAT_%s[%d][%d] = {\n', ten, size(A,1), size(A,2));
for i = 1:size(A,1), fprintf(f, '{'); fprintf(f, '%.9ef, ', A(i,1:end-1)); fprintf(f, '%.9ef},\n', A(i,end)); end
fprintf(f, '};\n');
end
