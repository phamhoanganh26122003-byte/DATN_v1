function b11_in_bang_K(p, tk, tep)
% In phan chinh cua K, K2: hang j = khop j tu than, doi ra buoc (6 x 36 day du nam o ket_qua/he_so_matlab.h).
% Cot: lech goc dong co, lech goc khau (buoc bu / buoc lech); van toc dong co, van toc khau (buoc bu / (buoc/ms)); xung bu nhip truoc.
f = fopen(tep, 'w'); fprintf(f, 'ma_tran,khop,goc_dong_co,goc_khau,van_toc_dong_co,van_toc_khau,u_truoc\n');
B = {tk.K, tk.K2}; ten = {'K','K2'};
for i = 1:2
    fprintf('%-3s  %12s %12s %12s %12s %12s\n', ten{i}, 'goc dong co', 'goc khau', 'v dong co', 'v khau', 'u truoc');
    for j = 1:6
        x = [B{i}(j,j) B{i}(j,6+j) B{i}(j,12+j)/p.Ts B{i}(j,18+j)/p.Ts B{i}(j,24+j)];
        g = ''; if p.u_max(j) == 0, g = '   (K6 khong bu)'; end
        fprintf('  K%d %12.4f %12.4f %12.4f %12.4f %12.4f%s\n', j, x, g); fprintf(f, '%s,K%d,%.6f,%.6f,%.6f,%.6f,%.6f\n', ten{i}, j, x);
    end
end
fclose(f);
end
