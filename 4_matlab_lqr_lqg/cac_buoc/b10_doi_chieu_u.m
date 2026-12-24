function b10_doi_chieu_u(kq, tep)
% BUOC 10 - So chuoi xung bu u: MATLAB tinh va ma C cua STM32 (lqg_rung_khau_v461.c, bien dich tren may tinh) tinh, cung dau vao chu A.
if ~exist(tep, 'file'), fprintf('Chua co %s\n', tep); return; end
C = dlmread(tep, ',', 1, 0); ten = {'LQR','LQG'};
for m = 1:2
    U = kq{m+1}.u_buoc(:,1:5); V = C(:, 1+(m-1)*5+(1:5)); n = min(size(U,1), size(V,1)); d = abs(U(1:n,:) - V(1:n,:));
    fprintf('u %s chu A, K1..K5 lon nhat (buoc): MATLAB', ten{m}); fprintf(' %d', max(abs(U))); fprintf(' | ma C'); fprintf(' %d', max(abs(V)));
    fprintf(' | giong het o %.2f%% so mau, lech nhieu nhat %d buoc\n', 100*mean(all(d == 0, 2)), max(d(:)));
end
end
