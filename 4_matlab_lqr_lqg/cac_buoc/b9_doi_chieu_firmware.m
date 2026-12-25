function sai = b9_doi_chieu_firmware(p, tk, tep_h)
% BUOC 9 - So K, K2, KT, L, AA, BA, EA va gioi han u cua MATLAB voi header dang nap trong STM32. Tra sai lech tuong doi lon nhat.
s = fileread(tep_h); ten = {'K','K2','KT','L','AA','BA','EA'}; A = {tk.K(:,1:30), tk.K2(:,1:30), tk.KT, tk.L, tk.s.Aa(1:24,1:30), tk.s.Ba(1:24,:), tk.s.Ea(1:24,:)}; sai = 0;
for i = 1:numel(ten)
    k = regexp(s, ['LQGRK_' ten{i} '\[\d+\]\[\d+\] = ([^;]*);'], 'tokens', 'once');
    x = sscanf(regexprep(k{1}, '[{}f,\s]+', ' '), '%f'); B = reshape(x, size(A{i},2), size(A{i},1)).';
    e = norm(A{i}-B, 'fro')/norm(B, 'fro'); sai = max(sai, e); fprintf('  %-22s lech tuong doi %.2e\n', ten{i}, e);
end
ten = {'UMAX','RATE','D_REF','D_M'}; A = {p.u_max(1:5).*p.dq(1:5), p.u_toc_do(1:5).*p.dq(1:5)/p.Ts, tk.d_ref(1:5), tk.d_m(1:5)}; mo_ta = {'u toi da','toc do doi u','tre khop','tre tru mo hinh'};
for i = 1:4                                              % K6 khong bu nen khong so
    k = regexp(s, ['LQGRK_' ten{i} '\[6\] = {([^}]*)}'], 'tokens', 'once'); B = sscanf(regexprep(k{1}, '[f,\s]+', ' '), '%f').'; B = B(1:5);
    e = norm(A{i}-B)/max(norm(B), 1e-12); sai = max(sai, e); fprintf('  %-22s lech tuong doi %.2e\n', mo_ta{i}, e);
end
k = regexp(s, 'LQGRK_DESIGN_ID (0x\w+)u', 'tokens', 'once'); fprintf('  Ma he so trong firmware: %s\n', k{1});
end
