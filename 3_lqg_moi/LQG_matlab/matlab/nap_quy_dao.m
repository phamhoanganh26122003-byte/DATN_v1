function qd = nap_quy_dao(p, tep, tc)
% Nap quy dao BAT KY tu Excel (.xlsx/.xls) hoac CSV: chuoi chu cua tool (sheet QUY_DAO), 11_quy_dao_robot cua phan xu ly anh, file tool V5_1, hoac file tu lam.
% Ten cot khong phan biet hoa thuong, khong can dung thu tu, viet "X (mm)" hay "x_mm" deu duoc:
%   thoi gian : t (s) | time_s                             (khong co -> tu lap lich theo tc.v_mm_s, tc.a_mm_s2)
%   goc khop  : q1..q6 | J1..J6, don vi do/deg/rad          (khong co -> dong hoc nguoc tu XYZ va huong but)
%   vi tri but: X (mm), Y (mm), Z (mm)                      (z = 0 la mat giay)
%   huong but : rx, ry, rz | Roll, Pitch, Yaw (do)          (khong co -> but thang dung)
%   but xuong : but | but_xuong (0/1) | event (WRITE... = ha but)   (khong co -> z <= 0)
% Co ca goc va XYZ ma lech nhau > 1 mm (file cu dung chieu dai but khac) -> tinh lai goc tu XYZ.
% qd: t (1 ms), q (rad), but, ten, ghi_chu
if nargin < 3, tc = struct(); end
if ~isfield(tc,'v_mm_s'), tc.v_mm_s = 30; end; if ~isfield(tc,'a_mm_s2'), tc.a_mm_s2 = 200; end   % gia dinh, chi dung khi file khong co thoi gian
if ~isfield(tc,'muot_ms'), tc.muot_ms = 20; end                                                  % lam muot Gauss cho file khong phai lich em 20 ms
assert(exist(tep,'file') == 2, 'Khong thay file quy dao: %s', tep);
[cha, ten, duoi] = fileparts(tep); if strncmp(ten,'11_quy_dao_robot',16), [~, cha] = fileparts(cha); ten = [cha '_xu_ly_anh']; end; qd.ten = regexprep(ten,'[^\w-]','_'); ghi = {}; Ts = p.Ts;
if strcmpi(duoi,'.csv') || strcmpi(duoi,'.txt'), [cot, B] = doc_csv(tep); else, [cot, B] = doc_excel(tep); end
for i = 1:numel(cot), cot{i} = ten_chuan(cot{i}); end; lay = @(ds) lay_cot(cot, B, ds);
t = lay({'time_s','t_s','time','t'}); Q = []; he = {{'q%d_deg','q%d_do'}, {'q%d_rad'}}; don = [pi/180, 1];
for i = 1:2
    if isempty(Q)
        C = cell(1,6); for j = 1:6, C{j} = lay(cellfun(@(s) sprintf(s,j), he{i}, 'UniformOutput', false)); end
        if ~any(cellfun(@isempty, C)), Q = cell2mat(C)*don(i); end
    end
end
X = {lay({'x_mm','x_chi_tiet_mm'}), lay({'y_mm','y_chi_tiet_mm'}), lay({'z_mm','z_chi_tiet_mm'})};
if any(cellfun(@isempty, X)), X = []; else, X = cell2mat(X)/1000; end
H = {lay({'rx_do','roll_do','rx_deg','roll_deg'}), lay({'ry_do','pitch_do','ry_deg','pitch_deg'}), lay({'rz_do','yaw_do','rz_deg','yaw_deg'})};
if any(cellfun(@isempty, H)) || isempty(X), H = repmat([pi 0 0], size(B,1), 1); co_huong = false; else, H = unwrap(cell2mat(H)*pi/180); co_huong = true; end   % huong but roll, pitch, yaw
assert(~isempty(Q) || ~isempty(X), 'File khong co goc khop (q1_deg..q6_deg) va cung khong co X_mm, Y_mm, Z_mm. Cot doc duoc: %s', strjoin(cot, ', '));
but = lay({'but_xuong','but','pen_down','pen'}); ie = find(strcmp(cot,'event'), 1);
if ~isempty(but), but = but > 0.5; elseif ~isempty(ie), but = cellfun(@(v) strncmpi(char_neu(v), 'WRITE', 5), B(:,ie)); end
ok = true(size(B,1),1); if ~isempty(t), ok = ok & isfinite(t); end; if ~isempty(Q), ok = ok & all(isfinite(Q),2); end; if ~isempty(X), ok = ok & all(isfinite([X H]),2); end
if any(~ok), ghi{end+1} = sprintf('bo %d dong thieu so', sum(~ok)); end
if ~isempty(t), t = t(ok); end; if ~isempty(Q), Q = Q(ok,:); end; if ~isempty(X), X = X(ok,:); end; H = H(ok,:); if ~isempty(but), but = but(ok); end
assert(sum(ok) >= 4, 'Quy dao chi co %d diem hop le, can it nhat 4.', sum(ok));
if ~isempty(Q) && ~isempty(X)
    e = 1000*max(sqrt(sum((vi_tri_but(p, Q) - X).^2, 2)));
    if e > 1, ghi{end+1} = sprintf('goc trong file lech XYZ toi %.1f mm (chieu dai but/robot khac) -> tinh lai goc tu XYZ', e); Q = []; end
end
if isempty(but)
    if ~isempty(X), z = X(:,3); else, z = vi_tri_but(p, Q); z = z(:,3); end
    if min(z) <= 0, but = z <= 0; ghi{end+1} = 'khong co cot but xuong -> ha but khi z <= 0 (mat giay)'; else, but = z <= min(z) + 0.002; ghi{end+1} = 'khong co cot but xuong -> lay z <= z nho nhat + 2 mm'; end
end
if isempty(t)                                             % tu lap lich: cham o goc nhon, khong vuot v va a
    assert(~isempty(X), 'File chi co goc khop ma khong co cot thoi gian (time_s).');
    [t, X, but, H] = lap_lich(X, but, tc.v_mm_s/1000, tc.a_mm_s2/1000, H);
    ghi{end+1} = sprintf('file khong co thoi gian -> tu lap lich v <= %g mm/s, a <= %g mm/s2', tc.v_mm_s, tc.a_mm_s2); Q = [];
end
assert(all(diff(t) >= 0), 'Cot thoi gian phai tang dan.');
giu = [diff(t) > 1e-9; true]; t = t(giu); but = but(giu); if ~isempty(Q), Q = Q(giu,:); end; if ~isempty(X), X = X(giu,:); end; H = H(giu,:);
t = t - t(1); dt = diff(t); em = ~isempty(Q) && max(dt) - min(dt) < 1e-4 && max(dt) < 0.0201;     % lich em 20 ms nhu A.csv
if em
    tg = (0:Ts:t(end)).'; qd.q = interp1(t, Q, tg, 'spline'); qd.but = interp1(t, double(but), tg, 'nearest') > 0.5;
else                                                      % dung yen 0.6 s dau/cuoi, PCHIP, lam muot
    g = 0.6; tt = [0; t+g; t(end)+2*g]; kep = @(A) A([1 1:end end],:); tg = (0:Ts:tt(end)).';
    if ~isempty(Q), Y = interp1(tt, kep(unwrap(Q)), tg, 'pchip'); else, Y = interp1(tt, kep([X H]), tg, 'pchip'); end
    Y0 = Y; Y = lam_muot(Y, tc.muot_ms/1000/Ts); qd.but = interp1(tt, double(kep(but)), tg, 'nearest') > 0.5;
    if isempty(Q), qd.q = dong_hoc_nguoc(p, Y(:,1:3), Y(:,4:6)); a = Y(:,1:3); b = Y0(:,1:3); else, qd.q = Y; a = vi_tri_but(p, Y); b = vi_tri_but(p, Y0); end
    if isempty(Q) && co_huong, ghi{end+1} = 'goc khop tinh tu XYZ + huong but (rx, ry, rz) trong file'; elseif isempty(Q), ghi{end+1} = 'goc khop tinh tu XYZ, but thang dung'; end
    ghi{end+1} = sprintf('lam muot Gauss %g ms, net viet lech nhieu nhat %.3f mm so voi file', tc.muot_ms, 1000*max(sqrt(sum((a(qd.but,:)-b(qd.but,:)).^2, 2))));
end
qd.t = tg; qd.ghi_chu = ghi;
% Kiem gioi han truoc khi mo phong
d = qd.q*180/pi; lo = [-170 0 -60 -180 -120 -360]; hi = [170 150 90 180 120 360];                % nguon: physics_M2026.mat (q_min_deg, q_max_deg)
for j = 1:6, assert(all(d(:,j) >= lo(j) & d(:,j) <= hi(j)), 'Khop K%d ra ngoai gioi han [%g, %g] do (quy dao: %.1f den %.1f).', j, lo(j), hi(j), min(d(:,j)), max(d(:,j))); end
qd.xung_max = max(abs(diff(qd.q)))/Ts./p.dq;             % xung/s
end

function [cot, B] = doc_csv(tep)
s = fileread(tep); if numel(s) > 3 && double(s(1)) == 65279, s = s(2:end); elseif numel(s) > 3 && isequal(double(s(1:3)), [239 187 191]), s = s(4:end); end   % bo dau BOM
 L = regexp(s, '\r?\n', 'split'); L = L(~cellfun(@isempty, strtrim(L)));
ng = ','; if any(L{1} == ';'), ng = ';'; elseif any(L{1} == sprintf('\t')), ng = sprintf('\t'); end
cot = lower(strtrim(strrep(strsplit(L{1}, ng, 'CollapseDelimiters', false), '"', ''))); n = numel(cot); B = cell(numel(L)-1, n);
for i = 2:numel(L)
    if ng == ';', L{i} = strrep(L{i}, ',', '.'); end      % Excel tieng Viet: dau phay thap phan
    c = strtrim(strsplit(L{i}, ng, 'CollapseDelimiters', false)); c(end+1:n) = {''}; B(i-1,:) = c(1:n);
end
end

function [cot, B] = doc_excel(tep)
oc = exist('OCTAVE_VERSION','builtin') > 0; if oc, pkg('load','io'); end
[~, sh] = xlsfinfo(tep); if oc, sh = sh(:,1); end; sh = sh(:).'; i = find(strcmp(sh,'XYZ_2MM_THOI_GIAN_THUC'), 1); if ~isempty(i), sh = sh([i, 1:i-1, i+1:end]); end
for k = 1:numel(sh)                                       % sheet dau tien co goc khop hoac XYZ
    [~, ~, R] = xlsread(tep, sh{k}); if size(R,1) < 5, continue; end
    c = cellfun(@(v) ten_chuan(char_neu(v)), R(1,:), 'UniformOutput', false);
    if any(ismember({'q1_deg','q1_do','q1_rad','x_mm','x_chi_tiet_mm'}, c)), cot = c; B = R(2:end,:); return; end
end
error('Khong sheet nao co cot q1_deg..q6_deg hoac X_mm, Y_mm, Z_mm.');
end

function s = ten_chuan(s)
% 'X (mm)' -> x_mm, 'rx (do)' -> rx_do (bo dau tieng Viet), 'J1 (do)' -> q1_do
s = regexprep(lower(strtrim(s)), '[^\x00-\x7F]+', 'o'); s = regexprep(regexprep(s, '[\s()]+', '_'), '_+$', ''); s = regexprep(regexprep(s, '_o$', '_do'), '^j([1-6])_', 'q$1_');
end

function s = char_neu(v)
if ischar(v), s = v; else, s = ''; end
end

function v = lay_cot(cot, B, ds)
v = [];
for i = 1:numel(ds)
    k = find(strcmp(cot, ds{i}), 1);
    if ~isempty(k), v = nan(size(B,1),1); for r = 1:numel(v), x = B{r,k}; if ischar(x), x = str2double(x); end; if isnumeric(x) && isscalar(x), v(r) = double(x); end; end; return; end
end
end

function P = vi_tri_but(p, Q)
P = zeros(size(Q,1),3); for k = 1:size(Q,1), T = b2_dong_hoc(p, Q(k,:)); P(k,:) = T(1:3,4,7).'; end
end

function Y = lam_muot(X, sg)
if sg <= 0, Y = X; return; end
m = ceil(4*sg); w = exp(-(-m:m).'.^2/(2*sg^2)); w = w/sum(w); Y = X;
for j = 1:size(X,2), c = conv([X(1,j)*ones(m,1); X(:,j); X(end,j)*ones(m,1)], w, 'valid'); Y(:,j) = c; end
end

function [t, Xs, bs, Hs] = lap_lich(X, but, v, a, H)
% Toc do doc duong: gioi han theo do cong (a huong tam) va gia toc tiep tuyen a; dung han o dau, cuoi va cho nhac/ha but
giu = [true; sqrt(sum(diff(X).^2,2)) > 1e-7]; X = X(giu,:); but = but(giu); H = H(giu,:); s = [0; cumsum(sqrt(sum(diff(X).^2,2)))];
n = max(20, ceil(s(end)/2e-4)); sg = linspace(0, s(end), n).'; ds = sg(2); Xs = interp1(s, X, sg, 'linear'); bs = interp1(s, double(but), sg, 'nearest') > 0.5; Hs = interp1(s, H, sg, 'linear');
h = max(1, round(5e-4/ds)); i1 = max((1:n).'-h, 1); i2 = min((1:n).'+h, n); u1 = Xs - Xs(i1,:); u2 = Xs(i2,:) - Xs;
l1 = max(sqrt(sum(u1.^2,2)), 1e-9); l2 = max(sqrt(sum(u2.^2,2)), 1e-9); goc = acos(min(max(sum(u1.*u2,2)./(l1.*l2), -1), 1));
vm = min(v, sqrt(a*(h*ds)./max(goc, 1e-6))); vm([1 end]) = 0; vm(find(diff(bs) ~= 0)) = 0;
for k = 2:n, vm(k) = min(vm(k), sqrt(vm(k-1)^2 + 2*a*ds)); end
for k = n-1:-1:1, vm(k) = min(vm(k), sqrt(vm(k+1)^2 + 2*a*ds)); end
t = [0; cumsum(2*ds./max(vm(1:end-1) + vm(2:end), 1e-4))];
end
