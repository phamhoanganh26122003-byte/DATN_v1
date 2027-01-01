function nap_excel_lqg(viec, m)
% NAP_EXCEL_LQG  Nối file Excel của phần xử lý ảnh vào mô hình LQG_6_khop.slx. Mô hình tự gọi, không cần chạy tay.
%   nap_excel_lqg('mo', m)    lúc mở mô hình: trỏ khối đọc Excel vào file trong kho này, nạp số liệu
%   nap_excel_lqg('nap', m)   lúc bấm Run: đọc file đang chọn, tính độ lệch động cơ khi CHƯA bù cho đúng quỹ đạo đó
%   nap_excel_lqg('ve', m)    lúc chạy xong: vẽ đồ thị trước và sau LQG
% Đổi chữ: bấm đúp khối "Excel từ xử lý ảnh", bấm đúp khối đọc file, chọn 1_xu_ly_anh\ket_qua\<chữ>\11_quy_dao_robot.xlsx khác rồi Run.
% Độ lệch chưa bù là MÔ PHỎNG: mo_phong_lqg_moi.m, thông số chỉnh theo 12 log robot, không có nhiễu động cơ đo thật.
tm = fileparts(mfilename('fullpath')); goc = fileparts(tm); addpath(goc, tm); b = [m '/Excel từ xử lý ảnh/Đọc file Excel'];
switch viec
    case 'mo',  tep = tim_tep(get_param(b,'FileName'), tm); if ~strcmp(tep, get_param(b,'FileName')), set_param(b,'FileName',tep); end; nap(tep, tm, goc);
    case 'nap', nap(get_param(b,'FileName'), tm, goc);
    case 've',  ve(get_param(b,'FileName'));
end
end

function tep = tim_tep(cu, tm)
kho = tm; for i = 1:4, kho = fileparts(kho); end; k = strfind(cu,'1_xu_ly_anh'); tep = cu;                          % ...\DATN_v1
if ~isempty(k), moi = fullfile(kho, cu(k(end):end)); if exist(moi,'file'), tep = moi; return; end; end
if ~exist(cu,'file'), tep = fullfile(kho,'1_xu_ly_anh','ket_qua','A','11_quy_dao_robot.xlsx'); end
end

function nap(tep, tm, goc)
assert(exist(tep,'file') > 0, 'Không thấy file Excel: %s', tep); d = dir(tep); dau = sprintf('%s|%.6f|%d', tep, d.datenum, d.bytes);
if evalin('base','exist(''dau_excel'',''var'')') && strcmp(evalin('base','dau_excel'), dau) && evalin('base','exist(''lech_excel'',''var'') && exist(''HS'',''var'')'), return; end
S = load(fullfile(tm,'du_lieu_lqg_6_khop.mat')); D = tinh_lech_chua_bu(readmatrix(tep), goc);
g = struct('HS',S.HS,'An',S.An,'F',S.F,'Ts',1e-3,'do_moi_xung',S.do_moi_xung(:).','t_excel',D.t,'lech_excel',D.lech,'lenh_dau',D.lenh(1,:),'T_excel',D.t(end),'dau_excel',dau);
for f = fieldnames(g).', assignin('base', f{1}, g.(f{1})); end
fprintf('Excel: %s\n  %.2f s, %d dòng, tốc độ động cơ lớn nhất %.2f vòng/s, độ lệch chưa bù lớn nhất khớp 1..6 (xung):%s\n', tep, D.T, D.dong, D.v, sprintf(' %d', max(abs(D.lech))));
end

function ve(tep)
k = evalin('base','do_moi_xung'); L = @(x) lay(evalin('base',x)); y0 = L('ra_truoc').*k; y1 = L('ra_sau').*k; but = L('ra_but'); n = size(y1,1); t = (0:n-1).'*1e-3; r0 = sqrt(mean(y0.^2)); r1 = sqrt(mean(y1.^2)); [~, chu] = fileparts(fileparts(tep));
f = findobj('Type','figure','Tag','lqg_tu_excel'); if isempty(f), f = figure('Tag','lqg_tu_excel'); end; clf(f); set(f,'Color','w','Name',['Sau bộ LQG, quỹ đạo Excel chữ ' chu],'NumberTitle','off','Position',[40 40 1250 820]); P = @(x) strrep(sprintf('%.4f',x),'.',',');
for j = 1:6
    axes('Parent',f,'Position',[.05+.31*mod(j-1,2), .71-.315*floor((j-1)/2), .265, .235]); %#ok<LAXES>
    plot(t,y0(:,j),'Color',[.62 .62 .62]); hold on; plot(t,y1(:,j),'b'); grid on; xlim([0 t(end)]); title(sprintf('Khớp %d: RMS %s° → %s°', j, P(r0(j)), P(r1(j))),'FontWeight','normal'); if mod(j,2), ylabel('Độ lệch (độ)'); end; if j > 4, xlabel('Thời gian (s)'); end
    if j == 1, legend({'trước LQG','sau LQG'},'Location','best'); end
end
b = but(:,1) > .5; X = but(:,2:4); X(~b,:) = NaN; E0 = but(:,5:7); E1 = but(:,8:10); pd = 50; axes('Parent',f,'Position',[.69 .30 .29 .62]);
plot(-X(:,2), X(:,1),'k','LineWidth',1.4); hold on; plot(-(X(:,2)+pd*E0(:,2)), X(:,1)+pd*E0(:,1),'Color',[.62 .62 .62]); plot(-(X(:,2)+pd*E1(:,2)), X(:,1)+pd*E1(:,1),'b'); axis equal; grid on; xlabel('-Y (mm)'); ylabel('X (mm)');
e0 = sqrt(mean(sum(E0(b,:).^2,2))); e1 = sqrt(mean(sum(E1(b,:).^2,2))); title({sprintf('Nét bút chữ %s, độ lệch vẽ phóng %d lần', chu, pd), sprintf('sai lệch đầu bút RMS %s → %s mm', P(e0), P(e1))},'FontWeight','normal'); legend({'quỹ đạo từ Excel','trước LQG','sau LQG'},'Location','southoutside');
annotation(f,'textbox',[.66 .02 .33 .12],'EdgeColor','none','String','Mô phỏng. Độ lệch chưa bù tính từ thông số chỉnh theo 12 log robot; sai lệch đầu bút chỉ gồm phần encoder thấy.');
fprintf('Sau LQG (mô phỏng), chữ %s: RMS khớp 1..6 (độ) trước%s | sau%s | đầu bút khi viết %.4f -> %.4f mm\n', chu, sprintf(' %.5f',r0), sprintf(' %.5f',r1), e0, e1);
end

function v = lay(s), v = squeeze(s.Data); if size(v,1) ~= numel(s.Time), v = v.'; end; v = double(v); end

function D = tinh_lech_chua_bu(B, goc)
% Từ bảng 11_quy_dao_robot (nút 20 ms: t, X, Y, Z, Roll, Pitch, Yaw, J1..J6, but, v) ra lệnh xung 1 ms và độ lệch encoder khi CHƯA bù.
% Lệnh phát đúng như khối "Nội suy 20 ms thành 1 ms" của mô hình: đoạn bậc ba giữa hai nút, chậm 40 ms vì phải biết nút kế tiếp.
addpath(goc); p = b1_tham_so_robot(); B = B(all(isfinite(B(:,1:13)),2),:); t = B(:,1) - B(1,1); assert(size(B,2) >= 14 && max(abs(diff(t) - .02)) < 1e-6, 'File phải có cột t cách đều 20 ms, J1..J6 ở cột 8..13 và cột but.');
x = B(:,8:13)*pi/180; Q = zeros(size(B,1),3); for k = 1:size(B,1), T = b2_dong_hoc(p, x(k,:)); Q(k,:) = 1000*T(1:3,4,7).'; end; e = max(sqrt(sum((Q - B(:,2:4)).^2,2))); assert(e < 1, 'Góc khớp và XYZ trong file lệch nhau %.1f mm.', e);
i2 = [1:size(x,1) size(x,1) size(x,1)]; x = x(i2,:); t = (0:size(x,1)-1).'*.02; n = floor(B(i2,8:13).*(4000*p.i/360) + .5 + 1e-6); v = (n([2:end end],:) - n([1 1:end-1],:))/.04; gt = max(abs(v(:)))/4000; a = max(abs(diff(n,2)))/4e-4/4000;
assert(gt <= 7.8 && all(a <= [6 25 30 30 29 4]), 'Quỹ đạo vượt giới hạn động cơ (%.1f vòng/s; gia tốc%s vòng/s2).', gt, sprintf(' %.1f',a));
L = struct('t',t,'q',x,'qm',x,'n',n,'vr',v*.16,'but',B(i2,14)); r = mo_phong_lqg_moi(p, load(fullfile(goc,'lqg_moi_so_lieu.mat')), L, false); m = size(r.enc,1); h = 40;
k = (0:m-1).'*1e-3; i = min(floor((k+1e-9)/.02), numel(t)-2) + 1; s = min((k - t(i))/.02, 1); P = n(i,:).*(2*s.^3-3*s.^2+1) + .02*v(i,:).*(s.^3-2*s.^2+s) + n(i+1,:).*(-2*s.^3+3*s.^2) + .02*v(i+1,:).*(s.^3-s.^2);
D = struct('t',(0:m+h-1).'*1e-3,'lenh',floor([repmat(n(1,:),h,1); P] + .5),'lech',[zeros(h,6); r.enc],'T',B(end,1)-B(1,1),'dong',size(B,1),'v',gt,'sai_dh_mm',e);
end
