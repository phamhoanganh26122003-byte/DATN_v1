function [n, vr, cach] = tron_nut(p, t, q, qm, but, kieu)
% LQG MOI, PHAN 1b - doi duong lenh q (m x 6, rad, nut 20 ms) thanh bang nut gui STM32: n (xung nguyen, tinh tu goc 0), vr (van toc nut, boi 6,25 xung/s).
% kieu 'thuong': tron toi xung gan nhat. kieu 'it_rung': chon xung sao cho dau but it rung.
%   'it_rung' goi DUNG ma cua tool (tich_hop/b_lap_lich/lq_nhin_truoc.py: lam_tron_nut) bang Python trong DATN_v1/2_tool_dieu_khien/.venv.
%   Khong thay Python thi tron co hoi tiep sai so (day sai so ra khoi 10-20 Hz): cung giam rung nhung it hon ma cua tool.
m = numel(t); x = q./repmat(p.dq,m,1); pp = spline(t(:).', [zeros(1,6); x; zeros(1,6)].'); [br,co,~,~,d] = unmkpp(pp); v = ppval(mkpp(br,[3*co(:,1) 2*co(:,2) co(:,3)],d), t(:).').'; n = floor(x + .5); vr = round(v*.16); cach = 'tron thuong';
if strcmp(kieu,'thuong'), return; end
[ok, n1, v1, ly] = goi_tool(t, q, qm); if ok, n = n1; vr = v1; cach = 'chon xung it rung (ma cua tool)'; return; end
% Hoi tiep sai so: chi luc but tren giay, khong tao them cho doi chieu
c1 = -2*.8*cos(2*pi*14.5*.02); c2 = .64; ch = sign(diff(x)).*(abs(diff(x)) > 1e-6); w = conv([repmat(double(but(1)),3,1); double(but(:)); repmat(double(but(end)),3,1)], ones(7,1)/7, 'valid'); viet = w > .3;
for j = 1:5
    e1 = 0; e2 = 0;
    for k = 2:m-1
        if viet(k), z = x(k,j) - c1*e1 - c2*e2; else, z = x(k,j); end
        u = floor(min(max(z, x(k,j)-.99), x(k,j)+.99) + .5); if ch(k-1,j) > 0, u = max(u,n(k-1,j)); elseif ch(k-1,j) < 0, u = min(u,n(k-1,j)); else, u = n(k-1,j); end
        n(k,j) = u; if viet(k), e2 = e1; e1 = z - u; else, e1 = 0; e2 = 0; end
    end
end
cach = ['tron co hoi tiep sai so (khong goi duoc ma cua tool: ' ly ')'];
end

function [ok, n, vr, ly] = goi_tool(t, q, qm)
ok = false; n = []; vr = []; tm = fileparts(mfilename('fullpath')); tool = getenv('TOOL_DATN'); if isempty(tool), d = tm; for i = 1:4, d = fileparts(d); tool = fullfile(d, '2_tool_dieu_khien'); if exist(tool,'dir'), break; end; end; end      % tim nguoc len: ...\DATN_v1\2_tool_dieu_khien
if ~exist(fullfile(tool,'tich_hop','b_lap_lich','lq_nhin_truoc.py'),'file'), ly = 'khong thay thu muc 2_tool_dieu_khien'; return; end
py = getenv('PYTHON_DATN'); if isempty(py), py = fullfile(tool,'.venv','Scripts','python.exe'); if ~exist(py,'file'), py = fullfile(tool,'.venv','bin','python'); end; end
if ~exist(py,'file'), ly = 'khong thay .venv cua tool'; return; end
a = [tempname '.csv']; b = [tempname '.csv']; don = onCleanup(@() xoa(a,b)); dlmwrite(a, [t(:) q*180/pi qm*180/pi], 'precision', '%.15g');
[ma, chu] = system(sprintf('"%s" "%s" "%s" "%s" "%s"', py, fullfile(tm,'cau_noi_tool.py'), tool, a, b)); if ispc && ma, [ma, chu] = system(sprintf('""%s" "%s" "%s" "%s" "%s""', py, fullfile(tm,'cau_noi_tool.py'), tool, a, b)); end
if ma || ~exist(b,'file'), L = regexp(strtrim(chu),'\r?\n','split'); ly = L{end}; return; end
X = dlmread(b, ','); n = X(:,1:6); vr = X(:,7:12); ok = true; ly = '';
end

function xoa(a, b)
if exist(a,'file'), delete(a); end; if exist(b,'file'), delete(b); end
end
