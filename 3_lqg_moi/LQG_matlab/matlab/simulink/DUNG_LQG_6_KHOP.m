function DUNG_LQG_6_KHOP(phan)
% DUNG_LQG_6_KHOP  Dựng, chạy và chụp mô hình Simulink của bộ LQG đủ 6 khớp.
% Hệ số K, L: lấy thẳng từ 4_stm32/firmware_stm32_khu_gon/Core/Inc/lqg_phan_lech_he_so.h của kho này, đúng bộ số phần mềm và firmware đang dùng.
% Cách dùng: mở file này bằng MATLAB rồi bấm Run (F5), chờ cửa sổ lệnh báo XONG. Ảnh và nhật ký ra ở ..\ket_qua\simulink_6_khop.
% Chỉ xem mô hình: mở thẳng LQG_6_khop.slx hoặc robot_6dof_lqg.slx rồi bấm Run, số liệu tự nạp. Đổi hệ số trong firmware thì phải chạy lại file này với du_lieu_lqg_6_khop.mat mới.
%   DUNG_LQG_6_KHOP(1)   LQG_6_khop       đầu vào là Excel của phần xử lý ảnh (1_xu_ly_anh\ket_qua\A\11_quy_dao_robot.xlsx), sáu vòng LQG, Scope ở từng giai đoạn, đồ thị trước và sau LQG (chỉ cần Simulink)
%   DUNG_LQG_6_KHOP(2)   robot_6dof_lqg   cả hệ, cùng file Excel: cơ cấu Simscape Multibody từ CAD + động cơ + encoder + LQG 6 khớp (cần Simscape Multibody; CAD nằm ở co_cau_robot)
%   DUNG_LQG_6_KHOP(3)   kiểm LQG với độ lệch encoder ĐO trên robot: viết chữ b, chạy thường (không bù), 1 kHz. Mô hình kiểm là bản tạm, không lưu lại.
% Phần sau bù đều là MÔ PHỎNG. So với mã C, sáu vòng LQG chỉ bỏ hai lớp tự ngắt (xung bù dao động trên 60 Hz; khớp 1 lắc quanh 4,4 Hz). Không nối robot, không mở cổng COM.
if nargin < 1, phan = [1 2 3]; end
tm = fileparts(mfilename('fullpath')); ra = fullfile(fileparts(tm),'ket_qua','simulink_6_khop'); if ~exist(ra,'dir'), mkdir(ra); end
nk = fullfile(ra, 'nhat_ky_6_khop.txt'); if exist(nk,'file'), delete(nk); end
diary(nk); dong = onCleanup(@() diary('off')); fprintf('MATLAB %s\n', version);
tam = tempname; mkdir(tam); Simulink.fileGenControl('set','CacheFolder',tam,'CodeGenFolder',tam); don = onCleanup(@() don_tam(tam));
S = load(fullfile(tm,'du_lieu_lqg_6_khop.mat')); ten = {'t','lech_do','lenh','HS','An','F'}; for i = 1:numel(ten), assignin('base', ten{i}, S.(ten{i})); end; assignin('base','Ts',1e-3); load_system('simulink');
for k = phan
    try
        if k == 1, tu_excel(tm, ra, S); elseif k == 2, ca_he(tm, ra, tam, S); else, sau_vong(tam, ra, S); end
        fprintf('Phần %d: ĐẠT\n', k);
    catch e
        fprintf('Phần %d: LỖI\n%s\n', k, getReport(e,'extended','hyperlinks','off'));
    end
end
fprintf('XONG. Ảnh ở %s\n', ra);
end

% ------------------------------------------------------------------ 3. kiểm sáu vòng LQG với độ lệch đo
function sau_vong(tm, ra, S)
m = 'LQG_kiem_chu_b'; if bdIsLoaded(m), close_system(m,0); end; new_system(m); open_system(m);
set_param(m,'DefaultBlockFontSize',12); kh(m,'simulink/Signal Routing/Mux','Gộp',[745 10 750 970],'Inputs','6','DisplayOption','bar','ShowName','off'); kh(m,'simulink/Sinks/Scope','Xung bù 6 khớp',[800 460 860 520]);
for j = 1:6
    y = 40 + (j-1)*160; a = sprintf('%d',j); dc = ['Động cơ, encoder khớp ' a]; lq = ['LQG khớp ' a];
    kh(m,'simulink/Sources/From Workspace',['Lệch đo khớp ' a],[30 y-2 150 y+22],'VariableName',sprintf('[t lech_do(:,%d)]',j),'SampleTime','Ts','OutputAfterFinalValue','Holding final value');
    kh(m,'simulink/Sources/From Workspace',['Lệnh khớp ' a],[30 y+38 150 y+62],'VariableName',sprintf('[t lenh(:,%d)]',j),'SampleTime','Ts','OutputAfterFinalValue','Holding final value');
    dong_co(m, dc, j, [230 y-10 370 y+110]); bo_lqg(m, lq, j, [490 y-10 630 y+110], S, true, 0); set_param([m '/' dc],'NamePlacement','alternate'); set_param([m '/' lq],'NamePlacement','alternate');
    noi(m, {['Lệch đo khớp ' a '/1'],[dc '/1']; ['Lệnh khớp ' a '/1'],[dc '/2']; [dc '/1'],[lq '/1']; [dc '/2'],[lq '/2']; [lq '/1'],['Gộp/' a]; [lq '/1'],[dc '/3']});
end
noi(m, {'Gộp/1','Xung bù 6 khớp/1'});
set_param(m,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep','Ts','StopTime',num2str(S.t(end),12),'ReturnWorkspaceOutputs','on');
save_system(m, fullfile(tm,[m '.slx']));
r = sim(m); n = numel(S.t); e = zeros(n,6); u = e; xt = e;
for j = 1:6, e(:,j) = lay(r,sprintf('e_%d',j),n); u(:,j) = lay(r,sprintf('u_%d',j),n); xt(:,j) = lay(r,sprintf('xt_%d',j),n); end
fprintf('Lệch lớn nhất so với chương trình kiểm bằng Python (xung), khớp 1..6: encoder%s | xung bù%s\n', sprintf(' %g',max(abs(e-S.e_py))), sprintf(' %g',max(abs(u-S.u_py))));
k = S.do_moi_xung; y0 = (S.lech_do + S.lenh - xt).*k; y1 = (e + S.lenh - xt).*k; r0 = sqrt(mean(y0.^2)); r1 = sqrt(mean(y1.^2));
for j = 1:6, fprintf('  Khớp %d: độ lệch RMS chưa bù %.5f độ (đo), sau LQG %.5f độ (mô phỏng), xung bù lớn nhất %d xung\n', j, r0(j), r1(j), max(abs(u(:,j)))); end
f = figure('Color','w','Name','LQG 6 khớp','Position',[60 60 1100 900]);
for j = 1:6
    subplot(3,2,j); plot(S.t, y0(:,j), 'Color',[.6 .6 .6]); hold on; plot(S.t, y1(:,j), 'b'); grid on; xlim([0 S.t(end)]);
    title(sprintf('Khớp %d: RMS %s° → %s°', j, phay(r0(j)), phay(r1(j))), 'FontWeight','normal'); ylabel('Độ lệch (độ)'); if j > 4, xlabel('Thời gian (s)'); end
    if j == 1, legend({'chưa bù, đo','sau LQG, mô phỏng'},'Location','northwest'); end
end
exportgraphics(f, fullfile(ra,'8_ket_qua_6_khop.png'), 'Resolution', 220); fprintf('  đã lưu %s\n', fullfile(ra,'8_ket_qua_6_khop.png')); close_system(m,0);
end

% ------------------------------------------------------------------ 1. Excel xử lý ảnh -> LQG -> đồ thị
function tu_excel(tm, ra, S)
m = 'LQG_6_khop'; if bdIsLoaded(m), close_system(m,0); end; new_system(m); open_system(m); set_param(m,'DefaultBlockFontSize',12); tep = fullfile(tm,[m '.slx']);
% Đầu vào: file Excel
s = [m '/Excel từ xử lý ảnh']; add_block('built-in/Subsystem', s, 'Position', [30 395 180 585], 'ContentPreviewEnabled','off'); xl = [s '/Đọc file Excel'];
add_block('simulink/Sources/From Spreadsheet', xl, 'Position', [30 30 650 590], 'FileName', file_excel(tm), 'SheetName', 'quy_dao', 'SampleTime', 'Ts', 'ExtrapolationBeforeFirstDataPoint', 'Hold first value', 'ExtrapolationAfterLastDataPoint', 'Hold last value', 'OutputAfterLastPoint', 'Hold final value'); ph = get_param(xl,'PortHandles'); assert(numel(ph.Outport) == 14, 'File Excel phải có 15 cột như 11_quy_dao_robot.xlsx (đọc được %d cột số liệu).', numel(ph.Outport));
kh(s,'simulink/Signal Routing/Mux','Gộp 6 khớp',[800 262 805 502],'Inputs','6','DisplayOption','bar','ShowName','off'); kh(s,'simulink/Sinks/Out1','Góc 6 khớp (độ)',[870 375 900 389]); kh(s,'simulink/Sinks/Out1','Bút chạm giấy',[870 525 900 539]);
for j = 1:14
    if j >= 7 && j <= 12, add_line(s, sprintf('Đọc file Excel/%d',j), sprintf('Gộp 6 khớp/%d',j-6), 'autorouting','on'); elseif j == 13, noi(s, {'Đọc file Excel/13','Bút chạm giấy/1'}); else, t = sprintf('Bỏ %d',j); y = 30 + 40*(j-.5); kh(s,'simulink/Sinks/Terminator',t,[720 round(y)-8 736 round(y)+8],'ShowName','off'); noi(s, {sprintf('Đọc file Excel/%d',j),[t '/1']}); end
end
noi(s, {'Gộp 6 khớp/1','Góc 6 khớp (độ)/1'});
% Lệnh 1 ms
ham(m,'Nội suy 20 ms thành 1 ms',[270 415 420 475], ma_noi_suy()); kh(m,'simulink/Signal Routing/Demux','Tách',[500 10 505 970],'Outputs','6','ShowName','off'); phat(m,'L',[460 330 490 350]); phat(m,'B',[270 530 300 550]);
noi(m, {'Excel từ xử lý ảnh/1','Nội suy 20 ms thành 1 ms/1'; 'Nội suy 20 ms thành 1 ms/1','Tách/1'; 'Nội suy 20 ms thành 1 ms/1','Phát L/1'; 'Excel từ xử lý ảnh/2','Phát B/1'});
pham_vi(m,'1. Góc khớp trong Excel',[270 250 330 300],1,'Góc khớp đọc từ Excel xử lý ảnh','Góc (độ)'); noi(m, {'Excel từ xử lý ảnh/1','1. Góc khớp trong Excel/1'});
% Sáu vòng LQG
kh(m,'simulink/Signal Routing/Mux','Gộp',[1190 10 1195 970],'Inputs','6','DisplayOption','bar','ShowName','off');
for j = 1:6
    y = 40 + (j-1)*160; a = sprintf('%d',j); dc = ['Động cơ, encoder khớp ' a]; lq = ['LQG khớp ' a];
    kh(m,'simulink/Sources/From Workspace',['Lệch chưa bù khớp ' a],[550 y-2 690 y+22],'VariableName',sprintf('[t_excel lech_excel(:,%d)]',j),'SampleTime','Ts','OutputAfterFinalValue','Holding final value','NamePlacement','alternate');
    dong_co(m, dc, j, [750 y-10 890 y+110]); bo_lqg(m, lq, j, [1000 y-10 1140 y+110], S, 2, 0); set_param([m '/' dc],'NamePlacement','alternate'); set_param([m '/' lq],'NamePlacement','alternate');
    noi(m, {['Lệch chưa bù khớp ' a '/1'],[dc '/1']; ['Tách/' a],[dc '/2']; [dc '/1'],[lq '/1']; [dc '/2'],[lq '/2']; [lq '/1'],['Gộp/' a]; [lq '/1'],[dc '/3']});
end
% Tín hiệu từng giai đoạn
g = [m '/Gom tín hiệu']; add_block('built-in/Subsystem', g, 'Position', [1270 60 1410 680], 'ContentPreviewEnabled','off'); gom(g); noi(m, {'Gộp/1','Gom tín hiệu/1'});
q = {'2. Độ lệch trước LQG','Độ lệch encoder khi chưa bù','Độ lệch (xung)'; '3. Độ lệch Kalman ước lượng','Độ lệch do bộ lọc Kalman ước lượng','Độ lệch (xung)'; '4. Xung bù','Xung bù của bộ điều khiển LQR','Xung bù (xung)'; '5. Độ lệch sau LQG','Độ lệch encoder sau khi có LQG','Độ lệch (xung)'; '6. Sai lệch đầu bút','Sai lệch đầu bút, phần encoder thấy','Sai lệch (mm)'};
for i = 1:5, pham_vi(m, q{i,1}, [1530 102+124*(i-1) 1590 152+124*(i-1)], 1, q{i,2}, q{i,3}); noi(m, {sprintf('Gom tín hiệu/%d',i),[q{i,1} '/1']}); if i < 5, ten_day(m, q{i,1}, {'khớp'}); end, end
g = [m '/Ghép trước và sau']; add_block('built-in/Subsystem', g, 'Position', [1270 760 1410 960], 'ContentPreviewEnabled','off');
for j = 1:6
    a = sprintf('%d',j); y = 30 + 70*(j-1); nhan_the(g, ['T' a], [30 y 70 y+20]); nhan_the(g, ['S' a], [30 y+30 70 y+50]); kh(g,'simulink/Signal Routing/Mux',['Gộp ' a],[150 y 155 y+50],'Inputs','2','DisplayOption','bar','ShowName','off'); kh(g,'simulink/Math Operations/Gain',['Ra độ ' a],[190 y+8 250 y+42],'Gain',['do_moi_xung(' a ')'],'ShowName','off'); kh(g,'simulink/Sinks/Out1',['Khớp ' a],[300 y+18 330 y+32]);
    noi(g, {['Nhận T' a '/1'],['Gộp ' a '/1']; ['Nhận S' a '/1'],['Gộp ' a '/2']; ['Gộp ' a '/1'],['Ra độ ' a '/1']; ['Ra độ ' a '/1'],['Khớp ' a '/1']}); ten_day(g, ['Gộp ' a], {'trước LQG','sau LQG'});
end
pham_vi(m,'7. So sánh trước và sau LQG',[1530 760 1600 960],6,'','Độ lệch (độ)'); for j = 1:6, noi(m, {sprintf('Ghép trước và sau/%d',j), sprintf('7. So sánh trước và sau LQG/%d',j)}); end; ten_day(m, '7. So sánh trước và sau LQG', repmat({'1 trước, 2 sau'},1,6));
set_param(m,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep','Ts','StopTime','T_excel','ReturnWorkspaceOutputs','off');
gt = @(v) sprintf('addpath(fileparts(get_param(''%s'',''FileName''))); nap_excel_lqg(''%s'',''%s'');', m, v, m); save_system(m, tep); evalin('base','clear dau_excel'); nap_excel_lqg('mo', m);
set_param(m,'PostLoadFcn',gt('mo'),'InitFcn',gt('nap'),'StopFcn',gt('ve')); save_system(m, tep);
chup(m, fullfile(ra,'6_LQG_6_khop.png')); chup(s, fullfile(ra,'5_khoi_doc_excel.png')); for j = [1 2 3], chup([m sprintf('/LQG khớp %d',j)], fullfile(ra,sprintf('7_ben_trong_LQG_khop_%d.png',j))); end; open_system(m); set_param(m,'ZoomFactor','FitSystem');
save_system(m, tep); evalin('base', sprintf('sim(''%s'');', m));
f = findobj('Type','figure','Tag','lqg_tu_excel'); exportgraphics(f, fullfile(ra,'12_ket_qua_tu_excel.png'),'Resolution',200); fprintf('  đã lưu %s\n', fullfile(ra,'12_ket_qua_tu_excel.png'));
b = find_system(m,'SearchDepth',1,'BlockType','Scope'); tn = {'goc_trong_excel','truoc_lqg','kalman_uoc_luong','xung_bu','sau_lqg','sai_lech_dau_but','so_sanh_truoc_sau'}; for i = 1:numel(b), n = get_param(b{i},'Name'); chup_scope(b{i}, fullfile(ra, sprintf('scope_%s_%s.png', n(1), tn{str2double(n(1))}))); end
ra_u = evalin('base','ra_xung_bu'); ra_y = evalin('base','ra_sau'); u = squeeze(ra_u.Data); y1 = squeeze(ra_y.Data); save(fullfile(ra,'tu_excel.mat'),'u','y1'); %#ok<NASGU>
end

function tep = file_excel(tm)
kho = tm; for i = 1:4, kho = fileparts(kho); end; tep = fullfile(kho,'1_xu_ly_anh','ket_qua','A','11_quy_dao_robot.xlsx'); assert(exist(tep,'file') > 0, 'Không thấy file Excel của phần xử lý ảnh: %s', tep);
end

function gom(g)
% Từ các thẻ trong mô hình ra độ lệch trước LQG, Kalman, xung bù, độ lệch sau LQG, sai lệch đầu bút
S1 = 'simulink/Math Operations/Sum'; G1 = 'simulink/Math Operations/Gain'; kh(g,'simulink/Sources/In1','Xung bù',[30 563 60 577]); tron = {'ShowName','off','IconShape','round','Inputs'};
kh(g,'simulink/Sources/From Workspace','Lệch chưa bù',[30 28 170 52],'VariableName','[t_excel lech_excel]','SampleTime','Ts','OutputAfterFinalValue','Holding final value'); nhan_the(g,'L',[120 90 160 110]);
bo = {'xt',150; 'd',290; 'y',430}; for i = 1:3, kh(g,'simulink/Signal Routing/Mux',['Gộp ' bo{i,1}],[130 bo{i,2} 135 bo{i,2}+120],'Inputs','6','DisplayOption','bar','ShowName','off'); for j = 1:6, t = sprintf('%s%d',bo{i,1},j); nhan_the(g, t, [30 bo{i,2}+20*(j-1)+2 75 bo{i,2}+20*(j-1)+18]); noi(g, {['Nhận ' t '/1'], sprintf('Gộp %s/%d',bo{i,1},j)}); end, end
kh(g,S1,'Trước',[250 30 276 56],tron{:},'|++'); kh(g,S1,'Trừ vị trí phải tới',[310 30 336 56],tron{:},'|+-'); noi(g, {'Lệch chưa bù/1','Trước/1'; 'Nhận L/1','Trước/2'; 'Trước/1','Trừ vị trí phải tới/1'; 'Gộp xt/1','Trừ vị trí phải tới/2'});
ten6 = arrayfun(@(j) sprintf('khớp %d',j), 1:6, 'UniformOutput', false); ra = {'Trừ vị trí phải tới/1','Trước LQG (xung)',0; 'Gộp d/1','Kalman (xung)',250; 'Xung bù/1','Xung bù (xung)',500; 'Gộp y/1','Sau LQG (xung)',375}; the = {'T','','','S'};
for i = 1:4
    y = ra{i,3}; d = sprintf('Tách %d',i); q = sprintf('Đặt tên %d',i); kh(g,'simulink/Signal Routing/Demux',d,[560 y 565 y+110],'Outputs','6','ShowName','off'); kh(g,'simulink/Signal Routing/Mux',q,[700 y 705 y+110],'Inputs','6','DisplayOption','bar','ShowName','off'); kh(g,'simulink/Sinks/Out1',ra{i,2},[780 y+48 810 y+62]);
    noi(g, {ra{i,1},[d '/1']}); for j = 1:6, noi(g, {sprintf('%s/%d',d,j),sprintf('%s/%d',q,j)}); if ~isempty(the{i}), phat(g, sprintf('%s%d',the{i},j), [620 round(y+9+18.3*(j-1))-5 650 round(y+9+18.3*(j-1))+5]); noi(g, {sprintf('%s/%d',d,j), sprintf('Phát %s%d/1',the{i},j)}); end, end
    noi(g, {[q '/1'],[ra{i,2} '/1']}); ten_day(g, q, ten6);
end
ham(g,'Động học thuận',[560 650 690 790], ma_dau_but()); nhan_the(g,'B',[400 764 440 784]); kh(g,'simulink/Discrete/Delay','Trễ 40 ms',[470 758 510 790],'DelayLength','40','SampleTime','Ts'); nhan_the(g,'L2',[470 660 510 680],'L');
noi(g, {'Nhận L2/1','Động học thuận/1'; 'Nhận B/1','Trễ 40 ms/1'; 'Trừ vị trí phải tới/1','Động học thuận/2'; 'Gộp y/1','Động học thuận/3'; 'Trễ 40 ms/1','Động học thuận/4'});
kh(g,'simulink/Sinks/Out1','Đầu bút (mm)',[780 678 810 692]); noi(g, {'Động học thuận/1','Đầu bút (mm)/1'});
w = {'ra_truoc','Trừ vị trí phải tới/1',[400 90 470 110]; 'ra_sau','Gộp y/1',[400 560 470 580]; 'ra_xung_bu','Xung bù/1',[130 600 200 620]; 'ra_but','Động học thuận/2',[780 745 850 765]}; for i = 1:4, ghi(g, w{i,1}, w{i,3}); noi(g, {w{i,2},[w{i,1} '/1']}); end
end

function s = ma_noi_suy()
s = strjoin({'function lenh = noi_suy(goc)', '%#codegen', '% Góc 6 khớp (độ), nút 20 ms -> lệnh xung mỗi 1 ms: đoạn bậc ba giữa hai nút như STM32 phát, chậm 40 ms vì phải biết nút kế tiếp', ...
    'persistent N k', 'x = floor(goc(:).*(4000*[18; 70; 100; 33; 21; 1]/360) + 0.5 + 1e-6);', 'if isempty(k), k = 0; N = repmat(x,1,4); elseif mod(k,20) == 0, N = [N(:,2:4) x]; end', ...
    's = mod(k,20)/20; v0 = (N(:,3)-N(:,1))/2; v1 = (N(:,4)-N(:,2))/2; k = k + 1;', 'lenh = floor(N(:,2)*(2*s^3-3*s^2+1) + v0*(s^3-2*s^2+s) + N(:,3)*(-2*s^3+3*s^2) + v1*(s^3-s^2) + 0.5);', 'end'}, newline);
end

function s = ma_dau_but()
s = strjoin({'function [sai, ghi] = dau_but(lenh, truoc, sau, but)', '%#codegen', '% Động học thuận DH: sai lệch đầu bút (mm) do độ lệch encoder gây ra, trước và sau LQG', 'q = 2*pi./(4000*[18;70;100;33;21;1]);', ...
    'x = mui(lenh(:).*q); e0 = mui((lenh(:)+truoc(:)).*q) - x; e1 = mui((lenh(:)+sau(:)).*q) - x;', 'sai = [norm(e0); norm(e1)]; ghi = [but; x; e0; e1];', 'end', 'function x = mui(q)', ...
    'a = [55 330 0 0 0 0]; d = [134 0 0 373 0 258]; ca = [0 1 0 0 0 1]; sa = [1 0 1 -1 1 0]; T = eye(4);', 'for j = 1:6', '  c = cos(q(j)); s = sin(q(j)); T = T*[c -s*ca(j) s*sa(j) a(j)*c; s c*ca(j) -c*sa(j) a(j)*s; 0 sa(j) ca(j) d(j); 0 0 0 1];', 'end', 'x = T(1:3,4);', 'end'}, newline);
end

function phat(cha, the, vt)
kh(cha,'simulink/Signal Routing/Goto',['Phát ' the],vt,'GotoTag',the,'TagVisibility','global','ShowName','off');
end

function nhan_the(cha, ten, vt, the)
if nargin < 4, the = ten; end; kh(cha,'simulink/Signal Routing/From',['Nhận ' ten],vt,'GotoTag',the,'ShowName','off');
end

function ten_day(cha, khoi, ten)
p = get_param([cha '/' khoi],'PortHandles'); for i = 1:numel(ten), set_param(get_param(p.Inport(i),'Line'),'Name',ten{i}); end
end

function pham_vi(m, ten, vt, n, tieu_de, don_vi)
kh(m,'simulink/Sinks/Scope',ten,vt,'NumInputPorts',sprintf('%d',n)); c = get_param([m '/' ten],'ScopeConfiguration'); if n > 1, c.LayoutDimensions = [n/2 2]; end
for i = 1:n, c.ActiveDisplay = i; if n > 1, c.Title = sprintf('Khớp %d',i); else, c.Title = tieu_de; end; c.YLabel = don_vi; c.ShowGrid = true; c.ShowLegend = true; end
v = {'AxesScaling','Auto'; 'TimeSpan','Auto'; 'Position',[120 120 900 520+180*(n > 1)]}; for i = 1:size(v,1), try, c.(v{i,1}) = v{i,2}; catch e, fprintf('  Scope %s: %s\n', ten, e.message); end, end
end

function chup_scope(b, tep)
open_system(b); drawnow; pause(1); f = findall(groot,'Type','figure','Tag','SIMULINK_SIMSCOPE_FIGURE'); i = find(strcmp(get(f,'Name'), get_param(b,'Name')), 1); assert(~isempty(i), 'Không thấy cửa sổ Scope %s', b); f = f(i);
a = findall(f,'Type','axes'); set(a,'Color','w','XColor','k','YColor','k','GridColor',[.6 .6 .6]); set(findall(f,'Type','text'),'Color','k'); set(findall(f,'Type','uipanel'),'BackgroundColor','w'); l = findall(f,'Type','legend'); set(l,'Color','w','TextColor','k');
d = findall(a,'-property','LineStyle','-and','-property','YData'); for k = 1:numel(d), x = get(d(k),'Color'); if x(1) > .9 && x(2) > .75, set(d(k),'Color',[.45 .45 .45]); elseif x(2) > .8 && x(3) > .8, set(d(k),'Color',[0 .5 .5]); end, end   % nền trắng: đổi màu vàng, xanh nhạt cho dễ đọc
for k = 1:numel(l), s = get(l(k),'String'); if numel(s) == 2, set(l(k),'String',{'trước LQG','sau LQG'}); else, set(l(k),'String',arrayfun(@(i) sprintf('khớp %d',i), 1:numel(s), 'UniformOutput', false)); end, end
set(f,'PaperPositionMode','auto','InvertHardcopy','off','Color','w'); print(f,'-dpng','-r200',tep); h = imread(tep); imwrite(h(1:round(.968*size(h,1)),:,:), tep); fprintf('  đã lưu %s\n', tep);
end

% ------------------------------------------------------------------ 2. cả hệ
function ca_he(tm, ra, tam, S)
goc = tm; cu = fullfile(goc,'robot_c54_lqg.slx'); co_san = exist(cu,'file') > 0; addpath(goc, fileparts(goc));
xl = file_excel(tm); CHAY_SIMULINK(xl, 'xem'); close_system('robot_c54_lqg', 0);            % nạp thông số, quỹ đạo Excel của phần xử lý ảnh và cơ cấu CAD
% Độ cứng driver và khớp lấy theo nhận dạng từ 12 log robot (lqg_moi_so_lieu.mat), giống mo_phong_lqg_moi.m. Để số cũ (driver khớp 1: 550 rad/s thay vì 2860) thì khớp 1 lắc khoảng 5-10 Hz khi bật LQG.
nd = load(fullfile(fileparts(goc),'lqg_moi_so_lieu.mat')); v = evalin('base','wn_c54'); assignin('base','wn_c54', v.*reshape(nd.ND_wn,size(v))); v = evalin('base','kk_c54')*nd.ND_ks; assignin('base','kk_c54', v); G0 = evalin('base','G0_c54'); assignin('base','lech0_c54', G0(:)./v(:));
x = 'robot_6dof_lqg'; tep = fullfile(tm,[x '.slx']); if bdIsLoaded(x), close_system(x,0); end
copyfile(fullfile(goc,'robot_c54_lqg.slx'), tep); fileattrib(tep,'+w'); if ~co_san, delete(cu); end; open_system(tep);          % robot_c54_lqg.slx chỉ là bước trung gian
c = [x '/LQR_LQG_C54']; vt = get_param(c,'Position'); d = get_param(c,'LineHandles'); d = [d.Inport d.Outport]; delete_line(d(d > 0)); delete_block(c); delete_block([x '/Mo_men_biet_truoc_1kHz']);
q = 'LQG_6_khop'; add_block('built-in/Subsystem',[x '/' q],'Position',vt,'ContentPreviewEnabled','off'); s = [x '/' q];
kh(s,'simulink/Sources/In1','Encoder (rad)',[20 303 50 317]); kh(s,'simulink/Sources/In1','Góc đặt (rad)',[20 463 50 477]);
kh(s,'simulink/Math Operations/Gain','Rad sang xung',[85 290 145 330],'Gain','1./dq_c54(:)'); kh(s,'simulink/Math Operations/Rounding Function','Tròn 1',[175 295 215 325],'Operator','round','ShowName','off');
kh(s,'simulink/Math Operations/Gain','Rad sang xung 2',[85 450 145 490],'Gain','1./dq_c54(:)'); kh(s,'simulink/Math Operations/Rounding Function','Tròn 2',[175 455 215 485],'Operator','round','ShowName','off');
kh(s,'simulink/Signal Routing/Mux','Ghép',[250 230 255 550],'Inputs','2','DisplayOption','bar','ShowName','off'); kh(s,'simulink/Signal Routing/Selector','Xếp theo khớp',[290 370 340 410],'InputPortWidth','12','Indices','[1 7 2 8 3 9 4 10 5 11 6 12]');
kh(s,'simulink/Signal Routing/Demux','Tách',[380 30 385 750],'Outputs','12','ShowName','off'); kh(s,'simulink/Signal Routing/Mux','Gộp',[620 30 625 750],'Inputs','6','DisplayOption','bar','ShowName','off'); assignin('base','bat_lqg',1);
kh(s,'simulink/Math Operations/Gain','Bật LQG',[660 370 710 410],'Gain','bat_lqg'); kh(s,'simulink/Math Operations/Gain','Xung sang rad',[760 290 820 330],'Gain','dq_c54(:)');
kh(s,'simulink/Sinks/Out1','Lệnh bù (rad)',[865 303 895 317]); kh(s,'simulink/Sinks/Out1','Xung bù',[865 383 895 397]);
noi(s, {'Encoder (rad)/1','Rad sang xung/1'; 'Rad sang xung/1','Tròn 1/1'; 'Tròn 1/1','Ghép/1'; 'Góc đặt (rad)/1','Rad sang xung 2/1'; 'Rad sang xung 2/1','Tròn 2/1'; 'Tròn 2/1','Ghép/2'; 'Ghép/1','Xếp theo khớp/1'; 'Xếp theo khớp/1','Tách/1'; 'Gộp/1','Bật LQG/1'; 'Bật LQG/1','Xung sang rad/1'; 'Xung sang rad/1','Lệnh bù (rad)/1'; 'Bật LQG/1','Xung bù/1'});
dref = evalin('base','dref_c54');
for j = 1:6
    a = sprintf('%d',j); y = 30 + (j-1)*120; lq = ['LQG khớp ' a]; bo_lqg(s, lq, j, [440 y+13 580 y+107], S, false, dref(j)); set_param([s '/' lq],'NamePlacement','alternate'); noi(s, {sprintf('Tách/%d',2*j-1),[lq '/1']; sprintf('Tách/%d',2*j),[lq '/2']; [lq '/1'],['Gộp/' a]});
end
% Driver khớp 1, 6 lọc lệnh bậc hai 80 rad/s (đo trên log robot), đúng với mô hình bên trong LQG; thay cho 15 ms trễ thuần của mô hình cũ
w = 'Driver_loc_lenh'; add_block('built-in/Subsystem',[x '/' w],'Position',[vt(1) vt(4)+60 vt(1)+120 vt(4)+110],'ContentPreviewEnabled','off'); f6 = [x '/' w]; kh(f6,'simulink/Sources/In1','Lệnh bù',[20 183 50 197]); kh(f6,'simulink/Signal Routing/Demux','Tách',[110 30 115 350],'Outputs','6','ShowName','off'); kh(f6,'simulink/Signal Routing/Mux','Gộp',[360 30 365 350],'Inputs','6','DisplayOption','bar','ShowName','off'); kh(f6,'simulink/Sinks/Out1','Ra',[430 183 460 197]); noi(f6, {'Lệnh bù/1','Tách/1'; 'Gộp/1','Ra/1'});
for j = 1:6, if j == 1 || j == 6, lo = sprintf('Driver lọc lệnh khớp %d',j); y = round(30+53.3*(j-.5)); kh(f6,'simulink/Discrete/Discrete State-Space',lo,[190 y-20 280 y+20],'A','F','B','[1;0]-F(:,1)','C','F(1,:)','D','1-F(1,1)','SampleTime','Ts'); noi(f6, {sprintf('Tách/%d',j),[lo '/1']; [lo '/1'],sprintf('Gộp/%d',j)}); else, noi(f6, {sprintf('Tách/%d',j),sprintf('Gộp/%d',j)}); end, end
dm = evalin('base','dm_c54'); dm([1 6]) = 0; assignin('base','dm_c54',dm);
noi(x, {'Encoder/1',[q '/1']; 'Dat_goc_1kHz/1',[q '/2']; [q '/1'],[w '/1']; [w '/1'],'Tre_tinh_toan/1'; [q '/2'],'log_xung_bu/1'; [q '/2'],'Scope_LQG/2'});
p = get_param([x '/Dat_goc_1kHz'],'Position'); kh(x,'simulink/Sinks/Scope','Scope_goc_dat_Excel',[p(1)+20 p(4)+40 p(1)+60 p(4)+80]); noi(x, {'Dat_goc_1kHz/1','Scope_goc_dat_Excel/1'});
c = get_param([x '/Scope_LQG'],'ScopeConfiguration'); c.LayoutDimensions = [3 1]; tt = {'Encoder (rad)','Xung bù LQG (xung)','Góc khâu Simscape (rad)'}; for i = 1:3, c.ActiveDisplay = i; c.Title = tt{i}; c.ShowGrid = true; end
co = {'Dong_co_driver',[190 190]; 'Lo_xo_khop',[190 160]; 'Encoder',[170 110]; q,[170 130]};
for i = 1:size(co,1), p = get_param([x '/' co{i,1}],'Position'); set_param([x '/' co{i,1}],'Position',[p(1) p(2) p(1)+co{i,2}(1) p(2)+co{i,2}(2)]); end
for v = {'Dat_goc','ts_q'; 'Dat_goc_1kHz','ts_q'; 'Dat_van_toc','ts_v'; 'Dat_gia_toc','ts_a'; 'Nhieu_la','ts_nhieu'}.', assignin('base', v{2}, evalin('base',[v{2} '_c54'])); set_param([x '/' v{1}],'VariableName',v{2}); end
assignin('base','lech0',evalin('base','lech0_c54')); set_param([x '/Lech_ban_dau'],'Value','lech0'); rt = sfroot;
for v = {'Encoder','encoder'; 'Lo_xo_khop','lo_xo_khop'; 'Dong_co_driver','dong_co'}.', c = rt.find('-isa','Stateflow.EMChart','Path',[x '/' v{1}]); c.Script = strrep(c.Script, [v{2} '_c54('], [v{2} '(']); end
v = evalin('base','who'); v = [v(~cellfun(@isempty, regexp(v,'^(?!ts_).*_c54$'))); {'smiData';'ts_q';'ts_v';'ts_a';'ts_nhieu';'lech0';'bat_lqg';'HS';'An';'F';'Ts'}];      % để mở thẳng file .slx là chạy được
evalin('base', sprintf('save(''%s'',%s);', fullfile(tm,'du_lieu_ca_he.mat'), strjoin(cellfun(@(w) ['''' w ''''], v(:).', 'UniformOutput',false), ',')));
set_param(x,'InitFcn','','PostLoadFcn','load(fullfile(fileparts(get_param(''robot_6dof_lqg'',''FileName'')),''du_lieu_ca_he.mat'')); addpath(fullfile(fileparts(get_param(''robot_6dof_lqg'',''FileName'')),''co_cau_robot'',''cad''));');
kho = get_param(x,'ModelWorkspace'); kho.DataSource = 'Model File'; if ~hasVariable(kho,'smiData'), assignin(kho,'smiData',evalin('base','smiData')); end      % kích thước, khối lượng cơ cấu nằm ngay trong file .slx, không cần nạp từ ngoài
set_param(x,'SimulationCommand','update'); save_system(x); chup(s, fullfile(ra,'10_khoi_LQG_6_khop.png'));
% Ảnh rút gọn: gộp cơ cấu Simscape vào một khối, làm trên một bản tạm
z = 'robot_6dof_rut_gon'; if bdIsLoaded(z), close_system(z,0); end; copyfile(tep, fullfile(tam,[z '.slx'])); open_system(fullfile(tam,[z '.slx']));
giu = {'Dat_goc','Dat_van_toc','Dat_gia_toc','Nhieu_la','Dat_goc_1kHz','Lo_xo_khop','Dong_co_driver','Van_toc_dong_co','Goc_dong_co','Lech_ban_dau','Do_lech_dong_co','Lay_mau_1kHz','Encoder',q,'Driver_loc_lenh','Scope_goc_dat_Excel','Tre_tinh_toan','log_goc_khau','log_encoder','log_xung_bu','Scope_LQG'};
b = find_system(z,'SearchDepth',1,'Type','Block'); b = b(~ismember(get_param(b,'Name'), giu)); h = cellfun(@(w) get_param(w,'Handle'), b);
set_param(z,'DefaultBlockFontSize',16); Simulink.BlockDiagram.createSubsystem(h,'Name','Co_cau_Simscape_Multibody'); set_param([z '/Lay_mau_1kHz'],'NamePlacement','alternate'); set_param([z '/Co_cau_Simscape_Multibody'],'ContentPreviewEnabled','off','Position',[0 0 130 100]); Simulink.BlockDiagram.arrangeSystem(z);
try
D = get_param([z '/Dong_co_driver'],'Position'); v = [z '/Dat_van_toc']; delete_line(z,'Dat_van_toc/1','Dong_co_driver/3'); P = get_param(v,'Position'); w = P(3)-P(1); c = P(4)-P(2); set_param(v,'Position',round([D(1)-272-w/2 D(2)+27-c/2 D(1)-272+w/2 D(2)+27+c/2]));      % tách dây vận tốc đặt khỏi dây mô-men lò xo
o1 = get_param(v,'PortHandles'); o1 = get_param(o1.Outport,'Position'); o2 = get_param([z '/Dong_co_driver'],'PortHandles'); o2 = get_param(o2.Inport(3),'Position'); add_line(z,[o1; D(1)-215 o1(2); D(1)-215 o2(2); o2]);
catch e, fprintf('  không tách được dây (chỉ ảnh hưởng cách vẽ): %s\n', e.message); end
chup(z, fullfile(ra,'9_ca_he_6_khop.png')); chup([z '/Co_cau_Simscape_Multibody'], fullfile(ra,'11_co_cau.png')); set_param(z,'Dirty','off'); close_system(z,0);
% Chạy: không bù rồi có LQG
p = b1_tham_so_robot(); qd = nap_quy_dao(p, xl); q0 = evalin('base','q_sim0_c54'); T = evalin('base','T_c54'); n = min(numel(qd.t), floor(T/p.Ts) + 1); k = 180/pi; kq = zeros(2,9); nhan = {'KHONG','LQG'};
for i = 1:2
    assignin('base','bat_lqg',i-1); fprintf('Đang chạy cả hệ, %s, %.1f s ... ', nhan{i}, T); tic; r = sim(x); fprintf('xong sau %.0f s\n', toc);
    en = lay6(r,'log_encoder',n); u = lay6(r,'log_xung_bu',n); ql = lay6(r,'log_goc_khau',n) - repmat(q0(:).',n,1); qr = qd.q(1:n,:) - repmat(qd.q(1,:),n,1); er = zeros(n,6); et = zeros(n,3); ee = et;
    for j = 1:6, er(:,j) = en(:,j) - qr(max((1:n).' - dref(j),1),j); end
    for w = 1:n, T1 = b2_dong_hoc(p, ql(w,:) + qd.q(1,:)); T0 = b2_dong_hoc(p, qd.q(w,:)); et(w,:) = 1000*(T1(1:3,4,7) - T0(1:3,4,7)).'; T2 = b2_dong_hoc(p, qd.q(w,:) + er(w,:)); ee(w,:) = 1000*(T2(1:3,4,7) - T0(1:3,4,7)).'; end
    bt = qd.but(1:n) > 0.5; if ~any(bt), bt(:) = true; end
    kq(i,:) = [sqrt(mean(er.^2))*k, sqrt(mean(sum(et(bt,:).^2,2))), max(abs(u(:))), sqrt(mean(sum(ee(bt,:).^2,2)))]; fprintf('  %-5s độ lệch encoder RMS khớp 1..6 (độ):%s | sai lệch đầu bút RMS %.4f mm (phần encoder thấy: %.4f mm) | xung bù lớn nhất %d\n', nhan{i}, sprintf(' %.5f',kq(i,1:6)), kq(i,7), kq(i,9), kq(i,8));
end
save(fullfile(ra,'ca_he_6_khop.mat'),'kq'); close_system(x,0);
end

% ------------------------------------------------------------------ các khối dùng chung
function bo_lqg(cha, ten, j, vt, S, theo_robot, tre_lenh)
% Bộ LQG của một khớp. Vào: encoder, vị trí lệnh (xung). Ra: xung bù.
H = S.HS(j); s = [cha '/' ten]; add_block('built-in/Subsystem', s, 'Position', vt, 'ContentPreviewEnabled', 'off'); h = @(x) sprintf('HS(%d).%s', j, x); loc = H.loc > 0; gon = H.gon > 0; X0 = '0'; if theo_robot == 2, X0 = sprintf('lenh_dau(%d)',j); elseif theo_robot, X0 = sprintf('lenh(1,%d)',j); end
S1 = 'simulink/Math Operations/Sum'; G1 = 'simulink/Math Operations/Gain'; Z1 = 'simulink/Discrete/Unit Delay'; tron = {'ShowName','off','IconShape','round','Inputs'}; mt = {'Multiplication','Matrix(K*u)'}; chan = j == 1; dx = 150*(gon || chan);
kh(s,'simulink/Sources/In1','Encoder',[10 98 40 112]); kh(s,'simulink/Sources/In1','Lệnh',[10 178 40 192]); vi_tri_driver(s, 'Vị trí driver phải tới', j, [65 163 150 207], loc && theo_robot, theo_robot, H, tre_lenh, X0);
kh(s,S1,'y',[165 92 191 118],tron{:},'|+-'); kh(s,S1,'Trừ đáp ứng xung bù',[235 92 261 118],tron{:},'|+-');
noi(s, {'Encoder/1','y/1'; 'Lệnh/1','Vị trí driver phải tới/1'; 'Vị trí driver phải tới/1','y/2'; 'y/1','Trừ đáp ứng xung bù/1'});
if gon                                                                      % Kalman có thêm gợn bước 80, 40, 20 xung
    toc_do(s,'Tốc độ lệnh',[65 230 150 266],X0); kh(s,'simulink/Signal Routing/Goto','Phát v',[185 238 225 258],'GotoTag','v','ShowName','off'); kh(s,'simulink/Signal Routing/Goto','Phát lệnh',[65 290 125 310],'GotoTag','lenh','ShowName','off');
    ham(s,'Kalman có gợn bước',[350 50 500 160], ma_kalman(H, S.An)); kh(s,'simulink/Signal Routing/From','Nhận v 1',[285 132 325 152],'GotoTag','v','ShowName','off');
    kh(s,'simulink/Signal Routing/Goto','Phát gợn',[540 122 590 142],'GotoTag','gon','ShowName','off'); kh(s,G1,'K_d',[604 57 654 97],'Gain',h('Kd'));
    noi(s, {'Lệnh/1','Tốc độ lệnh/1'; 'Tốc độ lệnh/1','Phát v/1'; 'Lệnh/1','Phát lệnh/1'; 'Encoder/1','Kalman có gợn bước/1'; 'Trừ đáp ứng xung bù/1','Kalman có gợn bước/2'; 'Nhận v 1/1','Kalman có gợn bước/3'; 'Kalman có gợn bước/1','K_d/1'; 'Kalman có gợn bước/2','Phát gợn/1'});
else
    % trạng thái: lệch chậm d, tốc độ của nó v, rung riêng 110 Hz (hai trạng thái)
    kh(s,S1,'Sai số dự báo',[305 92 331 118],tron{:},'|+-'); kh(s,G1,'L',[365 85 415 125],'Gain',h('L'),mt{:}); kh(s,S1,'Cập nhật',[455 92 481 118],tron{:},'|++');
    kh(s,G1,'A',[520 160 570 200],'Orientation','left','Gain','blkdiag([1 1;0 0.98],An)',mt{:}); kh(s,Z1,'Trễ trạng thái',[440 163 485 197],'Orientation','left','InitialCondition','zeros(4,1)','SampleTime','Ts');
    kh(s,G1,'C',[365 160 415 200],'Orientation','left','Gain','[1 0 1 0]',mt{:}); kh(s,G1,'K_d',[604 85 654 125],'Gain',['[' h('Kd') ' ' h('Kv') ' 0 0]'],mt{:});
    noi(s, {'Trừ đáp ứng xung bù/1','Sai số dự báo/1'; 'C/1','Sai số dự báo/2'; 'Sai số dự báo/1','L/1'; 'L/1','Cập nhật/1'; 'Trễ trạng thái/1','Cập nhật/2'; 'Cập nhật/1','A/1'; 'A/1','Trễ trạng thái/1'; 'Trễ trạng thái/1','C/1'; 'Cập nhật/1','K_d/1'});
end
kh(s,S1,'Mức đổi u',[682 92 708 118],tron{:},'|--'); kh(s,'simulink/Discontinuities/Saturation','Giới hạn tốc độ',[732 87 778 123],'UpperLimit',h('v_max'),'LowerLimit',['-' h('v_max')]);
kh(s,S1,'Cộng dồn',[812 92 838 118],tron{:},'|++'); kh(s,'simulink/Discontinuities/Saturation','Giới hạn biên độ',[868 87 914 123],'UpperLimit',h('u_max'),'LowerLimit',['-' h('u_max')]);
kh(s,Z1,'Trễ u',[802 163 847 197],'Orientation','left','InitialCondition','0','SampleTime','Ts'); kh(s,G1,'K_u',[735 160 785 200],'Orientation','left','Gain',h('Ku'));
lam_tron(s,'Làm tròn, phát xung',j,[965+dx 80 1065+dx 130]); kh(s,'simulink/Sinks/Out1','Xung bù',[1135+dx 98 1165+dx 112]);
noi(s, {'K_d/1','Mức đổi u/1'; 'Mức đổi u/1','Giới hạn tốc độ/1'; 'Giới hạn tốc độ/1','Cộng dồn/1'; 'Trễ u/1','Cộng dồn/2'; 'Cộng dồn/1','Giới hạn biên độ/1'; 'Giới hạn biên độ/1','Trễ u/1'; 'Trễ u/1','K_u/1'; 'Làm tròn, phát xung/1','Xung bù/1'});
if gon
    ham(s,'Bù gợn bước',[995 50 1085 160], ma_bu_gon(S)); v = {'gon','lenh','v'}; for i = 1:3, kh(s,'simulink/Signal Routing/From',['Nhận ' v{i}],[935 round(63.75+27.5*i)-9 975 round(63.75+27.5*i)+9],'GotoTag',v{i},'ShowName','off'); end
    noi(s, {'Giới hạn biên độ/1','Bù gợn bước/1'; 'Nhận gon/1','Bù gợn bước/2'; 'Nhận lenh/1','Bù gợn bước/3'; 'Nhận v/1','Bù gợn bước/4'; 'Bù gợn bước/1','Làm tròn, phát xung/1'});
elseif chan                                                                 % khớp 1: chặn dải quanh 2,6 Hz để không kéo cánh tay lắc quanh trục đế
    kh(s,'simulink/Discrete/Discrete Filter','Chặn dải 2,6 Hz',[950 82 1085 128],'Numerator',h('chan(1:3)'),'Denominator',['[1 ' h('chan(4:5)') ']'],'InitialStates','0','SampleTime','Ts'); noi(s, {'Giới hạn biên độ/1','Chặn dải 2,6 Hz/1'; 'Chặn dải 2,6 Hz/1','Làm tròn, phát xung/1'});
else
    noi(s, {'Giới hạn biên độ/1','Làm tròn, phát xung/1'});
end
if theo_robot == 2                                                          % phát tín hiệu từng giai đoạn cho các Scope
    phat(s, sprintf('y%d',j), [235 40 275 60]); phat(s, sprintf('xt%d',j), [185 205 225 225]); noi(s, {'y/1',sprintf('Phát y%d/1',j); 'Vị trí driver phải tới/1',sprintf('Phát xt%d/1',j)});
    if gon, phat(s, sprintf('d%d',j), [540 20 580 40]); noi(s, {'Kalman có gợn bước/1',sprintf('Phát d%d/1',j)}); else, kh(s,G1,'Lấy d',[520 35 560 65],'Gain','[1 0 0 0]',mt{:}); phat(s, sprintf('d%d',j), [600 40 640 60]); noi(s, {'Cập nhật/1','Lấy d/1'; 'Lấy d/1',sprintf('Phát d%d/1',j)}); end
end
if loc                                                                      % khớp 1, 6: driver lọc lệnh bậc hai
    kh(s,Z1,'Trễ 1 ms',[850 283 895 317],'Orientation','left','InitialCondition','0','SampleTime','Ts');
    kh(s,'simulink/Discrete/Discrete State-Space','Driver lọc lệnh',[735 277 815 323],'Orientation','left','A','F','B','[1;0]-F(:,1)','C','F','D','[1;0]-F(:,1)','SampleTime','Ts');
    kh(s,G1,'Lấy vị trí',[560 280 610 320],'Orientation','left','Gain','[1 0]',mt{:}); kh(s,G1,'K_p',[675 215 715 255],'Orientation','up','Gain',h('Kp'),mt{:}); kh(s,S1,'Cộng K',[682 167 708 193],'Orientation','up',tron{:},'|++');
    noi(s, {'Làm tròn, phát xung/1','Trễ 1 ms/1'; 'Trễ 1 ms/1','Driver lọc lệnh/1'; 'Driver lọc lệnh/1','Lấy vị trí/1'; 'Driver lọc lệnh/1','K_p/1'; 'K_p/1','Cộng K/1'; 'K_u/1','Cộng K/2'; 'Cộng K/1','Mức đổi u/2'; 'Lấy vị trí/1','Trừ đáp ứng xung bù/2'});
else                                                                        % khớp 2..5: xung bù tới encoder sau T ms
    n = H.tre; t1 = sprintf('Trễ %d ms',n); t2 = sprintf('Trễ %d ms',n+1); p1 = sprintf('Phần %d ms',n); p2 = sprintf('Phần %d ms',n+1);
    kh(s,'simulink/Discrete/Delay',t1,[735 245 785 279],'Orientation','left','DelayLength',num2str(n),'SampleTime','Ts'); kh(s,'simulink/Discrete/Delay',t2,[735 305 785 339],'Orientation','left','DelayLength',num2str(n+1),'SampleTime','Ts');
    kh(s,G1,p1,[620 242 670 282],'Orientation','left','Gain',['1-' h('le')]); kh(s,G1,p2,[620 302 670 342],'Orientation','left','Gain',h('le')); kh(s,S1,'Cộng trễ',[545 249 571 275],'Orientation','left',tron{:},'|++');
    noi(s, {'K_u/1','Mức đổi u/2'; 'Làm tròn, phát xung/1',[t1 '/1']; 'Làm tròn, phát xung/1',[t2 '/1']; [t1 '/1'],[p1 '/1']; [t2 '/1'],[p2 '/1']; [p1 '/1'],'Cộng trễ/1'; [p2 '/1'],'Cộng trễ/2'; 'Cộng trễ/1','Trừ đáp ứng xung bù/2'});
end
end

function dong_co(cha, ten, j, vt)
% Động cơ và encoder của một khớp: encoder = lệnh + làm tròn(độ lệch đo + đáp ứng của xung bù)
H = evalin('base', sprintf('HS(%d)',j)); s = [cha '/' ten]; add_block('built-in/Subsystem', s, 'Position', vt, 'ContentPreviewEnabled', 'off');
kh(s,'simulink/Sources/In1','Lệch đo',[20 43 50 57]); kh(s,'simulink/Sources/In1','Lệnh',[20 123 50 137]); kh(s,'simulink/Sources/In1','Xung bù',[20 203 50 217]);
kh(s,'simulink/Math Operations/Sum','Cộng',[330 40 350 60],'IconShape','round','Inputs','|++','ShowName','off'); kh(s,'simulink/Math Operations/Bias','Nửa xung',[380 35 420 65],'Bias','0.5'); kh(s,'simulink/Math Operations/Rounding Function','Encoder 1 xung',[450 35 490 65],'Operator','floor');
kh(s,'simulink/Math Operations/Sum','Cộng lệnh',[540 40 560 60],'IconShape','round','Inputs','|++','ShowName','off'); kh(s,'simulink/Sinks/Out1','Encoder',[610 43 640 57]); kh(s,'simulink/Sinks/Out1','Lệnh ra',[610 123 640 137]); ghi(s, sprintf('e_%d',j), [540 90 600 110]);
noi(s, {'Lệch đo/1','Cộng/1'; 'Cộng/1','Nửa xung/1'; 'Nửa xung/1','Encoder 1 xung/1'; 'Encoder 1 xung/1','Cộng lệnh/1'; 'Lệnh/1','Cộng lệnh/2'; 'Cộng lệnh/1','Encoder/1'; 'Lệnh/1','Lệnh ra/1'; 'Encoder 1 xung/1',[sprintf('e_%d',j) '/1']});
if H.loc > 0
    kh(s,'simulink/Discrete/Unit Delay','Trễ 1 ms',[90 195 130 225],'InitialCondition','0','SampleTime','Ts'); kh(s,'simulink/Discrete/Discrete State-Space','Driver lọc lệnh',[170 190 260 230],'A','F','B','[1;0]-F(:,1)','C','F(1,:)','D','1-F(1,1)','SampleTime','Ts');
    noi(s, {'Xung bù/1','Trễ 1 ms/1'; 'Trễ 1 ms/1','Driver lọc lệnh/1'; 'Driver lọc lệnh/1','Cộng/2'});
else
    n = H.tre; kh(s,'simulink/Discrete/Delay','Trễ a',[90 195 130 225],'DelayLength',num2str(n),'SampleTime','Ts'); kh(s,'simulink/Discrete/Delay','Trễ b',[90 255 130 285],'DelayLength',num2str(n+1),'SampleTime','Ts');
    kh(s,'simulink/Math Operations/Gain','Phần a',[170 195 210 225],'Gain',sprintf('1-HS(%d).le',j)); kh(s,'simulink/Math Operations/Gain','Phần b',[170 255 210 285],'Gain',sprintf('HS(%d).le',j)); kh(s,'simulink/Math Operations/Sum','Cộng trễ',[250 200 270 220],'IconShape','round','Inputs','|++','ShowName','off');
    noi(s, {'Xung bù/1','Trễ a/1'; 'Xung bù/1','Trễ b/1'; 'Trễ a/1','Phần a/1'; 'Trễ b/1','Phần b/1'; 'Phần a/1','Cộng trễ/1'; 'Phần b/1','Cộng trễ/2'; 'Cộng trễ/1','Cộng/2'});
end
end

function vi_tri_driver(cha, ten, j, vt, loc, theo_robot, H, tre_lenh, X0)
% Vị trí driver đáng lẽ tới: lệnh qua bộ lọc bậc hai (khớp 1, 6) hoặc lệnh trễ T_d (khớp 2..5)
s = [cha '/' ten]; add_block('built-in/Subsystem', s, 'Position', vt, 'ContentPreviewEnabled', 'off'); kh(s,'simulink/Sources/In1','Lệnh',[20 43 50 57]); kh(s,'simulink/Sinks/Out1','Vị trí',[520 43 550 57]); ghi(s, sprintf('xt_%d',j), [480 90 540 110]); x = [sprintf('xt_%d',j) '/1'];
if loc
    kh(s,'simulink/Discrete/Unit Delay','Nhịp trước',[90 85 130 115],'InitialCondition',X0,'SampleTime','Ts'); kh(s,'simulink/Math Operations/Sum','Mức đổi lệnh',[170 90 190 110],'IconShape','round','Inputs','+-|','ShowName','off');
    kh(s,'simulink/Discrete/Discrete State-Space','Driver lọc lệnh',[230 80 320 120],'A','F','B','-F(:,1)','C','F(1,:)','D','-F(1,1)','SampleTime','Ts'); kh(s,'simulink/Math Operations/Sum','Cộng',[380 40 400 60],'IconShape','round','Inputs','|++','ShowName','off');
    noi(s, {'Lệnh/1','Nhịp trước/1'; 'Lệnh/1','Mức đổi lệnh/1'; 'Nhịp trước/1','Mức đổi lệnh/2'; 'Mức đổi lệnh/1','Driver lọc lệnh/1'; 'Lệnh/1','Cộng/1'; 'Driver lọc lệnh/1','Cộng/2'; 'Cộng/1','Vị trí/1'; 'Cộng/1',x});
elseif theo_robot
    kh(s,'simulink/Discrete/Delay','Trễ a',[90 35 130 65],'DelayLength',num2str(H.dc),'InitialCondition',X0,'SampleTime','Ts'); kh(s,'simulink/Discrete/Delay','Trễ b',[90 95 130 125],'DelayLength',num2str(H.dc+1),'InitialCondition',X0,'SampleTime','Ts');
    kh(s,'simulink/Math Operations/Gain','Phần a',[180 35 220 65],'Gain',sprintf('1-HS(%d).dl',j)); kh(s,'simulink/Math Operations/Gain','Phần b',[180 95 220 125],'Gain',sprintf('HS(%d).dl',j)); kh(s,'simulink/Math Operations/Sum','Cộng',[380 40 400 60],'IconShape','round','Inputs','|++','ShowName','off');
    noi(s, {'Lệnh/1','Trễ a/1'; 'Lệnh/1','Trễ b/1'; 'Trễ a/1','Phần a/1'; 'Trễ b/1','Phần b/1'; 'Phần a/1','Cộng/1'; 'Phần b/1','Cộng/2'; 'Cộng/1','Vị trí/1'; 'Cộng/1',x});
else                                                                        % ghép vào mô hình toàn robot: trễ lệnh lấy đúng theo mô hình đó
    kh(s,'simulink/Discrete/Delay','Trễ lệnh',[90 35 130 65],'DelayLength',num2str(tre_lenh),'InitialCondition',X0,'SampleTime','Ts'); noi(s, {'Lệnh/1','Trễ lệnh/1'; 'Trễ lệnh/1','Vị trí/1'; 'Trễ lệnh/1',x});
end
end

function toc_do(cha, ten, vt, X0)
s = [cha '/' ten]; add_block('built-in/Subsystem', s, 'Position', vt, 'ContentPreviewEnabled', 'off'); kh(s,'simulink/Sources/In1','Lệnh',[20 43 50 57]); kh(s,'simulink/Discrete/Delay','Trễ 4 ms',[90 85 130 115],'DelayLength','4','InitialCondition',X0,'SampleTime','Ts');
kh(s,'simulink/Math Operations/Sum','Hiệu',[170 40 190 60],'IconShape','round','Inputs','|+-','ShowName','off'); kh(s,'simulink/Math Operations/Gain','Chia 4',[230 35 270 65],'Gain','0.25'); kh(s,'simulink/Sinks/Out1','v',[310 43 340 57]);
noi(s, {'Lệnh/1','Hiệu/1'; 'Lệnh/1','Trễ 4 ms/1'; 'Trễ 4 ms/1','Hiệu/2'; 'Hiệu/1','Chia 4/1'; 'Chia 4/1','v/1'});
end

function lam_tron(cha, ten, j, vt)
% Làm tròn có vùng chết rồi giới hạn số xung phát thêm mỗi ms
s = [cha '/' ten]; add_block('built-in/Subsystem', s, 'Position', vt, 'ContentPreviewEnabled', 'off'); a = 'simulink/Math Operations/Sum'; t = {'IconShape','round','ShowName','off','Inputs'}; g = sprintf('HS(%d).cap',j);
kh(s,'simulink/Sources/In1','u',[20 103 50 117]); kh(s,'simulink/Math Operations/Rounding Function','Tròn',[100 35 140 65],'Operator','round'); kh(s,a,'Lệch',[100 100 120 120],t{:},'|+-'); kh(s,'simulink/Math Operations/Abs','Trị tuyệt đối',[150 95 190 125]);
kh(s,'simulink/Signal Routing/Switch','Quá vùng chết thì đổi',[240 80 290 140],'Criteria','u2 > Threshold','Threshold',sprintf('HS(%d).chet',j)); kh(s,'simulink/Discrete/Unit Delay','Xung đang giữ',[240 175 290 205],'Orientation','left','InitialCondition','0','SampleTime','Ts');
kh(s,a,'Cần thêm',[340 100 360 120],t{:},'|+-'); kh(s,'simulink/Discontinuities/Saturation','Xung mỗi ms',[390 92 440 128],'UpperLimit',g,'LowerLimit',['-' g]); kh(s,a,'Đã phát',[480 100 500 120],t{:},'|++');
kh(s,'simulink/Discrete/Unit Delay','Trễ',[440 175 490 205],'Orientation','left','InitialCondition','0','SampleTime','Ts'); kh(s,'simulink/Sinks/Out1','Xung bù',[560 103 590 117]); ghi(s, sprintf('u_%d',j), [550 150 610 170]);
noi(s, {'u/1','Tròn/1'; 'u/1','Lệch/1'; 'Xung đang giữ/1','Lệch/2'; 'Lệch/1','Trị tuyệt đối/1'; 'Tròn/1','Quá vùng chết thì đổi/1'; 'Trị tuyệt đối/1','Quá vùng chết thì đổi/2'; 'Xung đang giữ/1','Quá vùng chết thì đổi/3'; 'Quá vùng chết thì đổi/1','Xung đang giữ/1';
    'Quá vùng chết thì đổi/1','Cần thêm/1'; 'Trễ/1','Cần thêm/2'; 'Cần thêm/1','Xung mỗi ms/1'; 'Xung mỗi ms/1','Đã phát/1'; 'Trễ/1','Đã phát/2'; 'Đã phát/1','Trễ/1'; 'Đã phát/1','Xung bù/1'; 'Đã phát/1',[sprintf('u_%d',j) '/1']});
end

function s = ma_kalman(H, An)
s = strjoin({'function [d, gon] = kalman_gon(encoder, nu, v)', '%#codegen', '% d: lệch chậm; gon: hệ số cos, sin của gợn chu kỳ 80, 40, 20 xung; hai trạng thái cuối: rung riêng 110 Hz', ...
    ['An = ' mat2str(An,17) '; W2 = ' mat2str(H.w2,17) '; V2 = ' mat2str(H.vv,17) ';'], 'persistent x P', 'if isempty(x)', '  x = zeros(9,1); P = diag([1 4*ones(1,6) 0.1 0.1]); x(1) = nu; d = nu; gon = zeros(6,1); return', 'end', ...
    'p = 2*pi/80*mod(encoder,80); C = [1; cos(p); sin(p); cos(2*p); sin(2*p); cos(4*p); sin(4*p); 1; 0];', 's = nu - C.''*x; Ch = C; if ~(abs(v) > 0.03 && abs(v) < 3.2), Ch(2:7) = 0; end', ...
    'Pc = P*Ch; S = V2 + Ch.''*Pc; x = x + Pc*(s/S);', 'd = x(1); gon = x(2:7);', 'A = eye(9); A(8:9,8:9) = An; P = A*(P - (Pc*Pc.'')/S)*A.'';', 'for i = 1:9, P(i,i) = P(i,i) + W2(i); end', 'for i = 2:7, P(i,i) = min(P(i,i), 4); end', 'x = A*x;', 'end'}, newline);
end

function s = ma_bu_gon(S)
s = strjoin({'function u = bu_gon(u_d, gon, lenh, v)', '%#codegen', '% bù gợn tại vị trí trục lúc xung bù tới nơi (0,8 ms sau); bỏ dần khi khớp quay nhanh', ['het = ' mat2str(S.het,17) '; doc = ' mat2str(S.doc,17) ';'], ...
    'p = 2*pi/80*(mod(lenh,80) + 0.8*v); g = 0;', 'for i = 1:3', '  h = 2^(i-1); m = min(max((het(i) - abs(v))*doc(i), 0), 1); g = g + m*(cos(h*p)*gon(2*i-1) + sin(h*p)*gon(2*i));', 'end', 'u = u_d - min(max(g, -8), 8);', 'end'}, newline);
end

function ham(cha, ten, vt, ma)
b = [cha '/' ten]; add_block('simulink/User-Defined Functions/MATLAB Function', b, 'Position', vt); r = sfroot; c = r.find('-isa','Stateflow.EMChart','Path',b); c.Script = ma;
end

function kh(cha, loai, ten, vt, varargin)
add_block(loai, [cha '/' ten], 'Position', vt, varargin{:});
end

function ghi(cha, bien, vt)
kh(cha,'simulink/Sinks/To Workspace',bien,vt,'VariableName',bien,'SaveFormat','Timeseries','SampleTime','Ts');
end

function noi(cha, day)
for i = 1:size(day,1), add_line(cha, day{i,1}, day{i,2}, 'autorouting','on'); end
end

function v = lay(r, ten, n)
v = squeeze(r.get(ten).Data); v = double(v(:)); v = v(1:n);
end

function v = lay6(r, ten, n)
v = squeeze(r.get(ten).Data); if size(v,1) == 6 && size(v,2) ~= 6, v = v.'; end; v = double(v(1:n,:));
end

function s = phay(x)
s = strrep(sprintf('%.4f',x),'.',',');
end

function chup(m, tep)
open_system(m); b = find_system(m,'SearchDepth',1,'BlockType','SubSystem'); for i = 1:numel(b), if ~strcmp(b{i},m), try, set_param(b{i},'ContentPreviewEnabled','off'); catch, end, end, end
set_param(bdroot(m),'PaperPositionMode','auto'); set_param(m,'ZoomFactor','FitSystem'); print(['-s' m], '-dpng', '-r200', tep); fprintf('  đã lưu %s\n', tep);
end

function don_tam(tam)
Simulink.fileGenControl('reset'); [~] = rmdir(tam,'s');
end
