function R=doc_lqg_stm32_v2(file,outdir)
% Doc file telemetry .jsonl do giao dien Python ghi (STM32/python/du_lieu/telemetry/run_*.jsonl)
% khi chay firmware_lqg (v461+). Giai ma:
%   goi kieu 20 (200 Hz): yq = goc encoder - goc dat, xq = uoc luong Kalman, yw = van toc encoder - dat,
%                         u = lenh bu LQR, corr = so xung bu da phat
%   goi kieu 6  (STATUS 100 Hz): so dem encoder va so xung ke hoach
% Ve do thi theo thoi gian: VAO (truoc/sau Kalman) va RA (sau LQR), kiem tra chieu encoder va ti so truyen.
if nargin<2||isempty(outdir),outdir=fileparts(file);end
p=robot_params_v2;fid=fopen(file,'r');assert(fid>0,'Khong mo duoc %s',file);c=onCleanup(@()fclose(fid));
meta=struct();L=zeros(0,1+1+1+1+30);S=zeros(0,1+12);hostL=[];hostS=[];
while true
 ln=fgetl(fid);if ~ischar(ln),break;end
 if contains(ln,'"metadata"'),m=jsondecode(ln);meta=m.metadata;continue;end
 if contains(ln,'"kind": 20')||contains(ln,'"kind":20')
  r=jsondecode(ln);b=hex2bytes(r.payload_hex);if numel(b)~=116,continue;end
  v=[double(typecast(b(1:4),'uint32')),double(typecast(b(5:6),'uint16')),double(b(7)),double(b(8)), ...
     double(typecast(b(9:104),'single')).',double(typecast(b(105:116),'int16')).'];
  L(end+1,:)=v;hostL(end+1,1)=r.host_monotonic; %#ok<AGROW>
 elseif contains(ln,'"kind": 6,')||contains(ln,'"kind":6,')
  r=jsondecode(ln);b=hex2bytes(r.payload_hex);if numel(b)<54,continue;end
  S(end+1,:)=[double(typecast(b(1:4),'uint32')),double(typecast(b(7:30),'int32')).',double(typecast(b(31:54),'int32')).']; %#ok<AGROW>
  hostS(end+1,1)=r.host_monotonic; %#ok<AGROW>
 end
end
assert(~isempty(L),'V2:NoLQG',['File khong co goi LQG (kieu 20). Board phai chay firmware_lqg v461+ va giao dien Python phai ghi telemetry trong luc MOVE.' newline 'File: %s'],file);
[~,o]=sort(L(:,1)+1e-6*(1:size(L,1)).');L=L(o,:);
t=(L(:,1)-L(1,1))/1000;yq=L(:,5:10);xq=L(:,11:16);yw=L(:,17:22);u=L(:,23:28);corr=L(:,29:34);mode=L(:,3);drop=sum(L(:,4));
gap=sum(diff(L(:,2))>5*1.5 & diff(L(:,2))>0);
% ti so truyen tu giao dien (step/do) so voi MATLAB
Ngui=nan(1,6);if isfield(meta,'step_per_degree'),Ngui=double(meta.step_per_degree(:)).'*360/400;end
mis=find(abs(Ngui-p.ratios.')>.01*p.ratios.');
% chieu encoder: so sanh toc do encoder va toc do xung ke hoach tu STATUS
sgn=nan(1,6);cc=nan(1,6);
if size(S,1)>20
 [~,o]=sort(S(:,1));S=S(o,:);de=diff(S(:,2:7));dc=diff(S(:,8:13))*10;   % 10 dem encoder / 1 xung (4000 vs 400 moi vong dong co)
 for j=1:6,if std(dc(:,j))>0 && std(de(:,j))>0,k=corrcoef(de(:,j),dc(:,j));cc(j)=k(1,2);sgn(j)=sign(cc(j));end,end
end
R=struct('file',file,'n_goi_lqg',size(L,1),'thoi_luong_s',t(end),'che_do',mode(end),'goi_bi_bo',drop,'khoang_trong',gap, ...
 'rms_vao_goc_urad',1e6*sqrt(mean(yq.^2)),'rms_vao_tru_kalman_urad',1e6*sqrt(mean((yq-xq).^2)),'rms_vao_van_toc',sqrt(mean(yw.^2)), ...
 'rms_u_mrad',1e3*sqrt(mean(u.^2)),'max_u_mrad',1e3*max(abs(u)),'xung_bu_cuoi',corr(end,:), ...
 'xung_bu_tren_giay',sum(abs(diff(corr)))/max(t(end),eps),'N_matlab',p.ratios.','N_giao_dien',Ngui,'tuong_quan_chieu_encoder',cc, ...
 'ghi_chu','Du lieu do tu board. yq/xq/u tinh tren STM32 bang cung he so voi mo phong. Encoder dong co khong do duoc do ro/hop so.');
if ~isfolder(outdir),mkdir(outdir);end
[~,name]=fileparts(file);fid2=fopen(fullfile(outdir,['tom_tat_lqg_' name '.json']),'w');fprintf(fid2,'%s',jsonencode(R,PrettyPrint=true));fclose(fid2);
writematrix([t yq xq yw u corr],fullfile(outdir,['lqg_' name '.csv']));save(fullfile(outdir,['lqg_' name '.mat']),'R','t','yq','xq','yw','u','corr','S','meta');
fd=fullfile(outdir,'figs');if ~isfolder(fd),mkdir(fd);end
f=figure('Name','STM32 LQG - nhieu vao/ra theo thoi gian','Renderer','painters','Color','w','Position',[40 40 1500 1000]);
md={'?','QUAN SAT (khong phat xung bu)','AP DUNG'};
for j=1:6
 subplot(6,3,3*j-2);plot(t,1e6*yq(:,j),'Color',[.6 .6 .6]);hold on;plot(t,1e6*xq(:,j),'b');grid on;ylabel(sprintf('J%d urad',j));
 if j==1,title({'VAO: goc encoder - dat (xam), SAU KALMAN (xanh)',['Che do: ' md{min(3,max(1,mode(end)+1))}]});legend('Encoder','Kalman','Location','best');end
 subplot(6,3,3*j-1);plot(t,yw(:,j),'Color',[.85 .4 .2]);grid on;ylabel('rad/s');if j==1,title('VAO: van toc encoder - dat');end
 subplot(6,3,3*j);yyaxis left;plot(t,1e3*u(:,j),'Color',[.1 .5 .2]);ylabel('u mrad');yyaxis right;stairs(t,corr(:,j),'k');ylabel('xung bu');grid on;if j==1,title('RA: lenh bu u sau LQR va xung bu');end
end
xlabel('t (s)');exportgraphics(f,fullfile(fd,['lqg_theo_thoi_gian_' name '.png']));
f=figure('Name','STM32 LQG - tom tat','Renderer','painters','Color','w');
subplot(2,2,1);bar([R.rms_vao_goc_urad;R.rms_vao_tru_kalman_urad].');grid on;legend('goc encoder - dat','encoder - Kalman');title('RMS vao (urad)');xlabel('Khop');
subplot(2,2,2);bar(R.rms_u_mrad);grid on;title('RMS u (mrad)');xlabel('Khop');
subplot(2,2,3);bar([p.ratios.';Ngui].');grid on;legend('N MATLAB','N giao dien');title('Ti so truyen');xlabel('Khop');
subplot(2,2,4);bar(cc);ylim([-1 1]);grid on;title('Tuong quan toc do encoder / xung (am = nguoc chieu)');xlabel('Khop');
exportgraphics(f,fullfile(fd,['lqg_tom_tat_' name '.png']));
if ~isempty(mis),warning('V2:Ratio','Ti so truyen tren giao dien khac MATLAB o khop %s: giao dien %s, MATLAB %s. Can sua mot ben roi xuat lai lqg_gains.h.',num2str(mis),mat2str(Ngui(mis),4),mat2str(p.ratios(mis).'));end
neg=find(cc<-.5);if ~isempty(neg),warning('V2:EncSign','Encoder nguoc chieu xung o khop %s: dat dau_encoder = -1 cho khop do trong stm32/firmware_lqg/cau_hinh_lqg.txt.',num2str(neg));end
end
function b=hex2bytes(h),h=char(h);if isempty(h),b=uint8([]);return;end;b=uint8(sscanf(reshape(h,2,[]),'%2x'));end
