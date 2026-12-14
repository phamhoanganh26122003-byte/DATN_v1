function T=chay_chu_c_v2(outdir)
% Simulation assumptions: effective CPR4000 after x4, 400 STEP/rev, optional x16.
% N=[18 70 100 33 21 1] (J4=33, J5=21, J6 truc tiep); Ts=1ms, actuator/sensor delay1; plant <=50us.
root=fileparts(fileparts(mfilename('fullpath')));init_v2;
if ~isfile(fullfile(root,'controller','thiet_ke_v2.mat')),thiet_ke_lqg_v2;init_v2;end
s=load(fullfile(root,'controller','thiet_ke_v2.mat'),'D');assert(s.D.accepted,'V2:AuditFailed','72-case stability gate failed; results/audit_72.csv must be reviewed.');
slxf=fullfile(root,'model','robot_v2_lqg.slx');lqrf=fullfile(root,'controller','LQR_1kHz.m');
if ~isfile(slxf) || dir(lqrf).datenum>dir(slxf).datenum,build_model_v2;end   % dung lai mo hinh khi code LQR moi hon
q=evalin('base','KIN_V2');p=robot_params_v2;t=q.t_grid(:);pd=logical(q.pen_down_1k(:));n=numel(t);
ref=zeros(n,3);for k=1:n,[~,~,a]=compute_robot_kinematics(q.q_ref(k,:).',p);ref(k,:)=1000*a.';end
ten=char(string(q.label));fprintf('[QUY DAO] %s | %.2f s\n',ten,t(end));
cases={'LQG nom',1,'nom',[]};ss=getenv('V2_SO_SANH');
if strcmp(ss,'1'),cases(end+1,:)={'Khong bu',0,'nom',[]};end   % so sanh co/khong LQG
if strcmp(ss,'3'),cases={'Khong bu',0,'nom',[];'LQG',1,'nom',[];'LQG + ff vat ly',2,'nom',[];'LQG + ff nhan dang (trong mau)',2,'nom',[625;276;349;0;133;375]*1e-6};end   % ff vat ly = nua khe ro + Tc/K1
ncase=size(cases,1);R=[];rows={}; % chi 1 luot theo yeu cau nguoi dung
for j=1:ncase
 evalin('base','clear smiData');assignin('base','MODE_CTRL',cases{j,2});assignin('base','LOSS_LEVEL',cases{j,3});if isempty(cases{j,4}),evalin('base','clear FF_V2');else,assignin('base','FF_V2',cases{j,4});end
 evalin('base','workspace_v2;');m='robot_v2_lqg';daMo=bdIsLoaded(m);load_system(fullfile(root,'model',[m '.slx']));if ~daMo,c=onCleanup(@()bdclose(m));else,c=[];end   % mo hinh nguoi dung dang mo: khong dong
 set_param(m,'SimMechanicsOpenEditorOnUpdate','off');out=sim(m,'StopTime',num2str(t(end),17),'MaxStep','0.00005');
 tcp=1000*read_log_v2(out,'log_tcp_xyz',3,t);u=read_log_v2(out,'log_u_lqr',6,t);qm=read_log_v2(out,'log_q_m',6,t);wm=read_log_v2(out,'log_w_m',6,t);
 yq=read_log_v2(out,'log_qm_meas',6,t);yw=read_log_v2(out,'log_wm_meas',6,t);ql=read_log_v2(out,'log_q_l',6,t);qcmd=read_log_v2(out,'log_q_cmd',6,t);
 ql_dh=ql-evalin('base','q_sim_init_rad').'+q.q_ref(1,:);
 err=sqrt(sum((tcp-ref).^2,2));step=evalin('base','dq_pulse_rad').';nc=round(qcmd./step);nr=round((q.q_ref-q.q_ref(1,:))./step);extra=(sum(abs(diff(nc)))-sum(abs(diff(nr))))/(t(end)-t(1));
 % Count encoder angles have startup origin removed. Evaluation true qm offset is qm(1).
 eq=yq-(qm-qm(1,:));ew=yw-wm;
 xq=read_xhat(out,t);qr=q.q_ref-q.q_ref(1,:);   % uoc luong Kalman goc dong co (tuong doi so voi dat)
 f=figure('Name',['Nhieu vao/ra theo thoi gian - ' ten],'Renderer','painters','Color','w','Position',[50 50 1500 1000]);
 for jj=1:6
  subplot(6,3,3*jj-2);plot(t,1e6*(yq(:,jj)-qr(:,jj)),'Color',[.6 .6 .6]);hold on;plot(t,1e6*((qm(:,jj)-qm(1,jj))-qr(:,jj)),'k');plot(t,1e6*xq(:,jj),'b');grid on;ylabel(sprintf('J%d urad',jj));if jj==1,title('VAO: goc encoder - dat (xam), that (den), SAU KALMAN (xanh)');end
  subplot(6,3,3*jj-1);plot(t,yw(:,jj)-q.dq_ref(:,jj),'Color',[.85 .4 .2]);grid on;ylabel('rad/s');if jj==1,title('VAO: van toc encoder - dat');end
  subplot(6,3,3*jj);plot(t,1e3*u(:,jj),'Color',[.1 .5 .2]);grid on;ylabel('mrad');if jj==1,title('RA: lenh bu u sau LQR');end
 end
 xlabel('t (s)');if ~isfolder(fullfile(outdir,'figs')),mkdir(fullfile(outdir,'figs'));end;if ncase==1,sfx='';else,sfx=['_' regexprep(cases{j,1},'[^A-Za-z0-9]+','_')];end;exportgraphics(f,fullfile(outdir,'figs',['nhieu_theo_thoi_gian' sfx '.png']));close(f);
 s=struct('name',cases{j,1},'tcp',tcp,'u',u,'q_l',ql_dh,'q_m',qm,'encoder_q',yq,'encoder_w',yw,'error_mm',err,'extra_STEP_Hz',extra,'noise_q_rms_rad',sqrt(mean(eq.^2)),'noise_w_rms_rad_s',sqrt(mean(ew.^2)),'u_rms_rad',sqrt(mean(u.^2)),'kalman_q_rad',xq); if isempty(R),R=s;else,R(j)=s;end
 rows(j,:)={ten,cases{j,1},sqrt(mean(err(pd).^2)),max(err(pd)),sum(extra),max(abs(u),[],'all')};
 clear out c;if ~daMo,bdclose(m);end;try,Simulink.sdi.clear;catch,end
end
T=cell2table(rows,'VariableNames',{'quy_dao','case_name','TCP_RMS_mm_pen_down','TCP_max_mm_pen_down','extra_STEP_per_s','u_max_rad'});
writetable(T,fullfile(outdir,'bang_so_sanh.csv'));save(fullfile(outdir,'ket_qua.mat'),'R','T','t','pd','ref','q','p','-v7.3');
figdir=fullfile(outdir,'figs');if ~isfolder(figdir),mkdir(figdir);end
f=figure('Name',[ten ' XY - mo phong, thong so gia dinh'],'Renderer','painters','Color','w');hold on;
a=ref;a(~pd,:)=NaN;plot(a(:,1),-a(:,3),'k-','DisplayName','Dat');
for j=1:ncase,a=R(j).tcp;a(~pd,:)=NaN;plot(a(:,1),-a(:,3),'DisplayName',R(j).name);end
axis equal;grid on;xlabel('DH X = World X (mm)');ylabel('DH Y = -World Z (mm)');legend;exportgraphics(f,fullfile(figdir,'XY.png'));
f=figure('Name','Sai so TCP','Renderer','painters');hold on;for j=1:ncase,plot(t,R(j).error_mm,'DisplayName',R(j).name);end;grid on;legend;xlabel('t (s)');ylabel('TCP mm');exportgraphics(f,fullfile(figdir,'TCP.png'));
f=figure('Name','Encoder motor suy ra goc khau — chi danh gia','Renderer','painters');
for j=1:6,subplot(3,2,j);hold on;for k=1:ncase,e=R(k).encoder_q(:,j)+q.q_ref(1,j)-R(k).q_l(:,j);plot(t,rad2deg(e),'DisplayName',R(k).name);end;ylabel(sprintf('J%d deg',j));grid on;end;legend;exportgraphics(f,fullfile(figdir,'goc_khau.png'));
f=figure('Name','Lenh bu u','Renderer','painters');for j=1:6,subplot(3,2,j);hold on;for k=1:ncase,plot(t,R(k).u(:,j),'DisplayName',R(k).name);end;ylabel(sprintf('J%d rad',j));grid on;end;legend;exportgraphics(f,fullfile(figdir,'u.png'));
f=figure('Name','Nhieu vao ra — don vi rieng','Renderer','painters');
metrics={'noise_q_rms_rad','noise_w_rms_rad_s','u_rms_rad','extra_STEP_Hz'};labs={'Encoder angle RMS rad','Encoder velocity RMS rad/s','u RMS rad','Extra STEP/s'};
for j=1:4,subplot(2,2,j);a=zeros(ncase,6);for k=1:ncase,a(k,:)=R(k).(metrics{j});end;bar(a.');grid on;title(labs{j});xlabel('Joint');end
exportgraphics(f,fullfile(figdir,'nhieu_vao_ra.png'));
noise=[];for k=1:ncase,for j=1:6,noise=[noise;k,j,R(k).noise_q_rms_rad(j),R(k).noise_w_rms_rad_s(j),R(k).u_rms_rad(j),R(k).extra_STEP_Hz(j)];end,end %#ok<AGROW>
writetable(array2table(noise,'VariableNames',{'case_id','joint','encoder_q_rms_rad','encoder_w_rms_rad_s','u_rms_rad','extra_STEP_Hz'}),fullfile(outdir,'nhieu_vao_ra.csv'));
if ncase>1   % Hinh chung minh: nhieu VAO (encoder) va sai lech RA (goc khau - dat) khi co / khong LQG
 qr=q.q_ref;f=figure('Name','Vao - ra: co LQG va khong bu','Renderer','painters','Color','w','Position',[40 40 1500 1000]);cs={[.1 .35 .8],[.55 .55 .55],[.85 .45 .1],[.2 .65 .3]};if ncase==4,cs=cs([2 1 3 4]);end;rr=zeros(ncase,6,2);
 for jj=1:6
  for k=1:ncase,ein=R(k).encoder_q(:,jj)-(R(k).q_m(:,jj)-R(k).q_m(1,jj));eout=R(k).q_l(:,jj)-qr(:,jj);eout=eout-eout(1);rr(k,jj,1)=sqrt(mean(ein.^2));rr(k,jj,2)=sqrt(mean(eout(pd).^2));
   subplot(6,2,2*jj-1);hold on;plot(t,1e6*ein,'Color',cs{k});subplot(6,2,2*jj);hold on;plot(t,1e6*eout,'Color',cs{k});end
  subplot(6,2,2*jj-1);grid on;ylabel(sprintf('J%d urad',jj));title(sprintf('VAO nhieu encoder RMS: %s',strjoin(compose('%.1f',1e6*rr(:,jj,1)),' / ')),'FontWeight','normal');
  subplot(6,2,2*jj);grid on;title(sprintf('RA sai lech khau RMS: %s urad',strjoin(compose('%.1f',1e6*rr(:,jj,2)),' / ')),'FontWeight','normal');if jj==1,legend(cases(:,1),'Location','best');end
 end
 xlabel('t (s)');exportgraphics(f,fullfile(outdir,'figs','so_sanh_vao_ra.png'));
 Tv=array2table([repmat((1:6).',ncase,1) kron((1:ncase).',ones(6,1)) 1e6*reshape(permute(rr(:,:,1),[2 1]),[],1) 1e6*reshape(permute(rr(:,:,2),[2 1]),[],1)],'VariableNames',{'joint','case_id','nhieu_vao_encoder_urad','sai_lech_ra_khau_urad'});writetable(Tv,fullfile(outdir,'so_sanh_vao_ra.csv'));
end
assignin('base','MODE_CTRL',1);assignin('base','LOSS_LEVEL','nom');evalin('base','clear FF_V2');if usejava('desktop'),open_system(fullfile(root,'model','robot_v2_lqg.slx'));end
set_param('robot_v2_lqg','SimMechanicsOpenEditorOnUpdate','on');
% User can Run now; no hidden extra fourth simulation.
end
function X=read_xhat(out,t)
% log_x_hat: 6 trang thai x 6 khop moi mau; lay trang thai 1 (goc dong co) cua moi khop
v=out.get('log_x_hat');a=v.Data;n=numel(v.Time);
if ndims(a)==3,if size(a,3)==n,a=reshape(a,36,n).';else,a=reshape(permute(a,[2 3 1]),36,n).';end,else,a=reshape(a,n,36);end
X=a(:,1:6:36);[tt,ii]=unique(v.Time,'last');X=interp1(tt,X(ii,:),t,'previous','extrap');
end
