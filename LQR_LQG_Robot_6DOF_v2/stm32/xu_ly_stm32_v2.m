function R=xu_ly_stm32_v2(file,outdir)
% OFFLINE replay only. Not real-time STM32 control or robot performance proof.
root=fileparts(fileparts(mfilename('fullpath')));p=robot_params_v2;
s=load(fullfile(root,'controller','thiet_ke_v2.mat'),'D');D=s.D;
T=readtable(file,'VariableNamingRule','preserve');needed=[{'t_us'},arrayfun(@(j)sprintf('n%d',j),1:6,'UniformOutput',false)];assert(all(ismember(needed,T.Properties.VariableNames)),'CSV missing t_us,n1..n6');
t=double(T.t_us)*1e-6;t=t-t(1);n=double(T{:,needed(2:end)});assert(all(isfinite([t n]),'all'),'Nonfinite CSV');assert(all(n==round(n),'all'),'Encoder count must be integer');assert(numel(t)>=10 && all(diff(t)>0),'Too few or unordered samples');
dt=diff(t);jitter=dt-p.ts;gaps=find(dt>1.5*p.ts);maxdn=ceil(50*4000*median(dt)*2);fixed=0;
for j=1:6,for k=2:numel(t)-1,a=n(k,j)-n(k-1,j);b=n(k+1,j)-n(k,j);if abs(a)>maxdn && abs(b)>maxdn && sign(a)~=sign(b),n(k,j)=round((n(k-1,j)+n(k+1,j))/2);fixed=fixed+1;end,end,end
q=(n-n(1,:)).*p.delta_theta.';w=[zeros(1,6);diff(q)./dt];
cols=arrayfun(@(j)sprintf('q_ref%d',j),1:6,'UniformOutput',false);hasref=all(ismember(cols,T.Properties.VariableNames));
q0=p.q_dh_cad0_rad;ref=zeros(size(q));if hasref,rr=double(T{:,cols});assert(all(isfinite(rr),'all'));q0=rr(1,:).';ref=rr-rr(1,:);end
% Filter designed at 1kHz: explicitly resample input timebase, do not change Riccati Ts.
tg=(0:p.ts:t(end)).';yg=interp1(t,q,tg,'previous');wg=interp1(t,w,tg,'previous');rg=interp1(t,ref,tg,'linear');vg=[zeros(1,6);diff(rg)/p.ts];
x=zeros(6,6);up=zeros(6,1);U=zeros(numel(tg),6);Qcmd=U;innovation=zeros(numel(tg),12);
for k=1:numel(tg)
 km=max(k-1,1);[x,e]=Kalman_1kHz(yg(km,:).'-rg(km,:).',wg(km,:).'-vg(km,:).',up,x,D.A,D.B,D.C,D.L);
 [up,cmd]=LQR_1kHz(x,rg(k,:).',up,D.K,p.du_max_rad,p.dudot_max_rad_s,p.ts,p.dq_pulse_rad,1,zeros(6,1));U(k,:)=up.';Qcmd(k,:)=cmd.';innovation(k,:)=e(:).';
end
[A,B]=linear_plant_v2(p,q0);xx=zeros(30,1);pred=zeros(size(yg));
for k=1:numel(tg),pred(k,:)=xx(1:6).';xx=A*xx+B*rg(k,:).';end
res=yg-pred;lag=nan(1,6);corrmax=lag;
for j=1:6,a=rg(:,j)-mean(rg(:,j));b=yg(:,j)-mean(yg(:,j));if hasref && std(a)>1e-6 && std(b)>1e-6,[c,l]=xcorr(b,a,min(round(.5/p.ts),numel(a)-1),'coeff');[corrmax(j),ii]=max(c);lag(j)=l(ii)*p.ts;end,end
pmeas=zeros(numel(tg),3);pref=pmeas;
for k=1:numel(tg),[~,~,a]=compute_robot_kinematics(q0+yg(k,:).',p);pmeas(k,:)=1000*a.';[~,~,a]=compute_robot_kinematics(q0+rg(k,:).',p);pref(k,:)=1000*a.';end
et=sqrt(sum((pmeas-pref).^2,2));steps=round(Qcmd./p.dq_pulse_rad.');refsteps=round(rg./p.dq_pulse_rad.');extra=(sum(abs(diff(steps)))-sum(abs(diff(refsteps))))/(tg(end)-tg(1));
R=struct('file',file,'offline_replay',true,'design_accepted',D.accepted,'n_samples',numel(t),'jitter_RMS_us',1e6*sqrt(mean(jitter.^2)), ...
 'gaps',numel(gaps),'despiked_count_samples',fixed,'RMS_measured_minus_model_rad',sqrt(mean(res.^2)),'lag_xcorr_s',lag,'xcorr_max',corrmax, ...
 'TCP_encoder_FK_RMS_mm',sqrt(mean(et.^2)),'TCP_encoder_FK_max_mm',max(et),'extra_STEP_Hz',extra, ...
 'note','Motor encoder FK cannot measure gearbox backlash/flex. Lag NaN without sufficient reference excitation; periodic signals ambiguous. Linear predictor driven by reference only.');
[~,name]=fileparts(file);fid=fopen(fullfile(outdir,['tom_tat_' name '.json']),'w');fprintf(fid,'%s',jsonencode(R,PrettyPrint=true));fclose(fid);
writematrix([tg yg wg rg pred U Qcmd innovation],fullfile(outdir,['doi_chieu_' name '.csv']));save(fullfile(outdir,['ket_qua_' name '.mat']),'R','tg','yg','wg','rg','pred','U','Qcmd','pmeas','pref','et');
fd=fullfile(outdir,'figs');if ~isfolder(fd),mkdir(fd);end
f=figure('Name','Dat / encoder / mo hinh','Renderer','painters','Color','w');
for j=1:6,subplot(6,2,2*j-1);plot(tg,rad2deg([rg(:,j),yg(:,j),pred(:,j)]));grid on;ylabel(sprintf('J%d deg',j));if j==1,legend('Dat','Encoder','Du doan');end;subplot(6,2,2*j);plot(tg,rad2deg(res(:,j)));grid on;ylabel('Do - mo hinh deg');end
exportgraphics(f,fullfile(fd,['doi_chieu_' name '.png']));
f=figure('Name','TCP suy tu encoder, chua tinh do ro','Renderer','painters','Color','w');subplot(1,2,1);plot(pref(:,1),-pref(:,3),'k',pmeas(:,1),-pmeas(:,3),'b');axis equal;grid on;xlabel('DH X mm');ylabel('DH Y mm');legend('Dat','Encoder FK');subplot(1,2,2);plot(tg,et);grid on;xlabel('t s');ylabel('Sai lech TCP mm');exportgraphics(f,fullfile(fd,['TCP_' name '.png']));
end
