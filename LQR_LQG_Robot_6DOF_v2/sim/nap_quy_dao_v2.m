function kin=nap_quy_dao_v2(file,outdir)
% Nap quy dao tu Excel/CSV de mo phong 1 chu hoac chuoi chu.
% Nhan dinh dang cua Tool_Quy_Dao_XYZ_V5_1 va Tool tu ghep chu (sheet XYZ_2MM_THOI_GIAN_THUC):
%   bat buoc : time_s, q1_deg..q6_deg   (goc khop DH, do)  -- hoac q1_rad..q6_rad
%   nen co   : event (WRITE/WRITE_SAMPLE = ha but; con lai = nhac but), character
% Noi suy PCHIP len luoi 1 kHz, them 0,3 s dung yen dau/cuoi, tinh van toc/gia toc giai tich,
% kiem tra xung/giay va kiem tra on dinh tuyen tinh LQG tai 6 tu the cua chinh quy dao nay.
if nargin<2||isempty(outdir),outdir=tempdir;end
assert(isfile(file),'V2:NoFile','Khong thay file quy dao: %s',file);
p=robot_params_v2;[~,stem,ext]=fileparts(file);
if any(strcmpi(ext,{'.xlsx','.xlsm','.xls'}))
 sh=sheetnames(file);pick='';
 if any(strcmp(sh,'XYZ_2MM_THOI_GIAN_THUC')),pick='XYZ_2MM_THOI_GIAN_THUC';
 else
  for k=1:numel(sh),o=detectImportOptions(file,'Sheet',sh{k},'VariableNamingRule','preserve');if any(strcmpi(o.VariableNames,'q1_deg'))||any(strcmpi(o.VariableNames,'q1_rad')),pick=sh{k};break;end,end
 end
 assert(~isempty(pick),'V2:NoSheet','File khong co sheet nao chua cot time_s va q1_deg..q6_deg. Hay xuat Excel bang Tool tu ghep chu (co sheet XYZ_2MM_THOI_GIAN_THUC).');
 T=readtable(file,'Sheet',pick,'VariableNamingRule','preserve');
else
 pick='';T=readtable(file,'VariableNamingRule','preserve');
end
vn=T.Properties.VariableNames;col=@(n)find(strcmpi(vn,n),1);
assert(~isempty(col('time_s')),'V2:NoTime','Thieu cot time_s (giay).');
if all(arrayfun(@(j)~isempty(col(sprintf('q%d_deg',j))),1:6)),Q=deg2rad(cell2mat(arrayfun(@(j)double(T{:,col(sprintf('q%d_deg',j))}),1:6,'UniformOutput',false)));
elseif all(arrayfun(@(j)~isempty(col(sprintf('q%d_rad',j))),1:6)),Q=cell2mat(arrayfun(@(j)double(T{:,col(sprintf('q%d_rad',j))}),1:6,'UniformOutput',false));
else,error('V2:NoQ','Thieu cot goc khop q1_deg..q6_deg. File chi co XYZ thi can chay IK (Tool tu ghep chu) truoc.');end
t=double(T{:,col('time_s')});
if ~isempty(col('event')),ev=string(T{:,col('event')});pen=startsWith(upper(strtrim(ev)),"WRITE");else,ev=repmat("WRITE",numel(t),1);pen=true(numel(t),1);end
chars="";if ~isempty(col('character')),c=string(T{:,col('character')});c=c(~ismissing(c)&strlength(c)==1);   % bo dong cau noi giua 2 chu (vd 'a->c')if ~isempty(c),chars=strjoin(unique(c,'stable'),'');end,end
ok=all(isfinite([t Q]),2);t=t(ok);Q=Q(ok,:);pen=pen(ok);ev=ev(ok);
assert(numel(t)>=3,'V2:FewPoints','Qua it diem hop le (%d).',numel(t));
assert(all(diff(t)>=0),'V2:TimeOrder','Cot time_s phai tang dan.');
keep=[diff(t)>1e-9;true];t=t(keep);Q=Q(keep,:);pen=pen(keep);ev=ev(keep);   % trung thoi gian: giu diem sau
Q=unwrap(Q);
hold_s=.3;t=[t(1)-hold_s;t;t(end)+hold_s];t=t-t(1);Q=[Q(1,:);Q;Q(end,:)];pen=[pen(1);pen;pen(end)];
Ts=p.ts;tend=round(t(end)/Ts)*Ts;t(end)=tend;tg=(0:Ts:tend).';
pp=pchip(t,Q.');[br,co,~,ord,dim]=unmkpp(pp);
d1=mkpp(br,co(:,1:ord-1).*(ord-1:-1:1),dim);d2=mkpp(br,co(:,1:ord-2).*((ord-1:-1:2).*(ord-2:-1:1)),dim);
q_ref=ppval(pp,tg).';dq_ref=ppval(d1,tg).';ddq_ref=ppval(d2,tg).';
pd=interp1(t,double(pen),tg,'previous')>.5;
n=numel(tg);pw=zeros(n,3);for k=1:n,[~,~,a]=compute_robot_kinematics(q_ref(k,:).',p);pw(k,:)=a.';end
pulse=max(abs(dq_ref))./p.dq_pulse_rad.';
dmax=max(abs(rad2deg(q_ref-q_ref(1,:))));
if strlength(chars)==0,label=stem;else,label=sprintf('%s (%s)',chars,stem);end
kin=struct('key',stem,'label',char(label),'path',file,'sheet_used',pick,'format_type','excel_time_q6', ...
 'pen_rule','event bat dau bang WRITE = ha but','t_raw',t,'q_raw_rad',Q,'pen_raw',pen,'event_raw',ev, ...
 't_grid',tg,'duration_s',tend,'q_ref',q_ref,'dq_ref',dq_ref,'ddq_ref',ddq_ref,'p_nom_W_tr',pw,'x_ref_xyz_1k',1000*pw,'pen_down_1k',pd, ...
 'interp','PCHIP goc khop, 1 kHz, dung yen 0.3 s dau/cuoi','max_pulse_hz',pulse,'max_dq_deg_s',rad2deg(max(abs(dq_ref))),'span_deg',dmax);
% Kiem tra on dinh LQG (bo he so co dinh) tai 6 tu the cua chinh quy dao nay
idx=find(pd);if numel(idx)<6,idx=(1:n).';end
sel=idx(round(linspace(1,numel(idx),6)));poses=rad2deg(q_ref(sel,:));
s=load(fullfile(fileparts(fileparts(mfilename('fullpath'))),'controller','thiet_ke_v2.mat'),'D');
A=audit_72_v2(s.D,outdir,poses);kin.lqg_stable_cases=sum(A.stable);kin.lqg_rho_max=max(A.rho);
save(fullfile(outdir,'quy_dao.mat'),'kin');
fid=fopen(fullfile(outdir,'kiem_tra_quy_dao.txt'),'w');
fprintf(fid,'Quy dao: %s\nFile: %s  sheet: %s\nSo diem goc: %d  thoi luong: %.3f s  ha but: %.1f %%\n',kin.label,file,pick,numel(t)-2,tend,100*mean(pd));
fprintf(fid,'Van toc khop lon nhat (do/s): %s\nXung STEP/s lon nhat moi khop: %s (gioi han firmware 50000)\n',num2str(kin.max_dq_deg_s,'%8.3f'),num2str(round(pulse)));
fprintf(fid,'Bien do goc so voi diem dau (do): %s\n',num2str(dmax,'%8.3f'));
fprintf(fid,'On dinh LQG tuyen tinh tai 6 tu the cua quy dao x 3 khoi luong x 4 tre: %d/72, rho max %.6f\n',kin.lqg_stable_cases,kin.lqg_rho_max);fclose(fid);
assert(all(pulse<50000),'V2:Pulse','Quy dao vuot 50000 xung/s o khop %s; giam toc do trong file Excel.',num2str(find(pulse>=50000)));
if kin.lqg_stable_cases<72,warning('V2:Stability','LQG KHONG on dinh o %d/72 truong hop tai tu the cua quy dao nay; ket qua mo phong chi de tham khao.',72-kin.lqg_stable_cases);end
end
