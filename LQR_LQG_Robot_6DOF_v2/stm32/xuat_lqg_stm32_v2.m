function f=xuat_lqg_stm32_v2(force)
% Sinh lqg_gains.h cho firmware STM32 tu controller/thiet_ke_v2.mat (cung bo he so voi mo phong).
% Doc cau hinh tu stm32/firmware_lqg/cau_hinh_lqg.txt:
%   che_do      = quan_sat | ap_dung   (quan_sat: tinh va gui du lieu, KHONG phat xung bu)
%   dau_encoder = 1 1 1 1 1 1          (dao chieu encoder so voi chieu xung STEP tung khop)
%   bu_theo_chieu = co | khong         (u_ff = (nua khe ro + Tc/K1)*tanh(dq_ref/0.002), giong LQR_1kHz.m mode 2)
% Tu chay lai khi thiet_ke_v2.mat hoac file cau hinh moi hon lqg_gains.h.
if nargin<1,force=false;end
root=fileparts(fileparts(mfilename('fullpath')));fw=fullfile(root,'stm32','firmware_lqg','ENCODER');
f=fullfile(fw,'Core','Inc','lqg_gains.h');mf=fullfile(root,'controller','thiet_ke_v2.mat');cf=fullfile(root,'stm32','firmware_lqg','cau_hinh_lqg.txt');
if ~isfolder(fw),warning('V2:NoFirmware','Khong co %s',fw);f='';return;end
if ~force && isfile(f) && dir(f).datenum>=dir(mf).datenum && (~isfile(cf) || dir(f).datenum>=dir(cf).datenum) && dir(f).datenum>=dir([mfilename('fullpath') '.m']).datenum,return;end
s=load(mf,'D');D=s.D;assert(D.accepted,'V2:AuditFailed','Thiet ke chua qua kiem tra 72 truong hop, khong xuat xuong STM32.');
p=robot_params_v2;mode=1;sgn=ones(1,6);ffon=1;
if isfile(cf)
 t=fileread(cf);
 m=regexp(t,'(?m)^\s*che_do\s*=\s*(\w+)','tokens','once');if ~isempty(m),mode=1+strcmpi(m{1},'ap_dung');end
 m=regexp(t,'(?m)^\s*bu_theo_chieu\s*=\s*(\w+)','tokens','once');if ~isempty(m),ffon=double(strcmpi(m{1},'co'));end
 m=regexp(t,'(?m)^\s*dau_encoder\s*=\s*([-\d\s]+)','tokens','once');if ~isempty(m),v=sscanf(m{1},'%d').';assert(numel(v)==6 && all(abs(v)==1),'dau_encoder phai la 6 so 1 hoac -1');sgn=v;end
end
fid=fopen(f,'w');assert(fid>0,'Khong ghi duoc %s',f);c=onCleanup(@()fclose(fid));
fprintf(fid,'/* TU DONG SINH boi MATLAB stm32/xuat_lqg_stm32_v2.m luc %s - KHONG SUA TAY.\n',char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(fid,' * Nguon: controller/thiet_ke_v2.mat (72/72 on dinh tuyen tinh: %d). Ts = %g s.\n',D.accepted,D.Ts);
fprintf(fid,' * Ti so truyen gia dinh N = [%s]; encoder %d dem/vong dong co sau x4; %d xung STEP/vong dong co.\n',num2str(p.ratios.'),p.enc_cpr_motor,p.steps_per_motor_rev);
fprintf(fid,' * N phai khop "step/do" tren giao dien Python (step/do = 400*N/360), neu khong he so bi sai thang do. */\n');
fprintf(fid,'#ifndef LQG_GAINS_H\n#define LQG_GAINS_H\n#include <stdint.h>\n#define LQG_AXES 6u\n#define LQG_MODE %d /* 1 = quan sat (khong phat xung bu), 2 = ap dung */\n',mode);
fprintf(fid,'#define LQG_TS %.17g\n#define LQG_HYST 0.75\n#define LQG_TELEM_DIV 5u /* gui 1 goi / 5 ms = 200 Hz */\n',D.Ts);
w=@(name,typ,x)fprintf(fid,'static const %s %s = %s;\n',typ,name,x);
w('LQG_A[6][6][6]','double',arr(@(j)arr(@(r)vec(D.A(r,:,j)),6),6));
w('LQG_B[6][6]','double',arr(@(j)vec(D.B(:,j).'),6));
w('LQG_C[6][2][6]','double',arr(@(j)arr(@(r)vec(D.C(r,:,j)),2),6));
w('LQG_L[6][6][2]','double',arr(@(j)arr(@(r)vec(D.L(r,:,j)),6),6));
w('LQG_K[6][6]','double',arr(@(j)vec(reshape(D.K(1,:,j),1,[])),6));
w('LQG_UMAX[6]','double',vec(p.du_max_rad.'));w('LQG_RATE[6]','double',vec(p.dudot_max_rad_s.'));
w('LQG_DQ_STEP[6]','double',vec(p.dq_pulse_rad.'));w('LQG_DELTA_ENC[6]','double',vec(p.delta_theta.'));
L=jsondecode(fileread(fullfile(root,'model','params_losses_M2026.json')));v=L.matlab_vectors_nom;ff=v.backlash_half_rad(:)+v.tc_m(:)./v.K1_t(:);
fprintf(fid,'#define LQG_FF_ON %d /* bu theo chieu chuyen dong */\n#define LQG_FF_EPS 0.002\n',ffon);w('LQG_FF[6]','double',vec(ff.'));
fprintf(fid,'static const int8_t LQG_ENC_SIGN[6] = {%s};\n',strjoin(string(sgn),', '));
fprintf(fid,'#endif\n');
end
function s=vec(v),s=['{' strjoin(arrayfun(@(a)sprintf('%.17g',a),v,'UniformOutput',false),', ') '}'];end
function s=arr(fn,n),c=cell(1,n);for k=1:n,c{k}=fn(k);end;s=['{' strjoin(c,', ') '}'];end
