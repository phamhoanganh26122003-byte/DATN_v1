function v2_entry(mode,outdir,varargin)
% GUI entry only. Launcher owns single-session lock; failures always get marker.
root=fileparts(fileparts(mfilename('fullpath')));for n={'controller','model','sim','stm32','cad'},addpath(fullfile(root,n{1}));end
if ~isfolder(outdir),mkdir(outdir);end
lockfile=fullfile(root,'results','.khoa_matlab.json');lock=struct('pid',feature('getpid'),'mode',mode,'outdir',outdir,'time',char(datetime('now')));write_json(lockfile,lock);
cleanup=onCleanup(@()unlock(lockfile,feature('getpid')));diary(fullfile(outdir,'matlab.log'));setenv('V2_RUN_DIR',outdir);
ok=false;
try
 setenv('V2_QUY_DAO','');   % mac dinh chu c; che do quy_dao dat lai sau khi nap Excel
 init_v2;
 mf=fullfile(root,'controller','thiet_ke_v2.mat');tf=fullfile(root,'controller','thiet_ke_lqg_v2.m');
 pf=fullfile(root,'controller','robot_params_v2.m');jf=fullfile(root,'model','params_losses_M2026.json');
 if ~isfile(mf) || dir(tf).datenum>dir(mf).datenum || dir(pf).datenum>dir(mf).datenum || dir(jf).datenum>dir(mf).datenum,thiet_ke_lqg_v2;init_v2;end   % thiet ke lai + kiem 72 ca khi thiet ke / tham so robot / hao hut moi hon
 try,xuat_lqg_stm32_v2;catch ex,warning('V2:Export','Khong cap nhat duoc lqg_gains.h: %s',ex.message);end   % he so firmware luon theo thiet ke moi nhat
 switch mode
 case 'chu_c',chay_chu_c_v2(outdir);
 case 'quy_dao'
  assert(~isempty(varargin),'V2:NoFile','Keo tha file Excel quy dao vao MO_PHONG_V2.cmd');
  nap_quy_dao_v2(varargin{1},outdir);setenv('V2_QUY_DAO',fullfile(outdir,'quy_dao.mat'));evalin('base','clear KIN_V2');init_v2;chay_chu_c_v2(outdir);
 case 'stm32',if isempty(varargin),f=fullfile(root,'stm32','mau_encoder.csv');else,f=varargin{1};end
  [~,~,e]=fileparts(f);if strcmpi(e,'.jsonl'),doc_lqg_stm32_v2(f,outdir);else,xu_ly_stm32_v2(f,outdir);end
 otherwise,error('Unknown mode');
 end
 ok=true;
catch e
 fid=fopen(fullfile(outdir,'loi_chi_tiet.txt'),'w');fprintf(fid,'%s',getReport(e,'extended','hyperlinks','off'));fclose(fid);disp(getReport(e,'extended','hyperlinks','off'));
end
if ok,marker='XONG_OK.txt';else,marker='XONG_LOI.txt';end
fid=fopen(fullfile(outdir,marker),'w');fprintf(fid,'%s\n',char(datetime('now')));fclose(fid);
fid=fopen(fullfile(root,'TIEN_DO.txt'),'a');fprintf(fid,'%s | %s | %s | %s\n',char(datetime('now','Format','HH:mm:ss')),mode,marker,outdir);fclose(fid);diary off;
% Keep GUI open, but lock remains while this MATLAB process lives (launcher checks PID).
clear cleanup;write_json(lockfile,lock);
end
function write_json(p,s),f=fopen(p,'w');assert(f>0);fprintf(f,'%s',jsonencode(s));fclose(f);end
function unlock(p,pid)
if isfile(p),try,s=jsondecode(fileread(p));if s.pid==pid,delete(p);end,catch,end,end
end
