function init_v2()
% Defaults only; no simulation start, no CAD overwrite, no original project dependencies.
root=fileparts(fileparts(mfilename('fullpath')));
for n={'controller','model','sim','stm32','cad'},addpath(fullfile(root,n{1}));end
p=robot_params_v2;assignin('base','P_V2',p);
f=getenv('V2_QUY_DAO');if isempty(f)||~isfile(f),f=fullfile(root,'sim','kin_chu_c.mat');end   % quy dao nap tu Excel (nap_quy_dao_v2) hoac chu c mac dinh
s=load(f,'kin');assignin('base','KIN_V2',s.kin);
if ~evalin('base','exist(''LOSS_LEVEL'',''var'')'),assignin('base','LOSS_LEVEL','nom');end
f=fullfile(root,'controller','thiet_ke_v2.mat');if isfile(f),d=load(f,'D');assignin('base','DESIGN_V2',d.D);end
end
