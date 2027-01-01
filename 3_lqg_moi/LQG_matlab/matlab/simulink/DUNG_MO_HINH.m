function DUNG_MO_HINH(v2)
% Dung robot_c54_lqg.slx: co cau Simscape Multibody tu CAD (ban v2: model\robot_v2_co_cau.slx) + truyen dong + encoder + bo dieu khien LQR/LQG C54.
% v2: thu muc co_cau_robot canh file nay (CAD, khoi luong, mo hinh co cau). CHAY_SIMULINK goi giup; cac bien *_c54 phai co san trong base workspace.
% Bam Run o file nay (khong co tham so): tu nap thong so, dung mo hinh neu chua co, roi mo ra xem.
if nargin < 1, addpath(fileparts(mfilename('fullpath'))); CHAY_SIMULINK('', 'xem'); return; end
tm = fileparts(mfilename('fullpath')); m = 'robot_c54_lqg'; tep = fullfile(tm, [m '.slx']); assert(~bdIsLoaded(m), 'Dong mo hinh %s truoc khi dung lai.', m);
goc = fullfile(v2,'model','robot_v2_co_cau.slx'); assert(exist(goc,'file') == 4 || exist(goc,'file') == 2, 'Khong thay %s', goc);
copyfile(goc, tep); fileattrib(tep, '+w'); load_system(tep); dong = onCleanup(@() bdclose(m)); load_system('sm_lib'); load_system('nesl_utility'); load_system('simulink');
set_param(m, 'PreLoadFcn', '', 'InitFcn', 'assert(exist(''K_c54'',''var'')==1, ''Hay chay CHAY_SIMULINK truoc (nap tham so va quy dao).'');');
% 1. Sau khop quay: nhan mo-men, do goc va van toc
ds = find_system(m, 'SearchDepth', 1, 'ReferenceBlock', 'sm_lib/Joints/Revolute Joint'); assert(numel(ds) == 6, 'Can 6 khop quay, thay %d.', numel(ds));
so = evalin('base','joint_smi_idx_c54'); kh = cell(1,6);
for k = 1:6
    tk = regexp(get_param(ds{k},'PositionTargetValue'), 'RevoluteJoint\((\d+)\)', 'tokens', 'once'); j = find(so == str2double(tk{1})); kh{j} = ds{k};
end
them(m,'simulink/Signal Routing/Demux','Tach_mo_men','Outputs','6'); them(m,'simulink/Signal Routing/Mux','Gop_goc_khau','Inputs','6'); them(m,'simulink/Signal Routing/Mux','Gop_van_toc_khau','Inputs','6');
for j = 1:6
    b = kh{j}; chon(b,'TorqueActuationMode','InputTorque'); chon(b,'MotionActuationMode','ComputedMotion');
    set_param(b, 'SensePosition','on', 'SenseVelocity','on', 'PositionTargetSpecify','on', 'PositionTargetPriority','High', 'PositionTargetValue',sprintf('q_sim0_do_c54(%d)',j), 'PositionTargetValueUnits','deg', ...
        'VelocityTargetSpecify','on', 'VelocityTargetPriority','High', 'VelocityTargetValue','0', 'VelocityTargetValueUnits','deg/s');
    ph = get_param(b,'PortHandles'); a = sprintf('%d',j);
    them(m,'nesl_utility/Simulink-PS Converter',['SP_mo_men_' a],'Unit','N*m'); them(m,'nesl_utility/PS-Simulink Converter',['PS_goc_' a],'Unit','rad'); them(m,'nesl_utility/PS-Simulink Converter',['PS_van_toc_' a],'Unit','rad/s');
    h1 = get_param([m '/SP_mo_men_' a],'PortHandles'); h2 = get_param([m '/PS_goc_' a],'PortHandles'); h3 = get_param([m '/PS_van_toc_' a],'PortHandles');
    add_line(m, ['Tach_mo_men/' a], ['SP_mo_men_' a '/1']); add_line(m, h1.RConn(1), ph.LConn(end)); add_line(m, ph.RConn(2), h2.LConn(1)); add_line(m, ph.RConn(end), h3.LConn(1));
    add_line(m, ['PS_goc_' a '/1'], ['Gop_goc_khau/' a]); add_line(m, ['PS_van_toc_' a '/1'], ['Gop_van_toc_khau/' a]);
end
% 2. Quy dao: ban lien tuc cho driver, ban 1 kHz cho bo dieu khien
for c = {'Dat_goc','ts_q_c54','0'; 'Dat_van_toc','ts_v_c54','0'; 'Dat_gia_toc','ts_a_c54','0'; 'Nhieu_la','ts_nhieu_c54','0'; 'Dat_goc_1kHz','ts_q_c54','0.001'; 'Mo_men_biet_truoc_1kHz','ts_tau_c54','0.001'}.'
    them(m,'simulink/Sources/From Workspace',c{1},'VariableName',c{2},'SampleTime',c{3});
end
% 3. Dong co, khop dan hoi
khoi_ma(m,'Lo_xo_khop',fullfile(tm,'lo_xo_khop_c54.m'),{'q_sim0','kk','cc','b','fc'}); khoi_ma(m,'Dong_co_driver',fullfile(tm,'dong_co_c54.m'),{'wn','zz','Jm','lech0','G0'});
them(m,'simulink/Continuous/Integrator','Van_toc_dong_co','InitialCondition','zeros(6,1)'); them(m,'simulink/Continuous/Integrator','Goc_dong_co','InitialCondition','lech0_c54');
% 4. Encoder -> LQR/LQG -> tre tinh toan
them(m,'simulink/Sources/Constant','Lech_ban_dau','Value','lech0_c54'); them(m,'simulink/Math Operations/Sum','Do_lech_dong_co','Inputs','+--'); them(m,'simulink/Discrete/Zero-Order Hold','Lay_mau_1kHz','SampleTime','0.001');
khoi_ma(m,'Encoder',fullfile(tm,'encoder_c54.m'),{'dq','dref','dm'}); khoi_ma(m,'LQR_LQG_C54',fullfile(tm,'dieu_khien_c54.m'),{'che_do','K','K2','KT','L','C','Aa','Ba','Ea','dq','umax','rate','hyst','lam','Ts','dref','dm'});
them(m,'simulink/Continuous/Transport Delay','Tre_tinh_toan','DelayTime','tre_tinh_c54','InitialOutput','0');
day = {'Nhieu_la/1','Lo_xo_khop/1'; 'Goc_dong_co/1','Lo_xo_khop/2'; 'Van_toc_dong_co/1','Lo_xo_khop/3'; 'Gop_goc_khau/1','Lo_xo_khop/4'; 'Gop_van_toc_khau/1','Lo_xo_khop/5'; 'Lo_xo_khop/1','Tach_mo_men/1';
    'Tre_tinh_toan/1','Dong_co_driver/1'; 'Dat_goc/1','Dong_co_driver/2'; 'Dat_van_toc/1','Dong_co_driver/3'; 'Dat_gia_toc/1','Dong_co_driver/4'; 'Van_toc_dong_co/1','Dong_co_driver/5'; 'Goc_dong_co/1','Dong_co_driver/6'; 'Lo_xo_khop/2','Dong_co_driver/7';
    'Dong_co_driver/1','Van_toc_dong_co/1'; 'Van_toc_dong_co/1','Goc_dong_co/1'; 'Goc_dong_co/1','Do_lech_dong_co/1'; 'Lech_ban_dau/1','Do_lech_dong_co/2'; 'Dat_goc/1','Do_lech_dong_co/3'; 'Do_lech_dong_co/1','Lay_mau_1kHz/1';
    'Dat_goc_1kHz/1','Encoder/1'; 'Lay_mau_1kHz/1','Encoder/2'; 'Encoder/1','LQR_LQG_C54/1'; 'Dat_goc_1kHz/1','LQR_LQG_C54/2'; 'Mo_men_biet_truoc_1kHz/1','LQR_LQG_C54/3'; 'LQR_LQG_C54/1','Tre_tinh_toan/1'};
for i = 1:size(day,1), add_line(m, day{i,1}, day{i,2}, 'autorouting','on'); end
% 5. Ghi so lieu, Scope
for c = {'log_goc_khau','Gop_goc_khau/1'; 'log_encoder','Encoder/1'; 'log_xung_bu','LQR_LQG_C54/2'}.'
    them(m,'simulink/Sinks/To Workspace',c{1},'VariableName',c{1},'SaveFormat','Timeseries','SampleTime','0.001'); add_line(m, c{2}, [c{1} '/1'], 'autorouting','on');
end
them(m,'simulink/Sinks/Scope','Scope_LQG','NumInputPorts','3'); add_line(m,'Encoder/1','Scope_LQG/1','autorouting','on'); add_line(m,'LQR_LQG_C54/2','Scope_LQG/2','autorouting','on'); add_line(m,'Gop_goc_khau/1','Scope_LQG/3','autorouting','on');
% 6. Bo giai
g = find_system(m,'SearchDepth',1,'RegExp','on','ReferenceBlock','nesl_utility/Solver\s+Configuration'); if ~isempty(g), set_param(g{1},'UseLocalSolver','off'); end
set_param(m,'SolverType','Variable-step','Solver','ode23t','MaxStep','2e-4','RelTol','1e-4','AbsTol','1e-7','StopTime','T_c54','ReturnWorkspaceOutputs','on','SimscapeLogType','none');
try, Simulink.BlockDiagram.arrangeSystem(m); catch, end
set_param(m,'SimulationCommand','update'); save_system(m, tep); fprintf('Da dung %s\n', tep);
end

function them(m, nguon, ten, varargin)
add_block(nguon, [m '/' ten], varargin{:});
end

function chon(b, ten, gt)
set_param(b, ten, gt);
end

function khoi_ma(m, ten, tep, ts)
% Khoi MATLAB Function: ma lay tu file .m (da kiem bang Octave); tham so ts -> bien ts_c54 trong workspace
s = fileread(tep); for i = 1:numel(ts), s = regexprep(s, ['\<' ts{i} '\>'], [ts{i} '_c54']); end
b = [m '/' ten]; add_block('simulink/User-Defined Functions/MATLAB Function', b); r = sfroot; c = r.find('-isa','Stateflow.EMChart','Path',b); c.Script = s;
for i = 1:numel(ts), d = c.find('-isa','Stateflow.Data','Name',[ts{i} '_c54']); assert(~isempty(d), 'Khoi %s thieu tham so %s', ten, ts{i}); d.Scope = 'Parameter'; end
end
