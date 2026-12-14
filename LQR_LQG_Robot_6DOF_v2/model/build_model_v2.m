function build_model_v2()
root=fileparts(fileparts(mfilename('fullpath')));addpath(fullfile(root,'controller'));
mdlpath=fullfile(root,'model','robot_v2_co_cau.slx');
if ~isfile(mdlpath),import_cad_v2;end
assert(isfile(mdlpath),'CAD import not ready');
assert(~bdIsLoaded('robot_v2_co_cau'),'Close imported CAD before building closed loop');
sim_mdl='robot_v2_lqg';
assert(~bdIsLoaded(sim_mdl),'Close robot_v2_lqg before rebuilding');
copyfile(mdlpath,fullfile(root,'model',[sim_mdl '.slx']));
evalin('base','workspace_v2;');joint_smi_idx_local=evalin('base','joint_smi_idx');
load_system(fullfile(root,'model',[sim_mdl '.slx']));
cleanup=onCleanup(@()bdclose(sim_mdl));load_system('sm_lib');load_system('nesl_utility');
wf_blks = find_system(sim_mdl, 'SearchDepth', 1, 'ReferenceBlock', 'sm_lib/Frames and Transforms/World Frame');
if isempty(wf_blks)
    wf_blks = find_system(sim_mdl, 'SearchDepth', 1, 'RegExp', 'on', 'Name', 'World.*');
end
wf_blk = wf_blks{1};
ph_wf = get_param(wf_blk, 'PortHandles');

% Cam bien DANH GIA ONLY (TCP & IMU) - KHONG NOI VAO BO DIEU KHIEN
tcp_src_port = attach_offset_frame(sim_mdl, 'but_long_thu_phap', 'T_Brush_Tip', 'Brush_Tip_Port', [0 113 0], [460, 260, 500, 300]);
tcp_sns = [sim_mdl '/TCP_Transform_Sensor'];
add_block('sm_lib/Frames and Transforms/Transform Sensor', tcp_sns, 'Position', [1320, 240, 1365, 300]);
set_enum_safe(tcp_sns, 'MeasurementFrame', {'World'});
set_param(tcp_sns, 'SenseX', 'on', 'SenseY', 'on', 'SenseZ', 'on');
ph_tcp = get_param(tcp_sns, 'PortHandles');
add_line(sim_mdl, ph_wf.RConn(1), ph_tcp.LConn(1), 'autorouting', 'on');
add_line(sim_mdl, tcp_src_port, ph_tcp.RConn(1), 'autorouting', 'on');

% 3. Map 6 Revolute Joint [J1..J6]
rev_blks = find_system(sim_mdl, 'SearchDepth', 1, 'ReferenceBlock', 'sm_lib/Joints/Revolute Joint');
if numel(rev_blks) ~= 6
    error('Ky vong 6 Revolute Joint, tim thay %d.', numel(rev_blks));
end
rev_by_smi = containers.Map('KeyType', 'double', 'ValueType', 'char');
for k = 1:numel(rev_blks)
    ptv = get_param(rev_blks{k}, 'PositionTargetValue');
    tok = regexp(ptv, 'RevoluteJoint\((\d+)\)', 'tokens', 'once');
    rev_by_smi(str2double(tok{1})) = rev_blks{k};
end

joint_paths = cell(6, 1);
for j = 1:6
    sidx = joint_smi_idx_local(j);
    joint_paths{j} = rev_by_smi(sidx);
    jb = joint_paths{j};
    set_enum_safe(jb, 'TorqueActuationMode', {'InputTorque'});
    set_enum_safe(jb, 'MotionActuationMode', {'ComputedMotion'});
    set_param(jb, 'SensePosition', 'on', 'SenseVelocity', 'on', ...
        'PositionTargetSpecify', 'on', 'PositionTargetPriority', 'High', ...
        'PositionTargetValue', sprintf('q_sim_init_deg(%d)', j), 'PositionTargetValueUnits', 'deg', ...
        'VelocityTargetSpecify', 'on', 'VelocityTargetPriority', 'High', ...
        'VelocityTargetValue', '0', 'VelocityTargetValueUnits', 'deg/s');
end

solver_blk = find_system(sim_mdl, 'SearchDepth', 1, 'ReferenceBlock', 'nesl_utility/Solver Configuration');
if isempty(solver_blk)
    solver_blk = find_system(sim_mdl, 'SearchDepth', 1, 'RegExp', 'on', 'Name', 'Solver.*');
end
set_param(solver_blk{1}, 'UseLocalSolver', 'off');
set_param(sim_mdl, 'SolverType', 'Variable-step', 'Solver', 'ode23t', ...
    'MaxStep', '0.00005', 'RelTol', '1e-4', 'AbsTol', '1e-6', 'StopTime', 'T_SIM');

mux_tcp = [sim_mdl '/Mux_TCP'];
add_block('simulink/Signal Routing/Mux', mux_tcp, 'Inputs', '3', 'Position', [1490, 235, 1495, 305]);
add_tw(sim_mdl, 'Log_TCP_XYZ', 'log_tcp_xyz', 'Mux_TCP/1', [1545, 255, 1625, 285]);
for ax = 1:3
    psc = [sim_mdl sprintf('/PS_TCP_%d', ax)];
    add_block('nesl_utility/PS-Simulink Converter', psc, 'Unit', 'm', 'Position', [1415, 225 + 24*ax, 1445, 245 + 24*ax]);
    ph_psc = get_param(psc, 'PortHandles');
    add_line(sim_mdl, ph_tcp.RConn(ax + 1), ph_psc.LConn(1), 'autorouting', 'on');
    add_line(sim_mdl, ph_psc.Outport(1), get_param(mux_tcp, 'PortHandles').Inport(ax), 'autorouting', 'on');
end

demux_tau = [sim_mdl '/Demux_tau_joint'];
mux_qsim  = [sim_mdl '/Mux_q_sim'];
mux_wsim  = [sim_mdl '/Mux_w_sim'];
add_block('simulink/Signal Routing/Demux', demux_tau, 'Outputs', '6', 'Position', [1180, 520, 1185, 680]);
add_block('simulink/Signal Routing/Mux',   mux_qsim,  'Inputs',  '6', 'Position', [1460, 500, 1465, 640]);
add_block('simulink/Signal Routing/Mux',   mux_wsim,  'Inputs',  '6', 'Position', [1460, 670, 1465, 810]);
ph_dtau = get_param(demux_tau, 'PortHandles');
ph_mqs  = get_param(mux_qsim,  'PortHandles');
ph_mws  = get_param(mux_wsim,  'PortHandles');

for k = 1:6
    jb = joint_paths{k};
    ph = get_param(jb, 'PortHandles');
    sp_t = [sim_mdl sprintf('/SP_tau_J%d', k)];
    ps_q = [sim_mdl sprintf('/PS_q_J%d', k)];
    ps_w = [sim_mdl sprintf('/PS_w_J%d', k)];
    add_block('nesl_utility/Simulink-PS Converter', sp_t, 'Unit', 'N*m',   'Position', [1235, 510+25*k, 1265, 528+25*k]);
    set_enum_safe(sp_t, 'FilteringAndDerivatives', {'zero', 'derivatives', 'filter'});
    add_block('nesl_utility/PS-Simulink Converter', ps_q, 'Unit', 'rad',   'Position', [1385, 490+23*k, 1415, 508+23*k]);
    add_block('nesl_utility/PS-Simulink Converter', ps_w, 'Unit', 'rad/s', 'Position', [1385, 660+23*k, 1415, 678+23*k]);
    ph_spt = get_param(sp_t, 'PortHandles'); ph_psq = get_param(ps_q, 'PortHandles'); ph_psw = get_param(ps_w, 'PortHandles');
    add_line(sim_mdl, ph_dtau.Outport(k), ph_spt.Inport(1), 'autorouting', 'on');
    add_line(sim_mdl, ph_spt.RConn(1),    ph.LConn(end),    'autorouting', 'on');
    add_line(sim_mdl, ph.RConn(2),        ph_psq.LConn(1),  'autorouting', 'on');
    add_line(sim_mdl, ph_psq.Outport(1),  ph_mqs.Inport(k), 'autorouting', 'on');
    add_line(sim_mdl, ph.RConn(end),      ph_psw.LConn(1),  'autorouting', 'on');
    add_line(sim_mdl, ph_psw.Outport(1),  ph_mws.Inport(k), 'autorouting', 'on');
end

% 5. Plant dan hoi + Servo dong co
flex_blk = [sim_mdl '/Flex_Transmission_Torque'];
srv_blk  = [sim_mdl '/Servo_Actuator_Motor'];
add_block('simulink/User-Defined Functions/MATLAB Function', flex_blk, 'Position', [960, 585, 1140, 720]);
add_block('simulink/User-Defined Functions/MATLAB Function', srv_blk,  'Position', [825, 455, 955, 575]);
set_ml_func_script(flex_blk, fileread(fullfile(root,'model','flex_transmission_torque_loss.m')));
set_ml_func_script(srv_blk,  fileread(fullfile(root,'model','servo_actuator_motor_loss.m')));

int_wm = [sim_mdl '/Integrator_w_motor'];
int_qm = [sim_mdl '/Integrator_q_motor'];
add_block('simulink/Continuous/Integrator', int_wm, 'InitialCondition', 'zeros(6,1)', 'Position', [990, 495, 1020, 525]);
add_block('simulink/Continuous/Integrator', int_qm, 'InitialCondition', 'delta_eq_0', 'Position', [1050, 495, 1080, 525]);


%% 1. Reference at 1kHz; two independent observable encoder channels.
for pair={'Ref_q_rel','ts_q_ref_rel';'Ref_dq','ts_dq_ref';'Ref_ddq','ts_ddq_ref';'Dist_tau','ts_tau_dist';'Dist_tau_m','ts_tau_dist_m';'Noise_wm','ts_n_wm';'Noise_qm','ts_n_qm';'TCP_Ref','ts_tcp_ref'}.'
 add_fw(sim_mdl,pair{1},pair{2},[100 100 200 125]);
end
add_ml(sim_mdl,'Encoder_1kHz',fileread(fullfile(root,'model','encoder_v2.m')), ...
 {'delta','phase','Ts'},{'delta_v2','phase_v2','Ts_ctrl'});
add_block('simulink/Signal Attributes/Rate Transition',[sim_mdl '/RT_q_m_1kHz'],'OutPortSampleTime','0.001');
add_line(sim_mdl,'Integrator_q_motor/1','RT_q_m_1kHz/1');
add_line(sim_mdl,'RT_q_m_1kHz/1','Encoder_1kHz/1');
add_line(sim_mdl,'Noise_wm/1','Encoder_1kHz/2');add_line(sim_mdl,'Noise_qm/1','Encoder_1kHz/3');
add_delay(sim_mdl,'Encoder_Q_Delay','zeros(6,1)');add_delay(sim_mdl,'Encoder_W_Delay','zeros(6,1)');
add_line(sim_mdl,'Encoder_1kHz/1','Encoder_W_Delay/1');add_line(sim_mdl,'Encoder_1kHz/2','Encoder_Q_Delay/1');
%% 2. Kalman -> state -> LQR, explicit one-cycle state memory.
add_ml(sim_mdl,'Kalman_1kHz',fileread(fullfile(root,'controller','kalman_ports_v2.m')), ...
 {'A','B','C','L'},{'A_v2','B_v2','C_v2','L_v2'});
add_ml(sim_mdl,'LQR_1kHz',fileread(fullfile(root,'controller','LQR_1kHz.m')), ...
 {'K','umax','rate','Ts','dqstep','mode','ff'},{'K_v2','umax_v2','rate_v2','Ts_ctrl','dq_pulse_rad','MODE_CTRL','ff_v2'});
for names={'Xhat_Delay','U_Delay','Ref_Q_Delay','Ref_W_Delay','Actuator_Delay'}
 if strcmp(names{1},'Xhat_Delay'),ic='zeros(6,6)';else,ic='zeros(6,1)';end
 add_delay(sim_mdl,names{1},ic);
end
add_line(sim_mdl,'Ref_q_rel/1','Ref_Q_Delay/1');add_line(sim_mdl,'Ref_dq/1','Ref_W_Delay/1');
for pair={'Encoder_Q_Delay/1','Kalman_1kHz/1';'Encoder_W_Delay/1','Kalman_1kHz/2';'Ref_Q_Delay/1','Kalman_1kHz/3';'Ref_W_Delay/1','Kalman_1kHz/4';'U_Delay/1','Kalman_1kHz/5';'Xhat_Delay/1','Kalman_1kHz/6';'Kalman_1kHz/1','Xhat_Delay/1';'Kalman_1kHz/1','LQR_1kHz/1';'Ref_q_rel/1','LQR_1kHz/2';'U_Delay/1','LQR_1kHz/3';'LQR_1kHz/1','U_Delay/1';'LQR_1kHz/2','Actuator_Delay/1'}.'
 add_line(sim_mdl,pair{1},pair{2},'autorouting','on');
end
add_line(sim_mdl, 'Dist_tau/1',                'Flex_Transmission_Torque/1', 'autorouting', 'on');
add_line(sim_mdl, 'Integrator_q_motor/1',      'Flex_Transmission_Torque/2', 'autorouting', 'on');
add_line(sim_mdl, 'Integrator_w_motor/1',      'Flex_Transmission_Torque/3', 'autorouting', 'on');
add_line(sim_mdl, 'Mux_q_sim/1',               'Flex_Transmission_Torque/4', 'autorouting', 'on');
add_line(sim_mdl, 'Mux_w_sim/1',               'Flex_Transmission_Torque/5', 'autorouting', 'on');
add_line(sim_mdl, 'Flex_Transmission_Torque/1','Demux_tau_joint/1',          'autorouting', 'on');

add_line(sim_mdl, 'Actuator_Delay/1',        'Servo_Actuator_Motor/1',     'autorouting', 'on');
add_line(sim_mdl, 'Ref_dq/1',                  'Servo_Actuator_Motor/2',     'autorouting', 'on');
add_line(sim_mdl, 'Ref_ddq/1',                 'Servo_Actuator_Motor/3',     'autorouting', 'on');
add_line(sim_mdl, 'Integrator_w_motor/1',      'Servo_Actuator_Motor/4',     'autorouting', 'on');
add_line(sim_mdl, 'Integrator_q_motor/1',      'Servo_Actuator_Motor/5',     'autorouting', 'on');
add_line(sim_mdl, 'Flex_Transmission_Torque/2','Servo_Actuator_Motor/6',     'autorouting', 'on');
add_line(sim_mdl, 'Dist_tau_m/1',              'Servo_Actuator_Motor/7',     'autorouting', 'on');

add_line(sim_mdl, 'Servo_Actuator_Motor/1',    'Integrator_w_motor/1',       'autorouting', 'on');
add_line(sim_mdl, 'Integrator_w_motor/1',      'Integrator_q_motor/1',       'autorouting', 'on');


assign_ml_func_params(flex_blk,{'q_sim_init_rad','k_nom','c_nom','backlash_half_rad','backlash_scale','b_load','k_plant_scale','backlash_enable','K1_t','K2_t','K3_t','T1_t','T2_t'});
assign_ml_func_params(srv_blk,{'jm','driver_wn','driver_wn_scale','driver_zeta','G_init','delta_eq_0','tc_m','eta_g','st_ratio','w_s','w_eps','loss_enable'});
%% 6. Signals for evaluation only. No physical q_l/TCP route to Kalman/LQR.
logs={'log_q_l','Mux_q_sim/1';'log_w_l','Mux_w_sim/1';'log_q_m','Integrator_q_motor/1';'log_w_m','Integrator_w_motor/1';'log_u_lqr','LQR_1kHz/1';'log_q_cmd','LQR_1kHz/2';'log_qm_meas','Encoder_1kHz/2';'log_wm_meas','Encoder_1kHz/1';'log_qm_meas_del','Encoder_Q_Delay/1';'log_wm_meas_del','Encoder_W_Delay/1';'log_e_y','Kalman_1kHz/2';'log_x_hat','Kalman_1kHz/1'};
for j=1:size(logs,1),add_tw(sim_mdl,['Log_' logs{j,1}],logs{j,1},logs{j,2},[1800 100+35*j 1900 125+35*j]);end
%% 7. Scopes use branches only; sampled true values are evaluation-only.
add_block('simulink/Signal Attributes/Rate Transition',[sim_mdl '/RT_w_m_1kHz'],'OutPortSampleTime','0.001');add_line(sim_mdl,'Integrator_w_motor/1','RT_w_m_1kHz/1');
add_block('simulink/Math Operations/Subtract',[sim_mdl '/Noise_Q']);add_line(sim_mdl,'Encoder_1kHz/2','Noise_Q/1');add_block('simulink/Sources/Constant',[sim_mdl '/Eval_Q_Initial'],'Value','delta_eq_0','Tag','EVAL_ONLY');
add_block('simulink/Math Operations/Subtract',[sim_mdl '/Eval_Q_Relative'],'Tag','EVAL_ONLY');
add_line(sim_mdl,'RT_q_m_1kHz/1','Eval_Q_Relative/1');add_line(sim_mdl,'Eval_Q_Initial/1','Eval_Q_Relative/2');add_line(sim_mdl,'Eval_Q_Relative/1','Noise_Q/2');
add_block('simulink/Math Operations/Subtract',[sim_mdl '/Noise_W']);add_line(sim_mdl,'Encoder_1kHz/1','Noise_W/1');add_line(sim_mdl,'RT_w_m_1kHz/1','Noise_W/2');
add_block('simulink/Math Operations/Subtract',[sim_mdl '/Error_TCP']);add_line(sim_mdl,'Mux_TCP/1','Error_TCP/1');add_line(sim_mdl,'TCP_Ref/1','Error_TCP/2');
add_block('simulink/Math Operations/Gain',[sim_mdl '/TCP_mm'],'Gain','1000');add_line(sim_mdl,'Error_TCP/1','TCP_mm/1');
scope(sim_mdl,'Scope_Nhieu_Vao_Ra',{'Noise_Q/1','Kalman_1kHz/2','LQR_1kHz/1','Mux_q_sim/1'},{'VAO goc encoder - goc dong co','SAU KALMAN innovation','RA lenh u rad','KET QUA goc khau'});
scope(sim_mdl,'Scope_Van_Toc',{'Noise_W/1','Encoder_W_Delay/1'},{'VAO van toc do - that','Van toc vao LQG sau tre'});
scope(sim_mdl,'Scope_TCP',{'TCP_mm/1'},{'Sai so TCP mm evaluation only'});
pre='v2r=fileparts(fileparts(which(''workspace_v2.m'')));if isempty(v2r),v2r=pwd;if ~isfolder(fullfile(v2r,''controller'')),v2r=fileparts(v2r);end;end;addpath(fullfile(v2r,''controller''),fullfile(v2r,''model''),fullfile(v2r,''sim''),fullfile(v2r,''stm32''),fullfile(v2r,''cad''));';
set_param(sim_mdl,'PreLoadFcn',pre,'InitFcn','workspace_v2;','StopTime','T_SIM','MaxStep','0.00005','ReturnWorkspaceOutputs','on','SimscapeLogType','none');
Simulink.Annotation(sim_mdl,'1 QUY DAO | 2 KALMAN -> LQR 1kHz | 3 SERVO + HAO HUT | 4 SIMSCAPE | 5 ENCODER | 6 LOG | 7 SCOPE');
try,Simulink.BlockDiagram.arrangeSystem(sim_mdl);catch,end
set_param(sim_mdl,'SimulationCommand','update');
assert(numel(find_system(sim_mdl,'Name','IMU_Transform_Sensor'))==0,'Unexpected IMU');
ch=get_param([sim_mdl '/Kalman_1kHz'],'PortConnectivity');names={};for j=1:numel(ch),if ~isempty(ch(j).SrcBlock)&&ch(j).SrcBlock>0,names{end+1}=get_param(ch(j).SrcBlock,'Name');end,end
assert(isequal(names,{'Encoder_Q_Delay','Encoder_W_Delay','Ref_Q_Delay','Ref_W_Delay','U_Delay','Xhat_Delay'}),'Controller isolation failed');
save_system(sim_mdl,fullfile(root,'model',[sim_mdl '.slx']));
end
function add_delay(m,n,ic)
add_block('simulink/Discrete/Unit Delay',[m '/' n],'SampleTime','0.001','InitialCondition',ic);
end
function add_ml(m,n,code,old,new)
for j=1:numel(old),code=regexprep(code,['\<' old{j} '\>'],new{j});end
b=[m '/' n];add_block('simulink/User-Defined Functions/MATLAB Function',b);set_ml_func_script(b,code);assign_ml_func_params(b,new);
end
function scope(m,n,sources,titles)
b=[m '/' n];add_block('simulink/Sinks/Scope',b,'NumInputPorts',num2str(numel(sources)),'Tag','KD_SCOPE');
% Khong dung ScopeConfiguration luc dung mo hinh: no mo cua so Scope va bi treo voi -softwareopengl (Claude 2026-12-13).
% Bo cuc nhieu khung dat qua tham so khoi (khong mo GUI); khong duoc thi bo qua.
try,set_param(b,'LayoutDimensionsString',sprintf('[%d 1]',numel(sources)));catch,end
for j=1:numel(sources),l=add_line(m,sources{j},[n '/' num2str(j)],'autorouting','on');set_param(l,'Name',titles{j});end
end
function src_port = attach_offset_frame(sim_mdl, part_pat, rt_name, port_name, offset_mm, pos_rt)
all_blks = find_system(sim_mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Type', 'Block');
target_blk = '';
for i = 1:numel(all_blks)
    try
        fn = get_param(all_blks{i}, 'ExtGeomFileName');
        if contains(fn, part_pat, 'IgnoreCase', true), target_blk = all_blks{i}; break; end
    catch
    end
end
parent_sys = get_param(target_blk, 'Parent');
rt_blk = [parent_sys '/' rt_name];
add_block('sm_lib/Frames and Transforms/Rigid Transform', rt_blk, 'Position', pos_rt);
set_enum_safe(rt_blk, 'RotationMethod', {'None'});
set_enum_safe(rt_blk, 'TranslationMethod', {'Cartesian'});
set_param(rt_blk, 'TranslationCartesianOffset', sprintf('[%g %g %g]', offset_mm(1), offset_mm(2), offset_mm(3)), ...
    'TranslationCartesianOffsetUnits', 'mm');
ph_t = get_param(target_blk, 'PortHandles'); ph_rt = get_param(rt_blk, 'PortHandles');
add_line(parent_sys, ph_t.RConn(1), ph_rt.LConn(1), 'autorouting', 'on');
if strcmp(parent_sys, sim_mdl)
    src_port = ph_rt.RConn(1);
else
    p_blk = [parent_sys '/' port_name];
    add_block('built-in/PMIOPort', p_blk, 'Position', [pos_rt(3)+60, pos_rt(2)+12, pos_rt(3)+90, pos_rt(2)+28]);
    set_param(p_blk, 'Side', 'Right');
    ph_p = get_param(p_blk, 'PortHandles');
    add_line(parent_sys, ph_rt.RConn(1), ph_p.RConn(1), 'autorouting', 'on');
    src_port = get_param(parent_sys, 'PortHandles').RConn(end);
end
end

function add_fw(mdl, name, varname, pos)
add_block('simulink/Sources/From Workspace', [mdl '/' name], 'VariableName', varname, 'SampleTime', '0.001', 'Position', pos);
end

function add_tw(mdl, name, varname, src_port, pos)
add_block('simulink/Sinks/To Workspace', [mdl '/' name], 'VariableName', varname, 'SaveFormat', 'Timeseries', 'SampleTime', '0.001', 'Position', pos);
add_line(mdl, src_port, [name '/1'], 'autorouting', 'on');
end

function set_enum_safe(blk, paramName, candidates)
op = get_param(blk, 'ObjectParameters');
if isfield(op, paramName) && isfield(op.(paramName), 'Enum')
    enums = op.(paramName).Enum;
    for ii = 1:numel(candidates)
        if any(strcmp(enums, candidates{ii})), set_param(blk, paramName, candidates{ii}); return; end
    end
end
set_param(blk, paramName, candidates{1});
end

function set_ml_func_script(blk, code_str)
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = code_str;
end

function assign_ml_func_params(blk, pnames)
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
orig = ch.Script;
for i = 1:numel(pnames)
    d = ch.find('-isa', 'Stateflow.Data', 'Name', pnames{i});
    if ~isempty(d), d.Scope = 'Parameter'; end
end
if ~strcmp(ch.Script, orig), ch.Script = orig; end
for i = 1:numel(pnames)
    d = ch.find('-isa', 'Stateflow.Data', 'Name', pnames{i});
    assert(~isempty(d) && strcmp(d.Scope, 'Parameter'), 'Tham so %s tai %s chua Scope=Parameter.', pnames{i}, blk);
end
end

