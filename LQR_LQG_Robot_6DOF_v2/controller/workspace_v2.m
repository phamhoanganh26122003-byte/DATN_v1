% Safe InitFcn script; no clear, no automatic design/build/recursive simulation.
V2_ROOT=fileparts(fileparts(mfilename('fullpath')));
for v2n={'controller','model','sim','stm32','cad'},addpath(fullfile(V2_ROOT,v2n{1}));end
if ~exist('P_V2','var'),P_V2=robot_params_v2;end
if ~exist('DESIGN_V2','var')
 v2_mf=fullfile(V2_ROOT,'controller','thiet_ke_v2.mat');v2_tf=fullfile(V2_ROOT,'controller','thiet_ke_lqg_v2.m');
 v2_pf=fullfile(V2_ROOT,'controller','robot_params_v2.m');v2_jf=fullfile(V2_ROOT,'model','params_losses_M2026.json');
 if ~isfile(v2_mf) || dir(v2_tf).datenum>dir(v2_mf).datenum || dir(v2_pf).datenum>dir(v2_mf).datenum || dir(v2_jf).datenum>dir(v2_mf).datenum
  DESIGN_V2=thiet_ke_lqg_v2;
 else
  v2d=load(v2_mf,'D');DESIGN_V2=v2d.D;
 end
end
if ~exist('KIN_V2','var'),v2f=getenv('V2_QUY_DAO');if isempty(v2f)||~isfile(v2f),v2f=fullfile(V2_ROOT,'sim','kin_chu_c.mat');end;v2k=load(v2f,'kin');KIN_V2=v2k.kin;end
if ~exist('MODE_CTRL','var'),MODE_CTRL=1;end
if ~exist('LOSS_LEVEL','var'),LOSS_LEVEL='nom';end
if ~exist('V2_MICROSTEP','var'),V2_MICROSTEP=1;end
run(fullfile(V2_ROOT,'cad','robot_v2_DataFile.m'));
q_init_rad=KIN_V2.q_ref(1,:).';q_init_est_rad=q_init_rad;
patterns={'de_robot','hop_so_khau_2','hop_so_khau_3','hop_so_khau_4','hop_so_khau_5','dc_khau_6'};
joint_smi_idx=zeros(6,1);q_sim_init_deg=zeros(6,1);
for j=1:6
 ids=arrayfun(@(v)contains(char(v.ID),patterns{j}),smiData.RevoluteJoint);ii=find(ids);assert(numel(ii)==1,'Ambiguous imported joint J%d',j);joint_smi_idx(j)=ii;
 q_sim_init_deg(j)=smiData.RevoluteJoint(ii).Rz.Pos+rad2deg(q_init_rad(j)-P_V2.q_dh_cad0_rad(j));
end
q_sim_init_rad=deg2rad(q_sim_init_deg);[~,G_init]=compute_robot_M_G(q_init_rad,P_V2);
Ts_ctrl=P_V2.ts;ratios=P_V2.ratios;jm=P_V2.jm;k_nom=P_V2.k_nom;c_nom=P_V2.c_nom;b_load=P_V2.b_load;
driver_wn=P_V2.driver_wn;driver_zeta=P_V2.driver_zeta;driver_wn_scale=1;
backlash_scale=1;k_plant_scale=1;backlash_enable=1;
load_losses_into_base(fullfile(V2_ROOT,'model','params_losses_M2026.json'),LOSS_LEVEL);
% Bien do bu theo chieu u_ff: mac dinh tu thong so vat ly = nua khe ro + Tc/K1 (khong chinh theo ket qua mo phong)
if ~exist('FF_V2','var'),ff_v2=backlash_half_rad(:)+tc_m(:)./K1_t(:);else,ff_v2=FF_V2(:);end
A_v2=DESIGN_V2.A;B_v2=DESIGN_V2.B;C_v2=DESIGN_V2.C;L_v2=DESIGN_V2.L;K_v2=DESIGN_V2.K;
umax_v2=P_V2.du_max_rad;rate_v2=P_V2.dudot_max_rad_s;delta_v2=P_V2.delta_theta;phase_v2=[.13;.57;.29;.81;.44;.66];
dq_pulse_rad=2*pi./(400*V2_MICROSTEP*ratios);
t=KIN_V2.t_grid(:);n=numel(t);T_SIM=t(end);
assert(size(KIN_V2.q_ref,1)==n && size(KIN_V2.p_nom_W_tr,1)==n,'Trajectory length mismatch');
ts_q_ref_rel=timeseries(KIN_V2.q_ref-q_init_rad.',t);ts_dq_ref=timeseries(KIN_V2.dq_ref,t);ts_ddq_ref=timeseries(KIN_V2.ddq_ref,t);
ts_tau_dist=timeseries(zeros(n,6),t);ts_tau_dist_m=timeseries(zeros(n,6),t);
ts_n_wm=timeseries(zeros(n,6),t);ts_n_qm=timeseries(zeros(n,6),t);
ts_tcp_ref=timeseries(KIN_V2.p_nom_W_tr,t);
% Quantization noise arises in encoder_v2, not independent additive Gaussian noise.
