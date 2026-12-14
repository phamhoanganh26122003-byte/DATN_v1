function p=robot_params_v2()
root=fileparts(fileparts(mfilename('fullpath')));
s=load(fullfile(root,'cad','physics_M2026.mat'),'physics');p=s.physics;
fields=fieldnames(p);for k=1:numel(fields),if isnumeric(p.(fields{k})),p.(fields{k})=double(p.(fields{k}));end,end
for n={'ratios','jm','k_nom','c_nom','b_load','driver_wn','driver_zeta','q_dh_cad0_rad','du_max_rad','dudot_max_rad_s','backlash_half_rad','jr_plus_gb'},p.(n{1})=p.(n{1})(:);end
for n={'g_world','p_imu_cad0','p_tcp_cad0'},p.(n{1})=p.(n{1})(:);end
ln=fieldnames(p.links);for k=1:numel(ln),p.links.(ln{k}).com_world0_m=p.links.(ln{k}).com_world0_m(:);end
p.ratios=[18;70;100;33;21;1];   % J4=33, J5=21, J6=1 truyen truc tiep (khop phan cung that va giao dien Python)
p.jm=p.jr_plus_gb.*p.ratios.^2;   % quan tinh dong co quy ve khau = (roto + dau vao hop so)*N^2; J6: N=1 -> 4.8e-5 (roto + khop noi, gia dinh)
p.backlash_half_rad(6)=0;          % J6 khong hop so -> khong do ro hop so
p.enc_cpr_motor=4000;p.encoder_counting='4000 effective counts/rev AFTER x4, assumed';
p.ts=.001;p.driver_wn_scale=1;p.steps_per_motor_rev=400;p.microstep_factor=1;
p.dq_pulse_rad=2*pi./(400*p.ratios);p.delta_theta=2*pi./(4000*p.ratios);
p.sig_q=p.delta_theta/sqrt(12);p.sig_w=p.delta_theta/(p.ts*sqrt(6));
p.mass_note='Weighed component masses; CAD COM retained and inertia scaled. No true COM/inertia measurements.';
assert(abs(p.total_mass_kg-18.1066023377)<.01,'M2026 mass mismatch');
end
