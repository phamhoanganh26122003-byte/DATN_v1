function p = b1_tham_so_robot()
% BUOC 1 - Tham so robot 6 bac (v461). Khong co IMU: bo dieu khien chi dung GOC + VAN TOC tu encoder dong co.
p.Ts    = 1e-3;                                         % chu ky dieu khien 1 ms
p.a     = [0.055 0.330 0 0 0 0];                        % DH a (m)
p.d     = [0.134 0 0 0.373 0 0.258];                    % DH d (m)
p.alpha = [90 0 90 -90 90 0]*pi/180;                    % DH alpha
p.m     = [7.5041 1.0470 4.7463 2.3141 1.0767 0.0409];  % khoi luong khau (kg, CAD)
p.Jm    = [0.018050 0.346920 0.597000 0.056628 0.022932 0.000028]; % quan tinh truyen dong quy ve khau (kg.m2)
p.b     = [1.850 4.200 3.100 0.680 0.320 0.015];        % ma sat nhot (Nm.s/rad)
p.fc    = [0.480 1.850 1.420 0.360 0.240 0.012];        % ma sat kho (Nm)
p.kk    = [18000 12000 3966.41 4000 2500 20];           % do cung khop (Nm/rad)
p.cc    = [9.50 14.00 2.6620 3.20 0.75 0.005];          % giam chan khop (Nm.s/rad)
% Driver HBS57 (vong kin vi tri) = khau bac 2. K2..K5 chinh theo log robot that 23/12/2026.
p.wn    = [550 430 430 530 530 360];                    % rad/s
p.zz    = [0.78 0.75 0.75 0.80 0.80 0.82];
p.tre_ms= [18 3 3 3 3 19];                              % tre lenh -> encoder, DO TREN ROBOT THAT 23/12/2026
p.tre_tinh_toan_s = 0.00048;                            % tre tinh toan trong 1 chu ky
% Xung va encoder
p.i     = [18 70 100 33 21 1];                          % ti so truyen
p.ppr   = 4000;                                         % xung/vong dong co = dem encoder/vong
p.dq    = 2*pi./(p.ppr*p.i);                            % rad khau / 1 buoc
% Gioi han xung bu u (chi siet, khong noi)
p.u_toc_do = [2 4 5 4 4 1];                             % buoc/ms = kha nang bo phat xung bu
p.u_max    = [40 120 160 30 30 0];                      % buoc; K6 khong bu (1 buoc = 1,57 mrad)
p.hyst     = 0.55;                                      % buoc: u lech qua muc nay moi doi xung bu
% Trong so
p.rw = [2 1 0.8 1.5 1 1]; p.q_load = 1.0; p.q_motor = 1e-3;  % LQR, rw tung khop
p.he_so_tau = [0.4 0.9 0.8 0.6 0.8 0];                  % phan bu truc tiep mo-men quy dao (1 = het lech tinh)
p.he_so_ma_sat = 0.7;                                   % phan ma sat kho dua vao tau
% g(q) - g(HOME) ~ G_tt*(q - HOME) (Nm/rad), khop tren duong HOME -> viet -> HOME (Python: lqg_rung_khau.G_TRONG_LUC)
p.G_tt = [0 0 0 0 0 0; 0 -25.2634 2.1372 0.0724 1.5425 0; 0 1.6699 2.4561 0.0966 1.3655 0;
          0 0.2001 0.2694 -0.8842 -0.0333 0; 0 0.7607 0.7733 -0.0968 0.7913 0; 0 0 0 0 0 0];
p.w_luc = 0.01; p.he_so_hc = 0.25; p.loc_cham_hz = 1.0; % Kalman
p.q_tk = [-4.28 72.48 -15.82 7.35 -72.24 -7.57]*pi/180; % tu the thiet ke (giua vung viet)
% Tam khoi luong va quan tinh khau (CAD, truc Y len) -> doi sang he DH
p.com_cad = [0.023120 0.099119 -0.021011; 0.010577 0.147507 0.006000; 0.067238 0.000006 0.008254;
             0.190041 0.000365 -0.043533; 0.060989 -0.058225 0.010237; 0 -0.045 0];
p.I_cad   = [0.062084 0.064367 0.030068; 0.017229 0.000971 0.018175; 0.011400 0.038577 0.030496;
             0.005932 0.008860 0.004335; 0.001480 0.001516 0.001709; 0.000025 0.000005 0.000025];
R0 = [1 0 0; 0 0 -1; 0 1 0];
T  = b2_dong_hoc(p, [0 84.2725 -12.2725 0 -72 0]*pi/180);
for j = 1:6
    Rj = T(1:3,1:3,j+1);
    p.com{j} = Rj.'*(T(1:3,4,j) + R0*p.com_cad(j,:).' - T(1:3,4,j+1));
    p.I{j}   = Rj.'*(R0*diag(p.I_cad(j,:))*R0.')*Rj;
end
end
