function [xh,e]=kalman_ports_v2(yq,yw,qr_old,vr_old,u_old,x_old,A,B,C,L)
%#codegen
[xh,e]=Kalman_1kHz(yq-qr_old,yw-vr_old,u_old,x_old,A,B,C,L);
end
