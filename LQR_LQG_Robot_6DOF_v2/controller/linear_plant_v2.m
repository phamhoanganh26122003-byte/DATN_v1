function [A,B,E,Cq,Cw,Z]=linear_plant_v2(p,q,mass)
if nargin<3,mass=1;end
[M,~]=compute_robot_M_G(q,p);M=M*mass;G=zeros(6);h=1e-5;
for j=1:6,v=zeros(6,1);v(j)=h;[~,a]=compute_robot_M_G(q+v,p);[~,b]=compute_robot_M_G(q-v,p);G(:,j)=mass*(a-b)/(2*h);end
Ji=diag(1./p.jm);Mi=M\eye(6);K=diag(p.k_nom);C=diag(p.c_nom);W=diag(p.driver_wn.^2);D=diag(2*p.driver_zeta.*p.driver_wn);
a=zeros(24);a(1:6,13:18)=eye(6);a(7:12,19:24)=eye(6);
a(13:18,1:6)=-W-Ji*K;a(13:18,7:12)=Ji*K;a(13:18,13:18)=-D-Ji*C;a(13:18,19:24)=Ji*C;
a(19:24,1:6)=Mi*K;a(19:24,7:12)=-Mi*(K+G);a(19:24,13:18)=Mi*C;a(19:24,19:24)=-Mi*(C+diag(p.b_load));
b=zeros(24,6);b(13:18,:)=W;e=zeros(24,6);e(19:24,:)=Mi;
z=expm([a,b,e;zeros(12,36)]*p.ts);
A=zeros(30);A(1:24,:)=z(1:24,1:30);B=[zeros(24,6);eye(6)];E=[z(1:24,31:36);zeros(6)];
Cq=[eye(6),zeros(6,24)];Cw=[zeros(6,12),eye(6),zeros(6,12)];
[~,~,~,~,~,J]=compute_robot_kinematics(q,p);Z=[zeros(3,6),1000*J,zeros(3,18)];
end
