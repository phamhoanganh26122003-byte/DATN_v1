function [u,qcmd]=LQR_1kHz(xhat,qref,u_prev,K,umax,rate,Ts,dqstep,mode,ff)
%#codegen
% mode 0: khong bu | 1: LQG | 2: LQG + bu theo chieu chuyen dong (u_ff).
% u_ff = ff.*tanh(dq_ref/0.002): bu do ro + do vong ma sat, dau theo chieu van toc dat (Claude 2026-12-13).
% LQR dieu chinh quanh quy dao da dich u_ff: v = -K*(xhat - xs) + u_ff, xs = trang thai can bang khi lenh lech u_ff.
% Bo luong tu CO TRE 0.75 xung: chi doi so xung khi lenh lech > 0.75 xung so voi xung dang giu.
persistent nhold qprev
if isempty(qprev),qprev=qref(:);end
dqr=(qref(:)-qprev)/Ts;qprev=qref(:);
uff=zeros(6,1);if mode>1.5,uff=ff(:).*tanh(dqr/0.002);end
u=zeros(6,1);
for j=1:6
 v=0;
 if mode>0.5,xs=[uff(j);uff(j);0;0;0;uff(j)];v=-K(:,:,j)*(xhat(:,j)-xs)+uff(j);end
 u(j)=min(max(u_prev(j)+min(max(v-u_prev(j),-rate(j)*Ts),rate(j)*Ts),-umax(j)),umax(j));
end
target=(qref(:)+u)./dqstep(:);
if isempty(nhold),nhold=round(target);end
for j=1:6
 if abs(target(j)-nhold(j))>0.75,nhold(j)=round(target(j));end
end
qcmd=nhold.*dqstep(:);
end
