function [xh,innovation]=Kalman_1kHz(yq,yw,u_prev,x_prev,A,B,C,L)
%#codegen
% Explicit state passed by Unit Delay; ONLY encoder observations enter.
% yq/yw are reference-relative, sensor delayed; six independent 6-state filters.
xh=zeros(6,6);innovation=zeros(2,6);
for j=1:6
 aj=A(:,:,j);bj=B(:,j);cj=C(:,:,j);lj=L(:,:,j);
 e=[yq(j);yw(j)]-cj*x_prev(:,j);
 xh(:,j)=aj*(x_prev(:,j)+lj*e)+bj*u_prev(j);innovation(:,j)=e;
end
end
