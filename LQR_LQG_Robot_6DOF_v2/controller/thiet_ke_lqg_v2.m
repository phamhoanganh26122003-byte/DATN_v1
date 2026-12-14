function D=thiet_ke_lqg_v2()
% Fixed per-joint 6-state design. No claims until coupled 72-case audit.
root=fileparts(fileparts(mfilename('fullpath')));p=robot_params_v2;
s=load(fullfile(root,'sim','kin_chu_c.mat'),'kin');idx=find(s.kin.pen_down_1k);q=s.kin.q_ref(idx(round((numel(idx)+1)/2)),:).';
[M,~]=compute_robot_M_G(q,p);G=zeros(6);h=1e-5;
for j=1:6,v=zeros(6,1);v(j)=h;[~,a]=compute_robot_M_G(q+v,p);[~,b]=compute_robot_M_G(q-v,p);G(:,j)=(a-b)/(2*h);end
A=zeros(6,6,6);B=zeros(6,6);C=zeros(2,6,6);K=zeros(1,6,6);L=zeros(6,2,6);
for j=1:6
 m=M(j,j);w=p.driver_wn(j);km=p.k_nom(j);cm=p.c_nom(j);jm=p.jm(j);
 ac=[0 0 1 0 0;0 0 0 1 0;-(w*w+km/jm) km/jm -(2*p.driver_zeta(j)*w+cm/jm) cm/jm 0;km/m -(km+G(j,j))/m cm/m -(cm+p.b_load(j))/m 1;0 0 0 0 -2*pi];
 z=expm([ac,[0;0;w*w;0;0];zeros(1,6)]*p.ts);a=[z(1:5,:);zeros(1,6)];b=[zeros(5,1);1];c=[1 0 0 0 0 0;0 0 1 0 0 0];
 twist=[1;-1;0;0;0;0];Q=10000*(twist*twist')+diag([0 100 .01 1 0 0]);R=6400;
 k=dlqr(a,b,Q,R);
 % d is load angular acceleration; AR1 time 1/(2pi) s. Assumed driving variance.
 W=diag([1e-15 1e-15 1e-8 1e-6 (.05/m)^2 1e-18]);V=diag([p.sig_q(j)^2 (10*p.sig_w(j))^2]); % van toc sai phan dem: giam tin x10 de bot nhieu vao lenh u (giam xung thua)
 pp=dare(a',c',W,V);l=pp*c'/(c*pp*c'+V);
 A(:,:,j)=a;B(:,j)=b;C(:,:,j)=c;K(:,:,j)=k;L(:,:,j)=l;
end
D=struct('A',A,'B',B,'C',C,'K',K,'L',L,'q_design',q,'Ts',p.ts,'accepted',false, ...
 'note','Candidate only; 72 coupled mass/delay cases NOT yet tested. Encoder angle/rate noise is temporally correlated; diagonal V is an approximation.');
od=getenv('V2_RUN_DIR');if isempty(od),od=fullfile(root,'results',[char(datetime('now','Format','yyyyMMdd_HHmmss')) '_design']);if ~isfolder(od),mkdir(od);end,end
T=audit_72_v2(D,od);D.accepted=all(T.stable);D.audit=T;D.note='72 predefined coupled linear cases passed only if accepted=true; H2 white-surrogate only, not Simscape or real robot proof.';
save(fullfile(root,'controller','thiet_ke_v2.mat'),'D');
fid=fopen(fullfile(od,'gain_table.txt'),'w');for j=1:6,fprintf(fid,'J%d K=%s L=%s\n',j,mat2str(K(:,:,j),10),mat2str(L(:,:,j),10));end;fclose(fid);
end
