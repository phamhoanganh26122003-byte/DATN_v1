function T=audit_72_v2(D,outdir,poses_deg)
% poses_deg (tuy chon, 6x6 do): kiem tra tai tu the khac (vd. tu the cua quy dao moi nap).
% Predeclared validation grid, NOT holdout. No saturation/backlash in linear H2.
p=robot_params_v2;if nargin<3||isempty(poses_deg),poses_deg=p.workspace_poses_deg;end;ac=zeros(36);bc=zeros(36,6);cc=zeros(12,36);kc=zeros(6,36);lc=zeros(36,12);
for j=1:6,i=(j-1)*6+(1:6);o=(j-1)*2+(1:2);ac(i,i)=D.A(:,:,j);bc(i,j)=D.B(:,j);cc(o,i)=D.C(:,:,j);kc(j,i)=D.K(:,:,j);lc(i,o)=D.L(:,:,j);end
rows={};
for pose=1:size(poses_deg,1)
 q=deg2rad(poses_deg(pose,:)).';
 for mass=[.8 1 1.2]
  [ap,bp,ep,cq,cw,z]=linear_plant_v2(p,q,mass);cp=zeros(12,30);sig=zeros(12,1);
  for j=1:6,cp(2*j-1,:)=cq(j,:);cp(2*j,:)=cw(j,:);sig(2*j-1)=p.sig_q(j);sig(2*j)=p.sig_w(j);end
  for delay=0:3
   n=30+36+6+max(delay,1)*12;ix=1:30;io=31:66;iu=67:72;ih=73:n;
   ym=zeros(12,n);if delay==0,ym(:,ix)=cp;else,ym(:,ih((delay-1)*12+(1:12)))=eye(12);end
   H=zeros(36,n);H(:,io)=ac*(eye(36)-lc*cc);H(:,iu)=bc;H=H+ac*lc*ym;U=-kc*H;
   F=zeros(n);F(ix,ix)=ap;F(ix,:)=F(ix,:)+bp*U;F(io,:)=H;F(iu,:)=U;
   F(ih(1:12),ix)=cp;if numel(ih)>12,F(ih(13:end),ih(1:end-12))=eye(numel(ih)-12);end
   N=ac*lc*diag(sig);G=zeros(n,18);G(ix,1:6)=ep;G(ix,7:18)=-bp*kc*N;G(io,7:18)=N;G(iu,7:18)=-kc*N;
   rho=max(abs(eig(F)));h2=inf;
   if rho<1,P=dlyap(F,G*G');Z=zeros(3,n);Z(:,ix)=z;h2=sqrt(max(0,trace(Z*P*Z')));end
   rows(end+1,:)={pose,mass,delay,rho,h2,rho<1}; %#ok<AGROW>
  end
 end
end
T=cell2table(rows,'VariableNames',{'pose','mass_scale','sensor_delay_ms','rho','H2_TCP_mm','stable'});
writetable(T,fullfile(outdir,'audit_72.csv'));
fid=fopen(fullfile(outdir,'audit_notes.txt'),'w');fprintf(fid,'72 predefined coupled cases, 1ms actuator delay, nominal observer 1ms sensor alignment. H2: discrete unit-white torque Nm/sample and white encoder surrogate. Count-difference noise is correlated; H2 is not a calibrated physical RMS. Historical S2=0.049 and FULL30=0.059 mm cannot be compared quantitatively without identical excitation definitions. Stable: %d/72; worst rho %.9f. No tuning on these results is called holdout.\n',sum(T.stable),max(T.rho));fclose(fid);
end
