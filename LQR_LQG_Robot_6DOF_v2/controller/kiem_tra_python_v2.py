"""Independent numeric cross-check. Never starts MATLAB. Not a Simscape validation."""
from pathlib import Path
import os,sys,json
for v in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS']:os.environ[v]='1'
try:
 import numpy as np
 from scipy.io import loadmat,savemat
 from scipy.linalg import expm,solve_discrete_are,solve_discrete_lyapunov
except ImportError as exc:
 raise SystemExit('Thieu thu vien Python (numpy, scipy). Hay cai dat bang lenh: pip install -r requirements.txt') from exc
root=Path(__file__).resolve().parents[1];p=loadmat(root/'cad/physics_M2026.mat',simplify_cells=True)['physics']
def vec(x):return np.asarray(x,dtype=float).reshape(-1)
p['ratios']=np.array([18,70,100,33,21,1.]);p['jm']=np.asarray(p['jr_plus_gb'],float).reshape(-1)*p['ratios']**2   # giong robot_params_v2.m: J4=33, J5=21, J6=1
q0=vec(p['q_dh_cad0_rad']);Ts=.001
jm=vec(p['jm']);kk=vec(p['k_nom']);cc=vec(p['c_nom']);bl=vec(p['b_load']);wn=vec(p['driver_wn']);zz=vec(p['driver_zeta']);delta=2*np.pi/(4000*vec(p['ratios']))
def rot(u,t):
 u=vec(u);u=u/np.linalg.norm(u);a,b,c=u;K=np.array([[0,-c,b],[c,0,-a],[-b,a,0]]);return np.eye(3)+np.sin(t)*K+(1-np.cos(t))*(K@K)
def geo(q):
 R=np.eye(3);t=np.zeros(3);pts=[];axes=[];com=[];Is=[]
 for j in range(6):
  pj=R@p['joint_points_cad0'][j]+t;aj=R@p['joint_axes_cad0'][j];aj/=np.linalg.norm(aj);pts.append(pj);axes.append(aj)
  dr=rot(aj,q[j]-q0[j]);R=dr@R;t=pj+dr@(t-pj);ld=p['links'][f'Link{j+1}'];com.append(R@vec(ld['com_world0_m'])+t);Is.append(R@ld['inertia_world0_kgm2']@R.T)
 tcp=R@vec(p['p_tcp_cad0'])+t;J=np.column_stack([np.cross(axes[j],tcp-pts[j]) for j in range(6)])
 return np.array(pts),np.array(axes),com,Is,J
def mg(q):
 pts,ax,com,Is,J=geo(q);M=np.zeros((6,6));G=np.zeros(6)
 for i in range(6):
  mass=p['links'][f'Link{i+1}']['mass_kg'];jv=np.zeros((3,6));jw=jv.copy()
  for j in range(i+1):jv[:,j]=np.cross(ax[j],com[i]-pts[j]);jw[:,j]=ax[j]
  M+=mass*jv.T@jv+jw.T@Is[i]@jw;G-=mass*jv.T@vec(p['g_world'])
 return (M+M.T)/2,G
kin=loadmat(root/'sim/kin_chu_c.mat',simplify_cells=True)['kin'];idx=np.flatnonzero(kin['pen_down_1k']);q=kin['q_ref'][idx[int(np.floor((len(idx)+1)/2+.5))-1]]
M,_=mg(q);G=np.column_stack([(mg(q+np.eye(6)[j]*1e-5)[1]-mg(q-np.eye(6)[j]*1e-5)[1])/2e-5 for j in range(6)])
A=np.zeros((6,6,6));B=np.zeros((6,6));C=np.zeros((2,6,6));K=np.zeros((1,6,6));L=np.zeros((6,2,6))
for j in range(6):
 m=M[j,j];w=wn[j];k=kk[j];c=cc[j];ji=jm[j]
 ac=np.array([[0,0,1,0,0],[0,0,0,1,0],[-w*w-k/ji,k/ji,-2*zz[j]*w-c/ji,c/ji,0],[k/m,-(k+G[j,j])/m,c/m,-(c+bl[j])/m,1],[0,0,0,0,-2*np.pi]])
 aug=np.zeros((6,6));aug[:5,:5]=ac;aug[2,5]=w*w;z=expm(aug*Ts);a=np.zeros((6,6));a[:5]=z[:5];b=np.array([0,0,0,0,0,1.])[:,None];c=np.array([[1,0,0,0,0,0],[0,0,1,0,0,0.]])
 tw=np.array([1,-1,0,0,0,0.]);Q=10000*np.outer(tw,tw)+np.diag([0,100,.01,1,0,0]);R=np.array([[float(os.environ.get('V2_R','6400'))]])
 pp=solve_discrete_are(a,b,Q,R);k=np.linalg.solve(R+b.T@pp@b,b.T@pp@a)
 W=np.diag([1e-15,1e-15,1e-8,1e-6,(.05/m)**2,1e-18]);V=np.diag([(delta[j]/np.sqrt(12))**2,(delta[j]/(Ts*np.sqrt(6)))**2]);pp=solve_discrete_are(a.T,c.T,W,V);l=np.linalg.solve(c@pp@c.T+V,c@pp).T
 A[:,:,j]=a;B[:,j]=b[:,0];C[:,:,j]=c;K[:,:,j]=k;L[:,:,j]=l
q_design=q.copy()
AC=np.zeros((36,36));BC=np.zeros((36,6));CC=np.zeros((12,36));KC=np.zeros((6,36));LC=np.zeros((36,12))
for j in range(6):
 ix=slice(j*6,(j+1)*6);iy=slice(j*2,(j+1)*2);AC[ix,ix]=A[:,:,j];BC[ix,j]=B[:,j];CC[iy,ix]=C[:,:,j];KC[j,ix]=K[0,:,j];LC[ix,iy]=L[:,:,j]
def plant(q,mass):
 m,_=mg(q);m*=mass;g=np.column_stack([(mg(q+np.eye(6)[j]*1e-5)[1]-mg(q-np.eye(6)[j]*1e-5)[1])*mass/2e-5 for j in range(6)])
 mi=np.linalg.inv(m);ji=np.diag(1/jm);kt=np.diag(kk);ct=np.diag(cc);w=np.diag(wn**2);d=np.diag(2*zz*wn)
 a=np.zeros((24,24));a[:6,12:18]=np.eye(6);a[6:12,18:24]=np.eye(6);a[12:18,:6]=-w-ji@kt;a[12:18,6:12]=ji@kt;a[12:18,12:18]=-d-ji@ct;a[12:18,18:24]=ji@ct;a[18:24,:6]=mi@kt;a[18:24,6:12]=-mi@(kt+g);a[18:24,12:18]=mi@ct;a[18:24,18:24]=-mi@(ct+np.diag(bl))
 b=np.zeros((24,6));b[12:18]=w;e=np.zeros((24,6));e[18:24]=mi;aug=np.zeros((36,36));aug[:24,:24]=a;aug[:24,24:30]=b;aug[:24,30:]=e;z=expm(aug*Ts)
 ap=np.zeros((30,30));ap[:24]=z[:24,:30];bp=np.vstack([np.zeros((24,6)),np.eye(6)]);ep=np.vstack([z[:24,30:],np.zeros((6,6))]);cp=np.zeros((12,30))
 for j in range(6):cp[2*j,j]=1;cp[2*j+1,12+j]=1
 ztcp=np.zeros((3,30));ztcp[:,6:12]=1000*geo(q)[4];return ap,bp,ep,cp,ztcp
rows=[];sig=np.ravel(np.column_stack([delta/np.sqrt(12),delta/(Ts*np.sqrt(6))]))
for pose,q in enumerate(np.deg2rad(p['workspace_poses_deg'])):
 for mass in [.8,1,1.2]:
  ap,bp,ep,cp,ztcp=plant(q,mass)
  for delay in range(4):
   nh=max(delay,1)*12;n=72+nh;ym=np.zeros((12,n))
   if delay==0:ym[:,:30]=cp
   else:ym[:,72+(delay-1)*12:72+delay*12]=np.eye(12)
   H=np.zeros((36,n));H[:,30:66]=AC@(np.eye(36)-LC@CC);H[:,66:72]=BC;H+=AC@LC@ym;U=-KC@H
   F=np.zeros((n,n));F[:30,:30]=ap;F[:30]+=bp@U;F[30:66]=H;F[66:72]=U;F[72:84,:30]=cp
   if nh>12:F[84:,72:-12]=np.eye(nh-12)
   rho=float(max(abs(np.linalg.eigvals(F))));h2=None
   if rho<1:
    N=AC@LC@np.diag(sig);G=np.zeros((n,18));G[:30,:6]=ep;G[:30,6:]=-bp@KC@N;G[30:66,6:]=N;G[66:72,6:]=-KC@N;PP=solve_discrete_lyapunov(F,G@G.T);Z=np.zeros((3,n));Z[:,:30]=ztcp;h2=float(np.sqrt(max(0,np.trace(Z@PP@Z.T))))
   rows.append(dict(pose=pose+1,mass=mass,delay=delay,rho=rho,H2_mm=h2))
 print('pose',pose+1,'done',flush=True)
od=root/('results/python_crosscheck_R'+os.environ.get('V2_R','6400'));od.mkdir(parents=True,exist_ok=True)
(od/'audit.json').write_text(json.dumps({'cases':rows,'stable_count':sum(v['rho']<1 for v in rows),'max_rho':max(v['rho'] for v in rows),'runtime':'Python/SciPy, NOT MATLAB/Simscape','K':K.tolist(),'L':L.tolist()},indent=2))
savemat(od/'design_python_crosscheck.mat',{'A':A,'B':B,'C':C,'K':K,'L':L,'q_design':q_design})
print('Stable',sum(v['rho']<1 for v in rows),'/72; max rho',max(v['rho'] for v in rows),flush=True)

