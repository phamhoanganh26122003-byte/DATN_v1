"""Coupled flexible-joint physics ported from read-only linear_plant_v2.m."""
from pathlib import Path
import numpy as np
from scipy.io import loadmat
from scipy.linalg import expm
from .gains import doc_he_so
ROOT=Path(__file__).resolve().parents[3]
p=loadmat(ROOT/'LQR_LQG_Robot_6DOF_v2/cad/physics_M2026.mat',simplify_cells=True)['physics']
def vec(x):return np.asarray(x,dtype=float).reshape(-1)
p['ratios']=doc_he_so()['N'].astype(float);p['jm']=vec(p['jr_plus_gb'])*p['ratios']**2
q0=vec(p['q_dh_cad0_rad']);Ts=.001
jm=vec(p['jm']);kk=vec(p['k_nom']);cc=vec(p['c_nom']);bl=vec(p['b_load']);wn=vec(p['driver_wn']);zz=vec(p['driver_zeta'])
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

def continuous(q,mass=1.,k_scale=1.):
 M,_=mg(q);M*=mass;G=np.column_stack([(mg(q+np.eye(6)[j]*1e-5)[1]-mg(q-np.eye(6)[j]*1e-5)[1])*mass/2e-5 for j in range(6)])
 mi=np.linalg.inv(M);ji=np.diag(1/jm);kt=np.diag(kk*k_scale);ct=np.diag(cc);w=np.diag(wn**2);d=np.diag(2*zz*wn)
 a=np.zeros((24,24));a[:6,12:18]=np.eye(6);a[6:12,18:24]=np.eye(6);a[12:18,:6]=-w-ji@kt;a[12:18,6:12]=ji@kt;a[12:18,12:18]=-d-ji@ct;a[12:18,18:24]=ji@ct;a[18:24,:6]=mi@kt;a[18:24,6:12]=-mi@(kt+G);a[18:24,12:18]=mi@ct;a[18:24,18:24]=-mi@(ct+np.diag(bl))
 b=np.zeros((24,6));b[12:18]=w;e=np.zeros((24,6));e[18:24]=mi
 return a,b,e,M,G

def discrete(q,delay_s=.00048,mass=1.,ts=.001,k_scale=1.):
 if not 0<=delay_s<=ts:raise ValueError('Actuator delay must be 0..Ts')
 a,b,e,M,G=continuous(q,mass,k_scale=k_scale)
 aug=np.zeros((36,36));aug[:24,:24]=a;aug[:24,24:30]=b;aug[:24,30:]=e;z=expm(aug*ts)
 fast=expm(aug*(ts-delay_s));return z[:24,:24],fast[:24,24:30],z[:24,24:30]-fast[:24,24:30],z[:24,30:],M,G

def tcp(q):
 R=np.eye(3);t=np.zeros(3)
 for j in range(6):
  pj=R@p['joint_points_cad0'][j]+t;aj=R@p['joint_axes_cad0'][j];dr=rot(aj,q[j]-q0[j]);R=dr@R;t=pj+dr@(t-pj)
 return R@vec(p['p_tcp_cad0'])+t

def tcp_batch(Q):
 """Vectorized forward kinematics matching tcp(q) for Q shape (N, 6)."""
 Q=np.asarray(Q,dtype=float);n=len(Q)
 if n==0:return np.zeros((0,3),dtype=float)
 R=np.broadcast_to(np.eye(3),(n,3,3)).copy();t=np.zeros((n,3),dtype=float)
 pts0=p['joint_points_cad0'];ax0=p['joint_axes_cad0'];eye=np.eye(3)[None,:,:]
 for j in range(6):
  pj=np.einsum('nij,j->ni',R,pts0[j])+t
  aj=np.einsum('nij,j->ni',R,ax0[j])
  aj=aj/np.linalg.norm(aj,axis=1,keepdims=True)
  ang=Q[:,j]-q0[j];s=np.sin(ang)[:,None,None];c=(1.-np.cos(ang))[:,None,None]
  a,b,d=aj[:,0],aj[:,1],aj[:,2]
  K=np.zeros((n,3,3),dtype=float);K[:,0,1]=-d;K[:,0,2]=b;K[:,1,0]=d;K[:,1,2]=-a;K[:,2,0]=-b;K[:,2,1]=a
  dr=eye+s*K+c*(K@K);R=dr@R;t=pj+np.einsum('nij,nj->ni',dr,t-pj)
 return np.einsum('nij,j->ni',R,vec(p['p_tcp_cad0']))+t
