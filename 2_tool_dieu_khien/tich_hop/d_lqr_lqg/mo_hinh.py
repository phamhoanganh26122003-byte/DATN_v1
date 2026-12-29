"""Coupled flexible-joint physics ported from read-only linear_plant_v2.m."""
from pathlib import Path
import numpy as np
from scipy.io import loadmat
from scipy.linalg import expm
from .gains import doc_he_so
ROOT=Path(__file__).resolve().parents[3]
# C33: ban chep (cung byte) trong tool -> giao dien chay doc lap; neu thieu thi doc ban goc o LQR_LQG_Robot_6DOF_v2
_MAT=Path(__file__).resolve().parent/'he_so'/'physics_M2026.mat'
if not _MAT.is_file():_MAT=ROOT/'LQR_LQG_Robot_6DOF_v2/cad/physics_M2026.mat'
p=loadmat(_MAT,simplify_cells=True)['physics']
def vec(x):return np.asarray(x,dtype=float).reshape(-1)
p['ratios']=doc_he_so()['N'].astype(float);p['jm']=vec(p['jr_plus_gb'])*p['ratios']**2
q0=vec(p['q_dh_cad0_rad']);Ts=.001
jm=vec(p['jm']);kk=vec(p['k_nom']);cc=vec(p['c_nom']);bl=vec(p['b_load']);wn=vec(p['driver_wn']);zz=vec(p['driver_zeta'])
_M2026_PT0=np.asarray(p['joint_points_cad0'],dtype=float)
_M2026_AX0=np.asarray(p['joint_axes_cad0'],dtype=float)
_M2026_COM0=np.stack([vec(p['links'][f'Link{j+1}']['com_world0_m']) for j in range(6)])
_M2026_I0=np.stack([np.asarray(p['links'][f'Link{j+1}']['inertia_world0_kgm2'],dtype=float) for j in range(6)])
_M2026_MASS=np.array([float(p['links'][f'Link{j+1}']['mass_kg']) for j in range(6)],dtype=float)
_M2026_TCP0=vec(p['p_tcp_cad0'])
_M2026_GW=vec(p['g_world'])
def _cross3(a,b):
 return np.array([a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],dtype=float)
def _cross3_batch(a,b):
 out=np.empty_like(b,dtype=float)
 out[...,0]=a[...,1]*b[...,2]-a[...,2]*b[...,1]
 out[...,1]=a[...,2]*b[...,0]-a[...,0]*b[...,2]
 out[...,2]=a[...,0]*b[...,1]-a[...,1]*b[...,0]
 return out
def rot(u,t):
 u=vec(u);u=u/np.linalg.norm(u);a,b,c=u;K=np.array([[0.,-c,b],[c,0.,-a],[-b,a,0.]],dtype=float);return np.eye(3)+np.sin(t)*K+(1.-np.cos(t))*(K@K)
def geo(q):
 R=np.eye(3);t=np.zeros(3);pts=[];axes=[];com=[];Is=[]
 for j in range(6):
  pj=R@_M2026_PT0[j]+t;aj=R@_M2026_AX0[j];aj=aj/np.linalg.norm(aj);pts.append(pj);axes.append(aj)
  dr=rot(aj,q[j]-q0[j]);R=dr@R;t=pj+dr@(t-pj);com.append(R@_M2026_COM0[j]+t);Is.append(R@_M2026_I0[j]@R.T)
 tcp_pt=R@_M2026_TCP0+t;J=np.column_stack([_cross3(axes[j],tcp_pt-pts[j]) for j in range(6)])
 return np.array(pts),np.array(axes),com,Is,J
def mg(q):
 pts,ax,com,Is,_=geo(q);M=np.zeros((6,6));G=np.zeros(6)
 for i in range(6):
  mass=_M2026_MASS[i];jv=np.zeros((3,6));jw=np.zeros((3,6))
  for j in range(i+1):jv[:,j]=_cross3(ax[j],com[i]-pts[j]);jw[:,j]=ax[j]
  M+=mass*(jv.T@jv)+jw.T@Is[i]@jw;G-=mass*(jv.T@_M2026_GW)
 return (M+M.T)/2,G
def mg_batch(Q):
 """Vectorized rigid-body M(q) (N,6,6) and G(q) (N,6) matching mg(q) for Q shape (N,6)."""
 Q=np.asarray(Q,dtype=float);n=len(Q)
 if n==0:return np.zeros((0,6,6),dtype=float),np.zeros((0,6),dtype=float)
 R=np.broadcast_to(np.eye(3),(n,3,3)).copy();t=np.zeros((n,3),dtype=float)
 eye=np.eye(3)[None,:,:]
 pts_all=np.empty((n,6,3),dtype=float);ax_all=np.empty((n,6,3),dtype=float)
 com_all=np.empty((n,6,3),dtype=float);Is_all=np.empty((n,6,3,3),dtype=float)
 for j in range(6):
  pj=np.einsum('nij,j->ni',R,_M2026_PT0[j])+t
  aj=np.einsum('nij,j->ni',R,_M2026_AX0[j])
  aj=aj/np.linalg.norm(aj,axis=1,keepdims=True)
  pts_all[:,j]=pj;ax_all[:,j]=aj
  ang=Q[:,j]-q0[j];s=np.sin(ang)[:,None,None];c=(1.-np.cos(ang))[:,None,None]
  a,b,d=aj[:,0],aj[:,1],aj[:,2]
  K=np.zeros((n,3,3),dtype=float);K[:,0,1]=-d;K[:,0,2]=b;K[:,1,0]=d;K[:,1,2]=-a;K[:,2,0]=-b;K[:,2,1]=a
  dr=eye+s*K+c*(K@K);R=dr@R;t=pj+np.einsum('nij,nj->ni',dr,t-pj)
  com_all[:,j]=np.einsum('nij,j->ni',R,_M2026_COM0[j])+t
  RI=np.einsum('nij,jk->nik',R,_M2026_I0[j])
  Is_all[:,j]=np.einsum('nik,njk->nij',RI,R)
 M=np.zeros((n,6,6),dtype=float);G=np.zeros((n,6),dtype=float)
 for i in range(6):
  mass=_M2026_MASS[i]
  k=i+1
  jv=_cross3_batch(ax_all[:,:k,:],com_all[:,i:i+1,:]-pts_all[:,:k,:])  # (n,k,3)
  jw=ax_all[:,:k,:]  # (n,k,3)
  Ijw=np.einsum('nab,nkb->nka',Is_all[:,i],jw)
  M[:,:k,:k]+=mass*np.einsum('nia,nja->nij',jv,jv)+np.einsum('nia,nja->nij',jw,Ijw)
  G[:,:k]-=mass*np.einsum('nia,a->ni',jv,_M2026_GW)
 return 0.5*(M+np.swapaxes(M,1,2)),G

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


# ==================== MO HINH VAT LY v461 (nguon_v461 CAD + MuJoCo + 4000 PPR) ====================
# Doc truc tiep tu nguon_v461/python/modules/thong_so_robot.py & MuJoCo SSOT ctay_rb_new 5 (KHONG sua nguon_v461).
V461_A_M = np.array([0.055, 0.330, 0.0, 0.0, 0.0, 0.0], dtype=float)
V461_D_M = np.array([0.134, 0.0, 0.0, 0.373, 0.0, 0.258], dtype=float)
V461_ALPHA_RAD = np.radians([90.0, 0.0, 90.0, -90.0, 90.0, 0.0])
V461_ALPHA_COS = np.cos(V461_ALPHA_RAD)
V461_ALPHA_SIN = np.sin(V461_ALPHA_RAD)
V461_Q_HOME_RAD = np.radians([0.0, 90.0, 0.0, 0.0, -90.0, 0.0])
V461_Q_MIN_DEG = np.array([-170.0, 30.0, -60.0, -180.0, -120.0, -360.0], dtype=float)
V461_Q_MAX_DEG = np.array([170.0, 130.0, 90.0, 180.0, 120.0, 360.0], dtype=float)
V461_RATIOS = np.array([18.0, 70.0, 100.0, 33.0, 21.0, 1.0], dtype=float)
V461_PPR = 4000.0
V461_ENC_CPR = 4000.0
V461_MASSES_KG = np.array([7.5041, 1.0470, 4.7463, 2.3141, 1.0767, 0.0409], dtype=float)  # CAD_LINK_MASSES_KG
V461_MUJOCO_JSON_MASSES_KG = np.array([7.6198, 1.0470, 4.7758, 2.3388, 1.0767, 0.0409], dtype=float)
jm_v461 = np.array([0.018050, 0.346920, 0.597000, 0.056628, 0.022932, 0.000028], dtype=float)  # JOINT_REF_INERTIA_KGM2
bl_v461 = np.array([1.850, 4.200, 3.100, 0.680, 0.320, 0.015], dtype=float)  # JOINT_DAMPING_NMS_RAD
friction_v461 = np.array([0.480, 1.850, 1.420, 0.360, 0.240, 0.012], dtype=float)  # JOINT_FRICTIONLOSS_NM
tau_lim_v461 = np.array([22.5, 128.0, 110.0, 41.5, 26.5, 0.85], dtype=float)  # GEARBOX_TORQUE_LIMITS_NM
V461_HARMONIC_F_HZ = 16.60
V461_HARMONIC_ZETA = 0.035
# J3 dung CSF-17-100: k3 = M33(write) * (2*pi*16.6)^2 = 3966.41 Nm/rad, c3 = 2*0.035*sqrt(k3*M33) = 2.6620 Nms/rad
kk_v461 = np.array([18000.0, 12000.0, 3966.41, 4000.0, 2500.0, 20.0], dtype=float)
cc_v461 = np.array([9.50, 14.00, 2.6620, 3.20, 0.75, 0.005], dtype=float)
# C50 (23/12/2026): do lai tu log robot that 17:01-17:39: K2..K5 bam xung phat ra tre 3-4 ms (truoc khai 260/220/360/320 -> 4,4-6,8 ms)
wn_v461 = np.array([550.0, 430.0, 430.0, 530.0, 530.0, 360.0], dtype=float)
zz_v461 = np.array([0.78, 0.75, 0.75, 0.80, 0.80, 0.82], dtype=float)
V461_WORKSPACE_POSES_DEG = np.array([
    [0.0, 90.0, 0.0, 0.0, -90.0, 0.0],       # HOME (TCP = 428, 0, 206 mm)
    [0.0, 60.0, -25.0, 0.0, -75.0, 0.0],     # Tu the viet giua 1
    [-12.0, 55.0, -20.0, 8.0, -75.0, -10.0], # Tu the viet 2
    [20.0, 45.0, -10.0, -12.0, -85.0, 15.0], # Tu the viet 3 (vuon xa)
    [-25.0, 105.0, -35.0, 5.0, -90.0, 20.0], # Bien tren vai / khuyu thu
    [25.0, 75.0, 15.0, -10.0, -100.0, -25.0],# Bien duoi / gap khuyu duong
], dtype=float)

def _dh_frames_v461(q):
    qr = vec(q)
    T = np.zeros((7, 4, 4), dtype=float)
    T[0] = np.eye(4)
    for j in range(6):
        c, s = np.cos(qr[j]), np.sin(qr[j])
        ca, sa = V461_ALPHA_COS[j], V461_ALPHA_SIN[j]
        a_v, d_v = V461_A_M[j], V461_D_M[j]
        A = np.array([
            [c, -s * ca,  s * sa, a_v * c],
            [s,  c * ca, -c * sa, a_v * s],
            [0.0, sa,     ca,     d_v],
            [0.0, 0.0,    0.0,    1.0],
        ], dtype=float)
        T[j + 1] = T[j] @ A
    return T

def _init_v461_link_tensors():
    # Chuyen doi COM (com_rel_m) va diaginertia tu CAD Y-up SSOT (dieu_khien_xoay_6_khop_mujoco.py) sang he DH Z-up tai q_cad0
    R_cad2dh = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]], dtype=float)
    q_cad0 = np.radians([0.0, 84.2725, -12.2725, 0.0, -72.0, 0.0])
    Tc = _dh_frames_v461(q_cad0)
    com_rel_cad = (
        (0.023120,  0.099119, -0.021011),
        (0.010577,  0.147507,  0.006000),
        (0.067238,  0.000006,  0.008254),
        (0.190041,  0.000365, -0.043533),
        (0.060989, -0.058225,  0.010237),
        (0.000000, -0.045000,  0.000000),
    )
    diag_I_cad = (
        (0.062084, 0.064367, 0.030068),
        (0.017229, 0.000971, 0.018175),
        (0.011400, 0.038577, 0.030496),
        (0.005932, 0.008860, 0.004335),
        (0.001480, 0.001516, 0.001709),
        (0.000025, 0.000005, 0.000025),
    )
    com_loc, I_loc = [], []
    for j in range(6):
        Rj = Tc[j + 1, :3, :3]
        pj = Tc[j + 1, :3, 3]
        ppj = Tc[j, :3, 3]
        com_w = ppj + R_cad2dh @ np.array(com_rel_cad[j], dtype=float)
        com_loc.append(Rj.T @ (com_w - pj))
        Iw = R_cad2dh @ np.diag(diag_I_cad[j]) @ R_cad2dh.T
        I_loc.append(Rj.T @ Iw @ Rj)
    return com_loc, I_loc

_V461_COM_LOC, _V461_I_LOC = _init_v461_link_tensors()

def dat_d6(d6_mm):
    """Đổi chiều dài đầu bút d6 (mm) của mô hình: động học thuận, Jacobian đầu bút của phần tính bù LQR/LQG theo bút mới.
    Trọng tâm từng khâu khai theo khớp đứng trước nó (com_rel_cad), nên tính lại com_loc thì khối bút vẫn ở nguyên chỗ so với cổ tay:
    ma trận quán tính M và mô-men trọng lực G không phụ thuộc d6, vì vậy K, K_f, phần khử gợn đã nạp trong STM32 vẫn đúng."""
    d6 = float(d6_mm)
    if not 0.0 < d6 <= 600.0:
        raise ValueError(f"d6 phải trong khoảng 0 đến 600 mm, đang là {d6_mm!r}")
    V461_D_M[5] = d6 / 1000.0
    com, I = _init_v461_link_tensors(); _V461_COM_LOC[:] = com; _V461_I_LOC[:] = I

def d6_mm():
    return float(V461_D_M[5]) * 1000.0

def geo_v461(q):
    T = _dh_frames_v461(q)
    pts = [T[j, :3, 3] for j in range(6)]
    axes = [T[j, :3, 2] for j in range(6)]
    com = []; Is = []
    for i in range(6):
        Ri = T[i + 1, :3, :3]
        pi = T[i + 1, :3, 3]
        com.append(pi + Ri @ _V461_COM_LOC[i])
        Is.append(Ri @ _V461_I_LOC[i] @ Ri.T)
    p_tcp = T[6, :3, 3]
    J = np.column_stack([np.cross(axes[j], p_tcp - pts[j]) for j in range(6)])
    return np.array(pts), np.array(axes), com, Is, J

def mg_v461(q, model='v461'):
    del model
    pts, ax, com, Is, _ = geo_v461(q)
    M = np.zeros((6, 6), dtype=float); G = np.zeros(6, dtype=float)
    g_w = np.array([0.0, 0.0, -9.80665], dtype=float)
    for i in range(6):
        mass = float(V461_MASSES_KG[i])
        jv = np.zeros((3, 6), dtype=float); jw = np.zeros((3, 6), dtype=float)
        for j in range(i + 1):
            jv[:, j] = np.cross(ax[j], com[i] - pts[j])
            jw[:, j] = ax[j]
        M += mass * (jv.T @ jv) + jw.T @ Is[i] @ jw
        G -= mass * (jv.T @ g_w)
    return 0.5 * (M + M.T), G

def continuous_v461(q, mass=1.0, k_scale=1.0):
    M, _ = mg_v461(q); M *= mass
    G = np.column_stack([(mg_v461(vec(q) + np.eye(6)[j] * 1e-5)[1] - mg_v461(vec(q) - np.eye(6)[j] * 1e-5)[1]) * mass / 2e-5 for j in range(6)])
    mi = np.linalg.inv(M); ji = np.diag(1.0 / jm_v461); kt = np.diag(kk_v461 * k_scale); ct = np.diag(cc_v461); w = np.diag(wn_v461 ** 2); d = np.diag(2.0 * zz_v461 * wn_v461)
    a = np.zeros((24, 24), dtype=float)
    a[:6, 12:18] = np.eye(6); a[6:12, 18:24] = np.eye(6)
    a[12:18, :6] = -w - ji @ kt; a[12:18, 6:12] = ji @ kt; a[12:18, 12:18] = -d - ji @ ct; a[12:18, 18:24] = ji @ ct
    a[18:24, :6] = mi @ kt; a[18:24, 6:12] = -mi @ (kt + G); a[18:24, 12:18] = mi @ ct; a[18:24, 18:24] = -mi @ (ct + np.diag(bl_v461))
    b = np.zeros((24, 6), dtype=float); b[12:18] = w; e = np.zeros((24, 6), dtype=float); e[18:24] = mi
    return a, b, e, M, G

def discrete_v461(q, delay_s=0.00048, mass=1.0, ts=0.001, k_scale=1.0):
    if not 0.0 <= delay_s <= ts:
        raise ValueError('Actuator delay must be 0..Ts')
    a, b, e, M, G = continuous_v461(q, mass=mass, k_scale=k_scale)
    aug = np.zeros((36, 36), dtype=float); aug[:24, :24] = a; aug[:24, 24:30] = b; aug[:24, 30:] = e
    z = expm(aug * ts); fast = expm(aug * (ts - delay_s))
    return z[:24, :24], fast[:24, 24:30], z[:24, 24:30] - fast[:24, 24:30], z[:24, 30:], M, G

def tcp_v461(q):
    return _dh_frames_v461(q)[6, :3, 3]

def tcp_batch_v461(Q, d6_mm=None):
    """Vectorized forward kinematics DH v461 (unit meters) matching tcp_v461(q) for Q shape (N, 6). d6_mm: chieu dai but khac voi mo hinh (doc log cu)."""
    Q = np.asarray(Q, dtype=float); n = len(Q)
    if n == 0:
        return np.zeros((0, 3), dtype=float)
    R = np.broadcast_to(np.eye(3), (n, 3, 3)).copy()
    t = np.zeros((n, 3), dtype=float)
    for j in range(6):
        c = np.cos(Q[:, j]); s = np.sin(Q[:, j])
        ca = float(V461_ALPHA_COS[j]); sa = float(V461_ALPHA_SIN[j])
        a_v = float(V461_A_M[j]); d_v = float(V461_D_M[j]) if j < 5 or d6_mm is None else float(d6_mm) / 1000.0
        t = t + d_v * R[:, :, 2]
        if a_v != 0.0:
            t = t + a_v * (R[:, :, 0] * c[:, None] + R[:, :, 1] * s[:, None])
        Aj = np.empty((n, 3, 3), dtype=float)
        Aj[:, 0, 0] = c; Aj[:, 0, 1] = -s * ca; Aj[:, 0, 2] = s * sa
        Aj[:, 1, 0] = s; Aj[:, 1, 1] = c * ca;  Aj[:, 1, 2] = -c * sa
        Aj[:, 2, 0] = 0.0; Aj[:, 2, 1] = sa;    Aj[:, 2, 2] = ca
        R = R @ Aj
    return np.ascontiguousarray(t, dtype=float)

def so_sanh_mo_hinh_v461_va_m2026():
    """Bang so sanh vat ly giua physics_M2026.mat va nguon_v461 tai HOME va 3 tu the viet."""
    poses = [
        ('HOME', V461_Q_HOME_RAD),
        ('VIET_1', np.radians([0.0, 60.0, -25.0, 0.0, -75.0, 0.0])),
        ('VIET_2', np.radians([-12.0, 55.0, -20.0, 8.0, -75.0, -10.0])),
        ('VIET_3', np.radians([20.0, 45.0, -10.0, -12.0, -85.0, 15.0])),
    ]
    m2026_masses = [float(p['links'][f'Link{i+1}']['mass_kg']) for i in range(6)]
    out_poses = {}
    for pname, qr in poses:
        M0, _ = mg(qr)
        M1, _ = mg_v461(qr)
        f_m2026 = [round(float(np.sqrt(kk[j] / M0[j, j]) / (2.0 * np.pi)), 2) for j in range(6)]
        f_v461 = [round(float(np.sqrt(kk_v461[j] / M1[j, j]) / (2.0 * np.pi)), 2) for j in range(6)]
        z_m2026 = [round(float((cc[j] + bl[j]) / (2.0 * np.sqrt(kk[j] * M0[j, j]))), 4) for j in range(6)]
        z_v461 = [round(float(cc_v461[j] / (2.0 * np.sqrt(kk_v461[j] * M1[j, j]))), 4) for j in range(6)]
        z_tot_v461 = [round(float((cc_v461[j] + bl_v461[j]) / (2.0 * np.sqrt(kk_v461[j] * M1[j, j]))), 4) for j in range(6)]
        out_poses[pname] = {
            'q_deg': np.round(np.degrees(qr), 2).tolist(),
            'M_diag_m2026': np.round(np.diag(M0), 6).tolist(),
            'M_diag_v461': np.round(np.diag(M1), 6).tolist(),
            'f_uncoupled_hz_m2026': f_m2026,
            'f_uncoupled_hz_v461': f_v461,
            'zeta_internal_m2026': z_m2026,
            'zeta_internal_v461': z_v461,
            'zeta_total_v461': z_tot_v461,
        }
    return {
        'm2026': {
            'masses_kg': m2026_masses, 'total_moving_mass_kg': round(sum(m2026_masses), 4),
            'jm': jm.tolist(), 'kk': kk.tolist(), 'cc': cc.tolist(), 'bl': bl.tolist(), 'ppr': 400, 'enc_cpr': 4000,
        },
        'v461': {
            'masses_cad_kg': V461_MASSES_KG.tolist(), 'total_moving_mass_cad_kg': round(float(np.sum(V461_MASSES_KG)), 4),
            'masses_mujoco_json_kg': V461_MUJOCO_JSON_MASSES_KG.tolist(),
            'jm': jm_v461.tolist(), 'kk': kk_v461.tolist(), 'cc': cc_v461.tolist(),
            'bl': bl_v461.tolist(), 'friction_nm': friction_v461.tolist(), 'tau_lim_nm': tau_lim_v461.tolist(),
            'harmonic_f_nom_hz': V461_HARMONIC_F_HZ, 'harmonic_zeta': V461_HARMONIC_ZETA,
            'ppr': int(V461_PPR), 'enc_cpr': int(V461_ENC_CPR),
        },
        'poses': out_poses,
    }
