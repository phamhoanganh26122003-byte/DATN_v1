"""SIL: so ban C (firmware_lqg_ghep/lqg_ghep_v461.c, bien dich host_sil.c) voi Python LQGGhep tren chu H. 20/12 Claude.
gcc -O2 -o firmware_lqg_ghep/host_sil.exe firmware_lqg_ghep/host_sil.c firmware_lqg_ghep/lqg_ghep_v461.c -lm
python scripts_claude/sil_lqg_ghep.py firmware_lqg_ghep/host_sil.exe"""
import sys,subprocess,numpy as np
sys.path.insert(0,str(__import__('pathlib').Path(__file__).resolve().parents[1]))
from tich_hop.lqg.lqg_ghep import thiet_ke_ghep, LQGGhep
from tich_hop.lqg.xuat_lqg_ghep import Q_THIET_KE_DO
from tich_hop.lqg.gains import doc_he_so, DEFAULT_LQG_V461_HEADER
from tich_hop.lqg import mo_phong as mp
from tich_hop.lqg.gains import doc_he_so_lqr, DEFAULT_LQR_V461_HEADER
g=doc_he_so(DEFAULT_LQG_V461_HEADER); r=doc_he_so_lqr(DEFAULT_LQR_V461_HEADER)
d=thiet_ke_ghep(np.radians(Q_THIET_KE_DO),delta_enc=g['DELTA_ENC'],rw=1.0)
# lay chuoi vao that tu mo phong chu H: ghi lai yq, tau, inj tung buoc
z=np.load(str(__import__('pathlib').Path(__file__).resolve().parents[1]/'results'/'ung_vien_1912'/'quy_dao_HOA_v461.npz')); q,t=z['H_q'],z['H_t']
log=[]
class Ghi(LQGGhep):
  def _step_fast_inplace(self,yq,yw,dqref=None,*,apply=None,tau=None):
    inj0=self.inj.copy(); super()._step_fast_inplace(yq,yw,dqref,apply=apply,tau=tau)
    log.append((np.array(yq,float),np.array(tau,float),self.inj.copy(),1 if apply is None else int(bool(apply)),self.hold.copy(),self.u.copy()))
o=mp.mo_phong_3_che_do(q,t,gains=g,lqr_gains=r,seed=1,gioi_han_anh_b=True,tau_lqg_tham_chieu=True,lqg_ghep=lambda gg: Ghi(gg,d,hyst=1.5))
inp="\n".join(" ".join("%.12e"%float(v) for v in list(y)+list(ta))+" "+" ".join(str(int(v)) for v in inj)+f" {ap}" for y,ta,inj,ap,_,_ in log)
out=subprocess.run([sys.argv[1] if len(sys.argv)>1 else 'firmware_lqg_ghep/host_sil.exe'],input=inp,capture_output=True,text=True).stdout.split("\n")
H=np.array([[float(x) for x in l.split()] for l in out if l.strip()])
hp=np.array([h for *_,h,_ in log]); up=np.array([u for *_,u in log])
print('so buoc',len(log),len(H),'| hold khac nhau:',int(np.sum(H[:,:6]!=hp)),'| max |u_C-u_py| =',np.abs(H[:,6:]-up).max(),'rad')
