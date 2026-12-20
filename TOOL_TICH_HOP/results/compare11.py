from pathlib import Path
import numpy as np,openpyxl
def read(p):
 w=openpyxl.load_workbook(p,read_only=True,data_only=True)
 a=np.array(list(w['QUY_DAO'].values)[1:],float)
 w.close()
 return a
base=Path('ket_qua/bang_chu_excel_co60_v461_thoi_gian_thuc/file_excel_bang_chu')
prev=Path('ket_qua/bang_chu_excel_thoi_gian_thuc_v461/file_excel_bang_chu')
print('char,n,new_s,old_s,max_press,new_step_maxdev_s,old_press,same')
for p in sorted(base.glob('*.xlsx')):
 a=read(p);b=read(prev/p.name)
 print(p.stem,len(a),a[-1,6],b[-1,6],-min(a[:,2]),max(abs(np.diff(a[:,6])-.01)),-min(b[:,2]),a.shape==b.shape and np.allclose(a,b,rtol=0,atol=1e-6),sep=',')
