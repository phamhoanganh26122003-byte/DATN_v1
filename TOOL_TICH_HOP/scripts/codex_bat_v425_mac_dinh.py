from pathlib import Path
import os,sys,subprocess,datetime,json,hashlib
root=Path(__file__).resolve().parents[1]
phase=sys.argv[1] if len(sys.argv)>1 else 'env'
env=os.environ.copy()
# Process-local repair of relocated CPython base; do not edit E:/datn/.venv.
env['PYTHONHOME']='E:/Moved_from_C/Programs/Python/Python314'
for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'): env[key]='1'
env['PYTHONPATH']=str(root/'results'/'host_build'/'deps')
env['PYTHONDONTWRITEBYTECODE']='1'
if phase=='env': env['TOOL_TICH_HOP_XLA_VERSION']='V42.5'
else: env.pop('TOOL_TICH_HOP_XLA_VERSION',None)
log=root/'results'/'test_v425_mac_dinh.txt'
cmd=['E:/datn/.venv/Scripts/python.exe','-m','pytest','-v','TOOL_TICH_HOP/tests']
if phase=='capture': cmd=['E:/datn/.venv/Scripts/python.exe',str(root/'app.py'),'--capture-screenshots',str(root/'ket_qua')]
with log.open('w' if phase=='env' else 'a',encoding='utf-8') as f:
 f.write('\n=== PHASE '+phase+' | '+datetime.datetime.now().isoformat()+' ===\n')
 f.write('COMMAND: '+subprocess.list2cmdline(cmd)+'\n')
 for k in ('TOOL_TICH_HOP_XLA_VERSION','OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','PYTHONPATH','PYTHONHOME'): f.write(k+'='+env.get(k,'<UNSET>')+'\n')
 f.flush()
 p=subprocess.run(cmd,cwd=root.parent,env=env,stdout=f,stderr=subprocess.STDOUT)
 f.write('\nEXIT_CODE_'+phase.upper()+'='+str(p.returncode)+'\n');f.flush()
print('PHASE',phase,'EXIT_CODE',p.returncode,flush=True)
sys.exit(p.returncode)
