from pathlib import Path
import os,subprocess,sys,datetime
ROOT=Path(__file__).resolve().parents[1]
env=os.environ.copy();env.update(PYTHONHOME='E:/Moved_from_C/Programs/Python/Python314',PYTHONPATH=str(ROOT/'results'/'host_build'/'deps'),PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',PYTHONUTF8='1')
log=ROOT/'results'/'A2_test_sau_duyet_06_07.txt'
with log.open('w',encoding='utf8') as f:
 for phase,ver in [('default',None),('V425','V42.5')]:
  if ver:env['TOOL_TICH_HOP_XLA_VERSION']=ver
  else:env.pop('TOOL_TICH_HOP_XLA_VERSION',None)
  cmd=['E:/datn/.venv/Scripts/python.exe','-m','pytest','-v','TOOL_TICH_HOP/tests']
  f.write('\n=== '+phase+' '+datetime.datetime.now().isoformat()+' ===\nCOMMAND: '+subprocess.list2cmdline(cmd)+'\nXLA_ENV='+str(ver)+'\n');f.flush()
  p=subprocess.run(cmd,cwd=ROOT.parent,env=env,stdout=f,stderr=subprocess.STDOUT)
  f.write('\nEXIT_CODE_'+phase+'='+str(p.returncode)+'\n');f.flush()
  print(phase,p.returncode,flush=True)
  if phase=='default' and p.returncode:sys.exit(p.returncode)
