from pathlib import Path
import os,sys,subprocess,time
r=Path(__file__).resolve().parents[1]
os.environ.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',MPLBACKEND='Agg',MPLCONFIGDIR=str(r/'results'/'host_build'/'mplcache'),PYTHONDONTWRITEBYTECODE='1')
sys.dont_write_bytecode=True
deps=r.parent/'xu_ly_anh'/'GOI_THU_PHAP_V42_4_20261213'/'HE_THONG'/'CHUONG_TRINH'/'.venv'/'Lib'/'site-packages'
os.environ['PYTHONPATH']=os.pathsep.join([str(deps),str(r/'results'/'host_build'/'deps'),str(Path('E:/datn/.venv/Lib/site-packages')),str(r)])
pytest_mode='--pytest-codex' in sys.argv
args=['-m','pytest','-q']+[str(x) for x in sorted((r/'tests').glob('test_codex*.py'))]+[str(r/'tests'/'test_claude_bu_truoc.py')] if pytest_mode else ['-m','unittest','discover','-s','TOOL_TICH_HOP/tests']
out=r/'results'/('codex_hoi_quy_C6_pytest.txt' if pytest_mode else 'codex_hoi_quy_C6.txt')
with out.open('w',encoding='utf-8') as f:
 f.write('COMMAND: '+sys.executable+' '+' '.join(args)+'\n');f.flush()
 p=subprocess.run([sys.executable]+args,cwd=r.parent,env=os.environ,stdout=f,stderr=subprocess.STDOUT)
 f.write('\nEXIT_CODE: '+str(p.returncode)+'\n')
print('Regression exit',p.returncode,'log',out,flush=True)
raise SystemExit(p.returncode)
