import os,subprocess,json
from pathlib import Path
out=[]
for home in [None,'E:/Moved_from_C/Programs/Python/Python314']:
 env=os.environ.copy()
 if home:env['PYTHONHOME']=home
 cmd=['E:/datn/.venv/Scripts/python.exe','-c','import sys,json; print(json.dumps(dict(executable=sys.executable,prefix=sys.prefix,base_prefix=sys.base_prefix,path=sys.path)))']
 p=subprocess.run(cmd,env=env,capture_output=True,text=True)
 out.append(dict(home=home,exit=p.returncode,stdout=p.stdout,stderr=p.stderr))
print(json.dumps(out,indent=2))
Path(__file__).with_name('python_startup_probe.json').write_text(json.dumps(out,indent=2),encoding='utf8')
