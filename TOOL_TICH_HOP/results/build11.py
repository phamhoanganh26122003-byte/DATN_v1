from pathlib import Path
import shutil,subprocess,os
fw=Path('firmware_v462_lqg_ghep')
old=Path('firmware_v461_lqg/cubeide_ws/ENCODER_LENH17')
gcc='E:/tools/mingw64/bin/gcc.exe'
env=dict(os.environ,PATH='E:/tools/mingw64/bin;E:/Moved_from_C/Programs/Python/Python314;'+os.environ['PATH'])
def run(*args):
 print(args,flush=True)
 print('rc',subprocess.call(args,env=env),flush=True)
for name,src in [('safety','firmware_v461_lqg/host_test/test_safety.c'),('mode3',fw/'host_test/test_lqg_ghep_host.c'),('sil','firmware_lqg_ghep/host_sil.c')]:
 exe='results/11_'+name+'.exe'
 run(gcc,'-O2','-Wall','-Wextra','-I'+str(fw/'Core/Inc'),'-Ifirmware_v461_lqg/Core/Inc',src,fw/'Core/Src/lqg_ghep_v461.c','-lm','-o',exe)
 if Path(exe).exists():
    if name=='sil': run('E:/datn/.venv/Scripts/python.exe','scripts_claude/sil_lqg_ghep.py',exe)
    else: run(exe)
for i,label in enumerate('AB'):
 dst=fw/'cubeide_ws'/label/'ENCODER'
 shutil.copytree(old,dst,ignore=shutil.ignore_patterns('Debug','Release','*.launch','*.ps1','*.bat'),dirs_exist_ok=True)
 shutil.copytree(fw/'Core',dst/'Core',dirs_exist_ok=True)
 cfg=dst/'Core/Inc/lenh17_config.h'
 if i: cfg.write_bytes(cfg.read_bytes().replace(b'#define ROBOT_CTRL_ALLOW_APPLY 0',b'#define ROBOT_CTRL_ALLOW_APPLY 1'))
 run('E:/STM32CubeIDE_1.19.0/STM32CubeIDE/stm32cubeidec.exe','-nosplash','--launcher.suppressErrors','-application','org.eclipse.cdt.managedbuilder.core.headlessbuild','-data',str(Path('results/ws11'+label).resolve()),'-import',str(dst.resolve()),'-build','ENCODER/Debug')
