"""Build only. NEVER flash/connect COM. No Debug folder dependency."""
import argparse,os,sys,subprocess,json,hashlib
from pathlib import Path
ap=argparse.ArgumentParser()
ap.add_argument('--lqg-v2',action='store_true',help='Compile with CTRL_USE_LQG_V2=1 (lqg_gains_v2.h)')
opt=ap.parse_args()
p=Path(__file__).resolve().parents[1];base=p.parents[1]
candidates=[]
if os.environ.get('ARM_GCC'):candidates.append(Path(os.environ['ARM_GCC']))
for d in ['E:/','C:/','D:/']:
 for pat in ['STM32CubeIDE*/STM32CubeIDE/plugins/*gnu-tools*/tools/bin/arm-none-eabi-gcc.exe','ST/STM32CubeIDE*/STM32CubeIDE/plugins/*gnu-tools*/tools/bin/arm-none-eabi-gcc.exe']:
  candidates.extend(Path(d).glob(pat))
assert candidates,'Set ARM_GCC or install STM32CubeIDE';gcc=next(c for c in candidates if c.is_file());size=gcc.with_name('arm-none-eabi-size.exe');out=p/'build';out.mkdir(exist_ok=True)
env=os.environ.copy();env['TMP']=env['TEMP']=str(out)
common=['-mcpu=cortex-m7','-mthumb','-mfpu=fpv5-d16','-mfloat-abi=hard','-O2','-std=gnu11','-ffp-contract=off','-ffunction-sections','-fdata-sections','-Wall','-Wextra','-DUSE_PWR_LDO_SUPPLY','-DUSE_HAL_DRIVER','-DSTM32H723xx']
if opt.lqg_v2:common.append('-DCTRL_USE_LQG_V2=1')
for a in ['Core/Inc','Drivers/STM32H7xx_HAL_Driver/Inc','Drivers/STM32H7xx_HAL_Driver/Inc/Legacy','Drivers/CMSIS/Device/ST/STM32H7xx/Include','Drivers/CMSIS/Include']:common+=['-I',str(p/a)]
core=list((p/'Core/Src').glob('*.c'))+list((p/'Core/Startup').glob('*.s'))
hal=['','_cortex','_dma','_dma_ex','_exti','_flash','_flash_ex','_gpio','_hsem','_i2c','_i2c_ex','_mdma','_pwr','_pwr_ex','_rcc','_rcc_ex','_tim','_tim_ex']
core += [p/('Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal'+s+'.c') for s in hal]
log=[];objs=[]
log_file=p.parent/('build_log_v2.txt' if opt.lqg_v2 else 'build_log.txt')
def call(args):
 rr=subprocess.run([str(x) for x in args],cwd=p,env=env,text=True,capture_output=True);log.append(' '.join(map(str,args))+'\n'+rr.stdout+rr.stderr);print(rr.stdout+rr.stderr,end='')
 log_file.write_text('\n'.join(log),encoding='utf-8')
 if rr.returncode:raise SystemExit(rr.returncode)
 return rr.stdout
for f in core:
 obj=out/((f.stem+'_v2' if opt.lqg_v2 else f.stem)+'.o');call([gcc,*common,'-c',f,'-o',obj]);objs.append(obj)
elf=out/('ENCODER_v2.elf' if opt.lqg_v2 else 'ENCODER.elf');call([gcc,*common,*objs,'-T',p/'STM32H723ZGTX_FLASH.ld','--specs=nano.specs','--specs=nosys.specs','-Wl,--gc-sections',f'-Wl,-Map={out / (elf.stem + ".map")}', '-Wl,--start-group','-lc','-lm','-Wl,--end-group','-o',elf]);sz=call([size,elf])
summary={'imu':'NONE (schema2, nguoi dung 14/12/2026)','ctrl_use_lqr_v2':1,'ctrl_use_lqg_v2':int(opt.lqg_v2),'gcc':str(gcc),'elf_sha256':hashlib.sha256(elf.read_bytes()).hexdigest(),'size':sz,'warning_lines':[line for v in log for line in v.splitlines() if 'warning:' in line],'ISR_TIM6_time':'UNMEASURED: board execution prohibited; DWT telemetry instruments cycles only'}
out_json=base/'results'/('build_v462_schema2_v2.json' if opt.lqg_v2 else 'build_v462_schema2.json')
out_json.write_text(json.dumps(summary,indent=2),encoding='utf-8')
