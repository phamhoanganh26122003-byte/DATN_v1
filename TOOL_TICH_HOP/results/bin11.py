from pathlib import Path
import subprocess,hashlib
root=Path('firmware_v462_lqg_ghep')
for c in 'AB':
 d=root/'cubeide_ws'/c/'ENCODER'/'Debug'
 dst=Path('results/11_'+c+'.bin')
 subprocess.run(['E:/STM32CubeIDE_1.19.0/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.win32_1.0.0.202411081344/tools/bin/arm-none-eabi-objcopy.exe','-O','binary',d/'ENCODER.elf',dst],check=True)
 ref=next((root/'build').glob('ENCODER_LQGG_'+c+'_*.bin'))
 for f in (dst,ref):print(f,f.stat().st_size,hashlib.sha256(f.read_bytes()).hexdigest())
