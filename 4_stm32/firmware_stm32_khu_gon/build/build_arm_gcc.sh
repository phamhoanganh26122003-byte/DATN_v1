#!/bin/bash
# Bien dich ENCODER_KHU_GON.bin (giong CubeIDE Debug: -O2, FPU hard), kem SHA256.txt va NGUON.txt. Chay o thu muc goc du an. $1 = thu muc ra, mac dinh out
set -e
[ -d Core/Src ] || { echo "Chay o thu muc goc du an firmware: bash build/build_arm_gcc.sh out"; exit 1; }
[ -f Core/Src/main.c ] || { echo "Thieu Core/Src/main.c: file nay khong kem trong repo, xem muc 'Khong kem trong repo' o README goc."; exit 1; }
command -v arm-none-eabi-gcc >/dev/null || { echo "Chua cai arm-none-eabi-gcc."; exit 1; }
OUT=${1:-out}; TEN=ENCODER_KHU_GON; mkdir -p $OUT; : > $OUT/warn.txt
EXTRA=""   # C35: mot firmware duy nhat (cau hinh trong Core/Inc/lenh17_config.h)
CF="-mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DUSE_PWR_LDO_SUPPLY -DUSE_HAL_DRIVER -DSTM32H723xx -ICore/Inc -IDrivers/STM32H7xx_HAL_Driver/Inc -IDrivers/STM32H7xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32H7xx/Include -IDrivers/CMSIS/Include -O2 -ffunction-sections -fdata-sections -Wall --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb $EXTRA"
OBJS=""
for f in Core/Src/*.c Drivers/STM32H7xx_HAL_Driver/Src/*.c; do o=$OUT/$(basename ${f%.c}).o; arm-none-eabi-gcc $CF -c $f -o $o 2>>$OUT/warn.txt; OBJS="$OBJS $o"; done
arm-none-eabi-gcc -mcpu=cortex-m7 -g3 -DDEBUG -c -x assembler-with-cpp --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb Core/Startup/startup_stm32h723zgtx.s -o $OUT/startup.o
arm-none-eabi-gcc -o $OUT/$TEN.elf $OBJS $OUT/startup.o -mcpu=cortex-m7 -TSTM32H723ZGTX_FLASH.ld --specs=nosys.specs -Wl,-Map=$OUT/$TEN.map -Wl,--gc-sections -static --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -Wl,--start-group -lc -lm -Wl,--end-group 2>>$OUT/warn.txt
arm-none-eabi-objcopy -O binary $OUT/$TEN.elf $OUT/$TEN.bin
(cd $OUT && sha256sum $TEN.bin > SHA256.txt)
python3 - "$PWD" "$TEN" > $OUT/NGUON.txt <<'PY'
# Ma bam ma nguon: cung cach tinh voi ma_nguon() trong 2_tool_dieu_khien/tich_hop/e_robot_that/nap_firmware.py
import hashlib, sys
from pathlib import Path
fw = Path(sys.argv[1]); h = hashlib.sha256()
for f in sorted([f for f in (fw / "Core").rglob("*") if f.suffix.lower() in (".c", ".h", ".s")] + list(fw.glob("*.ld")), key=lambda f: f.relative_to(fw).as_posix().lower()):
    h.update(f.relative_to(fw).as_posix().encode() + b"\0" + f.read_bytes().replace(b"\r\n", b"\n") + b"\0")
print(f"{h.hexdigest()}  ma nguon Core + .ld luc bien dich {sys.argv[2]}.bin")
PY
arm-none-eabi-size $OUT/$TEN.elf
