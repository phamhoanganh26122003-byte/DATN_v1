#!/bin/bash
# build ENCODER firmware (giong CubeIDE Debug: -O2, FPU hard). Chay o thu muc goc du an. $1 = thu muc ra
set -e
OUT=${1:-build}; mkdir -p $OUT
EXTRA=""   # C35: mot firmware duy nhat (cau hinh trong Core/Inc/lenh17_config.h)
CF="-mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DUSE_PWR_LDO_SUPPLY -DUSE_HAL_DRIVER -DSTM32H723xx -ICore/Inc -IDrivers/STM32H7xx_HAL_Driver/Inc -IDrivers/STM32H7xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32H7xx/Include -IDrivers/CMSIS/Include -O2 -ffunction-sections -fdata-sections -Wall --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb $EXTRA"
OBJS=""
for f in Core/Src/*.c Drivers/STM32H7xx_HAL_Driver/Src/*.c; do o=$OUT/$(basename ${f%.c}).o; arm-none-eabi-gcc $CF -c $f -o $o 2>>$OUT/warn.txt; OBJS="$OBJS $o"; done
arm-none-eabi-gcc -mcpu=cortex-m7 -g3 -DDEBUG -c -x assembler-with-cpp --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb Core/Startup/startup_stm32h723zgtx.s -o $OUT/startup.o
arm-none-eabi-gcc -o $OUT/ENCODER.elf $OBJS $OUT/startup.o -mcpu=cortex-m7 -TSTM32H723ZGTX_FLASH.ld --specs=nosys.specs -Wl,-Map=$OUT/ENCODER.map -Wl,--gc-sections -static --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -Wl,--start-group -lc -lm -Wl,--end-group 2>>$OUT/warn.txt
arm-none-eabi-objcopy -O binary $OUT/ENCODER.elf $OUT/ENCODER.bin
arm-none-eabi-size $OUT/ENCODER.elf
