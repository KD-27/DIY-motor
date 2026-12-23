#!/bin/sh
# Compiles the firmware for the board: firmware/build/diy-motor.elf (and .bin where objcopy exists)
#   sh firmware/build.sh                       with arm-none-eabi-gcc
#   CC="python -m ziglang cc -target thumb-freestanding-eabihf" sh firmware/build.sh
set -e
cd "$(dirname "$0")"
mkdir -p build
[ -d build/device ] || git -c advice.detachedHead=false clone -q --depth 1 --branch v1.2.4 https://github.com/STMicroelectronics/cmsis_device_g4 build/device
[ -d build/core ] || git -c advice.detachedHead=false clone -q --depth 1 --branch v5.6.0 https://github.com/STMicroelectronics/cmsis_core build/core
if [ -z "$CC" ]; then CC=arm-none-eabi-gcc; CPU="-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard"; else CPU="-mcpu=cortex_m4+vfp4d16sp"; fi
$CC $CPU -O2 -std=gnu11 -Wall -Wextra -Werror -Wdouble-promotion -ffreestanding -fno-strict-aliasing -ffunction-sections -fno-unwind-tables -fno-asynchronous-unwind-tables \
    -DSTM32G431xx -isystem build/device/Include -isystem build/core/Include \
    -nostdlib -Wl,--gc-sections -Wl,-e,Reset_Handler -T board/memory.ld -o build/diy-motor.elf board/startup.c board/main.c control/motor.c control/commands.c ${LIBS-"-lgcc"}
if command -v arm-none-eabi-objcopy > /dev/null; then
    arm-none-eabi-objcopy -O binary build/diy-motor.elf build/diy-motor.bin
    arm-none-eabi-size build/diy-motor.elf
fi
echo "Built firmware/build/diy-motor.elf"
