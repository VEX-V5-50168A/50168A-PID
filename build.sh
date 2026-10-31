#!/bin/sh
# Build on this Mac using system Clang and the installed ARM linker when the bundled VEX clang cannot run.
set -eu
cd "$(dirname "$0")"
task_sdk=${VEX_SDK_PATH:-"$HOME/Library/Application Support/Code/User/globalStorage/vexrobotics.vexcode/sdk/cpp/V5/V5_20240802_15_00_00"}
task_link=$(command -v arm-none-eabi-ld)
task_objcopy=$(command -v arm-none-eabi-objcopy)
task_size=$(command -v arm-none-eabi-size)
make "$@" "T=$task_sdk" CXX=/usr/bin/clang CC=/usr/bin/clang \
  "LINK=$task_link" "OBJCOPY=$task_objcopy" "SIZE=$task_size"
