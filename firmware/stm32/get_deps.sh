#!/bin/sh
# Fetches pinned third-party sources (CMSIS: Apache-2.0, FreeRTOS: MIT) into ./deps
set -e
cd "$(dirname "$0")"; mkdir -p deps; cd deps
get() { [ -d "$1" ] || { mkdir "$1"; curl -sSfL "$2" | tar xz -C "$1" --strip-components=1; }; }
get FreeRTOS-Kernel https://codeload.github.com/FreeRTOS/FreeRTOS-Kernel/tar.gz/refs/tags/V11.1.0
get CMSIS_5 https://codeload.github.com/ARM-software/CMSIS_5/tar.gz/refs/tags/5.9.0
get cmsis_device_f4 https://codeload.github.com/STMicroelectronics/cmsis_device_f4/tar.gz/refs/tags/v2.6.10
