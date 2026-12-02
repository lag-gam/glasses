#!/usr/bin/env bash
# Clones the ST HAL and CMSIS headers the Makefile needs into ./deps.
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p deps
cd deps
for repo in stm32l4xx_hal_driver cmsis_device_l4 cmsis_core; do
    if [ ! -d "$repo" ]; then
        git clone --depth 1 "https://github.com/STMicroelectronics/$repo.git"
    fi
done
echo "deps ready"
