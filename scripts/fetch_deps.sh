#!/bin/sh
# fetch_deps.sh - Put ST's HAL, CMSIS and USB Device Library in third_party/.
#
# Two ways:
#
#   scripts/fetch_deps.sh
#       Clone pinned versions from STMicroelectronics / ARM on GitHub.
#
#   scripts/fetch_deps.sh --from-cubeide <project-dir>
#       Copy them from an existing STM32CubeIDE project, e.g. the 2020 study:
#       ../STM32CubeIDE/workspace_1.4.0/3_integrated
#       (HAL V1.7.10, USB Device Library from STM32Cube FW_F4 V1.25.2)
#
# third_party/ is listed in .gitignore; nothing here is committed.

set -eu

cd "$(dirname "$0")/.."
DEST=third_party

# Pinned versions for the git method.  Change them if a tag disappears.
HAL_TAG=v1.8.3
DEVICE_TAG=v2.6.10
CMSIS_TAG=5.9.0
USB_TAG=v2.11.3

clone() {    # clone <url> <tag> <dir>
    if [ -d "$3" ]; then
        echo "$3 already exists, skipping"
        return
    fi
    git clone --depth 1 --branch "$2" "$1" "$3"
}

from_git() {
    mkdir -p "$DEST"
    clone https://github.com/STMicroelectronics/stm32f4xx_hal_driver.git "$HAL_TAG" "$DEST/stm32f4xx_hal_driver"
    clone https://github.com/STMicroelectronics/cmsis_device_f4.git "$DEVICE_TAG" "$DEST/cmsis_device_f4"
    clone https://github.com/STMicroelectronics/stm32_mw_usb_device.git "$USB_TAG" "$DEST/stm32_mw_usb_device"

    # CMSIS core headers (core_cm4.h etc.): only one folder of a big repo.
    if [ ! -d "$DEST/cmsis_core" ]; then
        tmp="$DEST/.cmsis5"
        rm -rf "$tmp"
        git clone --depth 1 --branch "$CMSIS_TAG" --filter=blob:none --sparse \
            https://github.com/ARM-software/CMSIS_5.git "$tmp"
        git -C "$tmp" sparse-checkout set CMSIS/Core/Include
        mkdir -p "$DEST/cmsis_core"
        cp -r "$tmp/CMSIS/Core/Include" "$DEST/cmsis_core/Include"
        rm -rf "$tmp"
    fi
}

from_cubeide() {
    src="$1"
    for d in Drivers/STM32F4xx_HAL_Driver Drivers/CMSIS/Device/ST/STM32F4xx \
             Drivers/CMSIS/Include Middlewares/ST/STM32_USB_Device_Library/Core; do
        [ -d "$src/$d" ] || { echo "Not found: $src/$d"; exit 1; }
    done
    if [ -e "$DEST" ]; then
        echo "$DEST/ already exists; remove it first to copy fresh libraries."
        exit 1
    fi
    mkdir -p "$DEST/stm32_mw_usb_device" "$DEST/cmsis_core"
    cp -r "$src/Drivers/STM32F4xx_HAL_Driver" "$DEST/stm32f4xx_hal_driver"
    cp -r "$src/Drivers/CMSIS/Device/ST/STM32F4xx" "$DEST/cmsis_device_f4"
    cp -r "$src/Drivers/CMSIS/Include" "$DEST/cmsis_core/Include"
    cp -r "$src/Middlewares/ST/STM32_USB_Device_Library/Core" "$DEST/stm32_mw_usb_device/Core"

    # CubeIDE projects only include the system file in Core/Src.
    tmpl="$DEST/cmsis_device_f4/Source/Templates"
    if [ ! -f "$tmpl/system_stm32f4xx.c" ]; then
        mkdir -p "$tmpl"
        cp "$src/Core/Src/system_stm32f4xx.c" "$tmpl/"
    fi
}

case "${1:-}" in
    --from-cubeide)
        [ $# -eq 2 ] || { echo "usage: $0 --from-cubeide <project-dir>"; exit 1; }
        from_cubeide "$2" ;;
    "")
        from_git ;;
    *)
        echo "usage: $0 [--from-cubeide <project-dir>]"; exit 1 ;;
esac

echo "Done. Libraries are in $DEST/"
