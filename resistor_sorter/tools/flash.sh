#!/bin/bash
# Compile and flash a sketch. Default: the Arduino IDE's ESP32 core 3.0.7.
# CORE=3.3.0 tools/flash.sh ... uses core 3.3.0 from ~/.arduino-resistor-sorter instead
# (on 3.3.0 the camera currently delivers no frames, so 3.0.7 is the working choice).
# Uses Arduino IDE's bundled arduino-cli, and esptool --no-stub because the normal
# upload drops out on this board's native USB.
# Usage: tools/flash.sh VisionController|MotorController [PORT]
# Close the live view / serial console first (only one program can hold the port).
set -euo pipefail
cd "$(dirname "$0")/.."
SKETCH="${1:?sketch folder, e.g. VisionController}"
PORT="${2:-$(ls /dev/cu.usbmodem* 2>/dev/null | head -1)}"   # check the MAC esptool prints
CLI="/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli"
if [ "${CORE:-3.0.7}" = "3.3.0" ]; then
  CFGARG=(--config-file "$HOME/.arduino-resistor-sorter/arduino-cli.yaml")
  PKG="$HOME/.arduino-resistor-sorter/data/packages/esp32"
  COREDIR="$PKG/hardware/esp32/3.3.0"
  ESPTOOL="$PKG/tools/esptool_py/5.0.0/esptool"
else
  CFGARG=()
  PKG="$HOME/Library/Arduino15/packages/esp32"
  COREDIR="$PKG/hardware/esp32/3.0.7"
  ESPTOOL="$PKG/tools/esptool_py/4.6/esptool"
fi
FQBN="esp32:esp32:esp32s3:PSRAM=opi,CDCOnBoot=cdc,USBMode=hwcdc,DebugLevel=none"
BUILD="${TMPDIR:-/tmp}/resistor_sorter_build_${CORE:-3.0.7}/$SKETCH"
"$CLI" ${CFGARG[@]+"${CFGARG[@]}"} compile -b "$FQBN" --build-path "$BUILD" "$SKETCH" | grep -E "Sketch uses|Global"
B="$BUILD/$SKETCH.ino"
"$ESPTOOL" --chip esp32s3 -p "$PORT" -b 115200 --before default_reset --after hard_reset --no-stub \
  write_flash -z --flash_mode dio --flash_freq 80m --flash_size 4MB \
  0x0 "$B.bootloader.bin" 0x8000 "$B.partitions.bin" 0xe000 "$COREDIR/tools/partitions/boot_app0.bin" \
  0x10000 "$B.bin" | grep -E "Hash|MAC|rror|Leaving|Hard"
