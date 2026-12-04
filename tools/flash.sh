#!/bin/sh
# Build the balance firmware and install it.
#   tools/flash.sh usb /dev/cu.usbserial-XXXX   full install, including bootloader
#   tools/flash.sh wifi [host]                  update over the network
set -eu
cd "$(dirname "$0")/../firmware"
. "$HOME/export-esp.sh"
cargo build --release --bin balance
out=target/xtensa-esp32-espidf/release
case "$1" in
  usb)
    espflash flash --port "$2" --non-interactive --partition-table partitions.csv \
      --bootloader "$out/bootloader.bin" --erase-parts otadata "$out/balance"
    ;;
  wifi)
    espflash save-image --chip esp32 --flash-size 8mb "$out/balance" "$out/balance.bin"
    ../tools/robot.py ${2:+--host "$2"} update "$out/balance.bin"
    # A build that fails to start is rolled back, so ask what is running.
    echo "waiting for the restart"
    sleep 18
    ../tools/robot.py ${2:+--host "$2"} console --seconds 3 --send 0.5:version |
      grep -m1 '^# version' || echo "no version reported: rolled back or offline"
    echo "expected: $(git describe --always --dirty)"
    ;;
  *)
    echo "usage: $0 usb PORT | wifi [HOST]" >&2
    exit 1
    ;;
esac
