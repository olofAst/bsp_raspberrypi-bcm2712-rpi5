#!/bin/sh
# Boot the SDP 7.1 Raspberry Pi 5 image in QEMU.
#
# Needs a QEMU with the "raspi5" machine of the Ebiroll/qemu-stm32 fork. It
# models the CPUs, GIC, debug UART, mailbox, SD controller and, behind the
# PCIe2 root complex, the RP1 south bridge with its UARTs, Ethernet and USB.
# "pciex4-reset=off" corresponds to pciex4_reset=0 in config.txt: RP1 is left
# as the firmware sets it up, which this BSP depends on.
#
# The on-board Ethernet (cgem0) is connected to QEMU's user-mode network: the
# guest gets 10.0.2.15 by DHCP, the host is 10.0.2.2, and qconn (port 8000) is
# reachable from the host on localhost:8000.
#
#   QEMU=/path/to/qemu-system-aarch64 ./run-qemu.sh [sd.img] [file.dtb]
#
# The console is on stdio; leave with Ctrl-A X.
QEMU=${QEMU:-qemu-system-aarch64}
DIR=$(dirname "$0")
SD=${1:+-drive file=$1,if=sd,format=raw}
DTB=${2:+-dtb $2}

exec "$QEMU" -M raspi5,pciex4-reset=off -m 2G -kernel "$DIR/ifs-rpi5.bin" $DTB $SD \
    -nic user,hostfwd=tcp:127.0.0.1:8000-:8000 \
    -serial mon:stdio -display none
