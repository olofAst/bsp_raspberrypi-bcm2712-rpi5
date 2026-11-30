# Raspberry Pi 5 BSP

QNX Board Support Package (BSP) for the Raspberry Pi 5

## QNX SDP 7.1 port (branch `qnx_71`)

This branch ports the SDP 8.0 BSP to **QNX SDP 7.1**. It boots to a shell in an emulator (see below) but has
**not yet been run on real hardware**; USB in particular is untested.

### What works / what is ported

| Component | State on SDP 7.1 |
|---|---|
| Startup (`startup-bcm2712-rpi5`) | Ported to the SDP 7.1 startup library (taken from the 7.1 Raspberry Pi 4 BSP, plus a Cortex-A76 id) |
| Debug serial (`devc-serpl011`) | 7.1 PL011 driver, with the RP1 UART interrupt acknowledge added |
| SD card (`devb-sdmmc-bcm2712`) | 7.1 sdmmc driver with the Pi 5 board layer |
| RP1 interrupts (`msix-rp1`) | Rewritten: programs MSI-X, the MIP and the PCIe inbound window directly, no `pci-server` |
| USB host | Stock SDP 7.1 `devu-hcd-xhci.so` on the two RP1 xHCI controllers |
| GPIO, mailbox, watchdog, fan utilities | Build unchanged |
| Framebuffer demo (`fbdemo-rpi5`) | New: draws into the firmware framebuffer obtained through the mailbox (no graphics driver). Verified in the emulator only |
| Network | `io-pkt` with the on-board Ethernet and USB Ethernet adapters (`asix`, `smsc9500`, `usbnet`) |
| On-board Ethernet (`devnp-cgem.so`, interface `cgem0`) | New io-pkt driver for the Cadence GEM MAC in the RP1. Works in the emulator (DHCP, ping, TCP); not yet run on real hardware. 1000 Mbit/s links only |
| Wi-Fi, I2C, SPI, PCIe expansion port | **Not ported** (no SDP 7.1 drivers / frameworks); the I2C and SPI sources are kept but excluded from the build with `Makefile.dnm` |

### Build

```
source <path to>/qnx710/qnxsdp-env.sh
make
```

The result is `images/ifs-rpi5.bin`.

### Boot

Prepare a FAT32 SD card with the Raspberry Pi firmware files (`bcm2712-rpi-5-b.dtb`,
`bcm2712d0-rpi-5-b.dtb`, `overlays/`) from https://github.com/raspberrypi/firmware/tree/stable/boot,
then copy `images/ifs-rpi5.bin` and `images/sdboot/config.txt` onto it.

`pciex4_reset=0` in `config.txt` is **mandatory**: SDP 7.1 has no BCM2712 PCIe driver, so the BSP
relies on the firmware leaving the PCIe link to the RP1 I/O controller up. Without it `msix-rp1`
reports that the link is down and USB does not start.

The console is the 3-pin debug UART header (115200 8N1).

### Emulator

`images/run-qemu.sh` boots the image on the minimal `raspi5` machine of the
[Ebiroll/qemu-stm32](https://github.com/Ebiroll/qemu-stm32) QEMU fork (`hw/arm/raspi5.c`):

```
QEMU=<qemu build dir>/qemu-system-aarch64 images/run-qemu.sh [sd.img] [bcm2712-rpi-5-b.dtb]
```

That machine has the four Cortex-A76 cores, GIC, debug UART, mailbox and SD controller. It has no
PCIe/RP1, so `msix-rp1` reports that the link is down and USB, the RP1 UARTs and RP1 GPIO are not
exercised. Verified in the emulator: startup, SMP bring-up through PSCI, the serial console,
the SD driver (mount, write, read back) and the shell.

### If USB does not come up

Run `msix-rp1 -vv -i 6,31,36` on the target. It prints the RP1 BARs, the PCIe windows and the
per-interrupt configuration it found and programmed. `msix-rp1 -B` prints the DMA offset that
`usb_start.sh` passes to `io-usb-otg` as `bmstr=`.

### Bluetooth

The radio's Bluetooth controller (CYW43455, a BCM4345C0) is on UARTA of the
BCM2712 at `0x107d50c000`, not on RP1. Its power line `BT_ON` is BCM2712
GPIO 29. `bt_start.sh` in the image brings it up from these pieces:

| Layer | What | From |
| --- | --- | --- |
| UART | `devc-ser8250` as `/dev/ser3` (register shift 2, IRQ 308, 96 MHz clock) | SDP 7.1 |
| HCI | `io-hci` with `hci-ser_generic.so`: firmware download, baud rate, `/dev/hcibt` | SDP 7.1 |
| Board | `hci-board_rpi5.so`: drives `BT_ON` for `io-hci` | this BSP |
| Host stack | `btstack-spp`: a shell over the Serial Port Profile | this BSP, on BTstack |

Two things are not in this repository and are optional at build time:

* **The firmware patch.** Copy `BCM4345C0.hcd` (from Raspberry Pi's
  `bluez-firmware` package) to `images/` before building the image. Without
  it Bluetooth is not started.
* **BTstack.** `btstack-spp` is built only when the BTstack sources are in
  `src/hardware/support/bcm2712/btstack-spp/btstack`, or where `BTSTACK_ROOT`
  points:

      git clone https://github.com/bluekitchen/btstack \
          src/hardware/support/bcm2712/btstack-spp/btstack

  BTstack is free for non-commercial use only; anything else needs a
  licence from BlueKitchen. Without it the image stops at `/dev/hcibt`.

`io-hci` is started with `-S 3000000,3000000`: its default of 921600 cannot
be used, because the UART divides 96 MHz by 16 and by an integer and would
send at 1000000. On the real radio the switch to 3000000 baud currently
fails (`io-hci` logs two timeouts) and the link stays at 115200, including
the firmware download. It works, only slower; the cause is not yet known.

The radio has no address of its own (it reports 43:45:C0:00:1F:AC). Set
one with `BT_ADDR=aa:bb:cc:dd:ee:ff` in the environment of `bt_start.sh`, or
`btstack-spp -a`. Pairings are kept in `/tmp`, so until the next boot,
unless `btstack-spp -k` names a file on a disk.

**Security:** as started by `bt_start.sh`, `btstack-spp` accepts every
pairing request and gives a root `ksh` without a login. Anyone in radio
range can use it. Give it a PIN (`btstack-spp -p`), run `login` instead of
`ksh`, or do not start it at boot before using the image outside a lab.

#### Connecting from a Linux PC

The scripts in `tools/` need Python 3 and a Bluetooth adapter, not root.
They take `-a address` (first argument) when the board is not on the
default address.

| Script | Use |
| --- | --- |
| `tools/btconsole.py` | interactive shell on the board; leave with Ctrl-] |
| `tools/btsh.py 'cmd' ...` | run commands and print their output |
| `tools/btput.py local remote` | copy a file to the board (gzip + base64 through the shell, checksum verified, about 10 KB/s) |

The standard tools work too: `sudo rfcomm connect /dev/rfcomm0 <address> 1`,
then open `/dev/rfcomm0` with any terminal program. One connection at a
time; after a disconnect, wait a few seconds before connecting again.

Status: runs on a real Raspberry Pi 5 (rev 1.0) as well as in QEMU against
an emulated controller. On the board: firmware download, `/dev/hcibt`,
`btstack-spp` up, name and Serial Port service readable from a PC, and a
shell over RFCOMM channel 1 used to run commands and to copy a 320 KB
program. Not yet looked into: the 3000000 baud switch, why the board does
not appear in a general scan (it answers when addressed), and why every
connection pairs anew.

## Usage (SDP 8.0 documentation)

For more information on this BSP, including how to build it and load it onto your board, see the official BSP User Guide:
* [BSP User Guide](https://www.qnx.com/developers/docs/BSP8.0/com.qnx.doc.bsp_raspberrypi.bcm2712.rpi5_8.0/topic/about.html)
* [Build the BSP](https://www.qnx.com/developers/docs/BSP8.0/com.qnx.doc.bsp_raspberrypi.bcm2712.rpi5_8.0/topic/common/bsp_build.html)

Note that this Git version of the BSP differs from the QNX Software Center (QSC) version in a couple ways:
* The Git version contains source code only (no prebuilt binaries).
* The Git version is not fully supported by the QNX Momentics IDE.
* The QSC version is delivered as a ZIP file. (You may notice references to a ZIP file in the BSP User Guide.)

## Preparation

* You need to have a local QNX SDP to build this project. To start, get a QNX SDP 8.0 license and follow the official instructions to install QNX SDP 8.0 to your host machine.
* In addition to a baseline SDP 8.0 installation, you will also need to confirm that you have installed all of the packages listed in "source.xml".

## Notice on Software Maturity and Quality

The software included in this repository is classified under our Software Maturity Standard as Experimental Software – Software Quality and Maturity Level (SQML) 1.

As defined in the [QNX Development License Agreement](http://www.qnx.com/download/feature.html?programid=68651), Experimental Software represents early-stage deliverables intended for evaluation or proof-of-concept purposes.

SQML 1 indicates that this software is provided without one or more of the following:
* Formal requirements
* Formal design or architecture
* Formal testing
* Formal support
* Formal documentation
* Certifications of any type
* End-of-Life or End-of-Support policy

Additionally, this software is not monitored or scanned under our Cybersecurity Management Standard.

No warranties, guarantees, or claims are offered at this SQML level.
