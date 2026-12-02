# Raspberry Pi 5 BSP

QNX Board Support Package (BSP) for the Raspberry Pi 5

## QNX SDP 7.1 port (branch `qnx_71`)

This branch ports the SDP 8.0 BSP to **QNX SDP 7.1**. It runs on real hardware and in an emulator
(see below):

* Raspberry Pi 5 rev 1.0 (8 GB, BCM2712 C1 stepping): boots to a shell from the SD card; USB,
  on-board Ethernet, Wi-Fi, Bluetooth and the firmware framebuffer on HDMI work.
* Raspberry Pi 5 rev 1.1 (16 GB, BCM2712 D0 stepping): boots to a shell; USB keyboard, Ethernet
  and Bluetooth work. Wi-Fi has not been tried on it.

Known gaps on hardware: a USB 3 camera streaming at SuperSpeed stalls after a few frames (the same
camera works at High speed), USB mass storage has not been seen working, and Wi-Fi is a first
version (see [Wi-Fi](#wi-fi)).

### What works / what is ported

| Component | State on SDP 7.1 |
|---|---|
| Startup (`startup-bcm2712-rpi5`) | Ported to the SDP 7.1 startup library (taken from the 7.1 Raspberry Pi 4 BSP, plus a Cortex-A76 id) |
| Debug serial (`devc-serpl011`) | 7.1 PL011 driver, with the RP1 UART interrupt acknowledge added |
| SD card (`devb-sdmmc-bcm2712`) | 7.1 sdmmc driver with the Pi 5 board layer |
| RP1 interrupts (`msix-rp1`) | Rewritten: programs MSI-X, the MIP and the PCIe inbound window directly, no `pci-server` |
| USB host | Stock SDP 7.1 `devu-hcd-xhci.so` on the two RP1 xHCI controllers. On hardware: keyboards and a UVC camera at High speed |
| GPIO, mailbox, watchdog, fan utilities | Build unchanged |
| Framebuffer demo (`fbdemo-rpi5`) | New: draws into the firmware framebuffer obtained through the mailbox (no graphics driver). Works on real hardware; the display must be connected before power-on, and the firmware keeps its own mode (1920x1080, 16 bit) |
| Network | `io-pkt` with the on-board Ethernet and USB Ethernet adapters (`asix`, `smsc9500`, `usbnet`) |
| On-board Ethernet (`devnp-cgem.so`, interface `cgem0`) | New io-pkt driver for the Cadence GEM MAC in the RP1. Works in the emulator and on real hardware (DHCP, ping, TCP). 1000 Mbit/s links only |
| Wi-Fi (`devnp-bwfm.so`, interface `bwfm0`) | New: io-pkt port of NetBSD's `bwfm` driver for the CYW43455. Open and WPA2-PSK networks, see [Wi-Fi](#wi-fi). Works in the emulator and on real hardware (DHCP, ping, TCP); still a first version |
| I2C (`i2c-dwc-rpi5`, `/dev/i2c1`) | The SDP 8.0 driver for RP1's DesignWare I2C, adapted to the 7.1 `i2c-master` library and to this port's RP1 interrupt handling. See [I2C and SPI](#i2c-and-spi) |
| SPI (`spi-dwc.so`, `/dev/spi0`) | New driver for RP1's DesignWare SSI, written for the 7.1 `spi-master` framework. The SDP 8.0 driver (`src/hardware/spi`, for the `io-spi` framework that 7.1 does not have) is kept but not built |
| PCIe expansion port | **Not ported** (no BCM2712 PCIe driver for SDP 7.1) |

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

The console is the 3-pin debug UART header (115200 8N1). A USB keyboard types into the same
console (`usbkbd-tty`, Swedish layout by default: `-l us` in `usb_start.sh` changes it), and a
shell is also reachable over Bluetooth, see [Bluetooth](#bluetooth).

### Emulator

`images/run-qemu.sh` boots the image on the `raspi5` machine of the
[Ebiroll/qemu-stm32](https://github.com/Ebiroll/qemu-stm32) QEMU fork (`hw/arm/raspi5.c`):

```
QEMU=<qemu build dir>/qemu-system-aarch64 images/run-qemu.sh [sd.img] [bcm2712-rpi-5-b.dtb]
```

That machine has the four Cortex-A76 cores, GIC, debug UART, mailbox and SD controller, and
PCIe2 with RP1 behind it: the two xHCI controllers, the Ethernet MAC, the RP1 UARTs and the
Bluetooth controller. The script starts it with `pciex4-reset=off`, the machine's counterpart of
`pciex4_reset=0` in `config.txt`. Seen working there with the current image: startup, SMP
bring-up through PSCI, the serial console, `msix-rp1` finding RP1, both USB host controllers,
`cgem0` with a DHCP address, the UART0 console (`/dev/ser1`) and Bluetooth up to `/dev/hcibt`;
earlier also the SD driver (mount, write, read back), with an SD image given to the script.
It has no Wi-Fi chip and no RP1 I2C, and its RP1 SPI does not answer like the real controller
(`/dev/spi0` appears, a transfer fails); for those use the hardware, or for Wi-Fi the machine
below.

The fork's fuller `raspi5b` machine also has PCIe2 with RP1 (Ethernet, USB, UARTs), the Bluetooth
controller and, with `sdio-wifi=on`, the Wi-Fi chip. It offers one open network, `qemu-cyw43455`,
so build the image with `ssid=qemu-cyw43455` as the only line of `images/wifi.conf`:

```
qemu-system-aarch64 -M raspi5b,pcie2-preinit=on,kernel-address=0x80000,sdio-wifi=on -m 4G \
    -kernel images/ifs-rpi5.bin \
    -nic user,hostfwd=tcp:127.0.0.1:8000-:8000 \
    -nic user,model=cyw43455-sdio,net=10.0.3.0/24 \
    -serial mon:stdio -display none
```

The first `-nic` is RP1's Ethernet (`cgem0`), with the guest's `qconn` forwarded to port 8000 of
the host; the second is the Wi-Fi chip (`bwfm0`). Give only one `-serial`: a second one replaces
the emulated Bluetooth controller. `RPI5_ADDR=127.0.0.1 tools/qsh.py 'ifconfig bwfm0'` runs a
command in the guest. Verified this way: firmware download, join, DHCP on `bwfm0` and ping of
its gateway.

### If USB does not come up

Run `msix-rp1 -vv -i 6,31,36` on the target. It prints the RP1 BARs, the PCIe windows and the
per-interrupt configuration it found and programmed. `msix-rp1 -B` prints the DMA offset that
`usb_start.sh` passes to `io-usb-otg` as `bmstr=`.

### I2C and SPI

`i2c_spi_start.sh` in the image starts one bus of each on the 40-pin header:

| Bus | Device | Header pins | Driver |
| --- | --- | --- | --- |
| I2C1 | `/dev/i2c1` | SDA GPIO2 (pin 3), SCL GPIO3 (pin 5) | `i2c-dwc-rpi5 -p0x1f00074000 -c200000000 -q0xa8 --u1` |
| SPI0 | `/dev/spi0` | MOSI GPIO10 (19), MISO GPIO9 (21), SCLK GPIO11 (23), CE0 GPIO8 (24), CE1 GPIO7 (26) | `spi-master -u0 -d dwc base=0x1f00050000` |

Both controllers are in RP1. The pins are switched to their bus function with
`gpio-rp1` first (`gpio-rp1 funcs` lists what each pin can do); other RP1
buses can be started the same way on other pins with another address and
unit number. The I2C interrupt (RP1 interrupt 8, GIC 168) is in the list
`rp1_start.sh` gives to `msix-rp1`.

Tools in the image:

```
i2c-scan -v                 # which addresses answer on /dev/i2c1
isend / isendrecv           # the SDP's I2C command line tools
spi-test                    # 16 bytes on /dev/spi0, prints what came back
spi-test -c 1 -s 4000000 -m 3 -b 16 de ad be ef
wittypi                     # state of a Witty Pi 5 HAT at address 0x51
```

To check SPI without any wiring, restart the driver with its controller in
loopback and run the test again; it then has to read back what it sent:

```
slay spi-master
spi-master -u0 -d dwc base=0x1f00050000,loopback
spi-test -n 200 -s 20000000
```

The SPI driver polls the controller. The controller lowers the chip select
by itself while its transmit FIFO holds data, so the driver loads up to 64
words before selecting the device and keeps the FIFO fed after that; a
longer transfer could in principle see the chip select rise if the driver
thread is held up. Words of 4 to 32 bits, most significant bit first, chip
select active low, all four clock modes, no DMA.

Status, on a Raspberry Pi 5 rev 1.0: both start at boot. SPI passes the
loopback test with 8, 16 and 32 bit words, clock modes 0 and 3, 1 to 20 MHz
and 200 bytes in one transfer; on the pins a transfer completes (nothing was
connected to answer). With a logic analyzer on MOSI and SCLK, eight bytes
sent at 500 kHz decode as sent, in 64 evenly spaced clock pulses, and 200
bytes at 2 MHz go out as 1600 pulses without a gap. With the analyzer on
the chip selects as well, a transfer to device 1 in clock mode 3 shows CE1
low from 1.5 us before the first clock pulse to 1 us after the last, and
one to device 0 shows CE0 low around its 64 pulses in the same way; both
decode as sent. During transfers of 120 and 200 bytes the analyzer (a 24 MHz
clone on flying leads) also showed single-sample spikes, 83 ns, on the CE0
channel while the clock ran on without a gap; they are taken for crosstalk,
since the controller stops its clock when it releases the chip select, but
that has not been confirmed with an oscilloscope. I2C was checked with a logic analyzer on the bus and a Witty Pi 5 HAT
as the device: `i2c-scan` finds it at address 0x51, the analyzer decodes
all 112 address probes with one acknowledge, a write followed by a read
with a repeated start, and a clock of 103 kHz.

`wittypi` reads that HAT's state (firmware version, supply voltages, output
current, power state, clock, temperature) and changes nothing on it.

Checked the same way: UART0 on pin 8 (`echo text > /dev/ser1` decodes at
115200 baud without framing errors; receive was not tested) and GPIO
outputs (`gpio-rp1 set <n> op dh`/`dl` on GPIO20 and GPIO21).

### Wi-Fi

The radio's Wi-Fi side (CYW43455) is an SDIO card on the BCM2712's second SD
controller at `0x1001100000`, not on RP1. Its power line `WL_ON` is BCM2712
GPIO 28, its pins are GPIO 30-35. `wifi_start.sh` in the image sets the pins,
takes the chip through reset, loads the driver and starts a DHCP client:

| Piece | What | From |
| --- | --- | --- |
| Driver | `devnp-bwfm.so`, interface `bwfm0`: a port of NetBSD's `bwfm(4)` to io-pkt, with its own SDIO host for the controller | this BSP (`src/hardware/devnp/bwfm`), ISC licence |
| Firmware | `brcmfmac43455-sdio.bin`, `.txt`, `.clm_blob` in `/etc/firmware` | Raspberry Pi's `firmware-nonfree` repository |
| Network | `/etc/wifi.conf` with the lines `ssid=<name>` and, for WPA2, `psk=<passphrase>` | you |

Neither the firmware nor the network file is in this repository. Put them
into `images/` before building the image (they are optional there, and
`.gitignore` keeps them out of a commit):

```
B=https://raw.githubusercontent.com/RPi-Distro/firmware-nonfree/bookworm/debian/config/brcm80211
curl -L -o images/brcmfmac43455-sdio.bin      $B/cypress/cyfmac43455-sdio-minimal.bin
curl -L -o images/brcmfmac43455-sdio.clm_blob $B/cypress/cyfmac43455-sdio.clm_blob
curl -L -o images/brcmfmac43455-sdio.txt      $B/brcm/brcmfmac43455-sdio.txt
printf 'ssid=MyNetwork\npsk=my passphrase\n' > images/wifi.conf
```

**Use the `minimal` firmware build.** The SDP's `wpa_supplicant` has no
driver for this kind of interface, so the WPA2 handshake is left to the
chip's firmware, and of Raspberry Pi's two builds only `minimal` contains
that supplicant (`idsup` in its build name). With the `standard` build the
board associates but never gets keys, and no data passes. The passphrase is
stored in clear text in the image.

Without the firmware files `wifi_start.sh` skips Wi-Fi; without
`/etc/wifi.conf` it loads the driver and joins nothing. By hand:

```
mount -T io-pkt -o conf=/etc/wifi.conf /lib/dll/devnp-bwfm.so
ifconfig bwfm0 up
dhclient -nw bwfm0
ifconfig bwfm0          # ssid, bssid, channel, "status: active", address
```

Driver options (`use devnp-bwfm.so`): `conf=file`, `fwdir=dir` (default
`/etc/firmware`), `verbose[=N]`. Before the driver is loaded the chip has to
come fresh out of reset (`WL_ON` low, then high), as `wifi_start.sh` does:
after an aborted SDIO transfer the chip answers every register read with the
data of the read before. Two test tools are in the image as well:
`wifi-probe` (reads the chip's ID) and `wifi-fwload -s` (loads the firmware
and scans, without the network stack).

Status: runs on a real Raspberry Pi 5 (rev 1.0, 8 GB) and in QEMU against an
emulated chip. On the board: joins a WPA2-PSK network on 5 GHz at boot, gets
an address by DHCP, ping and TCP in both directions. This is a first
version:

* the chip is polled every 3 ms instead of using its interrupt, so
  round-trip times are uneven (8 to 110 ms measured) and throughput has not
  been measured;
* some control requests to the firmware get no answer right after the radio
  is brought up or during a scan; the driver sends them again after 400 ms.
  The cause is not known;
* the chip's sleep mode is not used, and the bring-up prints debug lines to
  `slog2info`;
* one network, station mode only; WPA2-PSK with CCMP or open. No WPA3, no
  access point mode, no roaming control;
* not tried on a D0 stepping board (rev 1.1, 16 GB).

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
