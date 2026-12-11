.. SPDX-License-Identifier: GPL-2.0

==============================================
Sharp Zaurus SL-Cxx00 (Spitz family) on PXA27x
==============================================

The Sharp Zaurus SL-C1000, SL-C3000, SL-C3100 and SL-C3200 are PDAs based on
the PXA270 SoC. They boot from a device tree. The board file of the Spitz
family was removed.

Models
======

=========== ============== ======================== =========================
Model       Code name      Device tree              Compatible
=========== ============== ======================== =========================
SL-C3000    Spitz          pxa270-sharp-zaurus-     sharp,spitz
                           spitz.dtb
SL-C3100    Borzoi         pxa270-sharp-zaurus-     sharp,borzoi,
                           borzoi.dtb               sharp,spitz
SL-C3200    Terrier        pxa270-sharp-zaurus-     sharp,borzoi,
                           borzoi.dtb               sharp,spitz
SL-C1000    Akita          pxa270-sharp-zaurus-     sharp,akita,
                           akita.dtb                sharp,spitz
=========== ============== ======================== =========================

The device trees are in arch/arm/boot/dts/intel/pxa. The Spitz, Borzoi and
Terrier trees share the description in pxa270-sharp-zaurus-spitz.dtsi, which
includes pxa270-sharp-zaurus-common.dtsi. The Akita has an own tree on the
common description. It has no internal hard disk, only one CompactFlash slot,
and a different SCOOP assignment.

The NAND flash differs per model. The SL-C3000 uses a two-byte bad block
marker and the default OOB layout. The SL-C3100, SL-C3200 and SL-C1000 use a
one-byte bad block marker and the factory "akita" OOB layout
(``sharp,ecc-layout = "akita"``).

Configuration
=============

Select CONFIG_ARCH_PXA, CONFIG_MACH_PXA27X_DT, CONFIG_PXA_SHARPSL and the
model (CONFIG_MACH_SPITZ, CONFIG_MACH_BORZOI or CONFIG_MACH_AKITA). The power
management needs CONFIG_SHARPSL_PM and CONFIG_SHARP_SCOOP. The spitz_defconfig
file enables them.

The bootloader of the Zaurus does not pass a device tree. Append the device
tree of the model to the zImage (CONFIG_ARM_APPENDED_DTB), for example::

  cat arch/arm/boot/zImage \
      arch/arm/boot/dts/intel/pxa/pxa270-sharp-zaurus-borzoi.dtb > zImage-dtb

Hardware description
====================

SCOOP
  Two SCOOP companion chips provide GPIO lines for the power of the SD and
  CompactFlash slots, the backlight, the charger, the LEDs and the audio mute
  lines. See Documentation/devicetree/bindings/gpio/sharp,scoop-gpio.yaml.

NAND flash
  The flash is behind the static memory controller. The partitions come from,
  in this order, the "mtdparts=" command line, a "partitions" node and the
  Sharp partition table on the flash (smf, root and home).

PC Card and CompactFlash
  The PXA27x PCMCIA controller has two sockets. Socket 0 is the external
  CompactFlash slot (SCOOP #1, card detect on GPIO 94). Socket 1 is the
  internal CompactFlash slot of the SL-C3000, SL-C3100 and SL-C3200, which
  holds the hard disk (SCOOP #2, no card detect interrupt, polled). The
  SL-C1000 has only the external slot. The sharpsl-pcmcia driver drives both.

USB
  Port 2 is shared between the OHCI host and the device controller. The
  device tree selects host mode with ``marvell,up2ocr-host``. The device
  controller node is disabled.

Audio
  A WM8750 codec on the I2S controller, described by the
  ``sharp,spitz-audio`` card.

Power management
  The sharpsl-pm driver reads the battery and the charger through the MAX1111
  ADC, drives the charge LED and handles the On/Off key and the lid switch.
  The device wakes from sleep through the On/Off key, the keypad and the RTC
  alarm.

Status
======

The SL-C3100 is the model tested on hardware. The SL-C3000 and SL-C1000
device trees build, but were not tested. On the SL-C1000 the sleep pin
states (PGSR2 and PGSR3) are the ones of the SL-C3000.

Suspend to RAM does not resume on every boot. The cause is not yet known.
