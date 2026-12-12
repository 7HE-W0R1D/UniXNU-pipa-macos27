# Install macOS 27.3 so the tablet boots it without a computer

This is research software (software PAC on a CPU without PAC). It replaces the boot image in slot `b`; read the whole page first.
Everything below was done on one Xiaomi Pad 6 (pipa, 128 GB, unlocked) on 2026-12-12.

No Apple software is published here. You build the image from your own legally obtained macOS 27.3 (26C5035r) IPSW and your
tablet's stock ROM, as in the README.

## What you need

- The macOS system already written to `userdata` and booting with `fastboot boot` (README, "macOS 27"). The Data volume keeps
  its changes across boots.
- A `boot.img` from `./unixnu bootimg ... --os macos-27` that RAM-boots to the desktop. Ours is 237,713,408 B: a 2.8 MB UEFI
  plus a 224 MiB FAT32 RAM disk, too large for `boot_a`/`boot_b` (192 MiB = 0xC000000 B).
- `mtools` (`mformat`, `mcopy`), Python 3, Android platform tools.

## 1. Make the image fit the boot partition

```sh
python3 scripts/shrink-bootimg.py boot.img boot-persistent.img --drop-arg pipa-restart-after=
```

The tool copies the RAM disk's files into a FAT32 volume just large enough, checks every file reads back identically,
removes the timed restart argument (if your image has one), and writes the new size and the boot header's image ID. It
stops if the result is larger than 192 MiB. Ours: 195,770,368 B, SHA-256
`c1f35b22e34a64dc1d32a5f06092a859a3f834ceb431eda9b3abd037b4f17f31` (a rebuild from other inputs gives another hash).

## 2. Test it first, without writing anything

```sh
fastboot boot boot-persistent.img
```

Continue only if it reaches the desktop.

## 3. Check the slots (read-only)

```sh
fastboot getvar current-slot
fastboot getvar slot-successful:b
fastboot getvar slot-unbootable:b
```

Expected: `b`, `yes`, `no`. If slot `b` is not the active, successful slot, stop: a slot that is not marked successful is
abandoned by the bootloader after a few boots that macOS cannot mark as successful.

## 4. Flash and reboot

```sh
fastboot flash boot_b boot-persistent.img
fastboot reboot
```

The tablet starts macOS by itself (our tablet: network after 81 s, desktop after about 2 minutes).

## Getting back to fastboot

- From macOS: restart (`sudo shutdown -r now`), hold **volume up + volume down for 3 s**, or any kernel panic: the kernel
  sets the PMIC's reboot reason to bootloader, so every restart lands in fastboot. `fastboot reboot` starts macOS again.
- From power-off: **volume down + power**.
- RAM boots (`fastboot boot other.img`) keep working.
- Not tested: a hang without a panic (holding power about 10 s should restart into fastboot).

## Undo

```sh
fastboot flash boot_b stock/boot.img     # boot.img from your stock ROM's payload.bin
```

Android also needs its own `userdata` back (`fastboot -w` or a full stock fastboot ROM), because the macOS install replaced it.
