# Device agent guide

This repository owns the Xiaomi Pad 6 (`pipa`, SM8250-AC) board DTS, SoC profile, board drivers, component
selection, firmware list and packaging. The profile in daily use is `macos-27.3-26C5035r`.

## Read first

| Task | Required reading |
| --- | --- |
| Every change | [README.md](README.md), [porting.toml](porting.toml), [record guide](https://unixnu.com/porting/records) |
| Hardware | [Device tree](https://unixnu.com/porting/device-tree), `socs/sm8250/`, the `*Board.h` file of the subsystem |
| Submodules, UniXNU components, GPU driver | [patches/submodules/README.md](patches/submodules/README.md) |
| Kernel patches | [Source and patches](https://unixnu.com/xnu/source-and-patches), `patches/xnu/series`, `patches/xnu-12377/series` |
| Firmware files | [proprietary-files.txt](proprietary-files.txt) |
| Installing | [docs/INSTALL-PERSISTENT.md](docs/INSTALL-PERSISTENT.md) |

## Rules

1. Never commit Apple files, vendor firmware, device serial numbers, platform seeds or build outputs.
2. Test an image from RAM (`fastboot boot`) first. Flashing, erasing or repartitioning needs the owner's yes each time.
3. Keep `kernel_args` below 1000 bytes and `boot.img` within the 192 MiB `boot_b` partition.
4. The A77 and A55 cores have neither pointer authentication nor LRCPC2. Userspace code needs the PAC rewrite and
   Rust code needs `-C target-feature=-rcpc2`.
5. Do not read MDSS/DPU registers at `0xae01000` from the kernel, or SP, TPL1 and RB registers of a running or hung GPU.
6. Video decoding lives in [PipaVenus](https://github.com/7HE-W0R1D/PipaVenus) (GPL-2.0-only). Do not copy it here.
7. Keep host checks and tablet results apart in every record.

## Checks before a commit

```sh
python3 scripts/check-pipa.py --board-only
cc -std=c11 -Wall -Wextra -Werror -Ipackage package/AudioTests.c -o /tmp/pipa-AudioTests && /tmp/pipa-AudioTests
python3 ../UniXNU/scripts/porting-record.py check --device . --base origin/main
```

Run the `package/*Tests.c` file of each subsystem you change. Update the findings or evidence of each affected area
in `porting.toml` in the same change.
