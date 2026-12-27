# Patches for submodules and UniXNU components

These changes are needed for the current state but live in other repositories. Apply each one inside the repository it names, at the
commit it names, before building.

| Patch | Repository | Commit | Content |
| --- | --- | --- | --- |
| `Adreno650.patch` | xVanTuring/Adreno650 (`drivers/Adreno650`) | `01db67e0` | GPU restart after a hang, private GPU maps, coherent read-only imports |
| `PipaUfs.patch` | xVanTuring/PipaUfs (`drivers/PipaUfs`) | `5c64c012` | up to 8 reads at once, link report, boot slot mark |
| `ArmSmmu4K.patch` | xVanTuring/ArmSmmu4K (`kits/ArmSmmu4K`) | `6d4441db` | faults of one client no longer block the others |
| `GopFramebuffer.patch` | UniXNU/GopFramebuffer | `96c18349` | frames shown in step with the panel's refresh |
| `ArmCpu.patch` | UniXNU/ArmCpu | `13a27d44` | what a core finds after a deep power-down (measurement), PSCI OS-initiated mode switch |
| `ArmDTPlatform.patch` | UniXNU/ArmDTPlatform | `8491e986` | restart into fastboot, power management of Apple's virtual USB controller (cameras) |
| `Ath12kWifi.patch` | UniXNU/Ath12kWifi | `61c3fac1` | longer join time and renewed scan entries for CPUs without pointer authentication, wait for the radio before sleep, arm64 supplicant. That repository states no licence; the patch follows its terms |
| `UniXNU.patch` | UniXNU/UniXNU | `d87c345b` | macOS 27.3 driver roots for this tablet, stub names |
| `NativeMetal.patch` | UniXNU/NativeMetal | `0389d5f` | the Adreno 650 port of the Metal driver, see below |
| `Mesa.patch` | mesa/mesa | `85fda3b` | pixel shader inputs without gaps, needed by `NativeMetal.patch` |

## Metal driver (Adreno 650)

`NativeMetal.patch` is the source of the driver on our tablet: Adreno 650 command stream and shader target, compressed
private images, tiles for Maps, frame starts in step with the panel, copies between private linear images (map text).

Credits: the first A650 shader target is by [cyjin-yl](https://github.com/cyjin-yl/NativeMetal) (MIT); the patch also
carries UniXNU/NativeMetal pull requests
[#83](https://github.com/UniXNU/NativeMetal/pull/83) (huanmeng),
[#92](https://github.com/UniXNU/NativeMetal/pull/92) (Filip Navara) and
[#118](https://github.com/UniXNU/NativeMetal/pull/118) (Tinnci), fitted to this chip. NativeMetal is
BSD-2-Clause-Patent, Mesa is MIT.

Needed: Xcode, `meson`, `mako`, `ninja`, GNU bison 3 or newer (macOS ships 2.3), Rust 1.98.0 with `rust-src`, and `llvm-objcopy` or
Rust's `rust-objcopy`. From this repository, with a new work directory:

```sh
export NM=$HOME/nm-work PIPA=$PWD
git clone https://github.com/UniXNU/NativeMetal $NM/NativeMetal
git -C $NM/NativeMetal checkout 0389d5fdb4c1875636ea702c91396a204ecc29da
git -C $NM/NativeMetal apply $PIPA/patches/submodules/NativeMetal.patch
git clone https://gitlab.freedesktop.org/mesa/mesa.git $NM/mesa
git -C $NM/mesa checkout 85fda3b36405bcaea8bffc64aa4f2651dc90770d
git -C $NM/mesa apply $PIPA/patches/submodules/Mesa.patch
sh scripts/nativemetal/build-mesa-arm64e.sh
OBJCOPY=$(command -v llvm-objcopy) sh scripts/nativemetal/build-nmv2-bundle.sh
```

The result is `$NM/out-nmv2/NativeAdrenoMetalV2.bundle`, not signed and still with PAC instructions.
`scripts/nativemetal/add-nmv2-to-addon.py` rewrites and signs it and adds it to the GPU addon; the boot argument
`pipa-metal-v2=1` selects it.
