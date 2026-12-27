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
| `UniXNU.patch` | UniXNU/UniXNU | `d87c345b` | macOS 27.3 driver roots for this tablet, stub names |
