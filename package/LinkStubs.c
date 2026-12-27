// SPDX-License-Identifier: BSD-2-Clause-Patent
// No-op definitions of the probe hooks the patched XNU references while pipa_defconfig leaves their component out.
// Each hook runs only on its boot argument, which board.toml does not pass; the kernel link needs the symbol anyway.

// offline-component-load-probes.patch, bsd_init: called on offline-legacy-register=1 (NativeLegacyDisplay). Weak: with
// CONFIG_XNU_NATIVE_LEGACY_DISPLAY the display archive's LegacyDisplayProbe.cpp defines the real probe.
void native_legacy_display_probe(void);
__attribute__((weak)) void native_legacy_display_probe(void)
{
}

// NativeHidInput registers its button callback with a board button driver (power, volume up/down). Weak: Buttons.c (in the
// display archive) defines the real one. The kernel is linked statically, where an undefined weak reference does not link.
void native_buttons_set_sink(void (*sink)(void *, unsigned), void *context);
__attribute__((weak)) void native_buttons_set_sink(void (*sink)(void *, unsigned), void *context)
{
  (void)sink;
  (void)context;
}

// NativeAdrenoPublish.cpp (CONFIG_XNU_NATIVE_ADRENO) hands the Metal plugin's exported pipeline caches to the board log, which
// UniXNU-tb128fu's BootLog.c writes into NativeUfs's export region. pipa has no UFS write path yet: -4 is BootLog.c's answer
// when there is no export region.
typedef unsigned int u32;
/* Stack allocation alignment shift (32 KiB = 1 << 15) for 4 KiB native kernels;
 * bound by XnuPrelink 24A446/26C5035r fixtures for AMFI _CEElementIterate stack check. */
const int unixnu_kernel_stack_shift = 15;

/* Optional macOS 27.3 exit-trace hook (macos-droidvm-k27-parity.patch). */
void native_exit_trace(int pid, const char *name, int status);
void native_exit_trace(int pid, const char *name, int status)
{
  (void)pid;
  (void)name;
  (void)status;
}

int boot_log_export_put(u32 generation, u32 total, u32 offset, const void *data, u32 size);
int boot_log_export_put(u32 generation, u32 total, u32 offset, const void *data, u32 size)
{
  (void)generation;
  (void)total;
  (void)offset;
  (void)data;
  (void)size;
  return -4;
}

// UniXNU main's ArmCpu (2026-12-18, 1e2da72) declares these weak_import, and the arm64e static link cannot leave an undefined weak
// reference (its authenticated pointer has no target). The sheng XNU patches that define them are not part of the pipa kernel:
// no platform idle hooks (XNU never calls them, so ArmCpu's idle path stays unused), the panel never reads as "off", the system
// never reads as sleeping and no GPU render is ever active. Weak, so a real definition replaces them.
__attribute__((weak)) void *arm64_platform_idle_enter_hook;
__attribute__((weak)) void *arm64_platform_idle_resume_hook;
__attribute__((weak)) volatile u32 native_legacy_panel_off;
__attribute__((weak)) volatile u32 sheng_system_sleeping;
// sheng_sched_has_active_gpu_render is defined in PipaPlatformSleep.cpp (strong, as ArmCpu's authenticated pointer needs).
