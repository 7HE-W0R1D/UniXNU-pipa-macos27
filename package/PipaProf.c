/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Sampling profiler for speed work, root only, off until started (samples are taken by patches/xnu-12377/13-pipa-sampling-profiler.patch):
 *   kern.pipa_prof       write N > 0: take N samples (at most 60,000) from now on; 0: stop and free the buffer.
 *                        read: the number of samples taken so far
 *   kern.pipa_prof_data  read: the records, 10 little-endian 64-bit words each
 *   kern.pipa_lag        write anything: start recording; read: the last 4,096 finger reports and frames, 3 words each: time (us), kind (1 finger down or
 *                        moved, 2 lifted, 4 frame submitted, 5 its copy started, 6 its copy done), x | y << 16
 *   kern.pipa_touch_play write: "X0 Y0 X1 Y1 HOLD_MS MOVE_MS" (TouchProbe.cpp), one scripted finger
 *   kern.pipa_tlb        read: sCR0 of the apps and the GPU SMMU and the mean time of one broadcast TLB flush; write a mask
 *                        of the SMMUs that stay out of the CPUs' TLB flushes (1 apps, 2 GPU); 0, as the firmware leaves them, at boot, and 1
 *                        from the touch probe's start (the GPU's stays 0, perf53)
 *   kern.pipa_slow_cores mask of the slow cores (15 here: cores 0-3 are Cortex-A55, 4-7 Cortex-A77), which foreground work then avoids while a
 *                        fast one is idle; 15 from the touch probe's start (patches/xnu-12377/14-pipa-core-preference.patch)
 *                        add 256: a fast core that goes idle takes over the foreground thread of a slow one
 *                        (22-pipa-core-pull.patch); add 512: background work stays on the slow cores;
 *                        add 1024: urgent work (the window server) takes a fast core from an app; 1807 from the touch probe's start
 *   kern.pipa_pulls      read: how often a fast core did so
 *   kern.pipa_direct     write "MODE [LATCH_US]": 1 turns the display bank's translation on (NativeUfs.cpp pipa_dpu_enable, undone by itself at
 *                        a fault), 2 also makes the compositor's frames go to the display directly (NativeLegacyDisplay.cpp), 0 the GPU copy
 *                        again (the translation stays); read: mode, latch, bank state and the direct-path counters
 *   kern.pipa_llcc       system cache slices, bits: 1 CPUs, 2 SMMU table walks, 4 write cache (SysCache.h); read: their state
 *   kern.pipa_gpu_coherent 1, as at boot: the GPU reads new read-only imports through the CPU caches, no cleaning; 2: so mapped but cleaned;
 *                        0: not so mapped; read: mode, imports mapped so, refused
 *   kern.pipa_vsync      1: the panel's refresh interrupt on, which the display's tick and the direct flips then follow; 0: off, as at boot;
 *                        read: on, refreshes, last, shortest and longest interval (us), interrupts that came too soon
 *   kern.pipa_pace       refreshes a directly displayed frame stays at least before the next one (2: an even 60 a second; 0 or 1: no pacing;
 *                        +16: the first one after a pause waits one refresh more, as a reserve;
 *                        256 * N: a pause is N refreshes more than that)
 *   kern.pipa_ro_clean   how the GPU's read-only imports are cleaned: 0 whole every 50 ms, 1 spread over the submissions, 2 also without dropping the
 *                        CPU's lines (NativeAdrenoVm.cpp); a write starts the counters again
 *   kern.pipa_camera     write 1 (clock and power state), 2 (read both camera sensors' chip IDs) or 3 (and scan their buses, reads only);
 *                        read: the result (PipaCamera.cpp pipa_camera_command, CameraProbe.h); 4 to 12 take one raw frame (CameraCapture.h; 10 and 11 focus the rear lens)
 *   kern.pipa_camera_frame  that frame, packed RAW10 (sysctl -b)
 * While the sampler runs, a thread interrupts every core about once a millisecond. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include <string.h>
#include <libkern/OSAtomic.h>
#include <kern/thread.h>
#include <IOKit/IOLib.h>

#define WORDS 10
#define MOST 60000u

extern uint64_t *volatile pipa_prof_buffer;
extern volatile uint32_t pipa_prof_next, pipa_prof_limit;
extern unsigned int cpu_broadcast_xcall_simple(boolean_t self, void (*function)(void *), void *argument);

static uint64_t *held;          /* kept until the next start or stop, so that it can be read after the end */
static uint32_t held_records;
static volatile UInt32 running;

static void nothing(void *unused)
{
#pragma unused(unused)
}

static void ticker(void *unused, wait_result_t result)
{
#pragma unused(unused, result)
    while (pipa_prof_next < pipa_prof_limit) {
        cpu_broadcast_xcall_simple(FALSE, nothing, NULL);
        IOSleep(1);
    }
    pipa_prof_buffer = NULL;
    IOSleep(20);                /* no interrupt still holds the pointer after this */
    running = 0;
    thread_terminate(current_thread());
}

static int start_or_stop(int samples)
{
    thread_t thread;
    if (samples < 0 || (unsigned)samples > MOST) return EINVAL;
    pipa_prof_limit = 0;
    for (int i = 0; running && i < 200; ++i) IOSleep(5);
    if (!OSCompareAndSwap(0, 1, &running)) return EBUSY;
    if (held) IOFreeData(held, (size_t)held_records * WORDS * 8);
    held = NULL;
    held_records = 0;
    if (!samples) { running = 0; return 0; }
    held = IOMallocZeroData((size_t)samples * WORDS * 8);
    if (!held) { running = 0; return ENOMEM; }
    held_records = (uint32_t)samples;
    pipa_prof_next = 0;
    pipa_prof_limit = (uint32_t)samples;
    OSMemoryBarrier();
    pipa_prof_buffer = held;
    if (kernel_thread_start(ticker, NULL, &thread) != KERN_SUCCESS) {
        pipa_prof_buffer = NULL;
        IOSleep(20);
        running = 0;
        return ENOMEM;
    }
    thread_deallocate(thread);
    return 0;
}

static int prof_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    int value = (int)MIN(pipa_prof_next, held_records), error;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    return start_or_stop(value);
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_prof, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, prof_sysctl, "I", "");

static int data_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (running) return EBUSY;
    if (!held) return ENOENT;
    return SYSCTL_OUT(req, held, (size_t)MIN(pipa_prof_next, held_records) * WORDS * 8);
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_prof_data, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, data_sysctl, "S,pipa_prof", "kernel profiler records");

#define EVENTS 8192u
/* Allocated at the first start (kern.pipa_lag written with any value): the kernel's own data segment has no room for it. */
static struct pipa_lag_event { uint64_t us, kind, at; } *volatile events;
static volatile SInt32 event_count;

void pipa_lag_note(unsigned kind, int x, int y);
void pipa_lag_note(unsigned kind, int x, int y)
{
    uint64_t now;
    struct pipa_lag_event *const all = events;
    if (!all) return;
    absolutetime_to_nanoseconds(mach_absolute_time(), &now);
    const uint32_t i = (uint32_t)OSIncrementAtomic(&event_count) % EVENTS;
    all[i].us = now / 1000;
    all[i].kind = kind;
    all[i].at = (uint64_t)(uint16_t)x | (uint64_t)(uint16_t)y << 16;
}

static int lag_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    const size_t size = EVENTS * sizeof *events;
    if (req->newptr && !events) events = IOMallocZeroData(size);
    if (!events) return req->newptr ? ENOMEM : ENOENT;
    return req->oldptr || !req->newptr ? SYSCTL_OUT(req, events, size) : 0;      /* the reader sorts by time */
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_lag, CTLTYPE_OPAQUE | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, lag_sysctl, "S,pipa_lag", "finger reports and frames");

extern int pipa_touch_play(int x0, int y0, int x1, int y1, int hold_ms, int move_ms);
static int play_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    char text[64] = "";
    int v[6], error;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    error = sysctl_handle_string(oidp, text, sizeof text, req);
    if (error || !req->newptr) return error;
    if (sscanf(text, "%d %d %d %d %d %d", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) return EINVAL;
    return pipa_touch_play(v[0], v[1], v[2], v[3], v[4], v[5]) ? EINVAL : 0;
}
/* kern.pipa_touch_every_us: shortest time between two reports of moving fingers (TouchProbe.cpp publish), 0..50000. */
extern volatile uint32_t pipa_touch_every_us, pipa_touch_held;
static int touch_every_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    int value = (int)pipa_touch_every_us, changed = 0;
    const int error = sysctl_io_number(req, value, sizeof value, &value, &changed);
    if (error || !changed) return error;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (value < 0 || value > 50000) return EINVAL;
    pipa_touch_every_us = (uint32_t)value;
    return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_touch_every_us, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, touch_every_sysctl, "I", "");
/* kern.pipa_touch_align: 1, or a wait in us after the hand-over of a frame, delivers the reports of moving fingers in step with the frames (TouchProbe.cpp). */
extern volatile uint32_t pipa_touch_align;
static int touch_align_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    int value = (int)pipa_touch_align, changed = 0;
    const int error = sysctl_io_number(req, value, sizeof value, &value, &changed);
    if (error || !changed) return error;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (value < 0 || value > 16000) return EINVAL;
    pipa_touch_align = (uint32_t)value;
    return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_touch_align, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, touch_align_sysctl, "I", "");
static int touch_held_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    return sysctl_io_number(req, (int)pipa_touch_held, sizeof(int), NULL, NULL);
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_touch_held, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, touch_held_sysctl, "I", "");
SYSCTL_PROC(_kern, OID_AUTO, pipa_touch_play, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, play_sysctl, "A", "");

/* The apps SMMU's sCR0, see GpuProbe.cpp pipa_gpu_smmu_private. Its streams here are pass-through or use fixed tables. */
#define APPS_SMMU 0x15000000ULL
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern boolean_t ml_set_interrupts_enabled(boolean_t enable);
extern int pipa_gpu_smmu_private(int on, uint32_t *value);
static volatile uint32_t *apps_smmu;

static uint32_t apps_smmu_private(int on)
{
    if (!apps_smmu) return 0;
    if (on >= 0) {
        const uint32_t cr0 = *apps_smmu;
        *apps_smmu = on ? cr0 | 0x1800u : cr0 & ~0x1800u;
        __asm__ volatile("dsb sy" ::: "memory");
    }
    return *apps_smmu;
}

extern volatile uint64_t pipa_slow_cores;
void pipa_apps_smmu_init(void);
void pipa_apps_smmu_init(void)
{
    pipa_slow_cores = 15 | 0x700;
    const vm_offset_t at = ml_io_map(APPS_SMMU, 0x1000);
    if (!at) return;
    apps_smmu = (volatile uint32_t *)at;
    /* At once: starting the desktop is mostly page-table work. Every translating bank of this SMMU is flushed through its own registers when it
     * is set up (UsbHostBoard.h usbh_smmu_configure_coherent, NativeUfs.cpp dpuEnable); all other streams are pass-through. */
    const uint32_t before = *apps_smmu;
    IOLog("PipaTlb: apps SMMU sCR0 %08x -> %08x\n", before, apps_smmu_private(1));
}

static int tlb_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    char text[128] = "";
    uint32_t gpu = 0;
    uint64_t start, end, hz, worst = 0, total = 0;
    int error;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (!req->newptr) {
        const uint64_t page = 0xfffffff000000000ULL >> 12 & 0xfffffffffffULL;   /* an address nothing uses, any ASID */
        for (int i = 0; i < 1000; ++i) {
            const boolean_t on = ml_set_interrupts_enabled(FALSE);
            __asm__ volatile("isb\n\tmrs %0, cntpct_el0\n\tdsb ishst\n\ttlbi vaae1is, %2\n\tdsb ish\n\tisb\n\tmrs %1, cntpct_el0"
                             : "=&r"(start), "=r"(end) : "r"(page) : "memory");
            ml_set_interrupts_enabled(on);
            total += end - start;
            if (end - start > worst) worst = end - start;
        }
        __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
        if (!hz) hz = 19200000;
        (void)pipa_gpu_smmu_private(-1, &gpu);
        snprintf(text, sizeof text, "apps %08x gpu %08x flush mean %llu ns worst %llu ns (clock %llu)", apps_smmu_private(-1), gpu,
                 total * 1000000ULL / hz, worst * 1000000000ULL / hz, hz);
    }
    error = sysctl_handle_string(oidp, text, sizeof text, req);
    if (error || !req->newptr) return error;
    /* Bit 0: the apps SMMU, bit 1: the GPU's. */
    if (text[0] < '0' || text[0] > '3' || text[1]) return EINVAL;
    (void)apps_smmu_private((text[0] - '0') & 1);
    (void)pipa_gpu_smmu_private((text[0] - '0') >> 1, &gpu);
    return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_tlb, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, tlb_sysctl, "A", "");

/* kern.pipa_rtc: the PM8150's real-time counter, UTC minus it now (the value for pipa-rtc=), and what the calendar started from. */
extern int pipa_rtc_seconds(uint32_t *seconds) __attribute__((weak_import));
extern uint64_t pipa_rtc_boot __attribute__((weak_import));
static int rtc_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    char text[96] = "";
    uint32_t counter = 0;
    clock_sec_t secs = 0;
    clock_usec_t usecs = 0;
    if (req->newptr) return EPERM;
    if (!&pipa_rtc_seconds || !&pipa_rtc_boot) return ENOTSUP;
    const int rc = pipa_rtc_seconds(&counter);
    clock_get_calendar_microtime(&secs, &usecs);
    snprintf(text, sizeof text, "rc %d counter %u base %llu boot %llu", rc, counter, (unsigned long long)secs - counter, (unsigned long long)pipa_rtc_boot);
    return sysctl_handle_string(oidp, text, sizeof text, req);
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_rtc, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, rtc_sysctl, "A", "");

extern int pipa_gpu_vm_report(char *buf, size_t n) __attribute__((weak_import));
static int gpu_vm_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    char text[768] = "";
    if (req->newptr) return EPERM;
    if (pipa_gpu_vm_report) (void)pipa_gpu_vm_report(text, sizeof text);
    else strlcpy(text, "no GPU driver", sizeof text);
    return sysctl_handle_string(oidp, text, sizeof text, req);
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_gpu_vm, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, gpu_vm_sysctl, "A", "");

/* kern.pipa_gpu_restart: read: GPU restarts after a hang and the last one; write 1: restart now; 2: hang the GPU on purpose;
 * 3: restart now with the GPU's power taken away and given back; 4: reset the core without
 * draining the bus first, so that the power cycle has to rescue it (GpuProbe.cpp). */
extern int pipa_gpu_restart_report(char *buf, size_t n) __attribute__((weak_import));
extern int pipa_gpu_restart_test(unsigned what) __attribute__((weak_import));
static int gpu_restart_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    char text[320] = "";
    if (!&pipa_gpu_restart_report || !&pipa_gpu_restart_test) return ENOTSUP;
    (void)pipa_gpu_restart_report(text, sizeof text);
    const int error = sysctl_handle_string(oidp, text, sizeof text, req);
    if (error || !req->newptr) return error;
    if (text[0] < '1' || text[0] > '4' || text[1]) return EINVAL;
    return pipa_gpu_restart_test((unsigned)(text[0] - '0')) ? EIO : 0;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_gpu_restart, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, gpu_restart_sysctl, "A", "");

/* kern.pipa_gpu_hang (sysctl -b, root): the records of the last GPU hangs one after another (NativeAdrenoSubmit.cpp capture). */
extern const uint32_t *pipa_gpu_hang_record(unsigned n) __attribute__((weak_import));
static int gpu_hang_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (req->newptr) return EPERM;
    if (!&pipa_gpu_hang_record) return ENOTSUP;
    size_t total = 0;
    for (unsigned n = 0; pipa_gpu_hang_record(n); n++) total += 4 * (size_t)pipa_gpu_hang_record(n)[2];
    if (!total) return ENOENT;
    if (!req->oldptr) return SYSCTL_OUT(req, NULL, total);
    for (unsigned n = 0; pipa_gpu_hang_record(n); n++) {
        const uint32_t *record = pipa_gpu_hang_record(n);
        const int error = SYSCTL_OUT(req, record, 4 * (size_t)record[2]);
        if (error) return error;
    }
    return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_gpu_hang, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, gpu_hang_sysctl, "S", "");

extern unsigned pipa_swpac_report(char *out, unsigned cap) __attribute__((weak_import));
static int swpac_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    const unsigned cap = 16 * 1024;
    if (req->newptr) return EPERM;
    char *text = (char *)IOMalloc(cap);
    if (!text) return ENOMEM;
    text[0] = 0;
    if (pipa_swpac_report) (void)pipa_swpac_report(text, cap);
    else strlcpy(text, "no trap emulator", cap);
    const int error = sysctl_handle_string(oidp, text, cap, req);
    IOFree(text, cap);
    return error;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_swpac, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, swpac_sysctl, "A", "");

/* Root only. kern.pipa_ufs_slots: how many storage reads run at once (0, the start value: one at a time, as before; at most 8).
 * kern.pipa_ufs_queue: what has gone through those slots. drivers/PipaUfs/RootReadQueue.h. */
extern int native_ufs_read_slots(unsigned count) __attribute__((weak_import));
extern void native_ufs_read_stats(unsigned *limit, unsigned long long *reads, unsigned long long *retried, unsigned *most) __attribute__((weak_import));
static int ufs_slots_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (!native_ufs_read_slots || !native_ufs_read_stats) return ENXIO;
    unsigned limit = 0, most = 0;
    unsigned long long reads = 0, retried = 0;
    native_ufs_read_stats(&limit, &reads, &retried, &most);
    int value = (int)limit;
    int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    if (value < 0 || value > 8) return EINVAL;
    return native_ufs_read_slots((unsigned)value) ? EIO : 0;
}
/* Sleep power (PipaPlatformSleep.cpp), root only to write: what the next sleeps turn off, their timed wake, the last one's report. */
extern volatile int pipa_sleep_off __attribute__((weak_import));
extern volatile int pipa_sleep_wake_after __attribute__((weak_import));
extern char pipa_sleep_report[704] __attribute__((weak_import));
extern int pipa_sleep_set_psci(int) __attribute__((weak_import));
extern int pipa_sleep_get_psci(void) __attribute__((weak_import));
extern void pipa_sleep_set_wake_after(int) __attribute__((weak_import));
static int sleep_off_sysctl SYSCTL_HANDLER_ARGS {
  int value = &pipa_sleep_off ? pipa_sleep_off : -1;
  const int error = sysctl_handle_int(oidp, &value, 0, req);
  if (error || !req->newptr) return error;
  if (!&pipa_sleep_off || value < 0 || value > 0x7fff) return EINVAL;
  pipa_sleep_off = value;
  return 0;
}
static int sleep_wake_sysctl SYSCTL_HANDLER_ARGS {
  int value = &pipa_sleep_wake_after ? pipa_sleep_wake_after : -1;
  const int error = sysctl_handle_int(oidp, &value, 0, req);
  if (error || !req->newptr) return error;
  if (!&pipa_sleep_set_wake_after || value < 0 || value > 86400) return EINVAL;
  pipa_sleep_set_wake_after(value);
  return 0;
}
static int sleep_psci_sysctl SYSCTL_HANDLER_ARGS {
  int value = &pipa_sleep_get_psci ? pipa_sleep_get_psci() : -1;
  const int error = sysctl_handle_int(oidp, &value, 0, req);
  if (error || !req->newptr) return error;
  if (!&pipa_sleep_set_psci || value < 0) return EINVAL;
  return pipa_sleep_set_psci(value) ? EIO : 0;
}
static int sleep_report_sysctl SYSCTL_HANDLER_ARGS {
  if (!&pipa_sleep_report) return ENOTSUP;
  return SYSCTL_OUT(req, pipa_sleep_report, strnlen(pipa_sleep_report, sizeof pipa_sleep_report) + 1);
}
extern int pipa_soc_sleep_text(char *, unsigned) __attribute__((weak_import));
static int soc_sleep_sysctl SYSCTL_HANDLER_ARGS {
  if (!&pipa_soc_sleep_text) return ENOTSUP;
  char *text = IOMalloc(2048);
  if (!text) return ENOMEM;
  text[0] = 0;
  (void)pipa_soc_sleep_text(text, 2048);
  const int error = SYSCTL_OUT(req, text, strnlen(text, 2048) + 1);
  IOFree(text, 2048);
  return error;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_soc_sleep, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, soc_sleep_sysctl, "A", "");
extern int pipa_rpmh_dump(char *, unsigned) __attribute__((weak_import));
extern int pipa_sleep_votes_set(const char *) __attribute__((weak_import));
static int rpmh_dump_sysctl SYSCTL_HANDLER_ARGS {
  if (!&pipa_rpmh_dump) return ENOTSUP;
  char *text = IOMalloc(8192);
  if (!text) return ENOMEM;
  text[0] = 0;
  (void)pipa_rpmh_dump(text, 8192);
  const int error = SYSCTL_OUT(req, text, strnlen(text, 8192) + 1);
  IOFree(text, 8192);
  return error;
}
static int sleep_votes_sysctl SYSCTL_HANDLER_ARGS {
  if (!&pipa_sleep_votes_set) return ENOTSUP;
  char next[384];   // write only: reading gives an empty string
  next[0] = 0;
  const int error = sysctl_handle_string(oidp, next, sizeof next, req);
  if (error || !req->newptr) return error;
  return pipa_sleep_votes_set(next) ? EINVAL : 0;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_rpmh_dump, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, rpmh_dump_sysctl, "A", "");
SYSCTL_PROC(_kern, OID_AUTO, pipa_sleep_votes, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sleep_votes_sysctl, "A", "");
SYSCTL_PROC(_kern, OID_AUTO, pipa_sleep_off, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sleep_off_sysctl, "I", "");
SYSCTL_PROC(_kern, OID_AUTO, pipa_sleep_wake_after, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sleep_wake_sysctl, "I", "");
SYSCTL_PROC(_kern, OID_AUTO, pipa_sleep_psci, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sleep_psci_sysctl, "I", "");
extern volatile uint32_t armcpu_sleep_osi __attribute__((weak_import));
extern int armcpu_psci_raw(unsigned long long, unsigned long long, unsigned long long, unsigned long long, long long *) __attribute__((weak_import));
static int psci_osi_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
  if (!&armcpu_sleep_osi) return ENOTSUP;
  int value = (int)armcpu_sleep_osi, changed = 0;
  if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
  const int error = sysctl_io_number(req, value, sizeof value, &value, &changed);
  if (error || !changed) return error;
  armcpu_sleep_osi = value != 0;
  return 0;
}
// kern.pipa_psci_raw: write "fn a b c" in hex, read back the answer.
static char gPsciRawOut[64] = "none";
static int psci_raw_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
  if (!&armcpu_psci_raw) return ENOTSUP;
  if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
  char in[96] = {0};
  if (req->newptr) {
    int e = SYSCTL_IN(req, in, sizeof in - 1 < req->newlen ? sizeof in - 1 : req->newlen);
    if (e) return e;
    unsigned long long v[4] = {0, 0, 0, 0};
    char *q = in;
    for (int i = 0; i < 4; i++) {
      while (*q == ' ') q++;
      if (!*q) break;
      v[i] = strtouq(q, &q, 16);
    }
    long long rc = 0;
    if (armcpu_psci_raw(v[0], v[1], v[2], v[3], &rc)) snprintf(gPsciRawOut, sizeof gPsciRawOut, "refused");
    else snprintf(gPsciRawOut, sizeof gPsciRawOut, "%llx -> %llx (%lld)", v[0], (unsigned long long)rc, rc);
    return 0;
  }
  return SYSCTL_OUT(req, gPsciRawOut, strlen(gPsciRawOut) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_psci_osi, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, psci_osi_sysctl, "I", "");
SYSCTL_PROC(_kern, OID_AUTO, pipa_psci_raw, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, psci_raw_sysctl, "A", "");
SYSCTL_PROC(_kern, OID_AUTO, pipa_sleep_report, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sleep_report_sysctl, "A", "");

// PSCI idle core power-down (ArmCpu): kern.pipa_psci_idle mode 0..4, kern.pipa_psci_panel 1 = treat the panel as off (modes 1, 3, 4
// only power down then), kern.pipa_psci_report the driver's counters.
extern int armcpu_psci_idle_control(int set, int value) __attribute__((weak_import));
extern unsigned armcpu_stats_row(unsigned index, char *row, unsigned size) __attribute__((weak_import));
extern volatile unsigned int native_legacy_panel_off __attribute__((weak_import));
static int psci_idle_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
  if (!&armcpu_psci_idle_control) return ENOTSUP;
  int value = armcpu_psci_idle_control(0, 0), changed = 0;
  if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
  const int error = sysctl_io_number(req, value, sizeof value, &value, &changed);
  if (error || !changed) return error;
  return armcpu_psci_idle_control(1, value) ? EINVAL : 0;
}
static int psci_panel_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
  if (!&native_legacy_panel_off) return ENOTSUP;
  int value = (int)native_legacy_panel_off, changed = 0;
  if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
  const int error = sysctl_io_number(req, value, sizeof value, &value, &changed);
  if (error || !changed) return error;
  native_legacy_panel_off = value != 0;
  return 0;
}
static int psci_report_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
  if (!&armcpu_stats_row) return ENOTSUP;
  char *row = IOMalloc(2048);
  if (!row) return ENOMEM;
  int error = ENOENT;
  for (unsigned i = 0; armcpu_stats_row(i, row, 2048); i++)
    if (!strncmp(row, "[cpu psci]", 10)) {error = SYSCTL_OUT(req, row, strnlen(row, 2048) + 1); break;}
  IOFree(row, 2048);
  return error;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_psci_idle, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, psci_idle_sysctl, "I", "");
SYSCTL_PROC(_kern, OID_AUTO, pipa_psci_panel, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, psci_panel_sysctl, "I", "");
SYSCTL_PROC(_kern, OID_AUTO, pipa_psci_report, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, psci_report_sysctl, "A", "");
SYSCTL_PROC(_kern, OID_AUTO, pipa_ufs_slots, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, ufs_slots_sysctl, "I", "");

static int ufs_queue_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    if (!native_ufs_read_stats) return ENXIO;
    unsigned limit = 0, most = 0;
    unsigned long long reads = 0, retried = 0;
    char line[128];
    native_ufs_read_stats(&limit, &reads, &retried, &most);
    snprintf(line, sizeof line, "limit=%u reads=%llu retried=%llu most_at_once=%u", limit, reads, retried, most);
    return SYSCTL_OUT(req, line, strlen(line) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_ufs_queue, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, ufs_queue_sysctl, "A", "");

/* Diagnostic, root only: the speed of the UFS link (drivers/PipaUfs/NativeUfs.cpp, native_ufs_link). */
extern int native_ufs_link(char *report, unsigned cap) __attribute__((weak_import));
static int ufs_link_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (!native_ufs_link) return ENXIO;
    char *report = IOMalloc(2048);
    if (!report) return ENOMEM;
    const int error = native_ufs_link(report, 2048) ? EIO : SYSCTL_OUT(req, report, strlen(report) + 1);
    IOFree(report, 2048);
    return error;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_ufs_link, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, ufs_link_sysctl, "A", "");

/* The boot slot's "successful" flag in the GPT (drivers/PipaUfs/SlotMark.h). All three are root only. Reading kern.pipa_slot
 * shows both slots and what marking would change; writing 1 to kern.pipa_slot_mark sets the flag (the one write); reading
 * kern.pipa_slot_gpt returns both GPT copies as they are, for a backup. */
extern int native_ufs_slot(int op, char *report, unsigned cap, uint8_t *raw) __attribute__((weak_import));
#define SLOT_REPORT_BYTES 4096u
#define SLOT_GPT_BYTES (2u * 5u * 4096u)
static int slot_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1)
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (!native_ufs_slot) return ENXIO;
    const int raw_wanted = arg2 == 1;
    char *report = IOMalloc(SLOT_REPORT_BYTES);
    uint8_t *raw = raw_wanted ? IOMalloc(SLOT_GPT_BYTES) : NULL;
    int error = ENOMEM;
    if (report && (!raw_wanted || raw)) {
        const int result = native_ufs_slot(raw_wanted ? 2 : 0, report, SLOT_REPORT_BYTES, raw);
        if (result < 0) error = EIO;
        else error = raw_wanted ? SYSCTL_OUT(req, raw, SLOT_GPT_BYTES) : SYSCTL_OUT(req, report, strlen(report) + 1);
    }
    if (report) IOFree(report, SLOT_REPORT_BYTES);
    if (raw) IOFree(raw, SLOT_GPT_BYTES);
    return error;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_slot, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, slot_sysctl, "A", "");
SYSCTL_PROC(_kern, OID_AUTO, pipa_slot_gpt, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 1, slot_sysctl, "", "both GPT copies of the boot LUN, primary then backup");

static int slot_mark_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    static int last = -1;
    int value = last, changed = 0;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    const int error = sysctl_io_number(req, value, sizeof value, &value, &changed);
    if (error || !changed) return error;
    if (value != 1) return EINVAL;
    if (!native_ufs_slot) return ENXIO;
    char *report = IOMalloc(SLOT_REPORT_BYTES);
    if (!report) return ENOMEM;
    last = native_ufs_slot(1, report, SLOT_REPORT_BYTES, NULL);
    printf("pipa slot: %s", report);
    IOFree(report, SLOT_REPORT_BYTES);
    return last == 1 /* already */ || last == 2 /* marked */ ? 0 : EIO;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_slot_mark, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, slot_mark_sysctl, "I", "");

/* Live tuning of the magnetic keyboard's touchpad (PipaKeyboard.cpp reads them on every frame; 0 = built-in default). */
volatile int pipa_kbd_scroll_units = 0, pipa_kbd_scroll_max = 0, pipa_kbd_tap_ms = 0, pipa_kbd_swipe_units = 0, pipa_kbd_idle_ms = 0;
SYSCTL_INT(_kern, OID_AUTO, pipa_kbd_scroll_units, CTLFLAG_RW | CTLFLAG_LOCKED, (int *)&pipa_kbd_scroll_units, 0, "touchpad units of two-finger travel per wheel count (default 120; larger = slower)");
SYSCTL_INT(_kern, OID_AUTO, pipa_kbd_scroll_max, CTLFLAG_RW | CTLFLAG_LOCKED, (int *)&pipa_kbd_scroll_max, 0, "most wheel counts per touchpad frame (default 3)");
SYSCTL_INT(_kern, OID_AUTO, pipa_kbd_tap_ms, CTLFLAG_RW | CTLFLAG_LOCKED, (int *)&pipa_kbd_tap_ms, 0, "longest touch that still counts as a tap, ms (default 250)");
SYSCTL_INT(_kern, OID_AUTO, pipa_kbd_swipe_units, CTLFLAG_RW | CTLFLAG_LOCKED, (int *)&pipa_kbd_swipe_units, 0, "three-finger travel for a swipe, pad units (default 450)");
SYSCTL_INT(_kern, OID_AUTO, pipa_kbd_idle_ms, CTLFLAG_RW | CTLFLAG_LOCKED, (int *)&pipa_kbd_idle_ms, 0, "keyboard poll sleep after an empty frame, ms (default 4)");

/* 1 (default): the touchpad goes to macOS as an Apple multitouch trackpad (PipaTrackpadHid); 0: the driver's own mouse, tap and swipe conversion. */
volatile int pipa_kbd_mt = 1, pipa_kbd_noflipy = 0, pipa_kbd_hold_ms = 3000;
volatile int pipa_thermal_perf = 1;
SYSCTL_INT(_kern, OID_AUTO, pipa_thermal_perf, CTLFLAG_RW | CTLFLAG_LOCKED, (int *)&pipa_thermal_perf, 0, "CPU heat curve: 1 full speed to 75 C, 0 to 65 C");
SYSCTL_INT(_kern, OID_AUTO, pipa_kbd_hold_ms, CTLFLAG_RW | CTLFLAG_LOCKED, (int *)&pipa_kbd_hold_ms, 0, "resting fingers stay down this long without a report (0: lifted after 75 ms)");
SYSCTL_INT(_kern, OID_AUTO, pipa_kbd_mt, CTLFLAG_RW | CTLFLAG_LOCKED, (int *)&pipa_kbd_mt, 0, "touchpad as Apple multitouch trackpad (1) or the driver's own mouse conversion (0)");
SYSCTL_INT(_kern, OID_AUTO, pipa_kbd_noflipy, CTLFLAG_RW | CTLFLAG_LOCKED, (int *)&pipa_kbd_noflipy, 0, "1: leave the pad's Y axis as the controller sends it (default 0: flipped, as on sheng's cover)");

extern int pipa_kbd_report(char *buf, size_t n) __attribute__((weak_import));
static int kbd_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    char text[768] = "";
    if (req->newptr) return EPERM;
    if (pipa_kbd_report) (void)pipa_kbd_report(text, sizeof text);
    else strlcpy(text, "no keyboard driver", sizeof text);
    return sysctl_handle_string(oidp, text, sizeof text, req);
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_kbd, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, kbd_sysctl, "A", "");

static int slow_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    int mask = (int)pipa_slow_cores;
    const int error = sysctl_handle_int(oidp, &mask, 0, req);
    if (error || !req->newptr) return error;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (mask < 0 || (mask & ~0x7ff) || (mask & 0xff) == 0xff) return EINVAL;    /* at least one of the eight stays a fast one */
    pipa_slow_cores = (uint64_t)mask;
    return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_slow_cores, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, slow_sysctl, "I", "");
extern volatile uint32_t pipa_pulls;
SYSCTL_UINT(_kern, OID_AUTO, pipa_pulls, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(uint32_t *, &pipa_pulls), 0, "threads taken over from slow cores");

extern uint32_t pipa_dpu_enable(void) __attribute__((weak_import));
extern volatile uint32_t native_ufs_dpu_state __attribute__((weak_import));
extern volatile uint32_t native_legacy_direct[14] __attribute__((weak_import));  /* UniXNU NativeLegacyDisplay.cpp */
extern volatile uint32_t native_ufs_dpu_check[8] __attribute__((weak_import)), native_ufs_dpu_smmu[24] __attribute__((weak_import));
volatile uint32_t pipa_direct_ready = 0, pipa_direct_starts = 0;   /* written by NativeLegacyDisplay.cpp startDirect */
volatile uint32_t pipa_direct_why[8];                                /* written by NativeLegacyDisplay.cpp kickOnce */
extern volatile uint32_t native_legacy_swapstat[16] __attribute__((weak_import));
volatile uint32_t pipa_direct_mode = 0, pipa_direct_latch_us = 8500;     /* read by NativeLegacyDisplay.cpp */
static int vsync_set(bool on);
/* Once, from the log thread some seconds after the start: frames go straight to the panel, paced by its refresh. pipa-direct=0: not. */
void pipa_display_start(void);
void pipa_display_start(void)
{
    uint32_t mode = 2;
    PE_parse_boot_argn("pipa-direct", &mode, sizeof mode);
    if (mode < 2 || pipa_direct_mode || !&pipa_dpu_enable || (pipa_dpu_enable() >> 16) != 0x8000 || vsync_set(true)) return;
    pipa_direct_mode = 2;
}
static int direct_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    char text[1024] = "";
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (!&pipa_dpu_enable || !&native_ufs_dpu_state || !&native_legacy_direct[0]) return ENOTSUP;
    if (!req->newptr) {
        const volatile uint32_t *d = native_legacy_direct;
        snprintf(text, sizeof text, "mode %u latch %u bank %08x flips %u mapped %u mapfail %u slow %u worst %u us total %u us letgo %u copy %u "
                 "boot %u gpuwaits %u gpuwait-total %u us gpuwait-worst %u us gpuwait>=250ms %u gpuwait>=8ms %u", pipa_direct_mode, pipa_direct_latch_us,
                 native_ufs_dpu_state, d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], d[8], d[9], d[10], d[11], d[12], d[13]);
        size_t at = strlen(text);
        {
            const volatile uint32_t *y = pipa_direct_why;
            snprintf(text + at, sizeof text - at, " | why direct %u off %u half %u bypass %u latch %u fmt %08x/%u", y[0], y[1], y[2], y[3], y[4], y[5], y[6]);
            at = strlen(text);
        }
        if (&native_legacy_swapstat[0]) {
            const volatile uint32_t *q = native_legacy_swapstat;
            snprintf(text + at, sizeof text - at, " | swaps %u kicks %u busy %u notready %u nohead %u latchbusy %u fence %u copy %u blank %u flips %u latched %u "
                     "retired %u", q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7], q[8], q[9], q[10], q[11]);
            at = strlen(text);
        }
        if (&native_ufs_dpu_check[0] && &native_ufs_dpu_smmu[0]) {
            const volatile uint32_t *c = native_ufs_dpu_check, *m = native_ufs_dpu_smmu;
            /* check: TTBR0 lo, TCR, FSR before, FSR in the watch, FAR lo, FAR hi, FSYNR0, us watched; bank: group|bank<<16, SMR, S2CR,
             * CBAR, CBA2R, SCTLR, TTBR0 lo/hi, TCR as the firmware left them, CBA2R for the attempt */
            snprintf(text + at, sizeof text - at, " | ready %08x check %x %x %x %x far %x%08x fsynr %x us %u | bank %x smr %x s2cr %x cbar %x "
                     "cba2r %x sctlr %x ttbr %x%08x tcr %x cba2r-try %x | ttbr-hi %x tcr2 %x idr2 %x table %x%08x", pipa_direct_ready, c[0], c[1], c[2],
                     c[3], c[5], c[4], c[6], c[7], m[4], m[5], m[6], m[7], m[8], m[9], m[11], m[10], m[12], m[17], m[18], m[19], m[20], m[22], m[21]);
        }
    }
    int error = sysctl_handle_string(oidp, text, sizeof text, req);
    if (error || !req->newptr) return error;
    if (text[0] < '0' || text[0] > '2' || (text[1] && text[1] != ' ')) return EINVAL;
    uint32_t latch = pipa_direct_latch_us;
    if (text[1]) {
        latch = 0;
        for (const char *c = text + 2; *c; ++c) {
            if (*c < '0' || *c > '9' || latch > 100000) return EINVAL;
            latch = latch * 10 + (uint32_t)(*c - '0');
        }
        if (latch < 1000 || latch > 40000) return EINVAL;
    }
    const uint32_t mode = (uint32_t)(text[0] - '0');
    if (mode && (pipa_dpu_enable() >> 16) != 0x8000) return EIO;      /* the state says why (0xdead....) */
    if (mode > 1) (void)vsync_set(true);
    pipa_direct_latch_us = latch;
    pipa_direct_mode = mode;
    return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_direct, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, direct_sysctl, "A", "");

/* kern.pipa_vsync: the panel's own refresh as an interrupt (Linux dpu_hw_interrupts.c: INTR_EN 0x10, INTR_CLEAR 0x18, INTF 1 vsync is bit 27;
 * GIC SPI 83). Without it the display's tick is a free timer and frames appear at any point of the panel's scan. Registers are only written:
 * a read of this block once panicked the kernel (MdssProbe.cpp). 1: on, 0: off, as at boot; read: on, refreshes, last interval and the
 * extremes since it was switched on (us), interrupts that came too soon. NativeLegacyDisplay.cpp follows pipa_vsync_last. */
#define MDP_BASE 0x0ae01000UL
#define MDSS_INTID 115
#define INTF1_VSYNC (1u << 27)
extern int armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context, uint32_t *readback, uint64_t *router) __attribute__((weak_import));
extern int armcpu_spi_mask(uint32_t intid, bool masked) __attribute__((weak_import));
volatile uint64_t pipa_vsync_last;                       /* mach_absolute_time of the last refresh; 0 while off */
static volatile uint32_t vsync_on, vsync_count, vsync_us[3], vsync_soon, vsync_row;
static volatile uint32_t *mdp_regs;
static void vsync_fired(void *context)
{
#pragma unused(context)
    const uint64_t now = mach_absolute_time(), last = pipa_vsync_last;
    uint64_t ns = 0;
    mdp_regs[0x18 / 4] = 0xffffffffu;
    __asm__ volatile("dsb sy" ::: "memory");
    if (last) absolutetime_to_nanoseconds(now - last, &ns);
    if (last && ns < 2000000) {
        /* the same interrupt again before the acknowledgement arrived, or another source that nobody serves: then give up */
        vsync_soon++;
        if (++vsync_row > 64) {
            mdp_regs[0x10 / 4] = 0;
            armcpu_spi_mask(MDSS_INTID, true);
            vsync_on = 0;
            pipa_vsync_last = 0;
        }
        return;
    }
    vsync_row = 0;
    if (!vsync_on) return;
    pipa_vsync_last = now;
    vsync_count++;
    pipa_lag_note(7, 0, 0);
    if (last) {
        const uint32_t us = (uint32_t)(ns / 1000);
        vsync_us[0] = us;
        if (!vsync_us[1] || us < vsync_us[1]) vsync_us[1] = us;
        if (us > vsync_us[2]) vsync_us[2] = us;
    }
}
static int vsync_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    char text[96] = "";
    if (!&armcpu_spi_attach || !&armcpu_spi_mask) return ENOTSUP;
    snprintf(text, sizeof text, "%u %u %u %u %u %u", vsync_on, vsync_count, vsync_us[0], vsync_us[1], vsync_us[2], vsync_soon);
    const int error = sysctl_handle_string(oidp, text, sizeof text, req);
    if (error || !req->newptr) return error;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if ((text[0] != '0' && text[0] != '1') || text[1]) return EINVAL;
    return vsync_set(text[0] == '1');
}
static int vsync_set(bool on)
{
    static bool attached;
    if (!&armcpu_spi_attach || !&armcpu_spi_mask) return ENOTSUP;
    if (!on) {
        if (!attached) return 0;
        vsync_on = 0;
        mdp_regs[0x10 / 4] = 0;
        armcpu_spi_mask(MDSS_INTID, true);
        pipa_vsync_last = 0;
        return 0;
    }
    if (vsync_on) return 0;
    if (!mdp_regs) mdp_regs = (volatile uint32_t *)ml_io_map(MDP_BASE, 0x1000);
    if (!mdp_regs) return ENOMEM;
    vsync_count = vsync_us[0] = vsync_us[1] = vsync_us[2] = vsync_soon = vsync_row = 0;
    pipa_vsync_last = 0;
    mdp_regs[0x10 / 4] = 0;
    mdp_regs[0x18 / 4] = 0xffffffffu;
    __asm__ volatile("dsb sy" ::: "memory");
    vsync_on = 1;
    if (!attached) {
        uint32_t readback = 0;
        uint64_t router = 0;
        if (armcpu_spi_attach(MDSS_INTID, false, vsync_fired, NULL, &readback, &router)) {
            vsync_on = 0;
            return EIO;
        }
        attached = true;
    }
    armcpu_spi_mask(MDSS_INTID, false);
    mdp_regs[0x10 / 4] = INTF1_VSYNC;
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_vsync, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, vsync_sysctl, "A", "");

/* kern.pipa_pace: with direct display and kern.pipa_vsync=1, refreshes a frame stays on screen at least (NativeLegacyDisplay.cpp paceUntil) */
volatile uint32_t pipa_direct_pace = 0x112;
SYSCTL_INT(_kern, OID_AUTO, pipa_pace, CTLFLAG_RW | CTLFLAG_LOCKED, (int *)(uintptr_t)&pipa_direct_pace, 0, "");

/* Rotation study: last accepted and last rejected swap requests from LegacyDisplayProbe.cpp (32-byte header + 2 x 4096). */
extern volatile uint32_t native_swapdump_hdr[8] __attribute__((weak_import));
extern uint8_t native_swapdump_acc[4096] __attribute__((weak_import)), native_swapdump_rej[4096] __attribute__((weak_import));
static int swapdump_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (!&native_swapdump_hdr[0] || !&native_swapdump_acc[0] || !&native_swapdump_rej[0]) return ENOENT;
    uint32_t hdr[8];
    for (unsigned i = 0; i < 8; i++) hdr[i] = native_swapdump_hdr[i];
    int err = SYSCTL_OUT(req, hdr, sizeof hdr);
    if (!err) err = SYSCTL_OUT(req, native_swapdump_acc, 4096);
    if (!err) err = SYSCTL_OUT(req, native_swapdump_rej, 4096);
    return err;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_swapdump, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, swapdump_sysctl, "S,pipa_swapdump", "last accepted and rejected swap requests");
extern volatile uint32_t pipa_dpu_variant __attribute__((weak_import));
static int variant_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    if (!&pipa_dpu_variant) return ENOTSUP;
    int v = (int)pipa_dpu_variant;
    const int error = sysctl_handle_int(oidp, &v, 0, req);
    if (error || !req->newptr) return error;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (v < 0 || v > 31) return EINVAL;
    pipa_dpu_variant = (uint32_t)v;      /* used by the next kern.pipa_direct=1 (NativeUfs.cpp pipa_dpu_enable) */
    return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_dpu_variant, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, variant_sysctl, "I", "");

extern int pipa_llcc_set(unsigned mode) __attribute__((weak_import));
extern int pipa_llcc_report(char *buf, size_t n) __attribute__((weak_import));
static volatile uint32_t llcc_busy;
static int llcc_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    char text[256] = "";
    if (!&pipa_llcc_set || !&pipa_llcc_report) return ENOTSUP;
    (void)pipa_llcc_report(text, sizeof text);
    const int error = sysctl_handle_string(oidp, text, sizeof text, req);
    if (error || !req->newptr) return error;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (text[0] < '0' || text[0] > '7' || text[1]) return EINVAL;
    if (!OSCompareAndSwap(0, 1, &llcc_busy)) return EBUSY;
    const int rc = pipa_llcc_set((unsigned)(text[0] - '0'));
    llcc_busy = 0;
    return rc ? EIO : 0;                 /* the reason is in the text */
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_llcc, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, llcc_sysctl, "A", "");

extern volatile uint32_t native_adreno_readonly_mode __attribute__((weak_import));
extern volatile uint64_t native_adreno_readonly_stats[5] __attribute__((weak_import));
extern volatile uint64_t native_adreno_readonly_thread[6] __attribute__((weak_import));
static int ro_clean_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    char text[320] = "";
    if (!&native_adreno_readonly_mode || !&native_adreno_readonly_stats || !&native_adreno_readonly_thread) return ENOTSUP;
    uint64_t sum = 0, most = 0;
    absolutetime_to_nanoseconds(native_adreno_readonly_stats[2], &sum);
    absolutetime_to_nanoseconds(native_adreno_readonly_stats[3], &most);
    snprintf(text, sizeof text, "%u | cleans %llu KiB %llu us %llu worst %llu us | mapped %llu KiB", native_adreno_readonly_mode,
             native_adreno_readonly_stats[0], native_adreno_readonly_stats[1], sum / 1000, most / 1000, native_adreno_readonly_stats[4]);
    absolutetime_to_nanoseconds(native_adreno_readonly_thread[2], &sum);
    absolutetime_to_nanoseconds(native_adreno_readonly_thread[3], &most);
    const size_t used = strlen(text);
    snprintf(text + used, sizeof text - used, " | thread %llu KiB %llu us %llu worst %llu us pieces %llu failed %llu", native_adreno_readonly_thread[0],
             native_adreno_readonly_thread[1], sum / 1000, most / 1000, native_adreno_readonly_thread[4], native_adreno_readonly_thread[5]);
    const int error = sysctl_handle_string(oidp, text, sizeof text, req);
    if (error || !req->newptr) return error;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (text[0] < '0' || text[0] > '3' || text[1]) return EINVAL;
    native_adreno_readonly_mode = (uint32_t)(text[0] - '0');
    for (int i = 0; i < 5; i++) native_adreno_readonly_stats[i] = 0;
    for (int i = 0; i < 6; i++) native_adreno_readonly_thread[i] = 0;
    return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_ro_clean, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, ro_clean_sysctl, "A", "");

/* kern.pipa_gpu_coherent: 0, 1 or 2 (NativeAdrenoVm.cpp); reads "mode mapped refused". */
extern volatile uint32_t native_adreno_coherent_imports __attribute__((weak_import));
extern volatile uint32_t native_adreno_coherent_maps[2] __attribute__((weak_import));
static int coherent_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    char text[64] = "";
    if (!&native_adreno_coherent_imports || !&native_adreno_coherent_maps) return ENOTSUP;
    snprintf(text, sizeof text, "%u mapped %u refused %u", native_adreno_coherent_imports, native_adreno_coherent_maps[0], native_adreno_coherent_maps[1]);
    const int error = sysctl_handle_string(oidp, text, sizeof text, req);
    if (error || !req->newptr) return error;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (text[0] < '0' || text[0] > '7' || text[1]) return EINVAL;
    native_adreno_coherent_imports = (uint32_t)(text[0] - '0');
    return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_gpu_coherent, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, coherent_sysctl, "A", "");

/* kern.pipa_restart_after: write N (1..7200) to have a test image (pipa-restart-after) restart into fastboot N seconds from now,
 * sooner or later than its timer would. On an image without the timer it starts one (root only). */
extern volatile unsigned int pipa_restart_request;
static int restart_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    int value = 0, changed = 0;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    const int error = sysctl_io_number(req, value, sizeof value, &value, &changed);
    if (error || !changed) return error;
    if (value < 1 || value > 7200) return EINVAL;
    pipa_restart_request = (unsigned int)value;
    return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_restart_after, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, restart_sysctl, "I", "");

#include "PipaCameraLive.h"
extern int pipa_camera_command(int what) __attribute__((weak_import));
extern void pipa_camera_text(char *text, unsigned long size) __attribute__((weak_import));
static int camera_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    char text[640] = "";
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (!&pipa_camera_command || !&pipa_camera_text) return ENOTSUP;
    if (!req->newptr) pipa_camera_text(text, sizeof text);
    const int error = sysctl_handle_string(oidp, text, sizeof text, req);
    if (error || !req->newptr) return error;
    int what = 0;
    for (unsigned i = 0; text[i]; ++i) {
        if (text[i] < '0' || text[i] > '9' || i > 1) return EINVAL;
        what = what * 10 + text[i] - '0';
    }
    return pipa_camera_command(what);
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_camera, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, camera_sysctl, "A", "");

/* kern.pipa_camera_live: continuous frames (commands 20, 21; 22 stops). A 128-byte read gives the header alone, a larger one the newest frame too. */
extern unsigned long pipa_camera_live_begin(struct pipa_camera_live_header *h, int hold) __attribute__((weak_import));
extern void pipa_camera_live_copy(void *to, unsigned long at, unsigned long size) __attribute__((weak_import));
extern void pipa_camera_live_end(void) __attribute__((weak_import));
extern void *pipa_camera_live_part(void) __attribute__((weak_import));      /* 65536 bytes */
static int camera_live_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    static volatile int busy;
    const unsigned long room = 65536;                                        /* allocated: the kernel's data segment has no room for it */
    struct pipa_camera_live_header h;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (req->newptr) return EPERM;
    if (!&pipa_camera_live_begin) return ENOTSUP;
    if (!req->oldptr) return SYSCTL_OUT(req, NULL, sizeof h + 2640UL * 1560UL);
    if (req->oldlen < sizeof h) return ENOMEM;
    if (req->oldlen == sizeof h) {(void)pipa_camera_live_begin(&h, 0); return SYSCTL_OUT(req, &h, sizeof h);}
    if (__atomic_exchange_n(&busy, 1, __ATOMIC_ACQUIRE)) return EBUSY;
    const unsigned long total = pipa_camera_live_begin(&h, 1);
    int error = total && req->oldlen < sizeof h + total ? ENOMEM : SYSCTL_OUT(req, &h, sizeof h);
    void *part = pipa_camera_live_part();
    if (!part) error = ENOMEM;
    for (unsigned long at = 0; !error && at < total; at += room) {
        const unsigned long n = total - at < room ? total - at : room;
        pipa_camera_live_copy(part, at, n);
        error = SYSCTL_OUT(req, part, n);
    }
    if (total) pipa_camera_live_end();
    __atomic_store_n(&busy, 0, __ATOMIC_RELEASE);
    return error;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_camera_live, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, camera_live_sysctl, "S", "");

/* The last frame of kern.pipa_camera 4 to 9: sysctl -b kern.pipa_camera_frame > frame.raw */
extern unsigned long pipa_camera_frame(void *to, unsigned long at, unsigned long size) __attribute__((weak_import));
static int camera_frame_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    uint64_t part[256];
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (req->newptr) return EPERM;
    if (!&pipa_camera_frame) return ENOTSUP;
    const unsigned long total = pipa_camera_frame(NULL, 0, 0);
    if (!total) return ENOENT;
    if (!req->oldptr) return SYSCTL_OUT(req, NULL, total);
    for (unsigned long at = 0; at < total;) {
        const unsigned long n = total - at < sizeof part ? total - at : sizeof part;
        if (pipa_camera_frame(part, at, n) != n) return EBUSY;
        const int error = SYSCTL_OUT(req, part, n);
        if (error) return error;
        at += n;
    }
    return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_camera_frame, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, camera_frame_sysctl, "S", "");

/* BootRamoops.c's second copy of the log with the hardware marks: the previous boot's and this one's (tools/crumbs/crumbs.py). */
extern uint64_t pipa_keep_read(int which, void *to);
extern volatile uint32_t pipa_crumbs_off;
extern volatile uint64_t pipa_crumbs_made;
static int keep_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1)
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    const size_t size = (size_t)pipa_keep_read(arg2, NULL);
    if (!size) return ENOENT;
    if (!req->oldptr) return SYSCTL_OUT(req, NULL, size);
    void *copy = IOMallocData(size);
    if (!copy) return ENOMEM;
    pipa_keep_read(arg2, copy);
    const int error = SYSCTL_OUT(req, copy, size);
    IOFreeData(copy, size);
    return error;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_last_log, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 1, keep_sysctl, "S,pipa_keep", "the previous boot's log and hardware marks");
SYSCTL_PROC(_kern, OID_AUTO, pipa_this_log, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, keep_sysctl, "S,pipa_keep", "this boot's log and hardware marks");
SYSCTL_UINT(_kern, OID_AUTO, pipa_crumbs_off, CTLFLAG_RW | CTLFLAG_LOCKED, (unsigned int *)(uintptr_t)&pipa_crumbs_off, 0, "1: no hardware marks");
SYSCTL_QUAD(_kern, OID_AUTO, pipa_crumbs_made, CTLFLAG_RD | CTLFLAG_LOCKED, (uint64_t *)(uintptr_t)&pipa_crumbs_made, "hardware marks made");
