// SPDX-License-Identifier: BSD-2-Clause-Patent
// pipa's wake source for macOS platform sleep (boot-arg platform-sleep=1), given to ArmCpu (UniXNU drivers/ArmCpu, armcpu_sleep_register),
// which calls it on the boot core with interrupts masked while the other cores are off. After UniXNU-sheng's ShengSleep.cpp and
// ButtonProbe.cpp; the SM8250 facts and the pure logic are PlatformSleepBoard.h's.
// - Probe: maps the SPMI arbiter, finds the PM8150 PON's APID (its interrupts must be this EE's), sets PDC pin 1 level high and enabled,
//   and attaches SPI 481. Nothing is enabled in the PMIC while awake, so the line stays quiet; the handler clears whatever does arrive.
// - prepare: enables the power key's PON interrupt (rising edge) and its arbiter accumulator. should_wake: the arbiter's status for
//   the PON, its level or its latch. restore: takes the interrupt away again and tells Buttons.c not to report the waking press.
// - The cover (hall sensor, TLMM GPIO 110, active low): polled once a second while awake; a change is told to the power manager as the
//   clamshell closing or opening (a closed cover sleeps the system, as a Mac's lid), and the backlight and touch follow it. Asleep with
//   the cover closed, the pin interrupts level high (the cover opening) on the TLMM summary, SPI 208: should_wake reads the pin.
//   The summary is unmasked at the GIC only for a sleep with the cover closed (capability will-change to sleep) and masked again at the
//   wake, so pins nothing here knows of cannot disturb the awake system.
// - The calendar: registered as ArmDTPlatform's clock (armdt_platform_clock_register), reading the generic timer's physical count from
//   an anchor, so XNU's wake-up (clock_wakeup_calendar_legacy: UTC minus wall time) adds the time asleep. Anchored to the calendar when
//   registered and whenever the system sets the time.
// - tick (every 10 s asleep): pets BootRamoops.c's PMIC watchdog, for PIPA_SLEEP_WD_LIMIT_S at most (test images; 0 for ever).
// - A system sleep/wake interest turns the backlight and touch off as the system sleeps and on at the full wake.
// - A priority interest sees every wake, dark ones included (WillPowerOn/HasPoweredOn reach kernel clients only on a full wake,
//   IOPMrootDomain.cpp): when the system has the CPU but not graphics after a power-key wake, a thread call claims the wake and asks
//   powerd for user activity (requestUserActive), so the dark wake becomes a full wake with the display on (psleep1: it stayed dark).
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMessage.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
#include <IOKit/pwr_mgt/RootDomain.h>
#endif
extern "C" {
#include "PlatformSleepBoard.h"
#include "NativeBatteryBoard.h"
int snprintf(char *, unsigned long, const char *, ...);
}

// What a sleep turns off beyond the other cores, the backlight and touch: bits of kern.pipa_sleep_off (0, the start value: nothing).
#define PIPA_OFF_CPU      0x01   // the three CPU clock domains at their lowest row
#define PIPA_OFF_L3       0x02   // the L3 cache at its lowest row
#define PIPA_OFF_DDR      0x04   // this kernel's top-level DDR and interconnect vote taken back
#define PIPA_OFF_PANEL    0x08   // panel display-off and sleep-in, both interface timing engines off
#define PIPA_OFF_DISPCLK  0x10   // display clock branches gated (only with PIPA_OFF_PANEL)
#define PIPA_OFF_GPU      0x20   // the GPU at its lowest performance level, no DDR vote
#define PIPA_OFF_TOUCH    0x40   // the touch controller in deep sleep, its firmware loaded again on waking
#define PIPA_OFF_BT       0x80   // the Bluetooth controller told that the host sleeps
#define D(i) (&armcpu_sleep_deep_dbg ? armcpu_sleep_deep_dbg[i] : 0u)   // ArmCpu deep wait wake-state words
#define PIPA_OFF_WIFI     0x200  // the Wi-Fi radio off and the chip in MHI M3
#define PIPA_OFF_INPUT    0x100  // test only, saves nothing: the charger's input off, so that the meter reads the drain with a cable in

#define PIPA_OFF_VOTES    0x400  // the votes set in kern.pipa_sleep_votes (GpuProbe.cpp)

#define PIPA_OFF_SETS     0x800  // the same votes as RPMh sleep and wake sets, for a cluster power-down

#define PIPA_OFF_TIMER    0x1000 // the RSC wake-up timer set to never for the sleep

#define PIPA_OFF_PDC      0x2000 // every PDC wake pin but the power key's off for the sleep

#define PIPA_OFF_FULLSETS 0x4000 // the full RPMh sleep and wake table (every bus vote, rail and clock level), instead of 0x800's

#define PIPA_TICK_S 2u

// How long a sleep keeps petting the PMIC watchdog: 0 for ever (the default, installed images). Test images set a limit (psleep1 to 3
// used 300), so that a sleep that never wakes is reset into fastboot by the PMIC 60 s later.
#ifndef PIPA_SLEEP_WD_LIMIT_S
#define PIPA_SLEEP_WD_LIMIT_S 0u
#endif

// ArmCpuSleep.h's layout, declared here: the board does not build against the driver's headers (as ShengSleep.cpp).
struct armcpu_sleep_board {
    void (*prepare)(void);
    int (*should_wake)(uint32_t intid);
    void (*restore)(void);
    const uint32_t *wake_spis;
    uint32_t wake_spi_count;
    void (*tick)(void);
    uint32_t tick_s;
};
struct armcpu_sleep_stats {
    uint32_t phase, entries, spurious, last_intid, last_reason, cpu_off_failures;
    uint64_t asleep_ticks;
    uint32_t masked, ticks, unarmed;
};
static_assert(sizeof(armcpu_sleep_board) == 56, "armcpu_sleep_board differs from ArmCpuSleep.h");
static_assert(sizeof(armcpu_sleep_stats) == 48, "armcpu_sleep_stats differs from ArmCpuSleep.h");
extern "C" int armcpu_sleep_register(const struct armcpu_sleep_board *) __attribute__((weak_import));
extern "C" volatile struct armcpu_sleep_stats armcpu_sleep_stats __attribute__((weak_import));
extern "C" IOReturn armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
extern "C" IOReturn armcpu_spi_mask(uint32_t, bool) __attribute__((weak_import));
extern "C" int pipa_wd_sleep_feed(void) __attribute__((weak_import));          // BootRamoops.c
extern "C" int pipa_backlight_set_power(int) __attribute__((weak_import));     // PipaBacklight.cpp (pipa-backlight=4)
extern "C" volatile uint32_t pipa_panel_dark __attribute__((weak_import));     // LegacyDisplayProbe.cpp: touch and pen silent
extern "C" void pipa_hid_user_activity(void) __attribute__((weak_import));          // PipaMacHidInput.cpp: a Shift tap
extern "C" void armcpu_sleep_set_wake_after(uint32_t) __attribute__((weak_import));   // ArmCpu.cpp
extern "C" int pipa_sleep_clocks(int cpu_low, int l3_low) __attribute__((weak_import));  // BootRamoops.c
extern "C" void pipa_sleep_clocks_map(void) __attribute__((weak_import));                  // BootRamoops.c
extern "C" int pipa_sleep_ddr(int low) __attribute__((weak_import));                      // GpuProbe.cpp
extern "C" int pipa_sleep_votes(int low) __attribute__((weak_import));                     // GpuProbe.cpp
extern "C" int pipa_sleep_sets(int on) __attribute__((weak_import));                     // GpuProbe.cpp
extern "C" int pipa_sleep_timer(int on) __attribute__((weak_import));                    // GpuProbe.cpp
extern "C" int pipa_sleep_pdc(int on) __attribute__((weak_import));                      // GpuProbe.cpp
extern "C" int pipa_sleep_gpu(int low) __attribute__((weak_import));                      // GpuProbe.cpp (thread context)
extern "C" int pipa_display_sleep(int gate_clocks) __attribute__((weak_import));          // PipaDisplay.cpp
extern "C" int pipa_display_wake(void) __attribute__((weak_import));                      // PipaDisplay.cpp
extern "C" int pipa_touch_sleep(int down) __attribute__((weak_import));                   // TouchProbe.cpp (thread context)
extern "C" int pipa_bt_sleep(void) __attribute__((weak_import));                          // PipaBluetooth.cpp (thread context)
extern "C" int pipa_sleep_input(int off) __attribute__((weak_import));                    // NativeBattery.cpp
extern "C" int pipa_wifi_sleep(int sleeping) __attribute__((weak_import));                 // PipaAirport.cpp (thread context)
extern "C" int pipa_wd_sleep_suspend(void) __attribute__((weak_import));                   // BootRamoops.c
extern "C" void pipa_wd_sleep_resume(void) __attribute__((weak_import));
extern "C" int armcpu_sleep_register_deep(int (*)(void), void (*)(void)) __attribute__((weak_import));   // ArmCpu (2026-12 and later)
extern "C" int armcpu_sleep_psci_control(int set, uint32_t value) __attribute__((weak_import));
extern "C" volatile uint32_t armcpu_sleep_deep[8] __attribute__((weak_import));
extern "C" volatile uint32_t armcpu_sleep_deep_dbg[24] __attribute__((weak_import));
extern "C" volatile int32_t armcpu_osi_rc[2] __attribute__((weak_import));

// ArmCpu's optional PSCI idle (boot-arg armcpu-psci-idle): the hooks are in XNU (18-pipa-psci-idle.patch). The rest are
// sheng's board states, which this board does not have; kern.pipa_psci_panel sets native_legacy_panel_off for tests.
extern "C" {
volatile uint32_t sheng_system_sleeping = 0;
volatile uint32_t native_legacy_panel_off = 0;
volatile uint32_t native_external_display_active = 0;
bool sheng_sched_has_active_gpu_render(void) {return false;}
}
extern "C" void armdt_platform_clock_register(int (*)(uint64_t *), void (*)(uint64_t)) __attribute__((weak_import));   // ArmDTPlatform

// [0] stage (1 probing, 2 registered; negatives: the step that failed), [1] PON APID, [2] its interrupts ours, [3] PDC version,
// [4] sleeps armed, [5] power wakes, [6] last arm error, [7] will-sleep, [8] has-powered-on, [9] other APIDs cleared,
// [10] interrupts while awake, [11] last registration answer; pipa_platform_sleep_wakes: [0] capability wakes seen, [1] user
// activity requested, [2] last from caps, [3] last to caps; pipa_platform_sleep_lid: [0] stage (1 mapped, 2 polling, 3 interrupt
// attached, negatives failures), [1] closed now, [2] closes told, [3] opens told, [4] sleeps armed, [5] lid wakes, [6] interrupts
// while awake, [7] reads closed while asleep, [8] last INTR_CFG saved, [9] clock registered, [10] clock re-anchored
extern "C" {
volatile int32_t pipa_platform_sleep_stats[12];
volatile int32_t pipa_platform_sleep_wakes[4];
volatile int32_t pipa_platform_sleep_lid[11];
volatile int pipa_buttons_swallow_power;   // Buttons.c: the press that woke the system is not reported
volatile int pipa_sleep_off;               // kern.pipa_sleep_off: PIPA_OFF_* bits for the next sleeps
volatile int pipa_sleep_wake_after;        // kern.pipa_sleep_wake_after: seconds until a sleep wakes by itself; 0 never
char pipa_sleep_report[704];               // kern.pipa_sleep_report: the last sleep

// kern.pipa_sleep_psci: the PSCI power_state the boot core's sleep wait uses (ArmCpu's deep wait), 0 for WFI.
int pipa_sleep_set_psci(int value) {return armcpu_sleep_psci_control ? armcpu_sleep_psci_control(1, static_cast<uint32_t>(value)) : -1;}
int pipa_sleep_get_psci(void) {return armcpu_sleep_psci_control ? armcpu_sleep_psci_control(0, 0) : -1;}

void pipa_sleep_set_wake_after(int seconds) {
    pipa_sleep_wake_after = seconds;
    if (armcpu_sleep_set_wake_after) armcpu_sleep_set_wake_after(static_cast<uint32_t>(seconds));
}
}

namespace {
struct Window {IOMemoryMap *map; volatile uint32_t *va;};
Window gCore, gCnfg, gIntr, gChn, gObsPage, gPdc;
volatile uint32_t *gObs;   // the PON's observer channel
volatile uint32_t *gPonChn;
uint32_t gApids, gWords;
int gPon = -1;
bool gArmedThisSleep, gPower;
int gSource;                  // ps_source of the last wake
Window gLid;                  // GPIO 110's page
volatile bool gLidArm;        // the next sleep arms the cover (closed as it began)
bool gLidArmedThisSleep;
uint32_t gLidSavedCfg;
int gLidTold = -1;
volatile uint64_t gClockAnchorS, gClockAnchorUs, gClockAnchorCount;
uint8_t gSavedType, gSavedHigh, gSavedLow, gSavedEn;
uint32_t gAsleepS;
volatile bool gUserPending;   // a power-key wake not yet turned into user activity
thread_call_t gUserCall;
const uint32_t kWakeSpis[] = {PS_POWER_INTID, PS_LID_INTID};

bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
void barrier() {__asm__ volatile("dsb sy" ::: "memory");}
volatile uint32_t *apidReg(uint32_t apid, uint32_t reg) {return gChn.va + (PS_SPMI_CHNL_STRIDE * apid + reg) / 4;}

int spmiWait(volatile uint32_t *channel) {
    for (uint32_t poll = 0; poll < 100000u; ++poll) {
        const uint32_t status = channel[PS_SPMI_STATUS / 4];
        if (status & 1u) return (status & 0xeu) ? 2 : 0;
    }
    return 1;
}
int read8(uint8_t address, uint8_t *value) {
    gObs[PS_SPMI_CMD / 4] = (1u << 27) | (static_cast<uint32_t>(address) << 4);
    const int rc = spmiWait(gObs);
    if (!rc) *value = static_cast<uint8_t>(gObs[PS_SPMI_RDATA0 / 4]);
    return rc;
}
int write8(uint8_t address, uint8_t value) {
    gPonChn[PS_SPMI_WDATA0 / 4] = value;
    gPonChn[PS_SPMI_CMD / 4] = static_cast<uint32_t>(address) << 4;
    return spmiWait(gPonChn);
}

// Every APID of this EE the arbiter holds pending: the PON's status is returned (and cleared with the PON's latch), others are cleared.
uint32_t takePending(void) {
    uint32_t pon = 0;
    for (uint32_t word = 0; word < gWords; ++word) {
        uint32_t pending = gIntr.va[word];
        while (pending) {
            const uint32_t apid = word * 32 + static_cast<uint32_t>(__builtin_ctz(pending));
            pending &= pending - 1;
            const uint32_t status = *apidReg(apid, PS_IRQ_STATUS);
            *apidReg(apid, PS_IRQ_CLEAR) = status ? status : 0xffu;
            if (static_cast<int>(apid) == gPon) pon |= status;
            else pipa_platform_sleep_stats[9] = pipa_platform_sleep_stats[9] + 1;
        }
    }
    barrier();
    return pon;
}

uint64_t physicalCount() {
    uint64_t count;
    __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(count) :: "memory");
    return count;
}
uint64_t counterHz() {
    uint64_t hz;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
    return hz;
}
volatile uint32_t *lidReg(uint32_t offset) {return gLid.va + offset / 4;}
bool lidClosed() {return gLid.va && ps_lid_closed(*lidReg(PS_TLMM_IO));}

// ---- what a sleep turns off (kern.pipa_sleep_off) ----
volatile uint32_t *gSocObs;                 // the fuel gauge's SOC peripheral, read through its observer channel
int gSocBefore = -1, gSocAfter = -1;        // monotonic state of charge, 0..255
int gApplied;                               // the PIPA_OFF_* bits this sleep took
int gRcCpu, gRcDdr, gRcDisp, gRcDispWake, gRcGpu, gRcGpuWake;
uint32_t gSleeps;
int gRcTouch, gRcTouchWake, gRcBt, gRcInput, gRcWifi, gRcWifiWake, gRcVotes, gRcTimer, gRcPdc;
uint32_t gDeepBefore[3];   // armcpu_sleep_deep attempts, power-downs, inline returns at the start of this sleep
int gThreadOff;                             // PIPA_OFF_GPU and _TOUCH as taken before the sleep, to be put back after it
volatile uint32_t *gInfoObs;                // the fuel gauge's battery-info peripheral (current), its observer channel
int64_t gDrainSum;                          // mA, positive: out of the battery
int gDrainMin, gDrainMax;
uint32_t gDrainCount, gTicks;

int obsRead(volatile uint32_t *observer, uint8_t address, uint8_t *value) {
    observer[PS_SPMI_CMD / 4] = (1u << 27) | (static_cast<uint32_t>(address) << 4);
    const int rc = spmiWait(observer);
    if (!rc) *value = static_cast<uint8_t>(observer[PS_SPMI_RDATA0 / 4]);
    return rc;
}
// IBATT and its copy must agree (NativeBatteryBoard.h).
void sampleDrain() {
    if (!gInfoObs) return;
    for (int tries = 0; tries < 3; ++tries) {
        uint8_t b[4] = {0, 0, 0, 0};
        if (obsRead(gInfoObs, BAT_FG_IBATT_LSB, &b[0]) || obsRead(gInfoObs, BAT_FG_IBATT_LSB + 1, &b[1]) ||
            obsRead(gInfoObs, BAT_FG_IBATT_LSB_CP, &b[2]) || obsRead(gInfoObs, BAT_FG_IBATT_LSB_CP + 1, &b[3])) return;
        if (b[0] != b[2] || b[1] != b[3]) continue;
        const int ma = battery_current_ua(battery_u16(b)) / 1000;
        gDrainSum += ma;
        if (!gDrainCount || ma < gDrainMin) gDrainMin = ma;
        if (!gDrainCount || ma > gDrainMax) gDrainMax = ma;
        ++gDrainCount;
        return;
    }
}

// What needs a thread (sleeping I/O): off as the system begins to sleep, back at the wake or when the sleep is called off.
void threadPartsOff() {
    const int want = pipa_sleep_off;
    gRcGpu = gRcGpuWake = gRcTouch = gRcTouchWake = gRcBt = gRcWifi = gRcWifiWake = 0;
    if ((want & PIPA_OFF_WIFI) && pipa_wifi_sleep && !(gThreadOff & PIPA_OFF_WIFI)) {gRcWifi = pipa_wifi_sleep(1); gThreadOff |= PIPA_OFF_WIFI;}
    if ((want & PIPA_OFF_GPU) && pipa_sleep_gpu && !(gThreadOff & PIPA_OFF_GPU)) {gRcGpu = pipa_sleep_gpu(1); gThreadOff |= PIPA_OFF_GPU;}
    if ((want & PIPA_OFF_TOUCH) && pipa_touch_sleep && !(gThreadOff & PIPA_OFF_TOUCH)) {
        gRcTouch = pipa_touch_sleep(1);
        gThreadOff |= PIPA_OFF_TOUCH;
    }
    if ((want & PIPA_OFF_BT) && pipa_bt_sleep) gRcBt = pipa_bt_sleep();
}
void threadPartsOn() {
    if (gThreadOff & PIPA_OFF_WIFI) gRcWifiWake = pipa_wifi_sleep(0);   // first: it takes the longest and the others can wait
    if (gThreadOff & PIPA_OFF_GPU) gRcGpuWake = pipa_sleep_gpu(0);
    if (gThreadOff & PIPA_OFF_TOUCH) gRcTouchWake = pipa_touch_sleep(0);
    gThreadOff = 0;
}

// Two equal reads of the gauge's monotonic SOC and its copy (fg-batt-soc 0x09 and 0x0a); -1 when the gauge does not answer.
int readSoc() {
    if (!gSocObs) return -1;
    for (int tries = 0; tries < 4; ++tries) {
        uint8_t value[2] = {0, 0};
        int rc = 0;
        for (int i = 0; i < 2 && !rc; ++i) {
            gSocObs[PS_SPMI_CMD / 4] = (1u << 27) | (static_cast<uint32_t>(0x09 + i) << 4);
            rc = spmiWait(gSocObs);
            if (!rc) value[i] = static_cast<uint8_t>(gSocObs[PS_SPMI_RDATA0 / 4]);
        }
        if (!rc && value[0] == value[1]) return value[0];
    }
    return -1;
}

// Order: the display first (its commands are fetched from memory), then the clocks, the memory vote last; waking runs backwards.
void partsOff() {
    const int want = pipa_sleep_off;
    gApplied = 0;
    gRcCpu = gRcDdr = gRcDisp = gRcDispWake = gRcInput = gRcVotes = 0;
    if ((want & PIPA_OFF_INPUT) && pipa_sleep_input) {gRcInput = pipa_sleep_input(1); gApplied |= PIPA_OFF_INPUT;}
    if ((want & PIPA_OFF_PANEL) && pipa_display_sleep) {
        gRcDisp = pipa_display_sleep((want & PIPA_OFF_DISPCLK) != 0);
        gApplied |= want & (PIPA_OFF_PANEL | PIPA_OFF_DISPCLK);
    }
    if ((want & (PIPA_OFF_CPU | PIPA_OFF_L3)) && pipa_sleep_clocks) {
        gRcCpu = pipa_sleep_clocks((want & PIPA_OFF_CPU) != 0, (want & PIPA_OFF_L3) != 0);
        gApplied |= want & (PIPA_OFF_CPU | PIPA_OFF_L3);
    }
    if ((want & PIPA_OFF_DDR) && pipa_sleep_ddr) {
        gRcDdr = pipa_sleep_ddr(1);
        gApplied |= PIPA_OFF_DDR;
    }
    if ((want & PIPA_OFF_VOTES) && pipa_sleep_votes) {
        gRcVotes = pipa_sleep_votes(1);
        gApplied |= PIPA_OFF_VOTES;
    }
    if ((want & PIPA_OFF_PDC) && pipa_sleep_pdc) {
        gRcPdc = pipa_sleep_pdc(1);
        gApplied |= PIPA_OFF_PDC;
    }
    if ((want & PIPA_OFF_TIMER) && pipa_sleep_timer) {
        gRcTimer = pipa_sleep_timer(1);
        gApplied |= PIPA_OFF_TIMER;
    }
    if ((want & PIPA_OFF_FULLSETS) && pipa_sleep_sets) {
        gRcVotes = pipa_sleep_sets(2);
        gApplied |= PIPA_OFF_FULLSETS;
    }
    if ((want & PIPA_OFF_SETS) && pipa_sleep_sets) {
        gRcVotes = pipa_sleep_sets(1);   // reported as "votes": commands in each set
        gApplied |= PIPA_OFF_SETS;
    }
}

void partsOn() {
    if (gApplied & PIPA_OFF_PDC) (void)pipa_sleep_pdc(0);
    if (gApplied & PIPA_OFF_TIMER) (void)pipa_sleep_timer(0);
    if (gApplied & PIPA_OFF_FULLSETS) (void)pipa_sleep_sets(3);
    if (gApplied & PIPA_OFF_SETS) (void)pipa_sleep_sets(0);
    if (gApplied & PIPA_OFF_VOTES) gRcVotes = gRcVotes * 100 + pipa_sleep_votes(0);
    if (gApplied & PIPA_OFF_DDR) gRcDdr = gRcDdr * 100 + pipa_sleep_ddr(0);
    if (gApplied & (PIPA_OFF_CPU | PIPA_OFF_L3)) (void)pipa_sleep_clocks(0, 0);
    if ((gApplied & PIPA_OFF_PANEL) && pipa_display_wake) gRcDispWake = pipa_display_wake();
    if (gApplied & PIPA_OFF_INPUT) gRcInput = gRcInput * 100 + pipa_sleep_input(0);
}

// ---- ArmCpu's board callbacks: boot core, interrupts masked, the other cores off ----
void prepareLid() {
    gLidArmedThisSleep = false;
    if (!gLidArm || !gLid.va) return;
    gLidSavedCfg = *lidReg(PS_TLMM_INTR_CFG);
    pipa_platform_sleep_lid[8] = static_cast<int32_t>(gLidSavedCfg);
    *lidReg(PS_TLMM_INTR_STATUS) = 0u;
    *lidReg(PS_TLMM_INTR_CFG) = ps_lid_cfg_asleep(gLidSavedCfg);
    barrier();
    gLidArmedThisSleep = true;
    pipa_platform_sleep_lid[4] = pipa_platform_sleep_lid[4] + 1;
}

void prepare() {
    gPower = false;
    gSource = PsSourceNone;
    prepareLid();
    ++gSleeps;
    gSocBefore = readSoc();
    gDrainSum = 0; gDrainMin = gDrainMax = 0; gDrainCount = gTicks = 0;
    if (&armcpu_sleep_deep) {gDeepBefore[0] = armcpu_sleep_deep[1]; gDeepBefore[1] = armcpu_sleep_deep[2]; gDeepBefore[2] = armcpu_sleep_deep[3];}
    partsOff();
    gAsleepS = 0;
    gArmedThisSleep = false;
    uint8_t type = 0, high = 0, low = 0, en = 0;
    int rc = read8(PS_SET_TYPE, &type);
    if (!rc) rc = read8(PS_POL_HIGH, &high);
    if (!rc) rc = read8(PS_POL_LOW, &low);
    if (!rc) rc = read8(PS_EN_SET, &en);
    if (rc) {pipa_platform_sleep_stats[6] = 0x10 | rc; return;}
    gSavedType = type; gSavedHigh = high; gSavedLow = low; gSavedEn = en;
    const struct ps_pon_type t = ps_pon_asleep({type, high, low});
    *apidReg(static_cast<uint32_t>(gPon), PS_IRQ_CLEAR) = 0xffu;
    rc = write8(PS_LATCHED_CLR, PS_PWRKEY_BIT);
    if (!rc) rc = write8(PS_SET_TYPE, t.type);
    if (!rc) rc = write8(PS_POL_HIGH, t.high);
    if (!rc) rc = write8(PS_POL_LOW, t.low);
    if (!rc) rc = write8(PS_EN_SET, PS_PWRKEY_BIT);
    if (rc) {pipa_platform_sleep_stats[6] = 0x20 | rc; return;}
    *apidReg(static_cast<uint32_t>(gPon), PS_ACC_ENABLE) = 1u;
    barrier();
    gArmedThisSleep = true;
    pipa_platform_sleep_stats[4] = pipa_platform_sleep_stats[4] + 1;
}

int shouldWake(uint32_t intid) {
    if (intid == PS_LID_INTID) {
        if (!gLidArmedThisSleep) return 0;
        if (!lidClosed()) {gSource = PsSourceLid; return 1;}
        *lidReg(PS_TLMM_INTR_STATUS) = 0u;   // closed: not the cover opening
        barrier();
        pipa_platform_sleep_lid[7] = pipa_platform_sleep_lid[7] + 1;
        return 0;
    }
    if (intid != PS_POWER_INTID) return 0;
    const uint32_t status = takePending();
    uint8_t rt = 0, latched = 0;
    (void)read8(PS_RT_STS, &rt);
    (void)read8(PS_LATCHED_STS, &latched);
    (void)write8(PS_LATCHED_CLR, PS_PWRKEY_BIT);
    if (!ps_power_wakes(status, rt, latched)) return 0;
    gPower = true;
    gSource = PsSourcePower;
    return 1;
}

void restore() {
    sampleDrain();   // a deep wait has no ticks: the gauge's reading at the wake is the sleep's
    partsOn();
    gSocAfter = readSoc();
    // A wake with no source of ours is the timer: it becomes a full wake, as a key press would, so the system does not stay dark.
    if (gSource == PsSourceNone && pipa_sleep_wake_after) gUserPending = true;
    if (gLidArmedThisSleep) {
        *lidReg(PS_TLMM_INTR_CFG) = gLidSavedCfg;
        *lidReg(PS_TLMM_INTR_STATUS) = 0u;
        barrier();
        if (gSource == PsSourceLid) pipa_platform_sleep_lid[5] = pipa_platform_sleep_lid[5] + 1;
    }
    if (gSource == PsSourceLid) gUserPending = true;
    if (gArmedThisSleep) {
        *apidReg(static_cast<uint32_t>(gPon), PS_ACC_ENABLE) = 0u;
        if (!(gSavedEn & PS_PWRKEY_BIT)) (void)write8(PS_EN_CLR, PS_PWRKEY_BIT);
        (void)write8(PS_SET_TYPE, gSavedType);
        (void)write8(PS_POL_HIGH, gSavedHigh);
        (void)write8(PS_POL_LOW, gSavedLow);
        (void)write8(PS_LATCHED_CLR, PS_PWRKEY_BIT);
        *apidReg(static_cast<uint32_t>(gPon), PS_IRQ_CLEAR) = 0xffu;
        barrier();
    }
    if (gPower) {
        pipa_buttons_swallow_power = 1;
        gUserPending = true;
        pipa_platform_sleep_stats[5] = pipa_platform_sleep_stats[5] + 1;
    }
}

void tick() {
    gAsleepS += PIPA_TICK_S;
    if (++gTicks > 2u) sampleDrain();   // the first seconds still hold the way down
    if (ps_keep_petting(gAsleepS, PIPA_SLEEP_WD_LIMIT_S) && pipa_wd_sleep_feed) (void)pipa_wd_sleep_feed();
}

// ArmCpu's deep wait: no periodic tick in a power-down, so the PMIC watchdog that the tick pets is off for the sleep.
int tickSuspend() {return pipa_wd_sleep_suspend ? pipa_wd_sleep_suspend() : 1;}
void tickResume() {if (pipa_wd_sleep_resume) pipa_wd_sleep_resume();}

const armcpu_sleep_board gBoard = {prepare, shouldWake, restore, kWakeSpis, sizeof kWakeSpis / sizeof kWakeSpis[0], tick, PIPA_TICK_S};

// SPI 208 while awake: unmasked only between a sleep's will-change and its wake; the lid's status is cleared, a storm masks it.
void lidIrq(void *) {
    if (gLid.va) {*lidReg(PS_TLMM_INTR_STATUS) = 0u; barrier();}
    pipa_platform_sleep_lid[6] = pipa_platform_sleep_lid[6] + 1;
    static uint32_t burst;
    static uint64_t last;
    const uint64_t now = physicalCount();
    burst = now - last < counterHz() / 1000u ? burst + 1 : 0;
    last = now;
    if (burst >= 1000u && armcpu_spi_mask) {(void)armcpu_spi_mask(PS_LID_INTID, true); pipa_platform_sleep_lid[0] = -9;}
}

// The calendar clock (ArmDTPlatform): seconds since 1970 from the anchor and the physical count.
int clockRead(uint64_t *seconds) {
    if (!gClockAnchorS) return -1;
    *seconds = ps_clock_seconds(gClockAnchorS, gClockAnchorUs, gClockAnchorCount, physicalCount(), counterHz());
    return 0;
}
void clockAnchor() {
    clock_sec_t secs = 0;
    clock_usec_t usecs = 0;
    clock_get_calendar_microtime(&secs, &usecs);
    gClockAnchorCount = physicalCount();
    gClockAnchorUs = usecs;
    gClockAnchorS = secs;
}
void clockSet(uint64_t) {   // the system set the time: the calendar now holds it
    clockAnchor();
    pipa_platform_sleep_lid[10] = pipa_platform_sleep_lid[10] + 1;
}

// SPI 481 while awake: nothing of ours is enabled, so whatever arrives is cleared. A line that keeps firing is masked after 1000.
void awakeIrq(void *) {
    (void)takePending();
    pipa_platform_sleep_stats[10] = pipa_platform_sleep_stats[10] + 1;
    static uint32_t burst;
    static uint64_t last;
    uint64_t now;
    __asm__ volatile("mrs %0, cntvct_el0" : "=r"(now));
    burst = now - last < 19200u ? burst + 1 : 0;   // within ~1 ms at 19.2 MHz
    last = now;
    if (burst >= 1000u && armcpu_spi_mask) {(void)armcpu_spi_mask(PS_POWER_INTID, true); pipa_platform_sleep_stats[0] = -9;}
}

uint64_t counterMs(uint64_t ticks) {
    uint64_t hz;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
    return hz >= 1000 ? ticks / (hz / 1000) : 0;
}

void panel(bool on) {
    if (on && lidClosed()) on = false;   // the cover closed: stays dark
    if (&pipa_panel_dark) pipa_panel_dark = on ? 0u : 1u;
    if (pipa_backlight_set_power) (void)pipa_backlight_set_power(on ? 1 : 0);
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
void logWake(const char *when) {
    const volatile struct armcpu_sleep_stats &st = armcpu_sleep_stats;
    IOLog("PipaPlatformSleep: %s: woke by %s (intid %u) after %llu ms; sleeps %u, spurious %u, masked %u, ticks %u, unarmed %u, "
          "cpu_off failures %u, phase %u, arm error 0x%x\n", when, ps_woke_by(st.last_reason, gSource), st.last_intid,
          counterMs(st.asleep_ticks), st.entries, st.spurious, st.masked, st.ticks, st.unarmed, st.cpu_off_failures, st.phase,
          pipa_platform_sleep_stats[6]);
    snprintf(pipa_sleep_report, sizeof pipa_sleep_report,
             "sleep %u %s: woke by %s after %llu ms; asked %x applied %x; soc %d -> %d (of 255); "
             "rc cpu %d ddr %d disp %d/%d gpu %d/%d touch %d/%d bt %d wifi %d/%d input %d votes %d timer %x pdc %d; drain %d mA (%d to %d, %u samples); "
             "psci %x: attempts %u powerdowns %u inline %u errors %u lastrc %d tickrefused %u source %u; "
             "deep dbg waker %x sgi-pend %x sgi-en %x cntv %x since %u ms cval %d ms hppir %x outside %u: %u/%u %u/%u %u/%u %u/%u; pre wake-in %u ms cval-in %d ms ctl %x; osi set %d back %d",
             gSleeps, when, ps_woke_by(st.last_reason, gSource), counterMs(st.asleep_ticks), pipa_sleep_off, gApplied, gSocBefore,
             gSocAfter, gRcCpu, gRcDdr, gRcDisp, gRcDispWake, gRcGpu, gRcGpuWake, gRcTouch, gRcTouchWake, gRcBt, gRcWifi,
             gRcWifiWake, gRcInput, gRcVotes, gRcTimer, gRcPdc,
             gDrainCount ? static_cast<int>(gDrainSum / static_cast<int64_t>(gDrainCount)) : 0, gDrainMin, gDrainMax, gDrainCount,
             &armcpu_sleep_deep ? armcpu_sleep_deep[0] : 0u,
             &armcpu_sleep_deep ? armcpu_sleep_deep[1] - gDeepBefore[0] : 0u, &armcpu_sleep_deep ? armcpu_sleep_deep[2] - gDeepBefore[1] : 0u,
             &armcpu_sleep_deep ? armcpu_sleep_deep[3] - gDeepBefore[2] : 0u, &armcpu_sleep_deep ? armcpu_sleep_deep[4] : 0u,
             &armcpu_sleep_deep ? static_cast<int>(armcpu_sleep_deep[5]) : 0,
             &armcpu_sleep_deep ? armcpu_sleep_deep[6] : 0u, &armcpu_sleep_deep ? armcpu_sleep_deep[7] : 0u,
             D(0), D(1), D(2), D(3), D(4), static_cast<int>(D(5)), D(6), D(7), D(8), D(9), D(10), D(11), D(12), D(13), D(14), D(15), D(16), static_cast<int>(D(17)), D(18), &armcpu_osi_rc ? armcpu_osi_rc[0] : 0, &armcpu_osi_rc ? armcpu_osi_rc[1] : 0);
    IOLog("PipaPlatformSleep: %s\n", pipa_sleep_report);
}

// Thread call: outside the power-change callout, so powerd gets the request after the dark wake settles.
void userActive(thread_call_param_t, thread_call_param_t) {
    IOPMrootDomain *root = IOService::getPMRootDomain();
    if (!root) return;
    const char *why = gSource == PsSourceLid ? "pipa cover" : "pipa power key";
    root->claimSystemWakeEvent(root, 0x1 /* kIOPMWakeEventSource */, why);
    if (pipa_hid_user_activity) pipa_hid_user_activity();   // resets macOS's idle time, which counts the time asleep
    root->requestUserActive(root, why);
    pipa_platform_sleep_wakes[1] = pipa_platform_sleep_wakes[1] + 1;
    IOLog("PipaPlatformSleep: %s wake, user activity requested\n", gSource == PsSourceLid ? "cover" : "power-key");
}

// Priority interest: capability changes reach it on every wake, dark ones included.
IOReturn capability(void *, void *, natural_t message, IOService *, void *argument, vm_size_t) {
    if (message != kIOMessageSystemCapabilityChange || !argument) return kIOReturnSuccess;
    const IOPMSystemCapabilityChangeParameters *p = static_cast<const IOPMSystemCapabilityChangeParameters *>(argument);
    if ((p->changeFlags & kIOPMSystemCapabilityWillChange) && (p->fromCapabilities & kIOPMSystemCapabilityCPU) &&
        !(p->toCapabilities & kIOPMSystemCapabilityCPU)) {   // going to sleep: the cover wakes it if closed now
        gLidArm = pipa_platform_sleep_lid[0] >= 3 && lidClosed();
        if (gLidArm && armcpu_spi_mask) (void)armcpu_spi_mask(PS_LID_INTID, false);
        IOLog("PipaPlatformSleep: sleeping; cover %s, wakes by power key%s\n", lidClosed() ? "closed" : "open",
              gLidArm ? " and cover" : "");
        return kIOReturnSuccess;
    }
    if (!(p->changeFlags & kIOPMSystemCapabilityDidChange)) return kIOReturnSuccess;
    if ((p->fromCapabilities & kIOPMSystemCapabilityCPU) || !(p->toCapabilities & kIOPMSystemCapabilityCPU)) return kIOReturnSuccess;
    if (armcpu_spi_mask && pipa_platform_sleep_lid[0] >= 3) (void)armcpu_spi_mask(PS_LID_INTID, true);
    gLidArm = false;
    threadPartsOn();
    pipa_platform_sleep_wakes[0] = pipa_platform_sleep_wakes[0] + 1;
    pipa_platform_sleep_wakes[2] = static_cast<int32_t>(p->fromCapabilities);
    pipa_platform_sleep_wakes[3] = static_cast<int32_t>(p->toCapabilities);
    logWake((p->toCapabilities & kIOPMSystemCapabilityGraphics) ? "full wake" : "dark wake");
    if (gUserPending) {
        gUserPending = false;
        if (!(p->toCapabilities & kIOPMSystemCapabilityGraphics) && gUserCall) thread_call_enter(gUserCall);
    }
    return kIOReturnSuccess;
}

IOReturn sleepWake(void *, void *, natural_t message, IOService *, void *, vm_size_t) {
    switch (message) {
    case kIOMessageSystemWillSleep:
        pipa_platform_sleep_stats[7] = pipa_platform_sleep_stats[7] + 1;
        panel(false);
        threadPartsOff();
        IOLog("PipaPlatformSleep: sleeping; wake by power key (APID %d), watchdog petted for %u s (0: always)\n", gPon, PIPA_SLEEP_WD_LIMIT_S);
        break;
    case kIOMessageSystemWillNotSleep:   // cancelled after will-sleep
        threadPartsOn();
        break;
    case kIOMessageSystemHasPoweredOn:
        threadPartsOn();
        pipa_platform_sleep_stats[8] = pipa_platform_sleep_stats[8] + 1;
        panel(true);
        if (gSource != PsSourceNone && pipa_hid_user_activity) pipa_hid_user_activity();
        IOLog("PipaPlatformSleep: display on (full wake)\n");
        break;
    default:
        break;
    }
    return kIOReturnSuccess;
}
#endif

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
void lidThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "pipa cover");
    for (;;) {
        const int closed = lidClosed() ? 1 : 0;
        pipa_platform_sleep_lid[1] = closed;
        const enum ps_lid_message m = ps_lid_step(&gLidTold, closed);
        IOPMrootDomain *root = IOService::getPMRootDomain();
        if (m != PsLidNone && root) {
            panel(m == PsLidOpened);
            (void)root->receivePowerNotification(m == PsLidClosed ? kIOPMClamshellClosed : kIOPMClamshellOpened);
            if (m == PsLidOpened) root->requestUserActive(root, "pipa cover");
            pipa_platform_sleep_lid[m == PsLidClosed ? 2 : 3] = pipa_platform_sleep_lid[m == PsLidClosed ? 2 : 3] + 1;
            IOLog("PipaPlatformSleep: cover %s\n", m == PsLidClosed ? "closed" : "opened");
        }
        IOSleep(1000);
    }
}
#endif

void sleepThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "pipa platform sleep");
    IOReturn attached = kIOReturnNotReady;
    for (unsigned tries = 0; tries <= 240; ++tries) {   // the interrupt controller driver may start after this probe
        attached = armcpu_spi_attach(PS_POWER_INTID, false, awakeIrq, nullptr, nullptr, nullptr);
        if (attached != kIOReturnNotReady) break;
        IOSleep(250);
    }
    if (attached) {pipa_platform_sleep_stats[0] = -6; pipa_platform_sleep_stats[11] = attached; IOLog("PipaPlatformSleep: SPI 481 not attached (0x%x)\n", attached); return;}
    int rc = -1;
    for (unsigned tries = 0; tries <= 240; ++tries) {   // ArmCpu turns platform sleep on when its boot core starts
        rc = armcpu_sleep_register(&gBoard);
        if (rc == 0) break;
        IOSleep(250);
    }
    pipa_platform_sleep_stats[11] = rc;
    if (rc == 0 && armcpu_sleep_register_deep) (void)armcpu_sleep_register_deep(tickSuspend, tickResume);
    if (rc) {pipa_platform_sleep_stats[0] = -7; IOLog("PipaPlatformSleep: ArmCpu refused the wake source (%d)\n", rc); return;}
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    IONotifier *notifier = nullptr;
    for (unsigned tries = 0; tries <= 240 && !notifier; ++tries) {
        if (IOService::getPMRootDomain()) notifier = registerSleepWakeInterest(sleepWake, nullptr, nullptr);
        if (!notifier) IOSleep(250);
    }
    if (!notifier) {pipa_platform_sleep_stats[0] = -8; IOLog("PipaPlatformSleep: no sleep/wake interest\n"); return;}
    gUserCall = thread_call_allocate(userActive, nullptr);
    if (!gUserCall || !registerPrioritySleepWakeInterest(capability, nullptr, nullptr)) {
        pipa_platform_sleep_stats[0] = -11; IOLog("PipaPlatformSleep: no capability interest\n"); return;
    }
#endif
    if (pipa_sleep_clocks_map) pipa_sleep_clocks_map();
    if (gPon >= 0) {   // the fuel gauge's observer window, found as the PON's
        static Window page;
        uint32_t map[PS_SPMI_MAX_APIDS], owner[PS_SPMI_MAX_APIDS];
        for (uint32_t i = 0; i < gApids; ++i) {
            map[i] = gCore.va[(PS_SPMI_APID_MAP + 4 * i) / 4];
            owner[i] = map[i] ? gCnfg.va[(PS_SPMI_CNFG_OWNER + 4 * i) / 4] : 0u;
        }
        const int soc = ps_find_apid(map, owner, gApids, 0x240u, PS_SPMI_EE, nullptr);
        const uint64_t phys = soc < 0 ? 0 : PS_SPMI_OBSRVR + PS_SPMI_OBS_STRIDE * static_cast<uint64_t>(soc);
        if (phys && mapWindow(page, phys & ~0xfffull, 0x1000)) gSocObs = page.va + (phys & 0xfffu) / 4;
        static Window infoPage;
        const int info = ps_find_apid(map, owner, gApids, 0x241u, PS_SPMI_EE, nullptr);
        const uint64_t infoPhys = info < 0 ? 0 : PS_SPMI_OBSRVR + PS_SPMI_OBS_STRIDE * static_cast<uint64_t>(info);
        if (infoPhys && mapWindow(infoPage, infoPhys & ~0xfffull, 0x1000)) gInfoObs = infoPage.va + (infoPhys & 0xfffu) / 4;
    }
    pipa_platform_sleep_stats[0] = 2;
    IOLog("PipaPlatformSleep: wake source power key (APID %d, intid %u), PDC version 0x%x\n", gPon, PS_POWER_INTID,
          static_cast<unsigned>(pipa_platform_sleep_stats[3]));
    if (armdt_platform_clock_register) {
        clockAnchor();
        armdt_platform_clock_register(clockRead, clockSet);
        pipa_platform_sleep_lid[9] = 1;
    }
    IOLog("PipaPlatformSleep: calendar clock %s (counter %llu Hz)\n", armdt_platform_clock_register ? "registered" : "missing",
          counterHz());
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    if (pipa_platform_sleep_lid[0] == 1) {
        thread_t lid = nullptr;
        if (kernel_thread_start(lidThread, nullptr, &lid) == KERN_SUCCESS) {thread_deallocate(lid); pipa_platform_sleep_lid[0] = 2;}
        if (pipa_platform_sleep_lid[0] == 2 && armcpu_spi_mask &&
            armcpu_spi_attach(PS_LID_INTID, false, lidIrq, nullptr, nullptr, nullptr) == kIOReturnSuccess) {
            (void)armcpu_spi_mask(PS_LID_INTID, true);
            pipa_platform_sleep_lid[0] = 3;
        }
        IOLog("PipaPlatformSleep: cover on GPIO 110 %s now, wake source %s (INTR_CFG 0x%x)\n", lidClosed() ? "closed" : "open",
              pipa_platform_sleep_lid[0] >= 3 ? "yes" : "NO", *lidReg(PS_TLMM_INTR_CFG));
    }
#endif
}
}  // namespace

extern "C" void pipa_platform_sleep_probe(void) {
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("platform-sleep", &enabled, sizeof enabled) || enabled != 1 || pipa_platform_sleep_stats[0]) return;
    pipa_platform_sleep_stats[0] = 1;
    if (!armcpu_sleep_register || !armcpu_spi_attach) {pipa_platform_sleep_stats[0] = -1; return;}
    if (!mapWindow(gCore, PS_SPMI_CORE, 0x2000) || !mapWindow(gCnfg, PS_SPMI_CNFG, 0x1000) || !mapWindow(gIntr, PS_SPMI_INTR, 0x1000) ||
        !mapWindow(gPdc, PS_PDC_BASE, 0x2000)) {pipa_platform_sleep_stats[0] = -2; return;}
    const uint32_t version = gCore.va[0];
    gApids = gCore.va[1] & 0x7ffu;
    if (version < 0x50000000u || version >= 0x70000000u || !gApids || gApids > PS_SPMI_MAX_APIDS) {
        pipa_platform_sleep_stats[0] = -3; pipa_platform_sleep_stats[6] = static_cast<int32_t>(version); return;
    }
    gWords = (gApids + 31u) / 32u;
    uint32_t map[PS_SPMI_MAX_APIDS], owner[PS_SPMI_MAX_APIDS];
    for (uint32_t i = 0; i < gApids; ++i) {
        map[i] = gCore.va[(PS_SPMI_APID_MAP + 4 * i) / 4];
        owner[i] = map[i] ? gCnfg.va[(PS_SPMI_CNFG_OWNER + 4 * i) / 4] : 0u;
    }
    int irqOurs = 0;
    gPon = ps_find_apid(map, owner, gApids, PS_PON_PPID, PS_SPMI_EE, &irqOurs);
    pipa_platform_sleep_stats[1] = gPon;
    pipa_platform_sleep_stats[2] = irqOurs;
    if (gPon < 0 || !irqOurs) {pipa_platform_sleep_stats[0] = -4; return;}
    const uint64_t obsPhys = PS_SPMI_OBSRVR + PS_SPMI_OBS_STRIDE * static_cast<uint64_t>(gPon);
    if (!mapWindow(gChn, PS_SPMI_CHNLS, PS_SPMI_CHNL_STRIDE * gApids) || !mapWindow(gObsPage, obsPhys & ~0xfffull, 0x1000)) {
        pipa_platform_sleep_stats[0] = -5; return;
    }
    gObs = gObsPage.va + (obsPhys & 0xfffu) / 4;
    if (mapWindow(gLid, PS_TLMM_NORTH + static_cast<uint64_t>(PS_GPIO_STRIDE) * PS_LID_GPIO, PS_GPIO_STRIDE)) pipa_platform_sleep_lid[0] = 1;
    else pipa_platform_sleep_lid[0] = -1;
    gPonChn = apidReg(static_cast<uint32_t>(gPon), 0);
    // PDC pin 1: level high, enabled (qcom-pdc.c __pdc_enable_intr).
    const uint32_t pdcVersion = gPdc.va[PS_PDC_VERSION / 4];
    pipa_platform_sleep_stats[3] = static_cast<int32_t>(pdcVersion);
    gPdc.va[(PS_PDC_CFG + 4 * PS_PDC_PIN) / 4] = ps_pdc_cfg(pdcVersion);
    if (ps_pdc_uses_bank(pdcVersion)) gPdc.va[(PS_PDC_ENABLE_BANK + 4 * (PS_PDC_PIN / 32)) / 4] |= 1u << (PS_PDC_PIN % 32);
    barrier();
    thread_t thread = nullptr;
    if (kernel_thread_start(sleepThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else pipa_platform_sleep_stats[0] = -10;
}
