// SPDX-License-Identifier: BSD-2-Clause-Patent
// pipa's wake source for macOS platform sleep (boot-arg platform-sleep=1; UniXNU drivers/ArmCpu/ArmCpuSleep.h), after UniXNU-sheng's
// ShengSleep.h and ButtonProbe.cpp, for the SM8250 version 5 SPMI arbiter. Host-tested by PlatformSleepTests.c.
//
// Source-verified facts (Linux v6.12, 06090c9b622a7e1f797e775db4c035e0d779b76e):
// - sm8250.dtsi spmi@c440000: "core" 0x0c440000, "chnls" 0x0c600000, "obsrvr" 0x0e600000, "intr" 0x0e700000, "cnfg" 0x0c40a000,
//   qcom,ee = 0, periph_irq = <&pdc 1 IRQ_TYPE_LEVEL_HIGH>; pdc@b220000 qcom,pdc-ranges <0 480 94>: PDC pin 1 is SPI 481 (INTID 513).
// - pm8150.dtsi pon@800 pwrkey: interrupts <0x0 0x8 0x0 IRQ_TYPE_EDGE_BOTH>: SID 0, peripheral 0x08, interrupt bit 0.
// - spmi-pmic-arb.c v5: APID map core + 0x900 + 4n (bits 19:8 PPID, bit 24 IRQ owner), owner cnfg + 0x700 + 4n (bits 2:0),
//   per APID in "chnls" + 0x10000 n: ACC_ENABLE 0x100 (bit 0), IRQ_STATUS 0x104, IRQ_CLEAR 0x108; owner accumulated status
//   "intr" + 0x10000 ee + 4 word; QPNPINT RT_STS 0x10, SET_TYPE 0x11, POLARITY_HIGH 0x12, POLARITY_LOW 0x13, LATCHED_CLR 0x14,
//   EN_SET 0x15, EN_CLR 0x16, LATCHED_STS 0x18.
// - qcom-pdc.c: IRQ_ENABLE_BANK 0x10, IRQ_i_CFG 0x110, PDC_VERSION_REG 0x1000; below version 0x30200 the enable is a bit in
//   IRQ_ENABLE_BANK, from it bit 3 of IRQ_i_CFG; PDC_LEVEL_HIGH = 0b100.
//
// - pinctrl-sm8250.c: tiles west 0x0f100000, south 0x0f500000, north 0x0f900000 (sm8250.dtsi tlmm reg), PINGROUP(110, NORTH);
//   per pin 0x1000: CTL 0x0, IO 0x4 (bit 0 the level), INTR_CFG 0x8 (bit 0 enable, 1 polarity, 3:2 detection 0 level, 4 raw status,
//   7:5 target, 3 = the application processor), INTR_STATUS 0xc (bit 0; cleared by writing 0, intr_ack_high unset); the summary
//   interrupt is SPI 208 (INTID 240), level high. pinctrl-msm.c msm_gpio_irq_set_type/__msm_gpio_irq_unmask set target, raw status,
//   detection, polarity and enable so.
// - The lid (developer-reported in UniXNU-pipa SensorsSleepBoard.h from pipa's dtbo hall_key, event-hall-sensor SW_LID): TLMM GPIO 110,
//   active low, pull-up: IO bit 0 is 0 with the cover's magnet there (closed). Device-measured: to be confirmed by psleep3.
//
// While awake nothing changes in the PMIC: Buttons.c keeps polling. Only for the length of a sleep the power key's PON interrupt is
// enabled (rising edge, the press), its arbiter accumulator turned on, and taken away again at the wake.
#ifndef PIPA_PLATFORM_SLEEP_BOARD_H
#define PIPA_PLATFORM_SLEEP_BOARD_H
#include <stdint.h>

#define PS_SPMI_CORE           0x0c440000ull
#define PS_SPMI_CHNLS          0x0c600000ull
#define PS_SPMI_OBSRVR         0x0e600000ull
#define PS_SPMI_INTR           0x0e700000ull
#define PS_SPMI_CNFG           0x0c40a000ull
#define PS_SPMI_EE             0u
#define PS_SPMI_APID_MAP       0x900u
#define PS_SPMI_CNFG_OWNER     0x700u
#define PS_SPMI_MAX_APIDS      512u
#define PS_SPMI_OBS_STRIDE     0x80ull
#define PS_SPMI_CHNL_STRIDE    0x10000ull
#define PS_SPMI_CMD            0x00u
#define PS_SPMI_STATUS         0x08u
#define PS_SPMI_WDATA0         0x10u
#define PS_SPMI_RDATA0         0x18u
#define PS_ACC_ENABLE          0x100u
#define PS_IRQ_STATUS          0x104u
#define PS_IRQ_CLEAR           0x108u

#define PS_PON_PPID            0x008u
#define PS_PWRKEY_BIT          0x01u
#define PS_RT_STS              0x10u
#define PS_SET_TYPE            0x11u
#define PS_POL_HIGH            0x12u
#define PS_POL_LOW             0x13u
#define PS_LATCHED_CLR         0x14u
#define PS_EN_SET              0x15u
#define PS_EN_CLR              0x16u
#define PS_LATCHED_STS         0x18u

#define PS_PDC_BASE            0x0b220000ull
#define PS_PDC_ENABLE_BANK     0x10u
#define PS_PDC_CFG             0x110u
#define PS_PDC_VERSION         0x1000u
#define PS_PDC_VERSION_3_2     0x30200u
#define PS_PDC_LEVEL_HIGH      4u
#define PS_PDC_PIN             1u
#define PS_POWER_INTID         (32u + 481u)
#define PS_TLMM_NORTH          0x0f900000ull
#define PS_GPIO_STRIDE         0x1000u
#define PS_LID_GPIO            110u
#define PS_TLMM_IO             0x4u
#define PS_TLMM_INTR_CFG       0x8u
#define PS_TLMM_INTR_STATUS    0xcu
#define PS_LID_INTID           (32u + 208u)

// The APID mainline v5 (pmic_arb_read_apid_map_v5) uses for a PPID: the last one this EE may write, else the first one mapped; and
// whether this EE receives its interrupts (its own IRQ owner bit, or a later duplicate's that names this EE). -1 when none is mapped.
static inline int ps_find_apid(const uint32_t *map, const uint32_t *owner, uint32_t count, uint32_t ppid, uint32_t ee, int *irq_ours)
{
    int apid = -1, irq_ee = -1;
    for (uint32_t i = 0; i < count; ++i) {
        if (!map[i] || ((map[i] >> 8) & 0xfffu) != ppid) continue;
        const int write_ee = (int)(owner[i] & 7u), is_irq = (int)((map[i] >> 24) & 1u);
        if (apid < 0 || (uint32_t)write_ee == ee) {apid = (int)i; irq_ee = is_irq ? write_ee : -1;}
        else if (is_irq && (uint32_t)(owner[apid] & 7u) == ee) irq_ee = write_ee;
    }
    if (irq_ours) *irq_ours = apid >= 0 && irq_ee >= 0 && (uint32_t)irq_ee == ee;
    return apid;
}

// The PON's interrupt type registers while asleep: the power key's bit edge-triggered on its rising edge (the press) only.
struct ps_pon_type {uint8_t type, high, low;};
static inline struct ps_pon_type ps_pon_asleep(struct ps_pon_type awake)
{
    struct ps_pon_type t = {(uint8_t)(awake.type | PS_PWRKEY_BIT), (uint8_t)(awake.high | PS_PWRKEY_BIT),
                            (uint8_t)(awake.low & ~PS_PWRKEY_BIT)};
    return t;
}

// PDC pin configuration: the IRQ_i_CFG value, and whether the enable is a bank bit (older than 3.2) instead of cfg bit 3.
static inline uint32_t ps_pdc_cfg(uint32_t version) {return version >= PS_PDC_VERSION_3_2 ? (PS_PDC_LEVEL_HIGH | (1u << 3)) : PS_PDC_LEVEL_HIGH;}
static inline int ps_pdc_uses_bank(uint32_t version) {return version < PS_PDC_VERSION_3_2;}

// The power key woke the system: the arbiter saw its bit, or it is held now, or the PON latched it (a short press may be over).
static inline int ps_power_wakes(uint32_t irq_status, uint8_t rt_sts, uint8_t latched)
{
    return ((irq_status | rt_sts | latched) & PS_PWRKEY_BIT) != 0;
}

// While *pending (the press woke the system), Buttons.c reports neither that press nor its release; the first released read ends it.
static inline int ps_swallow(int *pending, int pressed)
{
    if (!*pending) return pressed;
    if (!pressed) *pending = 0;
    return 0;
}

// ArmCpuSleep.h's armcpu_wake_reason, for the wake log line.
enum ps_source {PsSourceNone, PsSourcePower, PsSourceLid};
static inline const char *ps_woke_by(uint32_t armcpu_reason, int source)
{
    if (source == PsSourcePower) return "power";
    if (source == PsSourceLid) return "lid";
    if (armcpu_reason == 2u) return "timer";
    return armcpu_reason == 3u ? "storm" : "nothing";
}

// Test images only (PIPA_SLEEP_WD_LIMIT_S): the board stops petting the PMIC watchdog after this long asleep, so a sleep that never
// wakes is reset by the PMIC 60 s later (into fastboot) instead of lasting until the battery ends. 0 pets for ever.
static inline int ps_keep_petting(uint32_t asleep_s, uint32_t limit_s) {return !limit_s || asleep_s < limit_s;}

// The lid: closed when the hall sensor pulls GPIO 110 low.
static inline int ps_lid_closed(uint32_t io) {return (io & 1u) == 0u;}
// Its INTR_CFG while asleep with the cover closed: level high (the cover opening), raw status, target the application processor, enabled.
// A cover already open when the wait starts keeps the line high, so the wait ends at once.
static inline uint32_t ps_lid_cfg_asleep(uint32_t cfg)
{
    return (cfg & ~((7u << 5) | (3u << 2) | 0x13u)) | (3u << 5) | (1u << 4) | (1u << 1) | 1u;
}
// What to tell the power manager about the lid: -1 nothing told yet, 0 open, 1 closed. Only changes are told; an open lid at start is
// what the power manager assumes and is not told (UniXNU-sheng LidClamshell.h lid_clamshell_step).
enum ps_lid_message {PsLidNone, PsLidClosed, PsLidOpened};
static inline enum ps_lid_message ps_lid_step(int *told, int closed)
{
    const int now = closed ? 1 : 0;
    if (*told == now) return PsLidNone;
    if (*told < 0 && !closed) {*told = 0; return PsLidNone;}
    *told = now;
    return closed ? PsLidClosed : PsLidOpened;
}

// The calendar's clock while the system sleeps: the generic timer's physical count keeps running when every core is off or waiting,
// though XNU's absolute time hides the sleep. Seconds since 1970 for a count, from an anchor (a calendar time and the count read then).
static inline uint64_t ps_clock_seconds(uint64_t anchor_s, uint64_t anchor_us, uint64_t anchor_count, uint64_t count, uint64_t hz)
{
    if (!hz || count < anchor_count) return anchor_s;
    const uint64_t ticks = count - anchor_count;
    const uint64_t us = anchor_us + (ticks % hz) * 1000000u / hz;
    return anchor_s + ticks / hz + us / 1000000u + ((us % 1000000u) >= 500000u ? 1u : 0u);   // to the nearest second
}

#endif
