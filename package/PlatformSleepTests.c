// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test for PlatformSleepBoard.h: cc -std=c11 -O2 -Wall -Wextra -Werror PlatformSleepTests.c -o /tmp/pst && /tmp/pst
#include <stdio.h>
#include <string.h>
#include "PlatformSleepBoard.h"

static int failures;
#define CHECK(x) do { if (!(x)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); ++failures; } } while (0)

static uint32_t map_entry(uint32_t ppid, int irq) {return (ppid << 8) | (irq ? (1u << 24) : 0u) | 1u;}

int main(void) {
    {   // one mapping, ours, IRQ owner
        uint32_t map[4] = {0, map_entry(0x008, 1), map_entry(0x0c5, 0), 0}, owner[4] = {0, 0, 0, 0};
        int ours = -1;
        CHECK(ps_find_apid(map, owner, 4, PS_PON_PPID, 0, &ours) == 1 && ours == 1);
    }
    {   // first mapping another EE's, a later one ours without the IRQ bit, then a duplicate naming EE 0 as IRQ owner
        uint32_t map[5] = {map_entry(0x008, 0), map_entry(0x008, 0), map_entry(0x008, 1), 0, 0}, owner[5] = {2, 0, 0, 0, 0};
        int ours = -1;
        CHECK(ps_find_apid(map, owner, 5, PS_PON_PPID, 0, &ours) == 2 && ours == 1);
    }
    {   // ours to write, but the interrupts go to another EE
        uint32_t map[3] = {map_entry(0x008, 0), map_entry(0x008, 1), 0}, owner[3] = {0, 3, 0};
        int ours = -1;
        CHECK(ps_find_apid(map, owner, 3, PS_PON_PPID, 0, &ours) == 0 && ours == 0);
    }
    {   // not mapped
        uint32_t map[2] = {map_entry(0x0c5, 1), 0}, owner[2] = {0, 0};
        int ours = 1;
        CHECK(ps_find_apid(map, owner, 2, PS_PON_PPID, 0, &ours) == -1 && ours == 0);
    }
    {
        struct ps_pon_type awake = {0x02, 0x02, 0x03}, t = ps_pon_asleep(awake);
        CHECK(t.type == 0x03 && t.high == 0x03 && t.low == 0x02);
    }
    CHECK(ps_pdc_cfg(0x30000) == 4u && ps_pdc_uses_bank(0x30000));
    CHECK(ps_pdc_cfg(0x30200) == 12u && !ps_pdc_uses_bank(0x30200));
    CHECK(PS_POWER_INTID == 513u);
    CHECK(ps_power_wakes(1, 0, 0) && ps_power_wakes(0, 1, 0) && ps_power_wakes(0, 0, 1) && !ps_power_wakes(2, 2, 2));
    {
        int pending = 1;
        CHECK(ps_swallow(&pending, 1) == 0 && pending == 1);
        CHECK(ps_swallow(&pending, 0) == 0 && pending == 0);
        CHECK(ps_swallow(&pending, 1) == 1);
    }
    CHECK(!strcmp(ps_woke_by(0, PsSourcePower), "power") && !strcmp(ps_woke_by(1, PsSourceLid), "lid") &&
          !strcmp(ps_woke_by(2, 0), "timer") && !strcmp(ps_woke_by(3, 0), "storm") && !strcmp(ps_woke_by(0, 0), "nothing"));
    CHECK(ps_lid_closed(0x0) && ps_lid_closed(0x2) && !ps_lid_closed(0x1));
    CHECK(ps_lid_cfg_asleep(0x0) == 0x73u);                 /* target 3, raw status, polarity high, level, enabled */
    CHECK(ps_lid_cfg_asleep(0xffu) == 0x73u);               /* edge detection and another target replaced */
    CHECK(ps_lid_cfg_asleep(0x1e0u | 0x100u) == 0x173u);    /* bits above the target kept */
    {
        int told = -1;
        CHECK(ps_lid_step(&told, 0) == PsLidNone && told == 0);   /* open at start: nothing */
        CHECK(ps_lid_step(&told, 0) == PsLidNone);
        CHECK(ps_lid_step(&told, 1) == PsLidClosed && ps_lid_step(&told, 1) == PsLidNone);
        CHECK(ps_lid_step(&told, 0) == PsLidOpened);
        told = -1;
        CHECK(ps_lid_step(&told, 1) == PsLidClosed);              /* closed at start: told */
    }
    CHECK(ps_clock_seconds(1000, 0, 500, 500 + 19200000ull * 98, 19200000) == 1098);
    CHECK(ps_clock_seconds(1000, 600000, 0, 0, 19200000) == 1001);           /* 1000.6 s to the nearest second */
    CHECK(ps_clock_seconds(1000, 400000, 0, 19200000ull / 2, 19200000) == 1001); /* 1000.4 + 0.5 */
    CHECK(ps_clock_seconds(1000, 0, 0, 0, 0) == 1000 && ps_clock_seconds(1000, 0, 10, 5, 19200000) == 1000);
    CHECK(ps_keep_petting(10, 0) && ps_keep_petting(119, 120) && !ps_keep_petting(120, 120));
    printf(failures ? "PlatformSleepTests: %d failures\n" : "PlatformSleepTests: all passed\n", failures);
    return failures != 0;
}
