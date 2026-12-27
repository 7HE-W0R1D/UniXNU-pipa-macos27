// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of SysCache.h against a small model of the cache controller. cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined
#include "SysCache.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static uint32_t bank[4][0x40000 / 4], version, banks; static unsigned writes; static int stuck;
static uint32_t rd(void *c, uint32_t at) {
    (void)c; const uint32_t i = at / LLCC_BANK_STEP, off = at % LLCC_BANK_STEP;
    assert(!(at & 3) && i < 4 && off < 0x40000);                 // never the broadcast window
    return off == LLCC_HW_INFO ? version : off == LLCC_STATUS0 ? banks << 28 : bank[i][off / 4];
}
static void wr(void *c, uint32_t at, uint32_t v) {
    (void)c; assert(at >= LLCC_BCAST && at < LLCC_BCAST + 0x22000); ++writes;
    const uint32_t off = at - LLCC_BCAST;
    for (int i = 0; i < 4; ++i) {
        if (off < 0x20000) {assert(!(off & 0xfff)); if ((v & 1) && !(stuck && i == 2)) bank[i][off / 4 + 1] = v & 2 ? 1 : 2;}
        else bank[i][off / 4] = v;
    }
}
static void dl(void *c, uint32_t us) {(void)c; (void)us;}
int main(void) {
    const llcc_io io = {0, rd, wr, dl};
    version = 0x02000000; banks = 4;
    for (int i = 0; i < 4; ++i) {for (int s = 0; s < 32; ++s) bank[i][s * 0x400 + 1] = 2; bank[i][LLCC_WRSC_EN / 4] = 0x1002; bank[i][LLCC_DIS_CAP / 4] = 2;}
    assert(!llcc_set(&io, 0) && !writes);
    assert(!llcc_set(&io, 1) && llcc_state(&io, 0) == LLCC_ACTIVE && llcc_state(&io, 1) == LLCC_INACTIVE);
    // 3072 KiB in four banks: 0x3000 lines each; fixed size, priority 1; all twelve ways
    assert(bank[3][0x2100c / 4] == 0x30000018 && bank[3][0x21008 / 4] == 0x0fff0000);
    assert(bank[0][LLCC_WRSC_EN / 4] == 0x1000 && bank[0][LLCC_DIS_CAP / 4] == 0 && bank[0][LLCC_PCB_ACT / 4] == 2);
    unsigned w = writes; assert(!llcc_set(&io, 1) && writes == w);
    assert(!llcc_set(&io, 7) && llcc_state(&io, 1) == LLCC_ACTIVE && llcc_state(&io, 2) == LLCC_ACTIVE);
    assert(bank[1][0x2106c / 4] == 0x10000018 && bank[1][0x210fc / 4] == 0x04000018 && bank[0][LLCC_PCB_ACT / 4] == 2);
    assert(!llcc_set(&io, 0) && llcc_state(&io, 0) == LLCC_INACTIVE);
    stuck = 1; assert(llcc_set(&io, 2) == 2); stuck = 0;
    w = writes; version = 0x04010000; assert(llcc_set(&io, 7) == -1); version = 0; assert(llcc_set(&io, 7) == -1);
    version = 0x02000000; banks = 2; assert(llcc_set(&io, 7) == -1 && writes == w);
    puts("system cache: ok"); return 0;
}
