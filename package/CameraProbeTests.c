/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* CameraProbe.h against a simulated camera block: a sensor answers only with its supplies, MCLK and bus pins on and reset released for 5 ms;
 * a CCI only with its clock; camcc only with GCC_CAMERA_AHB. Every unexpected access aborts. cc -std=c11 -Wall -Wextra CameraProbeTests.c */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "CameraProbe.h"
#define CHECK(x) do {if (!(x)) {printf("FAIL line %d: %s\n", __LINE__, #x); exit(1);}} while (0)

struct Dev {unsigned s; uint8_t addr; uint8_t (*reg)(uint16_t);};
static uint8_t rearReg(uint16_t r) {return r == 0x300a ? 0x56 : r == 0x300b ? 0x0d : r == 0x300c ? 0x42 : 0xee;}
static uint8_t frontReg(uint16_t r) {return r == 0x0f16 ? 0x46 : r == 0x0f17 ? 0x08 : 0xee;}
static struct Sim {
    uint32_t gcc[0x10000 / 4], camcc[0x10000 / 4], cfg[180], io[180];
    uint32_t irq[2], words[2][2][2][64]; unsigned n[2][2], out[2], level[2]; uint32_t fifo[2][4]; uint32_t scl[2][2];
    uint64_t now, resetAt[2]; int rail1, rail2, rail3, rail7, dead, gdscStuck, railFail, rail2Fail, votesWrong, haltedHf; uint16_t ptr[2]; uint8_t alt; unsigned halts;
} S;
static const struct cam_sensor_spec *spec(unsigned s) {return &pipa_camera_sensors[s];}
static int outHigh(unsigned g) {return (S.cfg[g] & 0x200) && !(S.cfg[g] >> 2 & 15) && (S.io[g] & 2);}
static int powered(unsigned s) {
    const struct cam_sensor_spec *p = spec(s);
    return S.rail1 && (s ? S.rail2 : S.rail3) && outHigh(p->vana_gpio) && outHigh(p->reset_gpio) && S.now - S.resetAt[s] >= 5000 &&
           (S.cfg[p->mclk_gpio] >> 2 & 15) == 1 && (S.camcc[(s ? 0x506c : 0x5018) / 4] & 1) && (S.cfg[p->sda_gpio] >> 2 & 15) == 1 &&
           (S.cfg[p->scl_gpio] >> 2 & 15) == 1 && !(S.dead >> s & 1);
}
/* CameraCaptureTests.c: a whole register file behind each sensor instead of the two chip IDs. */
static void (*regWrite)(unsigned s, uint16_t reg, const uint8_t *value, unsigned bytes);
static uint8_t (*regRead)(unsigned s, uint16_t reg);
static int (*lensWrite)(const uint8_t *value, unsigned bytes);   /* nonzero: no acknowledge */
static int cciClock(unsigned c) {return (S.camcc[0xc144 / 4] >> 31) && (S.camcc[(c ? 0xc0f0 : 0xc0d4) / 4] & 1) && (S.camcc[0xc16c / 4] & 1);}
static void start(unsigned c, uint32_t bits) {
    for (unsigned q = 0; q < 2; ++q) for (unsigned m = 0; m < 2; ++m) {
        if (!(bits >> (m * 2 + q) & 1)) continue;
        const uint32_t *w = S.words[c][0][q]; const unsigned n = S.n[c][q]; S.n[c][q] = 0;
        CHECK(m == spec(c)->cci_master); CHECK(S.scl[c][m] == (78u << 16 | 114u)); CHECK(n >= 2 && (w[0] & 15) == 1);
        const uint8_t addr = w[0] >> 4 & 0x7f;
        if (!c && !q && addr == 0x0c && lensWrite && S.rail7) {
            const unsigned len = w[1] >> 4 & 15; uint8_t b[8] = {0};
            memcpy(b, w + 1, len < 4 ? 4 : 8);
            CHECK((w[1] & 15) == 9 && w[n - 1] == 0x108);
            S.irq[c] |= lensWrite(b + 1, len) ? 1u << 27 : 1u << 4; continue;
        }
        const uint8_t mine = S.alt ? spec(c)->i2c_addr_alt : spec(c)->i2c_addr;
        if (addr != mine || !powered(c)) {S.irq[c] |= m ? 1u << (29 + q) : 1u << (27 + q); continue;}
        if (q == 0) {
            const unsigned len = w[1] >> 4 & 15;
            CHECK((w[1] & 15) == 9 && n == 2 + (len + 4) / 4 && w[n - 1] == 0x108 && (len == 2 || regWrite));
            if (len > 2) {
                uint8_t b[8]; memcpy(b, w + 1, 8);
                regWrite(c, (uint16_t)(b[1] << 8 | b[2]), b + 3, len - 2);
            }
            S.ptr[c] = (uint16_t)((w[1] >> 8 & 255) << 8 | (w[1] >> 16 & 255));
            S.irq[c] |= m ? 1u << 16 : 1u << 4;
        } else {
            CHECK(n == 2 && (w[1] & 15) == 10);
            const unsigned len = w[1] >> 4; uint8_t b[16] = {(uint8_t)(addr << 1 | 1)};
            for (unsigned i = 0; i < len; ++i) b[1 + i] = regRead ? regRead(c, (uint16_t)(S.ptr[c] + i)) : (c ? frontReg : rearReg)((uint16_t)(S.ptr[c] + i));
            memcpy(S.fifo[c], b, 16); S.level[c] = len / 4 + 1; S.out[c] = 0;
            S.irq[c] |= m ? 1u << 12 : 1u;
        }
    }
}
static uint32_t rd(void *x, uint64_t pa) {
    (void)x;
    if (pa >= 0x100000 && pa < 0x110000) return S.gcc[(pa - 0x100000) / 4] | ((pa == 0x10b02c || pa == 0x10b030) ? 1u << 31 : 0);   /* voted: reads off */
    if (pa >= 0xad00000 && pa < 0xad10000) {
        CHECK(S.gcc[0xb008 / 4] & 1);
        const uint32_t o = (uint32_t)pa & 0xffff, v = S.camcc[o / 4];
        if (o == 0xc144) return v;
        return v;
    }
    for (unsigned c = 0; c < 2; ++c) {
        const uint64_t b = c ? 0xac50000 : 0xac4f000;
        if (pa < b || pa >= b + 0x1000) continue;
        CHECK(cciClock(c));
        const uint32_t o = (uint32_t)(pa - b), m = spec(c)->cci_master;
        if (o == 0) return 0x10070000;
        if (o == 0xc0c) return S.irq[c];
        if (o == CCI_I2C_Mm_READ_BUF_LEVEL(m)) return S.level[c] - S.out[c];
        if (o == CCI_I2C_Mm_READ_DATA(m)) {CHECK(S.out[c] < S.level[c]); return S.fifo[c][S.out[c]++];}
        for (unsigned q = 0; q < 2; ++q) if (o == CCI_I2C_Mm_Qn_CUR_WCNT(m, q)) return S.n[c][q];
    }
    printf("unexpected read %llx\n", (unsigned long long)pa); exit(1);
}
static void wr(void *x, uint64_t pa, uint32_t v) {
    (void)x;
    if (pa >= 0x100000 && pa < 0x110000) {CHECK(pa == 0x10b008 || pa == 0x10b02c || pa == 0x10b030); S.gcc[(pa - 0x100000) / 4] = v; return;}
    if (pa >= 0xad00000 && pa < 0xad10000) {
        CHECK(S.gcc[0xb008 / 4] & 1);
        const uint32_t o = (uint32_t)pa & 0xffff;
        if (o == 0xc144) {S.camcc[o / 4] = (v & 0x7fffffff) | ((v & 1) || S.gdscStuck ? 0 : 1u << 31); return;}
        CHECK(S.camcc[0xc144 / 4] >> 31);
        const int root = o == 0x5000 || o == 0x5054 || o == 0x7058 || o == 0xc0bc || o == 0xc0d8 || o == 0xc0f8;
        S.camcc[o / 4] = root ? v & ~1u : v & 0x7fffffff;
        return;
    }
    if (pa >= 0xf900000 && pa < 0xfa00000) {
        const unsigned g = (unsigned)(pa - 0xf900000) / 0x1000, o = pa & 0xfff;
        CHECK(g == 31 || g == 84 || g == 93 || g == 94 || g == 97 || g == 101 || g == 102 || g == 107 || g == 108 || g == 109);
        CHECK(o == 0 || o == 4);
        for (unsigned s = 0; s < 2; ++s) if (g == spec(s)->reset_gpio && o == 4 && v == 2) S.resetAt[s] = S.now;
        (o ? S.io : S.cfg)[g] = v; return;
    }
    for (unsigned c = 0; c < 2; ++c) {
        const uint64_t b = c ? 0xac50000 : 0xac4f000;
        if (pa < b || pa >= b + 0x1000) continue;
        CHECK(cciClock(c));
        const uint32_t o = (uint32_t)(pa - b), m = spec(c)->cci_master;
        if (o == 0x004) {S.irq[c] |= 1u << 24; S.n[c][0] = S.n[c][1] = 0; return;}
        if (o == 0x008) {start(c, v); return;}
        if (o == 0x034) {++S.halts; return;}
        if (o == 0xc08) {S.irq[c] &= ~v; return;}
        if (o == 0xc00 || o == 0xc04) return;
        if (o == CCI_I2C_Mm_SCL_CTL(m)) {S.scl[c][m] = v; return;}
        if (o > CCI_I2C_Mm_SCL_CTL(m) && o <= CCI_I2C_Mm_MISC_CTL(m)) return;
        for (unsigned q = 0; q < 2; ++q) {
            if (o == CCI_I2C_Mm_Qn_EXEC_WCNT(m, q)) {CHECK(v == S.n[c][q]); return;}
            if (o == CCI_I2C_Mm_Qn_LOAD_DATA(m, q)) {CHECK(S.n[c][q] < 60); S.words[c][0][q][S.n[c][q]++] = v; return;}
        }
    }
    printf("unexpected write %llx\n", (unsigned long long)pa); exit(1);
}
static void us(void *x, unsigned n) {(void)x; S.now += n;}
static int rail(void *x, const char *name, uint32_t mv) {
    (void)x;
    if (S.railFail) return -1;
    if (!strcmp(name, "ldoc1")) {CHECK(mv == 1800); S.rail1 = 1; return 0;}
    if (!strcmp(name, "ldoc2")) {CHECK(mv == 1200 && S.rail1 && outHigh(spec(1)->vana_gpio) && !outHigh(spec(1)->reset_gpio)); if (S.rail2Fail) return -1; S.rail2 = 1; return 0;}
    if (!strcmp(name, "ldoc7")) {CHECK(mv == 2800 && lensWrite); S.rail7 = 1; return 0;}
    CHECK(!strcmp(name, "ldoc3") && mv == 1200);
    S.rail3 = 1; return 0;
}
static const struct cam_io io = {0, rd, wr, us, rail};
static void reset(void) {memset(&S, 0, sizeof S); S.camcc[0xc144 / 4] = 1;}
static void allOff(void) {for (unsigned s = 0; s < 2; ++s) {CHECK(!outHigh(spec(s)->reset_gpio)); CHECK(!outHigh(spec(s)->vana_gpio)); CHECK(!(S.camcc[(s ? 0x506c : 0x5018) / 4] & 1));}}
int main(void) {
    struct cam_probe_result r;
    reset(); CHECK(!cam_probe_sensors(&io, 0, &r)); CHECK(r.step == 8 && r.found[0] && r.found[1] && r.id[0][0] == 0x560d42 && r.id[1][0] == 0x0846); allOff();
    CHECK(!cam_probe_sensors(&io, 0, &r) && r.found[0] && r.found[1]);                          /* again without a restart */
    S.alt = 1; CHECK(!cam_probe_sensors(&io, 0, &r)); CHECK(r.rc[0][0] == -1 && r.found[0] && r.rc[1][0] == -1 && r.found[1]); allOff();
    S.alt = 0; CHECK(!cam_probe_sensors(&io, 1, &r)); CHECK(r.seen[0][0] == 1u << 16 && !r.seen[0][1] && r.seen[1][1] == 1 && r.found[0] && r.found[1]); allOff();
    reset(); S.dead = 1; CHECK(!cam_probe_sensors(&io, 0, &r)); CHECK(!r.found[0] && r.rc[0][0] == -1 && r.rc[0][1] == -1 && r.found[1]); allOff();
    reset(); S.gdscStuck = 1; CHECK(cam_probe_sensors(&io, 0, &r)); CHECK(r.step == -2);
    reset(); S.railFail = 1; CHECK(cam_probe_sensors(&io, 0, &r)); CHECK(r.step == -6 && r.detail == 1); allOff();
    reset(); S.rail2Fail = 1; CHECK(cam_probe_sensors(&io, 0, &r)); CHECK(r.step == -6 && r.detail == 2 && r.found[0] && !r.found[1]); allOff();
    puts("PASS: camera sensor probe (simulated OV13B10 + HI846)");
    return 0;
}
