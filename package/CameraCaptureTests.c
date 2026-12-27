/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* CameraCapture.h against CameraProbeTests.c's simulated block extended with PLL0, CSIPHY, CSID-lite0, IFE-lite0 and the apps SMMU. A frame lands only if
 * the sensor streams AND every setting on the way matches what that sensor sends (lanes, lane order, PHY, rates, data type, stream mapping).
 * The model is ours: it checks the sequence against our understanding, not against hardware. cc -std=c11 -Wall -Wextra CameraCaptureTests.c */
#define main probe_main
#include "CameraProbeTests.c"
#undef main
#include "CameraCapture.h"

static const struct cam_table_reg initR[] = {{0x0103, 1}}, initF[] = {{0x2000, 0x98e8}};
static const struct cam_table_reg r0[] = {{0x3808, 0x10}, {0x3809, 0x70}, {0x380a, 0x0c}, {0x380b, 0x30}}, r2[] = {{0x3808, 8}, {0x3809, 0x38}, {0x380a, 6}, {0x380b, 0x18}};
static const struct cam_table_reg f0[] = {{0x0a12, 0x0cc0}, {0x0a14, 0x0990}, {0x0a04, 0x014a}};
static const struct cam_table_reg f2[] = {{0x0a12, 0x0780}, {0x0a14, 0x0438}, {0x0a04, 0x014a}};
static const struct cam_sensor_table plain[2] = {
    {1, 4, 0x3210, initR, 1, 3, {{4208, 3120, 1176, 3184, 1120, 19, r0, 4}, {4208, 3120, 1176, 3184, 1120, 19, r0, 4}, {2104, 1560, 1176, 1592, 1120, 19, r2, 4}}},
    {2, 2, 0x10, initF, 1, 3, {{3264, 2448, 3800, 2526, 1440, 26, f0, 3}, {3264, 2448, 3800, 2526, 1440, 26, f0, 3}, {1920, 1080, 3800, 1263, 1440, 26, f2, 3}}},
};
static struct Cap {
    uint8_t reg[2][65536], phy[2][0x2000 / 4 * 4]; uint32_t csid[0x400], ife[0x800], smr[128], s2cr[128], sctlr, cbar, cba2r;
    int refuse, conflict, noFrame, goodSettle, pllDead, csidDead; unsigned light, frames, phyOnWrites; uint64_t armed; uint32_t crc, fifo[4], nfifo, last, underrun;
} C;
static uint8_t *memory;
static struct cam_stream T;
static struct {int unlocked, raw, dead, flat; unsigned dac, writes;} L;       /* the lens: sharpest at 430 */
static int lens(const uint8_t *v, unsigned n) {
    static const uint8_t want[4][2] = {{0xec, 0xa3}, {0xa1, 0x14}, {0xf2, 0}, {0xdc, 0x51}};
    if (L.dead) return 1;
    if (L.unlocked < 4) {CHECK(n == 2 && v[0] == want[L.unlocked][0] && v[1] == want[L.unlocked][1]); ++L.unlocked; return 0;}
    if (n == 2 && !L.writes && v[0] == 0xec) {L.unlocked = 1; return 0;}
    CHECK(n == (L.raw ? 2u : 3u) && (L.raw || v[0] == 3));
    const unsigned dac = L.raw ? (unsigned)v[0] << 4 | v[1] >> 4 : (unsigned)v[1] << 8 | v[2];
    CHECK(dac <= 1023 && (L.dac <= dac + 200)); L.dac = dac; ++L.writes; return 0;          /* never dropped far */
}
static int contrast(void) {const int c = 40 - abs((int)L.dac - 430) / 8; return L.flat || !L.unlocked || c < 0 ? 0 : c;}
static struct cam_frame_mem mem;
static uint32_t P(unsigned p, unsigned o) {return C.phy[p][o / 4];}
static void sensorWrite(unsigned s, uint16_t reg, const uint8_t *v, unsigned n) {
    if (s == 0 && reg == 0x0103) {memset(C.reg[0], 0, 65536); return;}
    for (unsigned i = 0; i < n; ++i) C.reg[s][(uint16_t)(reg + i)] = v[i];
}
static uint8_t sensorRead(unsigned s, uint16_t reg) {
    const uint8_t id = (s ? frontReg : rearReg)(reg);
    return id != 0xee ? id : C.reg[s][reg];
}
static unsigned be(unsigned s, uint16_t reg) {return C.reg[s][reg] << 8 | C.reg[s][reg + 1];}
static int streams(unsigned s) {return powered(s) && C.reg[s][s ? 0x0a00 : 0x0100] == 1;}
static int root(uint32_t o, uint32_t cfg) {return S.camcc[(o + 4) / 4] == cfg;}
static int branch(uint32_t o) {return S.camcc[o / 4] & 1;}
static int rxClocks(void) {
    return (S.camcc[0] >> 31) && (S.camcc[0] & 5) == 5 && S.camcc[0x38 / 4] == 1 && S.camcc[1] == 0x3e && S.camcc[0x40 / 4] == 0x8000 && (S.camcc[3] & 0x3107) == 0x3107 &&
           root(0xa068, 0x301) && root(0xc000, 0x301) && root(0xc01c, 0x301) && root(0xc0f8, 0x301) && branch(0xc040) && branch(0xc018) && branch(0xc034) &&
           branch(0xc03c) && branch(0xc044);
}
static int mapped(unsigned sid) {
    for (unsigned i = 0; i < 128; ++i)
        if (C.smr[i] >> 31 && !(((C.smr[i] ^ sid) & 0x7fff) & ~(C.smr[i] >> 16 & 0x7fff))) return (C.s2cr[i] & 255) == 73 && C.sctlr == 0 && C.cbar == 0x10000;
    return 0;
}
static void advance(void) {                                                /* called after time has passed */
    if (!(C.ife[0x1c00 / 4] & 1) || C.noFrame || S.now - C.armed < 30000 + 14ull * (streams(0) ? be(0, 0x380e) : streams(1) ? be(1, 6) : 0) || !rxClocks()) return;
    CHECK(C.ife[0x1c00 / 4] == 0x10001);
    unsigned w, h, s = 2; uint32_t bad = 0;
    if (C.csid[0x600 / 4] & 1) {w = C.csid[0x610 / 4] >> 16; h = C.csid[0x610 / 4] & 0xffff;}
    else {
        for (s = 0; s < 2 && !streams(s); ++s) {}
        if (s == 2) return;
        const unsigned phy = spec(s)->csiphy_id;
        if (C.csid[0x100 / 4] != (s ? (1u | 0x10u << 4 | 4u << 20) : (3u | 0x3210u << 4 | 1u << 20))) return;
        if (P(s, 0x814) != (s ? 0x85u : 0xd5u) || P(s, 0x818) != 1 || !root(0x6000 + 0x20 * phy, 0x203) || !branch(0x6018 + 0x20 * phy) || !branch(0x601c + 0x20 * phy)) return;
        const int off = (int)P(s, 8) - C.goodSettle;
        CHECK(P(s, 0x208) == P(s, 8) && P(s, 0x608) == P(s, 8) && P(s, 0x708) == P(s, 8));
        if (off > 7 || off < -7) return;
        if (off > 3 || off < -3) bad = 17;
        w = s ? be(1, 0x0a12) : be(0, 0x3808); h = s ? be(1, 0x0a14) : be(0, 0x380a);
    }
    if (C.csid[0x200 / 4] != (7u | 15u << 12 | 0x2bu << 16 | 1u << 31) || C.csid[0x208 / 4] != 1) return;
    if (!mapped(0xc00)) return;
    uint32_t pa = C.last;
    const uint32_t stride = C.ife[0x1c14 / 4];
    if (C.nfifo) {pa = C.last = C.fifo[0]; memmove(C.fifo, C.fifo + 1, 12); --C.nfifo;} else ++C.underrun;
    uint8_t *const frame = memory + (pa - mem.pa);
    CHECK(C.ife[0x1c08 / 4] == stride * h && stride % 16 == 0 && stride >= w * 10 / 8 && pa >= mem.pa && pa - mem.pa + stride * h <= mem.size);
    CHECK(T.held < 0 || T.state != CAM_STREAM_RUNNING || pa != cam_stream_pa(&mem, &T, T.held));      /* never into the reader's buffer */
    const uint32_t coarse = s == 2 ? 0 : s ? be(1, 0x74) : (uint32_t)C.reg[0][0x3500] << 16 | be(0, 0x3501), gain = s == 2 ? 0 : s ? 256u + 16u * C.reg[1][0x77] : be(0, 0x3508);
    if (s != 2 && coarse) CHECK((s ? be(1, 6) : be(0, 0x380e)) >= coarse + 8);       /* the exposure fits the frame */
    const uint64_t base = (uint64_t)C.light * coarse * gain / 1000000;
    for (unsigned y = 0; y < h; ++y) for (unsigned x = 0; x < w; x += 4) {
        uint8_t *g = frame + y * stride + x / 4 * 5;
        for (unsigned k = 0; k < 4; ++k) {
            uint64_t v = s == 2 ? x + k + y : 16 + base * (x + k) * 2 / w * ((x + k + y) % 2 ? 2 : 3) / 3;
            if (!s && x / 4 % 2) v += (unsigned)contrast();
            g[k] = v > 255 && s != 2 ? 255 : (uint8_t)v;
        }
        g[4] = 0x1b;
    }
    C.crc += bad; C.csid[0x160 / 4] = h + 2; C.csid[0x168 / 4] = C.crc; C.csid[0x20 / 4] |= 0x3ff;
    C.ife[0x40 / 4] |= 1u << 4; C.ife[0x1a28 / 4] |= 0x11; ++C.frames; C.armed = S.now;
}
static uint32_t rdc(void *x, uint64_t pa) {
    if (pa >= 0xac6c000 && pa < 0xac6e000) return P(0, (unsigned)(pa - 0xac6c000));
    if (pa >= 0xac72000 && pa < 0xac73000) return P(1, (unsigned)(pa - 0xac72000));
    if (pa >= 0xacd9200 && pa < 0xacda200) {CHECK(branch(0xc034)); return C.csid[(pa - 0xacd9200) / 4];}
    if (pa >= 0xacd9000 && pa < 0xacdb000) {CHECK(branch(0xc018)); return C.ife[(pa - 0xacd9000) / 4];}
    if (pa == 0x88e7008 || pa == 0x88e7014) return 6;
    if (pa >= 0x15000000 && pa < 0x150d0000) {
        const unsigned o = (unsigned)(pa - 0x15000000);
        if (o == 0x20) return 128;
        if (o == 0x24) return 6u << 28 | 74;                                 /* pipa: 128 pages, 74 banks */
        if (o >= 0x800 && o < 0xa00) return C.smr[(o - 0x800) / 4];
        if (o >= 0xc00 && o < 0xe00) return C.s2cr[(o - 0xc00) / 4];
        if (o == 0x1000 + 4 * 73) return C.cbar;
        if (o == 0x1800 + 4 * 73) return C.cba2r;
        if (o == (128 + 73) * 4096) return C.sctlr;
        if (o == (128 + 73) * 4096 + 0x58) return 0;
        printf("unexpected SMMU read %x\n", o); exit(1);
    }
    return rd(x, pa);
}
static void wrc(void *x, uint64_t pa, uint32_t v) {
    if (pa >= 0xac6c000 && pa < 0xac6e000) {CHECK(branch(0x603c)); C.phy[0][(pa - 0xac6c000) / 4] = (uint8_t)v; return;}
    if (pa >= 0xac72000 && pa < 0xac73000) {CHECK(branch(0x609c)); C.phy[1][(pa - 0xac72000) / 4] = (uint8_t)v; return;}
    if (pa >= 0xacd9200 && pa < 0xacd9900) {
        const unsigned o = (unsigned)(pa - 0xacd9200);
        CHECK(branch(0xc034));
        if (o == 0x10) {memset(C.csid, 0, sizeof C.csid); C.crc = 0; if (!C.csidDead) C.csid[0x70 / 4] = 1; return;}
        if (o == 0x28) {C.csid[0x20 / 4] &= ~v; return;}
        if (o == 0x38) {C.csid[0x30 / 4] &= ~v; return;}
        if (o == 0x78) {C.csid[0x70 / 4] &= ~v; return;}
        C.csid[o / 4] = v; return;
    }
    if (pa >= 0xacd9000 && pa < 0xacdb000) {
        const unsigned o = (unsigned)(pa - 0xacd9000);
        CHECK(branch(0xc018));
        if (o == 0x0c) {C.ife[0x40 / 4] |= 1u << 17; C.nfifo = 0; return;}
        if (o == 0x34) {C.ife[0x40 / 4] &= ~v; return;}
        if (o == 0x1a20) {C.ife[0x1a28 / 4] &= ~v; return;}
        if (o == 0x20) C.armed = S.now;
        if (o == 0x1c04) {CHECK(C.nfifo < 2); C.fifo[C.nfifo++] = v;}
        C.ife[o / 4] = v; return;
    }
    if (pa >= 0x15000000 && pa < 0x150d0000) {
        const unsigned o = (unsigned)(pa - 0x15000000), i = (o & 0x1ff) / 4;
        if (o >= 0x800 && o < 0xa00) {
            CHECK(i >= 10);                                                  /* never somebody else's */
            if (v >> 31) CHECK(C.s2cr[i] == 73);
            const int odd = v & 1;
            C.smr[i] = C.refuse == 2 || (C.refuse == 1 && odd) || (C.refuse == 3 && v >> 16 & 0x7fff) ? 0 : v; return;
        }
        if (o >= 0xc00 && o < 0xe00) {CHECK(i >= 10 && !(C.smr[i] >> 31)); C.s2cr[i] = v; return;}
        printf("unexpected SMMU write %x\n", o); exit(1);                    /* the shared bank is already set up */
    }
    if (pa >= 0xad00000 && pa < 0xad10000) {
        const unsigned o = pa & 0xffff;
        if (o == 0) {S.camcc[0] = (v & 0x7fffffff) | (S.camcc[0x38 / 4] == 1 && (v & 4) && !C.pllDead ? 1u << 31 : 0); return;}
        if (o == 0x38) {S.camcc[o / 4] = v; wrc(x, 0xad00000, S.camcc[0]); return;}
        if (o == 0xa068 || o == 0x6020 || o == 0x6080 || o == 0xc000 || o == 0xc01c || o == 0xc0f8) {
            if (S.camcc[(o + 4) / 4] & 0x700) CHECK(S.camcc[0] >> 31);       /* a source that does not run would hang the switch */
            S.camcc[o / 4] = v & ~1u; return;
        }
    }
    wr(x, pa, v);
}
static void usc(void *x, unsigned n) {us(x, n); advance();}
/* ---- the stream's clock, lock and a reader that comes by while it runs ---- */
static struct {unsigned reads, stopAfter, quiet, slow; int holding, locked; uint32_t seq; uint64_t until; unsigned brightAt;} R;
static uint64_t nowUs(void *x) {(void)x; return S.now;}
static void lockIt(void *x, int on) {(void)x; CHECK(R.locked == !on); R.locked = on;}
static void reader(void) {
    if (T.state != CAM_STREAM_RUNNING || R.locked || R.quiet) return;
    if (R.holding >= 0 && S.now < R.until) return;
    if (R.holding >= 0) {cam_stream_release(&T); R.holding = -1;}
    const int b = cam_stream_hold(&T);
    if (b < 0) return;
    CHECK(T.seqs[b] >= R.seq); R.reads += T.seqs[b] != R.seq; R.seq = T.seqs[b]; R.holding = b; R.until = S.now + (R.slow ? R.slow : 9000);
    if (R.brightAt && R.reads == R.brightAt) {C.light *= 6; R.brightAt = 0;}
    if (R.reads >= R.stopAfter) T.stop = 1;
}
static void usl(void *x, unsigned n) {usc(x, n); reader();}
static const struct cam_io iol = {0, rdc, wrc, usl, rail};
static const struct cam_io ioc = {0, rdc, wrc, usc, rail};
static void fresh(void) {
    reset(); memset(&C, 0, sizeof C); memset(&L, 0, sizeof L); memset(&T, 0, sizeof T); memset(&R, 0, sizeof R);
    T.now_us = nowUs; T.lock = lockIt; T.held = -1; R.holding = -1; R.stopAfter = 60;
    C.light = 60; C.goodSettle = 20; C.cbar = 0x10000; C.cba2r = 1;
    for (unsigned i = 0; i < 10; ++i) {C.smr[i] = 0x80000000u | (0x5a3 + i); C.s2cr[i] = i < 3 ? 73 : i;}
}
static void clean(void) {
    allOff();
    for (unsigned i = 0; i < 128; ++i) CHECK(i < 10 ? C.smr[i] >> 31 : !C.smr[i]);
    for (unsigned i = 10; i < 128; ++i) CHECK(!C.s2cr[i]);
    CHECK(!(S.camcc[0] & 1) && !S.camcc[0x38 / 4] && !branch(0xc018) && !branch(0xc034) && !branch(0xc044) && root(0xc0f8, 0) && !branch(0x603c) && !branch(0x609c));
    CHECK(!streams(0) && !streams(1));
}
static void all(const struct cam_sensor_table *t, const char *name) {
    struct cam_capture_result r;
    fresh(); CHECK(!cam_capture(&ioc, &mem, t, 0, 2, 0, 0, 0, &r)); clean();
    CHECK(r.step == 10 && r.valid && r.width == 2104 && r.height == 1560 && r.id == 0x560d42 && r.attempts == 1 && r.attempt[0].settle == 21 && r.written > r.expected * 98ull / 100);
    CHECK(r.ae_state == 1 && r.smmu_masked == 15);
    printf("%s rear: mean %u after %u frames, %u lines at %u/256, written %u of %u\n", name, r.mean, r.ae_frames, r.coarse, r.gain, r.written, r.expected);
    fresh(); CHECK(!cam_capture(&ioc, &mem, t, 0, 0, 0, 0, 0, &r)); clean(); CHECK(r.valid && r.width == 4208 && r.stride * r.height <= CAM_FRAME_SIZE);
    fresh(); CHECK(!cam_capture(&ioc, &mem, t, 1, 0, 0, 0, 0, &r)); clean(); CHECK(r.valid && r.lanes == 2 && r.width == 3264 && r.id == 0x0846 && r.ae_state == 1);
    printf("%s front: mean %u after %u frames, %u lines at %u/256\n", name, r.mean, r.ae_frames, r.coarse, r.gain);
    CHECK(!cam_capture(&ioc, &mem, t, 0, 2, 1, 0, 0, &r)); clean(); CHECK(r.valid && C.reg[0][0x5080] == 0x80 && !r.ae_frames);      /* a second run, colour bars */
    CHECK(!cam_capture(&ioc, &mem, t, 1, 0, 1, 0, 0, &r)); clean(); CHECK(r.valid && C.reg[1][0x0a05] == 0x4b && C.reg[1][0x020a] == 2);
    CHECK(!cam_capture(&ioc, &mem, t, CAM_SOURCE_GENERATOR, 0, 0, 0, 0, &r)); clean(); CHECK(r.valid && r.width == 1920 && r.attempts == 1);
    S.dead = 3; CHECK(!cam_capture(&ioc, &mem, t, CAM_SOURCE_GENERATOR, 0, 0, 0, 0, &r)); CHECK(r.valid);                             /* needs no sensor */
    CHECK(cam_capture(&ioc, &mem, t, 0, 2, 0, 0, 0, &r)); clean(); CHECK(r.step == -2 && !r.valid);
    fresh(); C.goodSettle = 26; CHECK(!cam_capture(&ioc, &mem, t, 1, 0, 0, 0, 0, &r)); clean(); CHECK(r.valid && r.attempts == 2 && r.attempt[1].settle == 26 && r.attempt[0].crc && !r.attempt[1].crc);
    fresh(); C.goodSettle = 60; CHECK(cam_capture(&ioc, &mem, t, 1, 0, 0, 0, 0, &r)); clean(); CHECK(r.step == -9 && r.attempts == 4 && !r.valid);
    fresh(); C.refuse = 1; CHECK(!cam_capture(&ioc, &mem, t, 0, 2, 0, 0, 0, &r)); clean(); CHECK(r.valid && r.smmu_masked == 5 && r.smmu_refused == 10);   /* as the Tab S7+ */
    fresh(); C.refuse = 3; CHECK(!cam_capture(&ioc, &mem, t, 0, 2, 0, 0, 0, &r)); clean(); CHECK(r.valid && r.smmu_exact == 0xff);
    fresh(); C.refuse = 2; CHECK(cam_capture(&ioc, &mem, t, 0, 2, 0, 0, 0, &r)); clean(); CHECK(r.step == -5 && r.detail == 3);
    fresh(); C.smr[4] = 0x80000000u | 0xc40; CHECK(cam_capture(&ioc, &mem, t, 0, 2, 0, 0, 0, &r)); clean(); CHECK(r.step == -5 && r.detail == C.smr[4]);
    fresh(); C.pllDead = 1; CHECK(cam_capture(&ioc, &mem, t, 0, 2, 0, 0, 0, &r)); allOff(); CHECK(r.step == -4);
    fresh(); C.csidDead = 1; CHECK(cam_capture(&ioc, &mem, t, 0, 2, 0, 0, 0, &r)); clean(); CHECK(r.step == -6);
    fresh(); C.light = 100000; CHECK(!cam_capture(&ioc, &mem, t, 1, 0, 0, 0, 0, &r)); clean(); CHECK(r.ae_frames && r.coarse < 2000);
    fresh(); C.light = 1; CHECK(!cam_capture(&ioc, &mem, t, 1, 0, 0, 0, 0, &r)); clean(); CHECK(r.ae_state == 2 && r.gain >= 15 * 256 && r.coarse == 9600);
    for (int raw = 0; raw < 2; ++raw) {
        fresh(); L.raw = raw; CHECK(!cam_capture(&ioc, &mem, t, 0, 2, 0, 1 + raw, 0, &r)); clean();
        CHECK(r.valid && r.focus_state == 1 && r.focus_count == 11 && abs((int)r.focus_best - 430) <= 62 && L.dac == 0);
    }
    printf("%s focus: %u of", name, r.focus_best); for (unsigned i = 0; i < r.focus_count; ++i) printf(" %u:%u", r.focus_at[i], r.focus_score[i]); puts("");
    fresh(); CHECK(!cam_capture(&ioc, &mem, t, 0, 0, 0, 1, 0, &r)); clean(); CHECK(r.valid && r.focus_state == 1);
    fresh(); L.flat = 1; CHECK(!cam_capture(&ioc, &mem, t, 0, 2, 0, 1, 0, &r)); clean(); CHECK(r.valid && r.focus_state == 2 && L.dac == 0);
    fresh(); L.dead = 1; CHECK(!cam_capture(&ioc, &mem, t, 0, 2, 0, 1, 0, &r)); clean(); CHECK(r.valid && r.focus_state == 4 && !r.focus_count);
    fresh(); CHECK(!cam_capture(&ioc, &mem, t, 1, 0, 0, 1, 0, &r)); clean(); CHECK(r.valid && !r.focus_state && !S.rail7);          /* the front lens is fixed */
    for (unsigned s = 0; s < 2; ++s) {                                       /* continuous frames; the last mode of each table */
        const unsigned mode = t[s].mode_count - 1u;
        fresh(); L.raw = 1; R.brightAt = 20; CHECK(!cam_capture(&iol, &mem, t, s, mode, 0, 2, &T, &r)); clean();
        CHECK(T.state == CAM_STREAM_ENDED && R.reads >= 60 && T.frames >= 60 && !T.bad && !T.starved && !C.underrun && L.dac == 0 && r.focus_state == !s);
        CHECK(r.mean >= 60 && r.mean <= 100 && T.exposure_changes && r.coarse <= 2u * t[s].modes[mode].fll);       /* followed the light */
        printf("%s stream %u: %u frames in %u ms, worst gap %u us, %u exposure changes\n", name, s, T.frames, (unsigned)((T.last_us - T.first_us) / 1000), T.worst_gap_us,
               T.exposure_changes);
        fresh(); L.raw = 1; R.slow = 400000; R.stopAfter = 5; CHECK(!cam_capture(&iol, &mem, t, s, mode, 0, 2, &T, &r)); clean();     /* a reader that keeps a picture long */
        CHECK(T.state == CAM_STREAM_ENDED && !T.bad && !T.starved && !C.underrun);
        fresh(); L.raw = 1; R.quiet = 1; CHECK(!cam_capture(&iol, &mem, t, s, mode, 0, 2, &T, &r)); clean(); CHECK(T.state == CAM_STREAM_ENDED && S.now - T.read_us > 9000000);
    }
    fresh(); L.raw = 1; CHECK(!cam_capture(&iol, &mem, t, 0, 0, 0, 0, &T, &r)); clean(); CHECK(T.state == CAM_STREAM_NO_ROOM);      /* 13 MP does not fit four times */
    fresh(); S.rail2Fail = 1; CHECK(cam_capture(&ioc, &mem, t, 1, 0, 0, 0, 0, &r)); clean(); CHECK(r.step == -2 && r.detail == 3);
}
int main(int argc, char **argv) {
    CHECK(!probe_main());
    regWrite = sensorWrite; regRead = sensorRead; lensWrite = lens;
    mem.size = CAM_FRAME_SIZE; mem.pa = CAM_FRAME_PA; mem.va = memory = calloc(1, CAM_FRAME_SIZE);
    all(plain, "plain tables");
#ifdef PIPA_CAMERA_HAVE_TABLES
    all(cam_sensor_tables, "stock tables");
    if (argc > 1) {                                                          /* a front frame for the picture converter's check */
        struct cam_capture_result r;
        fresh(); CHECK(!cam_capture(&ioc, &mem, cam_sensor_tables, 1, 0, 0, 0, 0, &r));
        FILE *f = fopen(argv[1], "wb"); CHECK(f && fwrite(memory, r.stride, r.height, f) == r.height); fclose(f);
    }
#else
    (void)argc; (void)argv; puts("stock tables: not present");
#endif
    puts("PASS: camera capture (simulated)");
    return 0;
}
