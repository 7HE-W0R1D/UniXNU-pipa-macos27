/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* One raw RAW10 frame from a pipa camera sensor (or from the CSID's own pattern generator) into memory, then simple auto exposure. Register access
 * goes through CameraProbe.h's callbacks, so CameraCaptureTests.c runs the whole sequence against a simulated camera block.
 *
 * Path, for either sensor: sensor -> CSIPHY 1 (rear) / 4 (front) -> CSID-lite0 RDI0 -> IFE-lite0 write master 0 -> apps SMMU pass-through -> buffer.
 * This is the path UniXNU-gts7xlwifi package/T970Camera.cpp stages C3/C4 use at 88b34f97 (BSD-2-Clause-Patent; SM8250, developer-reported
 * working on a Galaxy Tab S7+ with CSIPHY 3), and the sequence follows it. Register facts cross-checked with Linux v6.15 camss and camcc-sm8250.
 * pipa's own: PHY numbers (pipa.dts csiphy-sd-index), lanes, lane order, rates and register lists (CameraSensorTables.h, generated from the
 * stock ROM's sensor modules: the front camera has TWO data lanes), and the buffer (pil_cdsp_region, 20 MiB no-map, inside UEFI's "PIL Reserved"; no CDSP
 * is started here). */
#ifndef PIPA_CAMERA_CAPTURE_H
#define PIPA_CAMERA_CAPTURE_H
#include "CameraProbe.h"
#include "CameraStream.h"

struct cam_table_reg {uint16_t addr, value;};
struct cam_table_mode {
    uint16_t width, height, llp, fll, mbps;      /* mbps: per lane */
    uint8_t settle;                              /* the vendor's PHY settle count */
    const struct cam_table_reg *regs; uint16_t count;
};
struct cam_sensor_table {
    uint8_t value_bytes, lanes; uint16_t lane_assign;
    const struct cam_table_reg *init; uint16_t init_count;
    uint8_t mode_count; struct cam_table_mode modes[3];
};
#ifndef CAM_TABLES_HEADER
#define CAM_TABLES_HEADER "CameraSensorTables.h"
#endif
#if __has_include(CAM_TABLES_HEADER)
#include CAM_TABLES_HEADER
#endif

#define CAM_FRAME_PA 0x87800000ULL
#define CAM_FRAME_SIZE 0x1400000U
#define CAM_FILL 0xa5
#define CAM_LENS_ADDR 0x0cU
#define CAM_IFE_PAGE 0x0acd9000ULL               /* IFE-lite0; CSID-lite0 at + 0x200 */
#define CAM_IFE_PAGE_SIZE 0x3000ULL
#define CAM_REFGEN_PHYS 0x088e7000ULL
#define CAM_SOURCE_GENERATOR 2                   /* after the two sensors */

struct cam_frame_mem {volatile uint8_t *va; uint64_t pa; uint32_t size;};
enum cam_capture_step {
    CAM_CAP_BLOCK = 1, CAM_CAP_SENSOR = 2, CAM_CAP_TABLE = 3, CAM_CAP_CLOCKS = 4, CAM_CAP_SMMU = 5, CAM_CAP_CSID = 6, CAM_CAP_IFE = 7,
    CAM_CAP_STREAM = 8, CAM_CAP_FRAME = 9, CAM_CAP_DONE = 10,
};
#define CAM_ATTEMPTS 4
#define CAM_FOCUS_POINTS 11
enum cam_focus_state {CAM_FOCUS_NONE = 0, CAM_FOCUS_OK = 1, CAM_FOCUS_FLAT = 2, CAM_FOCUS_NO_SUPPLY = 3, CAM_FOCUS_NO_MOTOR = 4, CAM_FOCUS_NO_FRAME = 5};
struct cam_attempt {uint32_t settle, rx, packets, ecc, crc, long_packet, short_packet, rdi, ife, bus, phy, ms;};
struct cam_capture_result {
    int step;                                    /* enum cam_capture_step; negative: failed there */
    uint32_t detail, id, pll, refgen, csid_version, ife_version;
    uint32_t source, width, height, stride, lanes;
    struct cam_probe_result block;
    struct cam_attempt attempt[CAM_ATTEMPTS]; uint32_t attempts;
    uint32_t smmu_bank, smmu_masked, smmu_exact, smmu_refused, smmu_fault;
    uint32_t written, expected;                  /* bytes, sampled */
    uint32_t mean, lowest, highest, clipped, site[4];
    uint32_t coarse, gain, longest, ae_frames, ae_state;  /* state: 1 on target, 2 as bright as it gets, 3 as dark as it gets, 4 no frame, 5 gave up, 6 sensor write failed */
    int valid;                                   /* a frame is in the buffer */
    uint32_t focus_state, lens, focus_best, focus_count, focus_at[CAM_FOCUS_POINTS], focus_score[CAM_FOCUS_POINTS];   /* state: enum cam_focus_state */
};
static inline int cam_cap_fail(struct cam_capture_result *r, int step, uint32_t detail) {r->step = -step; r->detail = detail; return -1;}

/* ---- clocks: PLL0 1200 MHz (even 600, odd 400), as cam_cc_pll0_config ---- */
#define CAM_CC(off) (CAM_CAMCC_PHYS + (off))
static inline int cam_pll0_on(const struct cam_io *io, struct cam_capture_result *r) {
    if (!((cam_rd(io, CAM_CC(0x38)) & 1U) && (cam_rd(io, CAM_CC(0)) & 1U))) {
        static const uint32_t setup[][2] = {{0x04, 0x3e}, {0x08, 0x44}, {0x40, 0x8000}, {0x18, 0x20485699}, {0x1c, 0x2261}, {0x20, 0x329a699c},
                                            {0x0c, 0x3100}, {0x10, 0x805}};
        for (unsigned i = 0; i < sizeof setup / sizeof *setup; ++i) cam_wr(io, CAM_CC(setup[i][0]), setup[i][1]);
        cam_wr(io, CAM_CC(0), cam_rd(io, CAM_CC(0)) | 1U << 23);
        cam_wr(io, CAM_CC(0), cam_rd(io, CAM_CC(0)) & ~1U);
        cam_wr(io, CAM_CC(0x38), 0);
        cam_wr(io, CAM_CC(0), cam_rd(io, CAM_CC(0)) | 1U << 2);
        cam_wr(io, CAM_CC(0x38), 1);
        unsigned i = 0;
        while (i < 2000 && !(cam_rd(io, CAM_CC(0)) >> 31)) {cam_us(io, 5); ++i;}
        r->pll = cam_rd(io, CAM_CC(0));
        if (!(r->pll >> 31)) return -1;
        cam_wr(io, CAM_CC(0x0c), cam_rd(io, CAM_CC(0x0c)) | 7U);
        cam_wr(io, CAM_CC(0), cam_rd(io, CAM_CC(0)) | 1U);
    }
    r->pll = cam_rd(io, CAM_CC(0));
    return 0;
}
static inline void cam_pll0_off(const struct cam_io *io) {cam_wr(io, CAM_CC(0), cam_rd(io, CAM_CC(0)) & ~1U); cam_wr(io, CAM_CC(0x38), 0);}
static inline int cam_root_set(const struct cam_io *io, uint32_t cmd, uint32_t cfg) {
    cam_wr(io, CAM_CC(cmd + 4), cfg);
    cam_wr(io, CAM_CC(cmd), cam_rd(io, CAM_CC(cmd)) | CAMCC_RCG_CMD_UPDATE);
    for (unsigned i = 0; i < 400; ++i) {if (!(cam_rd(io, CAM_CC(cmd)) & CAMCC_RCG_CMD_UPDATE)) return 0; cam_us(io, 5);}
    return -1;
}
#define CAM_400MHZ (3U << 8 | 1U)                /* PLL0 odd, undivided */
#define CAM_300MHZ (2U << 8 | 3U)                /* PLL0 even / 2 */
static inline void cam_rx_clocks(unsigned phy, uint32_t roots[5], uint32_t branches[7]) {
    const uint32_t r[5] = {CAMCC_CPHY_RX_RCG, 0x6000U + 0x20U * phy, CAMCC_IFE_LITE_RCG, CAMCC_IFE_LITE_CSID_RCG, CAMCC_CAMNOC_AXI_RCG};
    const uint32_t b[7] = {0x601cU + 0x20U * phy, 0x6018U + 0x20U * phy, CAMCC_IFE_LITE_AHB_CBCR, CAMCC_IFE_LITE_CBCR, CAMCC_IFE_LITE_CSID_CBCR,
                           CAMCC_IFE_LITE_CPHY_RX_CBCR, CAMCC_IFE_LITE_AXI_CBCR};
    for (unsigned i = 0; i < 5; ++i) roots[i] = r[i];
    for (unsigned i = 0; i < 7; ++i) branches[i] = b[i];
}
static inline int cam_rx_clocks_on(const struct cam_io *io, unsigned phy, struct cam_capture_result *r) {
    uint32_t roots[5], branches[7];
    cam_rx_clocks(phy, roots, branches);
    for (unsigned i = 0; i < 5; ++i) if (cam_root_set(io, roots[i], i == 1 ? CAM_300MHZ : CAM_400MHZ)) return cam_cap_fail(r, CAM_CAP_CLOCKS, roots[i]);
    for (unsigned i = 0; i < 7; ++i) if (cam_branch_on(io, CAM_CC(branches[i]))) return cam_cap_fail(r, CAM_CAP_CLOCKS, branches[i]);
    return 0;
}
static inline void cam_rx_clocks_off(const struct cam_io *io, unsigned phy) {
    uint32_t roots[5], branches[7];
    cam_rx_clocks(phy, roots, branches);
    for (unsigned i = 0; i < 7; ++i) cam_branch_off(io, CAM_CC(branches[i]));
    for (unsigned i = 0; i < 5; ++i) (void)cam_root_set(io, roots[i], 0);   /* back to XO before the PLL stops */
}

/* ---- apps SMMU: the IFE's stream IDs onto the pass-through bank every other bypass stream of this board uses (SmmuBypass.h) ---- */
#define CAM_SMMU(off) (CAM_APPS_SMMU_PHYS + (off))
struct cam_smmu_route {unsigned bank; uint32_t slot[8], old_s2cr[8], smr[8]; unsigned count;};
static inline int cam_smmu_stream(const struct cam_io *io, struct cam_smmu_route *t, unsigned groups, uint32_t smr) {
    unsigned slot = groups;
    for (unsigned i = 0; i < groups; ++i) if (!(cam_rd(io, CAM_SMMU(0x800 + 4 * i)) >> 31)) {slot = i; break;}
    if (slot == groups || t->count == 8) return -1;
    const uint32_t old = cam_rd(io, CAM_SMMU(0xc00 + 4 * slot));
    cam_wr(io, CAM_SMMU(0xc00 + 4 * slot), t->bank);                     /* S2CR first, then the match */
    if ((cam_rd(io, CAM_SMMU(0xc00 + 4 * slot)) & 0x300ffU) == t->bank) {
        cam_wr(io, CAM_SMMU(0x800 + 4 * slot), smr);
        if (cam_rd(io, CAM_SMMU(0x800 + 4 * slot)) == smr) {
            t->slot[t->count] = slot; t->old_s2cr[t->count] = old; t->smr[t->count++] = smr;
            return 0;
        }
        cam_wr(io, CAM_SMMU(0x800 + 4 * slot), 0);
    }
    cam_wr(io, CAM_SMMU(0xc00 + 4 * slot), old);
    return -1;
}
static inline void cam_smmu_undo(const struct cam_io *io, struct cam_smmu_route *t) {
    while (t->count) {
        --t->count;
        cam_wr(io, CAM_SMMU(0x800 + 4 * t->slot[t->count]), 0);
        cam_wr(io, CAM_SMMU(0xc00 + 4 * t->slot[t->count]), t->old_s2cr[t->count]);
    }
}
/* detail: 1 not a geometry we know, 2 the bank is not pass-through, 3 nothing accepted, otherwise the match register in the way. */
static inline int cam_smmu_route(const struct cam_io *io, struct cam_smmu_route *t, struct cam_capture_result *r) {
    static const uint32_t ids[4] = {0x800, 0x801, 0x840, 0x841};        /* pipa.dts msm_cam_smmu_ife, each with mask 0x400 */
    const uint32_t id0 = cam_rd(io, CAM_SMMU(0x20)), id1 = cam_rd(io, CAM_SMMU(0x24));
    const unsigned banks = id1 & 255U, pages = 1U << ((id1 >> 28 & 7U) + 1U);
    unsigned groups = id0 & 255U;
    t->count = 0;
    if (groups > 128) groups = 128;
    if (id1 >> 31 || !groups || banks < 2 || banks > 128 || (pages + banks) * 4096U > CAM_APPS_SMMU_SIZE) return cam_cap_fail(r, CAM_CAP_SMMU, 1);
    t->bank = r->smmu_bank = banks - 1;
    const uint64_t cb = CAM_SMMU((uint64_t)(pages + t->bank) * 4096U);
    unsigned sharing = 0;
    for (unsigned i = 0; i < groups; ++i) {
        const uint32_t smr = cam_rd(io, CAM_SMMU(0x800 + 4 * i));
        if (!(smr >> 31)) continue;
        for (unsigned k = 0; k < 4; ++k)
            if (!(((smr ^ ids[k]) & 0x7fffU) & ~((smr >> 16 & 0x7fffU) | 0x400U))) return cam_cap_fail(r, CAM_CAP_SMMU, smr);
        const uint32_t s2cr = cam_rd(io, CAM_SMMU(0xc00 + 4 * i));
        if (!(s2cr >> 16 & 3U) && (s2cr & 255U) == t->bank) ++sharing;
    }
    const uint32_t sctlr = cam_rd(io, cb), cbar = cam_rd(io, CAM_SMMU(0x1000 + 4 * t->bank)), cba2r = cam_rd(io, CAM_SMMU(0x1800 + 4 * t->bank));
    if (sctlr != 0 || cbar != 0x10000 || cba2r != 1) {
        if (sharing || (sctlr & 1U)) return cam_cap_fail(r, CAM_CAP_SMMU, 2);
        cam_wr(io, cb, 0);
        cam_wr(io, CAM_SMMU(0x1800 + 4 * t->bank), 1);
        cam_wr(io, CAM_SMMU(0x1000 + 4 * t->bank), 0x10000);
        if (cam_rd(io, cb) != 0 || cam_rd(io, CAM_SMMU(0x1000 + 4 * t->bank)) != 0x10000) return cam_cap_fail(r, CAM_CAP_SMMU, 2);
    }
    for (unsigned k = 0; k < 4; ++k) {                                   /* the firmware refuses some: on the Tab S7+ 0x801 and 0x841, both ways */
        if (!cam_smmu_stream(io, t, groups, 1U << 31 | 0x400U << 16 | ids[k])) {r->smmu_masked |= 1U << k; continue;}
        const int low = cam_smmu_stream(io, t, groups, 1U << 31 | ids[k]), high = cam_smmu_stream(io, t, groups, 1U << 31 | 0x400U | ids[k]);
        if (!low) r->smmu_exact |= 1U << k;
        if (!high) r->smmu_exact |= 1U << (k + 4);
        if (low && high) r->smmu_refused |= 1U << k;
    }
    return t->count ? 0 : cam_cap_fail(r, CAM_CAP_SMMU, 3);
}

/* ---- CSIPHY ---- */
static inline uint64_t cam_phy_base(unsigned phy) {return phy == 4 ? CAM_CSIPHY4_PHYS : CAM_CSIPHY1_PHYS;}
static inline void cam_phy_on(const struct cam_io *io, uint64_t phy, unsigned lanes, uint32_t lane_assign, uint32_t settle) {
    uint8_t position[4];
    for (unsigned i = 0; i < 4; ++i) position[i] = lane_assign >> (4 * i) & 3U;
    cam_wr(io, phy + CSIPHY_CMN_CTRL(0), 1); cam_us(io, 6000); cam_wr(io, phy + CSIPHY_CMN_CTRL(0), 0);
    cam_wr(io, phy + CSIPHY_CMN_CTRL(5), cam_csiphy_ctrl5_mask((uint8_t)lanes, position));
    cam_wr(io, phy + CSIPHY_CMN_CTRL(6), CSIPHY_CMN_CTRL6_PWRDN_B);
    cam_wr(io, phy + CSIPHY_CMN_CTRL(7), 2);
    cam_wr(io, phy + CSIPHY_CMN_CTRL(0), 0);
    for (unsigned i = 0; i < CAM_CSIPHY_SM8250_REG_COUNT; ++i) {
        const struct cam_csiphy_reg_entry *e = &cam_csiphy_sm8250_regs[i];
        if (e->param_type != CAM_CSIPHY_DNP) cam_wr(io, phy + e->offset, e->param_type == CAM_CSIPHY_SETTLE_LOW ? settle : e->data);
    }
    for (unsigned i = 11; i < 22; ++i) cam_wr(io, phy + CSIPHY_CMN_CTRL(i), 0);
}
static inline void cam_phy_off(const struct cam_io *io, uint64_t phy) {cam_wr(io, phy + CSIPHY_CMN_CTRL(5), 0); cam_wr(io, phy + CSIPHY_CMN_CTRL(6), 0);}

/* ---- CSID-lite0 ---- */
#define CAM_CSID(off) (CAM_IFE_PAGE + 0x200U + (off))
static inline int cam_csid_on(const struct cam_io *io, unsigned lanes, uint32_t lane_assign, unsigned phy, struct cam_capture_result *r) {
    r->csid_version = cam_rd(io, CAM_CSID(0));
    cam_wr(io, CAM_CSID(CSID_TOP_IRQ_CLEAR), 1); cam_wr(io, CAM_CSID(CSID_IRQ_CMD), 1);
    cam_wr(io, CAM_CSID(CSID_TOP_IRQ_MASK), 1);
    cam_wr(io, CAM_CSID(CSID_RST_STROBES), CSID_RST_STROBES_PRESERVE);
    unsigned i = 0;
    while (i < 1000 && !(cam_rd(io, CAM_CSID(CSID_TOP_IRQ_STATUS)) & 1U)) {cam_us(io, 10); ++i;}
    cam_wr(io, CAM_CSID(CSID_TOP_IRQ_CLEAR), 1); cam_wr(io, CAM_CSID(CSID_IRQ_CMD), 1);
    if (i == 1000) return cam_cap_fail(r, CAM_CAP_CSID, cam_rd(io, CAM_CSID(CSID_TOP_IRQ_STATUS)));
    cam_wr(io, CAM_CSID(CSID_CSI2_RX_IRQ_MASK), 0x0fffffff);             /* masked sources do not latch; no interrupt line is connected */
    cam_wr(io, CAM_CSID(CSID_CSI2_RX_CFG0), cam_csid_rx_cfg0_val((uint8_t)lanes, lane_assign, (uint8_t)phy, 0));
    cam_wr(io, CAM_CSID(CSID_CSI2_RX_CFG1), 1U | 1U << 6);
    cam_wr(io, CAM_CSID(0x108), 1U | 1U << 1 | MIPI_CSI2_DT_RAW10 << 4); /* capture the headers of a RAW10 and of a short packet */
    cam_wr(io, CAM_CSID(CSID_CSI2_RX_IRQ_CLEAR), 0x0fffffff); cam_wr(io, CAM_CSID(CSID_IRQ_CMD), 1);
    return 0;
}
static inline void cam_csid_off(const struct cam_io *io) {
    cam_wr(io, CAM_CSID(CSID_TPG_CTRL), 0);
    cam_wr(io, CAM_CSID(0x208), 0); cam_wr(io, CAM_CSID(0x200), 0); cam_wr(io, CAM_CSID(0x34), 0);
    cam_wr(io, CAM_CSID(0x108), 0); cam_wr(io, CAM_CSID(CSID_CSI2_RX_CFG0), 0); cam_wr(io, CAM_CSID(CSID_CSI2_RX_IRQ_MASK), 0);
}
static inline void cam_rdi_on(const struct cam_io *io) {
    static const uint32_t setup[][2] = {{0x34, 0x7fff}, {0x204, 2}, {0x210, 1}, {0x20c, 0}, {0x218, 1}, {0x214, 0}, {0x228, 1}, {0x224, 0}, {0x230, 1},
                                        {0x22c, 0}, {0x208, 0}, {0x208, 1}};
    cam_wr(io, CAM_CSID(0x200), cam_csid_rdi_cfg0_val(0, MIPI_CSI2_DT_RAW10, 0, 0));
    for (unsigned i = 0; i < sizeof setup / sizeof *setup; ++i) cam_wr(io, CAM_CSID(setup[i][0]), setup[i][1]);
    cam_wr(io, CAM_CSID(0x200), cam_csid_rdi_cfg0_val(0, MIPI_CSI2_DT_RAW10, 0, 1));
}
/* The CSID's own generator (Linux __csid_configure_testgen): RAW10, counting payload, endless frames. Needs no sensor, pins or PHY. */
static inline void cam_generator_on(const struct cam_io *io, uint32_t width, uint32_t height) {
    cam_wr(io, CAM_CSID(CSID_TPG_VC_CFG0), 1U << 10);
    cam_wr(io, CAM_CSID(CSID_TPG_VC_CFG1), 0x740U | 0x3ffU << 12);
    cam_wr(io, CAM_CSID(CSID_TPG_LFSR_SEED), 0x12345678);
    cam_wr(io, CAM_CSID(0x610), height | width << 16);
    cam_wr(io, CAM_CSID(0x614), MIPI_CSI2_DT_RAW10);
    cam_wr(io, CAM_CSID(0x618), 0xbeU << 4 | 2U << 16);
    cam_wr(io, CAM_CSID(0x640), 0); cam_wr(io, CAM_CSID(0x644), 0);
    cam_wr(io, CAM_CSID(CSID_TPG_CTRL), 7U | 3U << 4 | 0x64U << 8 | 0xaU << 20);
}

/* ---- IFE-lite0 write master 0 ---- */
#define CAM_IFE(off) (CAM_IFE_PAGE + (off))
#define CAM_BUS(off) (CAM_IFE_PAGE + VFE480_LITE_BUS_BASE + (off))
static inline int cam_ife_reset(const struct cam_io *io, struct cam_capture_result *r) {
    r->ife_version = cam_rd(io, CAM_IFE(0));
    cam_wr(io, CAM_IFE(0x28), 1U << 17);
    cam_wr(io, CAM_IFE(0x0c), 1U << 1);
    unsigned i = 0;
    while (i < 1000 && !(cam_rd(io, CAM_IFE(0x40)) & 1U << 17)) {cam_us(io, 10); ++i;}
    cam_wr(io, CAM_IFE(0x34), cam_rd(io, CAM_IFE(0x40))); cam_wr(io, CAM_IFE(0x24), 1);
    return i < 1000 ? 0 : cam_cap_fail(r, CAM_CAP_IFE, cam_rd(io, CAM_IFE(0x40)));
}
/* next: a second buffer to queue behind the first, 0 for one frame. */
static inline void cam_master_arm2(const struct cam_io *io, uint32_t pa, uint32_t next, uint32_t stride, uint32_t lines) {
    cam_wr(io, CAM_BUS(0x20), 0xffffffff); cam_wr(io, CAM_BUS(0x30), 1);
    const uint32_t setup[][2] = {{0x08, 0x3ffffff}, {0xdc, 0}, {0x208, stride * lines}, {0x264, 0xf}, {0x20c, 0xffff}, {0x214, stride}, {0x218, 0},
                                 {0x238, 0}, {0x23c, 1}, {0x230, 0}, {0x234, 1}, {0x200, 1U | 1U << 16}, {0x204, pa}};
    for (unsigned i = 0; i < sizeof setup / sizeof *setup; ++i) cam_wr(io, CAM_BUS(setup[i][0]), setup[i][1]);
    if (next) cam_wr(io, CAM_BUS(0x204), next);
    cam_wr(io, CAM_IFE(0x28), 1U << 17 | 1U << 4);
    cam_wr(io, CAM_BUS(0x18), 1U | 1U << 4);
    cam_wr(io, CAM_IFE(0x20), 1);                                        /* RDI0 register update */
}
static inline void cam_master_arm(const struct cam_io *io, uint32_t pa, uint32_t stride, uint32_t lines) {cam_master_arm2(io, pa, 0, stride, lines);}
static inline void cam_master_stop(const struct cam_io *io) {cam_wr(io, CAM_BUS(0x200), 0); cam_wr(io, CAM_BUS(0x18), 0); cam_wr(io, CAM_IFE(0x28), 0);}

/* Waits for the armed frame; collects every status on the way. 0: the write master is done (and stopped). */
static inline int cam_frame_wait(const struct cam_io *io, unsigned ms, struct cam_attempt *a) {
    int rc = -1;
    for (unsigned t = 0; t < ms && rc; t += 5) {
        cam_us(io, 5000);
        a->ms += 5;
        const uint32_t rx = cam_rd(io, CAM_CSID(CSID_CSI2_RX_IRQ_STATUS)), rdi = cam_rd(io, CAM_CSID(0x30)), top = cam_rd(io, CAM_IFE(0x40)),
                       bus = cam_rd(io, CAM_BUS(0x28));
        if (rx) cam_wr(io, CAM_CSID(CSID_CSI2_RX_IRQ_CLEAR), rx);
        if (rdi) cam_wr(io, CAM_CSID(0x38), rdi);
        if (rx || rdi) cam_wr(io, CAM_CSID(CSID_IRQ_CMD), 1);
        if (top) {cam_wr(io, CAM_IFE(0x34), top); cam_wr(io, CAM_IFE(0x24), 1);}
        if (bus) {cam_wr(io, CAM_BUS(0x20), bus); cam_wr(io, CAM_BUS(0x30), 1);}
        a->rx |= rx; a->rdi |= rdi; a->ife |= top; a->bus |= bus;
        if (bus & 1U << 4) rc = 0;
    }
    cam_master_stop(io);
    return rc;
}

/* ---- sensor registers ---- */
static inline int cam_reg_write(const struct cam_io *io, const struct cam_sensor_spec *s, uint8_t addr, uint16_t reg, uint32_t value, unsigned bytes,
                                struct cam_probe_result *r) {
    const uint64_t cci = cam_cci_base(s);
    uint8_t b[6] = {(uint8_t)(reg >> 8), (uint8_t)reg};
    uint32_t words[3];
    for (unsigned i = 0; i < bytes; ++i) b[2 + i] = (uint8_t)(value >> (8 * (bytes - 1 - i)));
    const unsigned count = cam_cci_pack_write_words(b, (uint16_t)(2 + bytes), words, 3);
    cam_wr(io, cci + CCI_I2C_Mm_Qn_LOAD_DATA(s->cci_master, CCI_QUEUE_WRITE), cam_cci_pack_set_param(addr));
    for (unsigned i = 0; i < count; ++i) cam_wr(io, cci + CCI_I2C_Mm_Qn_LOAD_DATA(s->cci_master, CCI_QUEUE_WRITE), words[i]);
    cam_wr(io, cci + CCI_I2C_Mm_Qn_LOAD_DATA(s->cci_master, CCI_QUEUE_WRITE), cam_cci_pack_report_cmd());
    return cam_cci_run(io, cci, s->cci_master, CCI_QUEUE_WRITE, r);
}
static inline int cam_table_write(const struct cam_io *io, const struct cam_sensor_spec *s, uint8_t addr, const struct cam_table_reg *regs, unsigned count,
                                  unsigned bytes, struct cam_capture_result *r) {
    for (unsigned i = 0; i < count; ++i) {
        if (cam_reg_write(io, s, addr, regs[i].addr, regs[i].value, bytes, &r->block)) return cam_cap_fail(r, CAM_CAP_TABLE, regs[i].addr);
        if (s->id == CAM_SENSOR_REAR_WIDE && regs[i].addr == 0x0103) cam_us(io, 10000);   /* software reset */
    }
    return 0;
}
static inline int cam_sensor_stream(const struct cam_io *io, const struct cam_sensor_spec *s, uint8_t addr, int on, struct cam_probe_result *r) {
    return s->id == CAM_SENSOR_REAR_WIDE ? cam_reg_write(io, s, addr, 0x0100, on ? 1 : 0, 1, r) : cam_reg_write(io, s, addr, 0x0a00, on ? 0x0100 : 0, 2, r);
}
/* gain: 256 = 1x. Both analogue gains go to 15.5x at least (stock ROM: rear 1.1 to 15.5, front 1 to 16). An exposure longer than the mode's frame
 * makes the frame longer (rear 0x380e, front 0x0006: the registers the stock mode lists set). */
static inline int cam_sensor_expose(const struct cam_io *io, const struct cam_sensor_spec *s, uint8_t addr, uint32_t fll, uint32_t coarse, uint32_t gain,
                                    struct cam_probe_result *r) {
    if (coarse + 16U > fll) fll = coarse + 16U;
    if (cam_reg_write(io, s, addr, s->id == CAM_SENSOR_REAR_WIDE ? 0x380e : 0x0006, fll, 2, r)) return -1;
    if (s->id == CAM_SENSOR_REAR_WIDE) {
        const int rc = cam_reg_write(io, s, addr, OV13B10_REG_EXPOSURE, coarse, 3, r);
        return rc ? rc : cam_reg_write(io, s, addr, OV13B10_REG_ANALOG_GAIN, gain, 2, r);
    }
    const int rc = cam_reg_write(io, s, addr, 0x0074, coarse, 2, r);
    return rc ? rc : cam_reg_write(io, s, addr, 0x0077, gain / 16U - 16U, 1, r);          /* gain = code / 16 + 1 */
}
static inline int cam_sensor_pattern(const struct cam_io *io, const struct cam_sensor_spec *s, uint8_t addr, struct cam_probe_result *r) {
    if (s->id == CAM_SENSOR_REAR_WIDE) return cam_reg_write(io, s, addr, 0x5080, 0x80, 1, r);              /* colour bars */
    uint8_t isp = 0;
    int rc = cam_reg_read(io, cam_cci_base(s), s->cci_master, addr, 0x0a05, &isp, 1, r);
    if (!rc) rc = cam_reg_write(io, s, addr, 0x0a05, isp | 1U, 1, r);
    return rc ? rc : cam_reg_write(io, s, addr, 0x020a, 2, 1, r);
}

/* ---- the picture ---- */
/* Packed RAW10: 4 pixels in 5 bytes, the 8 top bits of pixel x at (x / 4) * 5 + x % 4. */
static inline void cam_measure(const struct cam_frame_mem *m, struct cam_capture_result *r) {
    uint64_t sum = 0, site[4] = {0};
    uint32_t n = 0, hot = 0, low = 255, high = 0, samples = 0, filled = 0;
    const uint32_t line = r->width * 10U / 8U;
    for (uint32_t y = 0; y < r->height; ++y)
        for (uint32_t i = y * 7U % 64U; i < line; i += 64) {++samples; filled += m->va[y * r->stride + i] != CAM_FILL;}
    for (uint32_t y = 0; y + 1 < r->height; y += 14)
        for (uint32_t x = 0; x + 1 < r->width; x += 14)
            for (unsigned q = 0; q < 4; ++q) {
                const uint32_t px = x + (q & 1U), v = m->va[(y + (q >> 1)) * r->stride + px / 4U * 5U + px % 4U];
                site[q] += v; sum += v; hot += v >= 250; if (v < low) low = v; if (v > high) high = v;
                ++n;
            }
    r->expected = line * r->height;
    r->written = samples ? (uint32_t)((uint64_t)r->expected * filled / samples) : 0;
    r->mean = n ? (uint32_t)(sum / n) : 0;
    r->lowest = low; r->highest = high; r->clipped = n ? (uint32_t)((uint64_t)hot * 1000 / n) : 0;
    for (unsigned q = 0; q < 4; ++q) r->site[q] = n ? (uint32_t)(site[q] * 4 / n) : 0;
}
#define CAM_BLACK 16U                            /* the usual 10-bit pedestal of 64, in top bits */
#define CAM_TARGET 80U
#define CAM_LONGEST 9600U                        /* lines: about 100 ms rear, 125 ms front */
#define CAM_LINE_US 14U                          /* at most (rear 10.5, front 13.2) */
/* One whole frame that starts after `settle` frame times. 0: measured. */
static inline int cam_next_frame(const struct cam_io *io, const struct cam_frame_mem *m, const struct cam_table_mode *mode, unsigned settle,
                                 struct cam_capture_result *r) {
    const uint32_t lines = r->coarse + 16U > mode->fll ? r->coarse + 16U : mode->fll, frame_us = lines * CAM_LINE_US;
    struct cam_attempt a = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    cam_us(io, settle * frame_us);
    cam_master_arm(io, (uint32_t)m->pa, r->stride, r->height);
    if (cam_frame_wait(io, 100U + 3U * frame_us / 1000U, &a)) {r->valid = 0; return -1;}
    cam_measure(m, r);
    return 0;
}
static inline void cam_auto_exposure(const struct cam_io *io, const struct cam_sensor_spec *s, uint8_t addr, const struct cam_table_mode *mode,
                                     const struct cam_frame_mem *m, struct cam_capture_result *r) {
    const uint32_t longest = r->longest, most = 15U * 256U, least = s->id == CAM_SENSOR_REAR_WIDE ? 282U : 256U;
    r->ae_state = 5;
    for (r->ae_frames = 0; r->ae_frames < 6; ++r->ae_frames) {
        if (r->mean + 10 >= CAM_TARGET && r->mean <= CAM_TARGET + 10) {r->ae_state = 1; return;}
        const uint64_t now = (uint64_t)r->coarse * r->gain;
        uint64_t want = r->mean >= 230 || r->clipped > 200 ? now / 4 : now * (CAM_TARGET - CAM_BLACK) / (r->mean > CAM_BLACK ? r->mean - CAM_BLACK : 1);
        if (want > now * 8) want = now * 8;
        if (want < now / 8) want = now / 8;
        uint32_t coarse = (uint32_t)(want / least > longest ? longest : want / least);
        if (coarse < 8) coarse = 8;
        uint32_t gain = (uint32_t)(want / coarse > most ? most : want / coarse);
        if (gain < least) gain = least;
        if (coarse == r->coarse && gain / 16 == r->gain / 16) {r->ae_state = r->mean < CAM_TARGET ? 2 : 3; return;}
        if (cam_sensor_expose(io, s, addr, mode->fll, coarse, gain, &r->block)) {r->ae_state = 6; return;}
        r->coarse = coarse; r->gain = gain;
        if (cam_next_frame(io, m, mode, 3, r)) {r->ae_state = 4; return;}   /* three frames: the new values are in effect */
    }
}

/* ---- rear lens: CN3927 at 0x0c on the sensor's bus, 2.8 V from ldoc7 (nothing else in pipa.dts uses it). Set-up bytes, register and 10-bit range are the
 * stock module's actuatorDriver (slave 0x18; ec a3, a1 14, f2 00, dc 51; position: register 3, 16 bits). raw: the two-byte form of the DW9714
 * family instead, whose unlock bytes these are. It is the one that works (cam3, 2026-12-15): the register form is acknowledged, but nothing moves. */
static inline int cam_lens_write(const struct cam_io *io, const struct cam_sensor_spec *s, const uint8_t *b, unsigned n, struct cam_probe_result *r) {
    const uint64_t cci = cam_cci_base(s);
    uint32_t words[3];
    const unsigned count = cam_cci_pack_write_words(b, (uint16_t)n, words, 3);
    cam_wr(io, cci + CCI_I2C_Mm_Qn_LOAD_DATA(s->cci_master, CCI_QUEUE_WRITE), cam_cci_pack_set_param(CAM_LENS_ADDR));
    for (unsigned i = 0; i < count; ++i) cam_wr(io, cci + CCI_I2C_Mm_Qn_LOAD_DATA(s->cci_master, CCI_QUEUE_WRITE), words[i]);
    cam_wr(io, cci + CCI_I2C_Mm_Qn_LOAD_DATA(s->cci_master, CCI_QUEUE_WRITE), cam_cci_pack_report_cmd());
    return cam_cci_run(io, cci, s->cci_master, CCI_QUEUE_WRITE, r);
}
static inline int cam_lens_to(const struct cam_io *io, const struct cam_sensor_spec *s, uint32_t dac, int raw, struct cam_capture_result *r) {
    for (;;) {                                                           /* down in steps of 200: no click against the stop */
        const uint32_t at = r->lens > dac + 200U ? r->lens - 200U : dac;
        const uint8_t reg[3] = {3, (uint8_t)(at >> 8), (uint8_t)at}, two[2] = {(uint8_t)(at >> 4 & 0x3f), (uint8_t)(at << 4)};
        if (raw ? cam_lens_write(io, s, two, 2, &r->block) : cam_lens_write(io, s, reg, 3, &r->block)) return -1;
        r->lens = at;
        if (at == dac) return 0;
        cam_us(io, 10000);
    }
}
/* Detail in the middle third: squared steps between neighbouring 4-pixel columns, two rows and two pixels of one colour summed against noise. */
static inline uint32_t cam_sharpness(const struct cam_frame_mem *m, const struct cam_capture_result *r) {
    uint64_t sum = 0;
    uint32_t n = 0;
    for (uint32_t y = r->height / 3U & ~1U; y + 2 < r->height * 2U / 3U; y += 12) {
        int before = -1;
        for (uint32_t b = r->width / 12U; b < r->width / 6U; ++b) {
            const volatile uint8_t *p = m->va + y * r->stride + b * 5U, *q = p + 2U * r->stride;
            const int now = p[0] + p[2] + q[0] + q[2];
            if (before >= 0) {sum += (uint64_t)((now - before) * (now - before)); ++n;}
            before = now;
        }
    }
    return n ? (uint32_t)(sum * 16U / n) : 0;
}
static inline int cam_focus_try(const struct cam_io *io, const struct cam_sensor_spec *s, const struct cam_table_mode *mode, const struct cam_frame_mem *m, uint32_t dac,
                                int raw, struct cam_capture_result *r) {
    if (cam_lens_to(io, s, dac, raw, r)) {r->focus_state = CAM_FOCUS_NO_MOTOR; return -1;}
    cam_us(io, 30000);
    if (cam_next_frame(io, m, mode, 1, r)) {r->focus_state = CAM_FOCUS_NO_FRAME; return -1;}
    const uint32_t i = r->focus_count++;
    r->focus_at[i] = dac; r->focus_score[i] = cam_sharpness(m, r);
    return 0;
}
static inline void cam_lens_rest(const struct cam_io *io, const struct cam_sensor_spec *s, int raw, struct cam_capture_result *r) {
    if (r->lens) (void)cam_lens_to(io, s, 0, raw, r);
}
/* Leaves the lens where the picture is sharpest; cam_lens_rest puts it back. */
static inline void cam_focus(const struct cam_io *io, const struct cam_sensor_spec *s, const struct cam_table_mode *mode, const struct cam_frame_mem *m, int raw,
                             struct cam_capture_result *r) {
    static const uint8_t setup[4][2] = {{0xec, 0xa3}, {0xa1, 0x14}, {0xf2, 0x00}, {0xdc, 0x51}};
    if (io->rail(io->ctx, "ldoc7", 2800)) {r->focus_state = CAM_FOCUS_NO_SUPPLY; return;}
    cam_us(io, 12000);
    for (unsigned i = 0; i < 4; ++i) if (cam_lens_write(io, s, setup[i], 2, &r->block)) {r->focus_state = CAM_FOCUS_NO_MOTOR; return;}
    uint32_t best = 0, low = ~0U;
    for (uint32_t dac = 0; dac <= 1000; dac += 125) if (cam_focus_try(io, s, mode, m, dac, raw, r)) return;
    for (uint32_t i = 0; i < r->focus_count; ++i) {
        if (r->focus_score[i] > r->focus_score[best]) best = i;
        if (r->focus_score[i] < low) low = r->focus_score[i];
    }
    r->focus_best = r->focus_at[best];
    if (r->focus_score[best] * 4U < low * 5U) {             /* under 25 %: no peak worth following */
        r->focus_state = CAM_FOCUS_FLAT;
        (void)cam_lens_to(io, s, 250, raw, r);                           /* somewhere in the lower half of the travel: a guess */
        return;
    }
    {
        const uint32_t middle = r->focus_best;
        if (middle >= 60 && cam_focus_try(io, s, mode, m, middle - 60U, raw, r)) return;
        if (cam_focus_try(io, s, mode, m, middle + 60U > 1023U ? 1023U : middle + 60U, raw, r)) return;
        for (uint32_t i = 9; i < r->focus_count; ++i) if (r->focus_score[i] > r->focus_score[best]) best = i;
        r->focus_best = r->focus_at[best];
    }
    if (cam_lens_to(io, s, r->focus_best, raw, r)) {r->focus_state = CAM_FOCUS_NO_MOTOR; return;}
    cam_us(io, 30000);
    r->focus_state = cam_next_frame(io, m, mode, 1, r) ? CAM_FOCUS_NO_FRAME : CAM_FOCUS_OK;
}

/* ---- continuous frames (CameraStream.h) ---- */
static inline volatile uint64_t *cam_stream_mark(const struct cam_frame_mem *m, const struct cam_stream *t, const struct cam_capture_result *r, int b) {
    return (volatile uint64_t *)(m->va + (((uint64_t)t->bytes * (uint32_t)b + (uint64_t)r->stride * (r->height - 1U) + r->width * 10U / 8U - 16U) & ~7ULL));
}
static inline uint32_t cam_stream_pa(const struct cam_frame_mem *m, const struct cam_stream *t, int b) {return (uint32_t)(m->pa + (uint64_t)t->bytes * (uint32_t)b);}
/* Brightness of one buffer from about 4000 samples of each colour site. */
static inline void cam_stream_measure(const struct cam_frame_mem *m, const struct cam_stream *t, int b, struct cam_capture_result *r) {
    const volatile uint8_t *va = m->va + (uint64_t)t->bytes * (uint32_t)b;
    uint32_t site[4] = {0}, n = 0, hot = 0;
    for (uint32_t y = 0; y + 1 < r->height; y += 28)
        for (uint32_t x = 0; x + 1 < r->width; x += 28, ++n)
            for (unsigned q = 0; q < 4; ++q) {
                const uint32_t px = x + (q & 1U), v = va[(y + (q >> 1)) * r->stride + px / 4U * 5U + px % 4U];
                site[q] += v; hot += v >= 250;
            }
    if (!n) return;
    r->mean = (site[0] + site[1] + site[2] + site[3]) / (4U * n); r->clipped = hot * 250U / n;
    for (unsigned q = 0; q < 4; ++q) r->site[q] = site[q] / n;
}
/* Half the way to the wanted brightness at a time, in logarithmic terms roughly: no flicker. 1: changed. */
static inline int cam_stream_expose(const struct cam_io *io, const struct cam_sensor_spec *s, uint8_t addr, const struct cam_table_mode *mode, struct cam_capture_result *r) {
    const uint32_t least = s->id == CAM_SENSOR_REAR_WIDE ? 282U : 256U, most = 15U * 256U;
    if (r->mean + 12 >= CAM_TARGET && r->mean <= CAM_TARGET + 12) return 0;
    const uint64_t now = (uint64_t)r->coarse * r->gain;
    uint64_t want = r->mean >= 230 ? now / 2 : now * (CAM_TARGET - CAM_BLACK) / (r->mean > CAM_BLACK ? r->mean - CAM_BLACK : 1);
    if (want > now * 4) want = now * 4;
    want = (want + now) / 2;
    /* Up to one frame time first, then gain to 4x, then a longer frame, then the rest of the gain. */
    const uint32_t frame = mode->fll - 16U;
    uint32_t coarse = (uint32_t)(want / least > frame ? frame : want / least);
    if (want / coarse > 1024U) coarse = (uint32_t)(want / 1024U > r->longest ? r->longest : want / 1024U);
    if (coarse < 8) coarse = 8;
    uint32_t gain = (uint32_t)(want / coarse > most ? most : want / coarse);
    if (gain < least) gain = least;
    if (coarse == r->coarse && gain / 16 == r->gain / 16) return 0;
    if (cam_sensor_expose(io, s, addr, mode->fll, coarse, gain, &r->block)) return 0;
    r->coarse = coarse; r->gain = gain;
    return 1;
}
/* The sensor streams and the write master is stopped. Runs until t->stop, an error, or nobody reads any more. */
static inline void cam_stream_run(const struct cam_io *io, const struct cam_sensor_spec *s, uint8_t addr, const struct cam_table_mode *mode, const struct cam_frame_mem *m,
                                  struct cam_stream *t, struct cam_capture_result *r) {
    int queued[2] = {0, 1};
    unsigned bad_in_a_row = 0, next_measure = 4;
    t->bytes = (r->stride * r->height + 0xfffU) & ~0xfffU;
    t->latest = t->held = -1;
    if ((uint64_t)t->bytes * CAM_STREAM_BUFFERS > m->size) {t->state = CAM_STREAM_NO_ROOM; return;}
    for (int b = 0; b < 2; ++b) *cam_stream_mark(m, t, r, b) = CAM_STREAM_MARK;
    cam_barrier();
    cam_master_arm2(io, cam_stream_pa(m, t, 0), cam_stream_pa(m, t, 1), r->stride, r->height);
    t->first_us = t->last_us = t->read_us = t->now_us(t->ctx);
    t->state = CAM_STREAM_RUNNING;
    while (!t->stop) {
        cam_us(io, 1000);
        const uint64_t now = t->now_us(t->ctx);
        const uint32_t top = cam_rd(io, CAM_IFE(0x40)), bus = cam_rd(io, CAM_BUS(0x28));
        if (top) {cam_wr(io, CAM_IFE(0x34), top); cam_wr(io, CAM_IFE(0x24), 1); t->ife |= top;}
        if (bus) {cam_wr(io, CAM_BUS(0x20), bus); cam_wr(io, CAM_BUS(0x30), 1);}
        if (!(bus & 1U << 4)) {
            if (now - t->last_us > 1000000ULL) {t->state = CAM_STREAM_NO_FRAMES; break;}
            if (now > t->read_us && now - t->read_us > CAM_STREAM_IDLE_US) break;
            continue;
        }
        cam_barrier();
        const int done = queued[0];
        const int good = *cam_stream_mark(m, t, r, done) != CAM_STREAM_MARK;
        int fresh = -1;
        t->lock(t->ctx, 1);
        if (good) for (int b = 0; b < CAM_STREAM_BUFFERS; ++b) if (b != done && b != queued[1] && b != t->latest && b != t->held) fresh = b;
        if (good && fresh < 0 && t->latest >= 0 && t->latest != t->held) fresh = t->latest;       /* the old newest one: replaced now */
        if (good && fresh >= 0) {t->latest = done; t->seqs[done] = ++t->seq; t->stamps[done] = now;}
        t->lock(t->ctx, 0);
        if (!good) {++t->bad; fresh = done;}
        else if (fresh < 0) {++t->starved; fresh = done;}
        *cam_stream_mark(m, t, r, fresh) = CAM_STREAM_MARK;
        cam_barrier();
        cam_wr(io, CAM_BUS(0x204), cam_stream_pa(m, t, fresh));
        queued[0] = queued[1]; queued[1] = fresh;
        if (t->frames && now - t->last_us > t->worst_gap_us) t->worst_gap_us = (uint32_t)(now - t->last_us);
        t->last_us = now; ++t->frames;
        bad_in_a_row = good ? 0 : bad_in_a_row + 1;
        if (bad_in_a_row > 20) {t->state = CAM_STREAM_BAD_FRAMES; break;}
        if (good && t->latest == done && t->frames >= next_measure) {
            cam_stream_measure(m, t, done, r);
            const int changed = cam_stream_expose(io, s, addr, mode, r);
            t->exposure_changes += (unsigned)changed;
            next_measure = t->frames + (changed ? 4U : 2U);
        }
    }
    t->crc = cam_rd(io, CAM_CSID(0x168));
    for (unsigned i = 0; i < 4; ++i) t->status[i] = cam_rd(io, CAM_BUS(0x268 + 4 * i));           /* address status, for the log */
    cam_master_stop(io);
    t->lock(t->ctx, 1); t->latest = -1; if (t->state == CAM_STREAM_RUNNING) t->state = CAM_STREAM_ENDED; t->lock(t->ctx, 0);
}

/* source: CAM_SENSOR_REAR_WIDE, CAM_SENSOR_FRONT or CAM_SOURCE_GENERATOR. pattern: the sensor's own colour bars, no auto exposure.
 * live: go on with continuous frames after the first picture (0: one picture).
 * focus (rear only): 0 lens not touched, 1 search the sharpest position, 2 the same with the two-byte lens protocol.
 * Everything it switched on is off again when it returns, except camcc's top domain, the CCIs and the two supplies, as after the sensor check. */
static inline int cam_capture(const struct cam_io *io, const struct cam_frame_mem *m, const struct cam_sensor_table *tables, unsigned source, unsigned mode_index,
                              int pattern, int focus, struct cam_stream *live, struct cam_capture_result *r) {
    for (unsigned i = 0; i < sizeof *r; ++i) ((uint8_t *)r)[i] = 0;
    const int generator = source == CAM_SOURCE_GENERATOR;
    const struct cam_sensor_spec *s = generator ? 0 : &pipa_camera_sensors[source];
    const struct cam_sensor_table *table = generator ? 0 : &tables[source];
    const struct cam_table_mode *mode = generator ? 0 : &table->modes[mode_index];
    const unsigned phy = generator ? 1 : s->csiphy_id, lanes = generator ? 4 : table->lanes;
    const uint32_t assign = generator ? 0x3210 : table->lane_assign;
    uint8_t addr = 0;
    r->source = source; r->lanes = lanes;
    r->width = generator ? 1920 : mode->width; r->height = generator ? 1080 : mode->height;
    r->stride = cam_vfe_raw10_stride(r->width);
    if ((uint64_t)r->stride * r->height > m->size) return cam_cap_fail(r, CAM_CAP_BLOCK, r->stride);

    if (cam_block_on(io, &r->block)) return cam_cap_fail(r, CAM_CAP_BLOCK, r->block.detail);
    r->refgen = (cam_rd(io, CAM_REFGEN_PHYS + 8) & 0xffU) | (cam_rd(io, CAM_REFGEN_PHYS + 0x14) & 0xffU) << 8;   /* shared with the display's PHYs: read only */
    if (!generator) {
        const int up = cam_sensor_up(io, s);
        if (up) {cam_sensor_down(io, s); return cam_cap_fail(r, CAM_CAP_SENSOR, up == -2 ? 3 : 1);}         /* 3: ldoc2 */
        for (unsigned a = 0; a < 2 && !addr; ++a) {
            const uint8_t try_addr = a ? s->i2c_addr_alt : s->i2c_addr;
            uint8_t b[3] = {0};
            const int rear = source == CAM_SENSOR_REAR_WIDE;
            if (cam_reg_read(io, cam_cci_base(s), s->cci_master, try_addr, rear ? OV13B10_REG_CHIP_ID : HI846_REG_CHIP_ID_L, b, rear ? 3 : 2, &r->block)) continue;
            r->id = rear ? (uint32_t)b[0] << 16 | (uint32_t)b[1] << 8 | b[2] : (uint32_t)b[1] << 8 | b[0];
            if (r->id == s->chip_id_expected) addr = try_addr;
        }
        if (!addr) {cam_sensor_down(io, s); return cam_cap_fail(r, CAM_CAP_SENSOR, 2);}
        if (cam_table_write(io, s, addr, table->init, table->init_count, table->value_bytes, r) ||
            cam_table_write(io, s, addr, mode->regs, mode->count, table->value_bytes, r)) {cam_sensor_down(io, s); return -1;}
        r->longest = live ? 2U * mode->fll - 16U : CAM_LONGEST;          /* video: at least half the mode's rate */
        r->coarse = mode->fll - 16U; r->gain = 4 * 256;                  /* a frame time at 4x: about right for a room */
        if ((pattern && cam_sensor_pattern(io, s, addr, &r->block)) || cam_sensor_expose(io, s, addr, mode->fll, r->coarse, r->gain, &r->block)) {
            cam_sensor_down(io, s); return cam_cap_fail(r, CAM_CAP_TABLE, 0);
        }
    }

    struct cam_smmu_route route;
    route.count = 0;
    int rc = -1;
    if (cam_pll0_on(io, r)) (void)cam_cap_fail(r, CAM_CAP_CLOCKS, 0);
    else if (!cam_rx_clocks_on(io, phy, r) && !cam_smmu_route(io, &route, r)) {
        for (uint32_t i = 0; i + 8 <= m->size; i += 8) *(volatile uint64_t *)(m->va + i) = 0x0101010101010101ULL * CAM_FILL;
        /* Settle counts to try: Linux's formula at the 300 MHz timer, the vendor's number, then a little to either side. */
        const uint32_t formula = generator ? 0 : cam_csiphy_settle_cnt_calc(mode->mbps * 500000ULL, 300000000U);
        const uint32_t vendor = generator ? 0U : mode->settle, settles[CAM_ATTEMPTS] = {formula, vendor, formula + 10, formula > 8 ? formula - 8 : 1};
        for (unsigned n = 0; n < (generator ? 1U : CAM_ATTEMPTS) && rc; ++n) {
            struct cam_attempt *a = &r->attempt[n];
            r->attempts = n + 1;
            a->settle = settles[n];
            if (!generator) cam_phy_on(io, cam_phy_base(phy), lanes, assign, a->settle);
            if (cam_csid_on(io, lanes, assign, generator ? 0 : phy, r) || cam_ife_reset(io, r)) {
                cam_csid_off(io);
                if (!generator) cam_phy_off(io, cam_phy_base(phy));
                break;
            }
            cam_master_arm(io, (uint32_t)m->pa, r->stride, r->height);
            cam_rdi_on(io);
            if (generator) cam_generator_on(io, r->width, r->height);
            const int started = generator ? 0 : cam_sensor_stream(io, s, addr, 1, &r->block);
            int got = -1;
            if (started) {cam_master_stop(io); (void)cam_cap_fail(r, CAM_CAP_STREAM, r->block.last_irq);}
            else {
                got = cam_frame_wait(io, 500, a);
                a->packets = cam_rd(io, CAM_CSID(0x160)); a->ecc = cam_rd(io, CAM_CSID(0x164)); a->crc = cam_rd(io, CAM_CSID(0x168));
                a->long_packet = cam_rd(io, CAM_CSID(0x130)); a->short_packet = cam_rd(io, CAM_CSID(0x128));
                if (!generator) for (unsigned i = 0; i < 4; ++i) a->phy |= (cam_rd(io, cam_phy_base(phy) + CSIPHY_CMN_STATUS(i)) & 0xffU) << (8 * i);
                if (got) (void)cam_cap_fail(r, CAM_CAP_FRAME, a->bus);
                else {
                    r->valid = 1;
                    cam_measure(m, r);
                    const int last = n + 1 == CAM_ATTEMPTS || generator;
                    if ((a->ecc || a->crc) && !last) got = -1;          /* a damaged picture: another settle count */
                    else if (!generator && !pattern) {
                        cam_auto_exposure(io, s, addr, mode, m, r);
                        if (focus && r->valid && source == CAM_SENSOR_REAR_WIDE) cam_focus(io, s, mode, m, focus == 2, r);
                        if (live && r->valid) cam_stream_run(io, s, addr, mode, m, live, r);
                        cam_lens_rest(io, s, focus == 2, r);
                    }
                }
            }
            if (!generator) (void)cam_sensor_stream(io, s, addr, 0, &r->block);
            cam_us(io, 150000);                                          /* a frame in flight ends, at the longest exposure too */
            cam_csid_off(io);
            if (!generator) cam_phy_off(io, cam_phy_base(phy));
            if (started) break;
            if (!got) {rc = 0; r->step = CAM_CAP_DONE; r->detail = 0;}
        }
        if (rc && r->valid) {rc = 0; r->step = CAM_CAP_DONE; r->detail = 1;}   /* only damaged frames */
        const unsigned pages = 1U << ((cam_rd(io, CAM_SMMU(0x24)) >> 28 & 7U) + 1U);
        r->smmu_fault = cam_rd(io, CAM_SMMU((uint64_t)(pages + route.bank) * 4096U + 0x58));
    }
    cam_smmu_undo(io, &route);
    cam_rx_clocks_off(io, phy);
    cam_pll0_off(io);
    if (!generator) cam_sensor_down(io, s);
    return rc;
}
#endif
