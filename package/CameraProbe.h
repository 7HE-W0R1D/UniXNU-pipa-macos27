/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Power up pipa's two camera sensors, read their chip IDs over the CCI and power them down again. Register and supply access go through
 * callbacks, so CameraProbeTests.c runs this against a simulated camera block. Nothing streams, no DMA, no SMMU.
 *
 * Sequence and CCI handling follow UniXNU-gts7xlwifi package/T970Camera.cpp stage C1 at 88b34f97 (BSD-2-Clause-Patent; SM8250,
 * developer-reported working on a Galaxy Tab S7+); pins, supplies and addresses are pipa's (uefi-pipa Resources/DTBs/pipa.dts
 * qcom,cam-sensor@0/@1 and gpio-regulator@0/@1; addresses from Linux ov13b10.c / hi846.c and CameraBoard.h).
 *
 * Supplies: VIO ldoc1 1.8 V (cameras only), rear VDIG ldoc3 1.2 V (rear camera only), VANA two fixed 2.8 V LDOs behind GPIO 31 / 84.
 * The front camera's VDIG is ldoc2, 1.2 V. pipa.dts also names it as the display's generic dvdd-supply, but pipa's own panel (dsi_panel_pwr_supply_m82)
 * takes dvddbuck and dvddldo, two GPIO regulators, so nothing else had it on (cam2, 2026-12-15: the sensor was silent). It is voted on, never off.
 * The voted supplies stay on afterwards (the sensors are held in reset with VANA off). */
#ifndef PIPA_CAMERA_PROBE_H
#define PIPA_CAMERA_PROBE_H
#include "CameraBoard.h"

struct cam_io {
    void *ctx;
    uint32_t (*rd)(void *ctx, uint64_t pa);
    void (*wr)(void *ctx, uint64_t pa, uint32_t value);      /* completes before it returns */
    void (*delay_us)(void *ctx, unsigned us);
    int (*rail)(void *ctx, const char *name, uint32_t mv);   /* 0 once the supply is on */
};

enum cam_probe_step {
    CAM_STEP_NONE = 0, CAM_STEP_GCC = 1, CAM_STEP_GDSC = 2, CAM_STEP_ROOTS = 3, CAM_STEP_BRANCHES = 4, CAM_STEP_CCI = 5,
    CAM_STEP_RAILS = 6, CAM_STEP_READ = 7, CAM_STEP_DONE = 8,
};
#define CAM_RC_NOT_TRIED 1
#define CAM_RC_NACK (-1)
#define CAM_RC_TIMEOUT (-2)
#define CAM_RC_ERROR (-3)

struct cam_probe_result {
    int step;                        /* enum cam_probe_step; negative: failed there */
    uint32_t detail;                 /* the register that did not come up, or the supply that failed (1 ldoc1, 2 ldoc2, 3 ldoc3) */
    uint32_t gdscr, cci_version[2], last_irq;
    int rc[CAM_SENSOR_COUNT][2];     /* per sensor: first and second address */
    uint32_t id[CAM_SENSOR_COUNT][2];
    int found[CAM_SENSOR_COUNT];     /* the expected ID was read */
    uint32_t seen[2][4];             /* scan: 7-bit addresses that answered a read, per sensor bus */
    int scanned;
};

#define CAM_CAMCC_GDSC_CBCR 0xC16CU

static inline uint32_t cam_rd(const struct cam_io *io, uint64_t pa) {return io->rd(io->ctx, pa);}
static inline void cam_wr(const struct cam_io *io, uint64_t pa, uint32_t v) {io->wr(io->ctx, pa, v);}
static inline void cam_us(const struct cam_io *io, unsigned us) {io->delay_us(io->ctx, us);}
static inline int cam_fail(struct cam_probe_result *r, int step, uint32_t detail) {r->step = -step; r->detail = detail; return -1;}

static inline uint64_t cam_pin(unsigned gpio) {return CAM_TLMM_NORTH_PHYS + cam_tlmm_cfg_off(gpio);}   /* all camera pins: north tile */
static inline void cam_pin_out(const struct cam_io *io, unsigned gpio, int high) {
    cam_wr(io, cam_pin(gpio) + 4U, high ? CAM_TLMM_IO_OUT_BIT : 0U);                                   /* the level first, then the driver */
    cam_wr(io, cam_pin(gpio), cam_tlmm_pack_cfg(CAM_TLMM_PULL_NONE, CAM_TLMM_FUNC_GPIO, CAM_TLMM_DRV_2MA, 1));
}
static inline void cam_pin_func(const struct cam_io *io, unsigned gpio, uint32_t func, uint32_t pull) {
    cam_wr(io, cam_pin(gpio), cam_tlmm_pack_cfg(pull, func, CAM_TLMM_DRV_4MA, 0));
}

static inline int cam_branch_on(const struct cam_io *io, uint64_t pa) {
    cam_wr(io, pa, cam_rd(io, pa) | CAMCC_CBCR_ENABLE);
    for (unsigned i = 0; i < 400; ++i) {if (!(cam_rd(io, pa) & CAMCC_CBCR_CLK_OFF)) return 0; cam_us(io, 5);}
    return -1;
}
static inline void cam_branch_off(const struct cam_io *io, uint64_t pa) {cam_wr(io, pa, cam_rd(io, pa) & ~CAMCC_CBCR_ENABLE);}
static inline int cam_root_xo(const struct cam_io *io, uint32_t cmd) {
    const uint64_t pa = CAM_CAMCC_PHYS + cmd;
    cam_wr(io, pa + CAMCC_RCG_CFG_OFF, 0);                   /* XO, divider bypassed */
    cam_wr(io, pa, cam_rd(io, pa) | CAMCC_RCG_CMD_UPDATE);
    for (unsigned i = 0; i < 400; ++i) {if (!(cam_rd(io, pa) & CAMCC_RCG_CMD_UPDATE)) return 0; cam_us(io, 5);}
    return -1;
}

static inline int cam_clocks_on(const struct cam_io *io, struct cam_probe_result *r) {
    static const uint32_t roots[] = {CAMCC_SLOW_AHB_RCG, CAMCC_CAMNOC_AXI_RCG, CAMCC_CCI_0_RCG, CAMCC_CCI_1_RCG, CAMCC_MCLK0_RCG,
                                     CAMCC_MCLK3_RCG};
    static const uint32_t branches[] = {CAM_CAMCC_GDSC_CBCR, CAMCC_CORE_AHB_CBCR, CAMCC_CPAS_AHB_CBCR, CAMCC_CAMNOC_AXI_CBCR,
                                        CAMCC_CCI_0_CBCR, CAMCC_CCI_1_CBCR};
    /* GCC_CAMERA_AHB clocks camcc's own registers: nothing of camcc may be touched before it runs. */
    if (cam_branch_on(io, CAM_GCC_PHYS + GCC_CAMERA_AHB_CBCR)) return cam_fail(r, CAM_STEP_GCC, GCC_CAMERA_AHB_CBCR);
    /* Voted branches (Linux BRANCH_HALT_VOTED): their halt bit is no proof either way, so it is not waited for. */
    cam_wr(io, CAM_GCC_PHYS + GCC_CAMERA_HF_AXI_CBCR, cam_rd(io, CAM_GCC_PHYS + GCC_CAMERA_HF_AXI_CBCR) | 1U);
    cam_wr(io, CAM_GCC_PHYS + GCC_CAMERA_SF_AXI_CBCR, cam_rd(io, CAM_GCC_PHYS + GCC_CAMERA_SF_AXI_CBCR) | 1U);

    const uint64_t gdsc = CAM_CAMCC_PHYS + CAMCC_TITAN_TOP_GDSCR;
    const uint32_t g = cam_rd(io, gdsc);
    int on = 0;
    if (g & CAMCC_GDSCR_SW_COLLAPSE) cam_wr(io, gdsc, g & ~CAMCC_GDSCR_SW_COLLAPSE);
    for (unsigned i = 0; i < 500 && !on; ++i) {
        on = (cam_rd(io, gdsc) & CAMCC_GDSCR_PWR_ON) || (cam_rd(io, gdsc + 4U) & (1U << 16));
        if (!on) cam_us(io, 10);
    }
    r->gdscr = cam_rd(io, gdsc);
    if (!on) return cam_fail(r, CAM_STEP_GDSC, cam_rd(io, gdsc + 4U));
    for (unsigned i = 0; i < sizeof roots / sizeof *roots; ++i)
        if (cam_root_xo(io, roots[i])) return cam_fail(r, CAM_STEP_ROOTS, roots[i]);
    for (unsigned i = 0; i < sizeof branches / sizeof *branches; ++i)
        if (cam_branch_on(io, CAM_CAMCC_PHYS + branches[i])) return cam_fail(r, CAM_STEP_BRANCHES, branches[i]);
    return 0;
}

/* ---- CCI, polled ---- */
static inline uint32_t cam_cci_wait(const struct cam_io *io, uint64_t cci, uint32_t want, unsigned us, struct cam_probe_result *r) {
    uint32_t seen = 0;
    for (unsigned i = 0; i < us / 10; ++i) {
        const uint32_t s = cam_rd(io, cci + CCI_IRQ_STATUS_0);
        if (s) {cam_wr(io, cci + CCI_IRQ_CLEAR_0, s); cam_wr(io, cci + CCI_IRQ_GLOBAL_CLEAR_CMD, 1); seen |= s;}
        if (seen & want) break;
        cam_us(io, 10);
    }
    r->last_irq = seen;
    return seen;
}
static inline int cam_cci_init(const struct cam_io *io, uint64_t cci, unsigned m, struct cam_probe_result *r) {
    const struct cam_cci_hw_params *hw = &cam_cci_timings[CAM_CCI_CLK_19_2MHZ][CAM_CCI_MODE_STANDARD];
    cam_wr(io, cci + CCI_IRQ_MASK_0, 0x07111111U | CCI_IRQ_M0_ERROR | CCI_IRQ_M1_ERROR);
    cam_wr(io, cci + CCI_RESET_CMD, CCI_RESET_CMD_MASK);
    if (!(cam_cci_wait(io, cci, CCI_IRQ_RST_DONE_ACK, 100000, r) & CCI_IRQ_RST_DONE_ACK)) return -1;
    cam_wr(io, cci + CCI_I2C_Mm_SCL_CTL(m), (uint32_t)hw->thigh << 16 | hw->tlow);
    cam_wr(io, cci + CCI_I2C_Mm_SDA_CTL_0(m), (uint32_t)hw->tsu_sto << 16 | hw->tsu_sta);
    cam_wr(io, cci + CCI_I2C_Mm_SDA_CTL_1(m), (uint32_t)hw->thd_dat << 16 | hw->thd_sta);
    cam_wr(io, cci + CCI_I2C_Mm_SDA_CTL_2(m), hw->tbuf);
    cam_wr(io, cci + CCI_I2C_Mm_MISC_CTL(m), (uint32_t)hw->trdhld << 4 | hw->tsp);   /* no clock stretching, as i2c-qcom-cci.c */
    return 0;
}
static inline int cam_cci_run(const struct cam_io *io, uint64_t cci, unsigned m, unsigned q, struct cam_probe_result *r) {
    const uint32_t err = m ? CCI_IRQ_M1_ERROR : CCI_IRQ_M0_ERROR;
    const uint32_t nack = m ? (CCI_IRQ_M1_Q0_NACK | CCI_IRQ_M1_Q1_NACK) : (CCI_IRQ_M0_Q0_NACK | CCI_IRQ_M0_Q1_NACK);
    const uint32_t done = m ? (CCI_IRQ_M1_RD_DONE | CCI_IRQ_M1_Q0_REPORT | CCI_IRQ_M1_Q1_REPORT)
                            : (CCI_IRQ_M0_RD_DONE | CCI_IRQ_M0_Q0_REPORT | CCI_IRQ_M0_Q1_REPORT);
    cam_wr(io, cci + CCI_I2C_Mm_Qn_EXEC_WCNT(m, q), cam_rd(io, cci + CCI_I2C_Mm_Qn_CUR_WCNT(m, q)));
    cam_wr(io, cci + CCI_QUEUE_START, 1U << (m * 2 + q));
    const uint32_t s = cam_cci_wait(io, cci, done | err, 100000, r);
    if (!(s & err) && (s & done)) return 0;
    cam_wr(io, cci + CCI_HALT_REQ, m ? CCI_HALT_REQ_M1_Q0Q1 : CCI_HALT_REQ_M0_Q0Q1);      /* an error or a timeout: empty the queues */
    cam_us(io, 1000);
    cam_wr(io, cci + CCI_RESET_CMD, m ? CCI_RESET_CMD_M1_MASK : CCI_RESET_CMD_M0_MASK);
    (void)cam_cci_wait(io, cci, CCI_IRQ_RST_DONE_ACK, 20000, r);
    r->last_irq = s;
    return (s & nack) ? CAM_RC_NACK : (s & err) ? CAM_RC_ERROR : CAM_RC_TIMEOUT;
}
static inline int cam_cci_read(const struct cam_io *io, uint64_t cci, unsigned m, uint8_t addr, uint8_t *out, unsigned n,
                               struct cam_probe_result *r) {
    cam_wr(io, cci + CCI_I2C_Mm_Qn_LOAD_DATA(m, CCI_QUEUE_READ), cam_cci_pack_set_param(addr));
    cam_wr(io, cci + CCI_I2C_Mm_Qn_LOAD_DATA(m, CCI_QUEUE_READ), cam_cci_pack_read_cmd((uint16_t)n));
    const int rc = cam_cci_run(io, cci, m, CCI_QUEUE_READ, r);
    if (rc) return rc;
    uint32_t words[4] = {0};
    const uint32_t level = cam_rd(io, cci + CCI_I2C_Mm_READ_BUF_LEVEL(m));
    if (level != cam_cci_read_words_expected((uint16_t)n) || level > 4) return CAM_RC_ERROR;
    for (uint32_t i = 0; i < level; ++i) words[i] = cam_rd(io, cci + CCI_I2C_Mm_READ_DATA(m));
    return cam_cci_unpack_read_words(words, level, out, (uint16_t)n) == n ? 0 : CAM_RC_ERROR;
}
static inline int cam_reg_read(const struct cam_io *io, uint64_t cci, unsigned m, uint8_t addr, uint16_t reg, uint8_t *out, unsigned n,
                               struct cam_probe_result *r) {
    const uint8_t at[2] = {(uint8_t)(reg >> 8), (uint8_t)reg};
    uint32_t words[3];
    const unsigned count = cam_cci_pack_write_words(at, 2, words, 3);
    cam_wr(io, cci + CCI_I2C_Mm_Qn_LOAD_DATA(m, CCI_QUEUE_WRITE), cam_cci_pack_set_param(addr));
    for (unsigned i = 0; i < count; ++i) cam_wr(io, cci + CCI_I2C_Mm_Qn_LOAD_DATA(m, CCI_QUEUE_WRITE), words[i]);
    cam_wr(io, cci + CCI_I2C_Mm_Qn_LOAD_DATA(m, CCI_QUEUE_WRITE), cam_cci_pack_report_cmd());
    const int rc = cam_cci_run(io, cci, m, CCI_QUEUE_WRITE, r);
    return rc ? rc : cam_cci_read(io, cci, m, addr, out, n, r);
}

static inline uint32_t cam_mclk_cbcr(unsigned sensor) {return sensor == CAM_SENSOR_FRONT ? CAMCC_MCLK3_CBCR : CAMCC_MCLK0_CBCR;}
static inline void cam_sensor_down(const struct cam_io *io, const struct cam_sensor_spec *s) {
    cam_pin_out(io, s->reset_gpio, 0);
    cam_branch_off(io, CAM_CAMCC_PHYS + cam_mclk_cbcr(s->id));
    cam_pin_out(io, s->mclk_gpio, 0);
    cam_pin_out(io, s->vana_gpio, 0);
}
static inline int cam_sensor_up(const struct cam_io *io, const struct cam_sensor_spec *s) {
    cam_pin_out(io, s->reset_gpio, 0);
    cam_pin_out(io, s->vana_gpio, 1);
    cam_us(io, 1000);
    if (s->id == CAM_SENSOR_FRONT && io->rail(io->ctx, "ldoc2", 1200)) return -2;    /* stock order: VIO, VANA, VDIG, MCLK, reset */
    cam_us(io, 5000);
    cam_pin_func(io, s->mclk_gpio, CAM_TLMM_FUNC_CAM_MCLK, CAM_TLMM_PULL_NONE);
    if (cam_branch_on(io, CAM_CAMCC_PHYS + cam_mclk_cbcr(s->id))) return -1;
    cam_us(io, 2000);
    cam_pin_out(io, s->reset_gpio, 1);
    cam_us(io, 12000);               /* ov13b10.c waits 5 ms, the stock front module 11 ms */
    return 0;
}

static inline uint64_t cam_cci_base(const struct cam_sensor_spec *s) {return s->cci_idx ? CAM_CCI1_PHYS : CAM_CCI0_PHYS;}

/* Clocks, both CCIs and the two supplies on; both sensors held off. Clears *r. */
static inline int cam_block_on(const struct cam_io *io, struct cam_probe_result *r) {
    for (unsigned i = 0; i < sizeof *r; ++i) ((uint8_t *)r)[i] = 0;
    for (unsigned s = 0; s < CAM_SENSOR_COUNT; ++s) r->rc[s][0] = r->rc[s][1] = CAM_RC_NOT_TRIED;
    if (cam_clocks_on(io, r)) return -1;

    cam_pin_func(io, CAM_GPIO_CCI0_I2C0_SDA, CAM_TLMM_FUNC_CCI_I2C, CAM_TLMM_PULL_UP);
    cam_pin_func(io, CAM_GPIO_CCI0_I2C0_SCL, CAM_TLMM_FUNC_CCI_I2C, CAM_TLMM_PULL_UP);
    cam_pin_func(io, CAM_GPIO_CCI1_I2C1_SDA, CAM_TLMM_FUNC_CCI_I2C, CAM_TLMM_PULL_UP);
    cam_pin_func(io, CAM_GPIO_CCI1_I2C1_SCL, CAM_TLMM_FUNC_CCI_I2C, CAM_TLMM_PULL_UP);
    for (unsigned s = 0; s < CAM_SENSOR_COUNT; ++s) {
        const struct cam_sensor_spec *spec = &pipa_camera_sensors[s];
        r->cci_version[s] = cam_rd(io, cam_cci_base(spec) + CCI_HW_VERSION);
        if (cam_cci_init(io, cam_cci_base(spec), spec->cci_master, r)) return cam_fail(r, CAM_STEP_CCI, r->last_irq);
    }
    for (unsigned s = 0; s < CAM_SENSOR_COUNT; ++s) cam_sensor_down(io, &pipa_camera_sensors[s]);
    if (io->rail(io->ctx, "ldoc1", 1800)) return cam_fail(r, CAM_STEP_RAILS, 1);
    if (io->rail(io->ctx, "ldoc3", 1200)) return cam_fail(r, CAM_STEP_RAILS, 3);
    cam_us(io, 2000);
    return 0;
}

/* scan: also read one byte from every 7-bit address of both sensor buses (reads only: a write could move the lens or change an EEPROM). */
static inline int cam_probe_sensors(const struct cam_io *io, int scan, struct cam_probe_result *r) {
    static const uint64_t cci[2] = {CAM_CCI0_PHYS, CAM_CCI1_PHYS};
    if (cam_block_on(io, r)) return -1;
    int failed = 0;
    for (unsigned s = 0; s < CAM_SENSOR_COUNT; ++s) {
        const struct cam_sensor_spec *spec = &pipa_camera_sensors[s];
        const uint64_t bus = cci[spec->cci_idx];
        const int up = cam_sensor_up(io, spec);
        if (up) {
            failed = 1;
            (void)cam_fail(r, up == -2 ? CAM_STEP_RAILS : CAM_STEP_READ, up == -2 ? 2 : cam_mclk_cbcr(s));
        } else {
            for (unsigned a = 0; a < 2 && !r->found[s]; ++a) {
                const uint8_t addr = a ? spec->i2c_addr_alt : spec->i2c_addr;
                uint8_t b[3] = {0};
                if (s == CAM_SENSOR_REAR_WIDE) {
                    r->rc[s][a] = cam_reg_read(io, bus, spec->cci_master, addr, OV13B10_REG_CHIP_ID, b, 3, r);
                    r->id[s][a] = (uint32_t)b[0] << 16 | (uint32_t)b[1] << 8 | b[2];
                } else {
                    r->rc[s][a] = cam_reg_read(io, bus, spec->cci_master, addr, HI846_REG_CHIP_ID_L, &b[0], 1, r);
                    if (!r->rc[s][a]) r->rc[s][a] = cam_reg_read(io, bus, spec->cci_master, addr, HI846_REG_CHIP_ID_H, &b[1], 1, r);
                    r->id[s][a] = (uint32_t)b[1] << 8 | b[0];
                }
                r->found[s] = !r->rc[s][a] && r->id[s][a] == spec->chip_id_expected;
            }
            for (unsigned addr = 0x08; scan && addr < 0x78; ++addr) {
                uint8_t b = 0;
                if (!cam_cci_read(io, bus, spec->cci_master, (uint8_t)addr, &b, 1, r)) r->seen[s][addr / 32] |= 1U << (addr % 32);
            }
        }
        cam_sensor_down(io, spec);
    }
    r->scanned = scan;
    if (!failed) r->step = CAM_STEP_DONE;
    return failed ? -1 : 0;
}
#endif
