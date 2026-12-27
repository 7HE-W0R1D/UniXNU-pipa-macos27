// SPDX-License-Identifier: BSD-2-Clause-Patent
// Default-off staged bring-up of Xiaomi Pad 6 (pipa, SM8250) Cameras:
//   - Rear Wide (13 MP): OmniVision OV13B10 (`ovti,ov13b10`) on cci0_i2c0 @ 0x10 (fallback 0x36),
//     MCLK0 (GPIO 94, 19.2 MHz), XSHUTDN/reset (GPIO 93, active-low), AVDD GPIO LDO (GPIO 31, active-high),
//     CSIPHY1 (0x0ac6c000, 4-lane D-PHY, 560 MHz) -> CSID0 (0x0acb5200) -> VFE0 (0x0acb4000, Bus WM 23).
//   - Front (8 MP): SK Hynix Hi-846 / Hi-846W (`hynix,hi846`, vendor `pipa_aac_hi846w_front.bin`) on
//     cci1_i2c1 @ 0x20 (fallback 0x21), MCLK3 (GPIO 97, 19.2 MHz), reset (GPIO 109, active-low),
//     AVDD GPIO LDO (GPIO 84, active-high), CSIPHY4 (0x0ac72000, D-PHY) -> CSID2 (0x0acd9200) -> VFE_LITE0
//     (0x0acd9000, Bus WM 0). Downstream DTBO (`dtbo_16.dts`) binds generic `compatible = "qcom,cam-sensor"`.
//
// Boot argument `pipa-camera=<stage>`:
//   0  disabled (default)
//   1  read-only snapshot of GCC camera clocks, camcc GDSCs/RCGs/CBCRs, TLMM camera pins, and (only if
//      TITAN_TOP_GDSC PWR_ON & GCC_CAMERA_AHB active) cci0/cci1 HW_VERSION
//   2  CameraProbe.h: clocks, supplies and pins on, read the OV13B10 (0x560d42) and HI846 (0x0846) chip IDs, sensors off again.
//      Also at run time, without the boot argument: sysctl kern.pipa_camera=2 (3: and scan both buses)
//      Run time only (CameraCapture.h, one raw frame into pil_cdsp_region): 4 rear 2104x1560, 5 front 3264x2448, 6 and 7 the same with the
//      sensor's colour bars, 8 the CSID's own pattern generator (no sensor), 9 rear 4208x3120, 10 and 11 as 4 and 9 with the rear lens focused,
//      20 and 21: continuous frames, rear 2104x1560 (focused once) and front 1920x1080; 22 stops; kern.pipa_camera_live reads them (PipaCameraLive.h).
//      12 as 10 with the lens motor's register protocol (the stock module's; pipa's motor does not move with it, cam3 2026-12-15). Read the frame with kern.pipa_camera_frame.
//   3  enable IFE_0_GDSC / IFE_1_GDSC + CSIPHY/CSID/VFE clocks, read CSIPHY1/CSIPHY4 3PH HW revision &
//      program verified SM8250 D-PHY lane tables + settle counts, reset & configure CSID0/CSID2 Gen2 RDI0
//      (RAW10 DT=0x2b) and VFE0/VFE_LITE0 Bus WM DMA, and dry-run validate apps SMMU IFE stream IDs
//   4  publish IOKit `PipaCamera` IOService + `PipaCameraUserClient` frame-ring bridge for CoreMediaIO HAL
//
// Safety:
//   - All MMIO polls and CCI queue waits are strictly bounded.
//   - Never touches unclocked CAMSS/CCI registers if TITAN_TOP_GDSC or GCC_CAMERA_AHB fails to come up.
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSharedPtr.h>
#include <pexpert/pexpert.h>
#include "CameraBoard.h"
#include "CameraProbe.h"
#include "CameraCapture.h"
#include "GpuPowerBoard.h"
#include "PipaCamera.h"
#include "PipaCameraLive.h"
#include "SmmuBypass.h"

extern "C" {
int snprintf(char *, unsigned long, const char *, ...);
int PE_parse_boot_argn(const char *arg_string, void *arg_ptr, int max_arg);
void IOSleep(unsigned milliseconds);
void IODelay(unsigned microseconds);
extern uint64_t vm_first_phys __attribute__((weak_import));
extern uint64_t vm_last_phys __attribute__((weak_import));
uint64_t ml_io_map(uint64_t phys_addr, uint64_t size);
uint64_t mach_absolute_time(void);
}

char pipa_camera_row[160];
volatile uint32_t pipa_camera_stage_req;
volatile uint32_t pipa_camera_stage_done;
volatile uint32_t pipa_camera_rear_chip_id;
volatile uint32_t pipa_camera_front_chip_id;
volatile uint32_t pipa_camera_csiphy1_ver;
volatile uint32_t pipa_camera_csiphy4_ver;
volatile uint32_t pipa_camera_csid0_ver;
volatile uint32_t pipa_camera_vfe0_ver;
volatile uint32_t pipa_camera_frames_rx;
volatile int pipa_camera_error;

namespace {

constexpr uint32_t kPollLimit = 20000u;

struct Region {
    OSSharedPtr<IOMemoryMap> keep;
    uintptr_t va = 0;
};

struct CamState {
    Region gcc, tlmmNorth, camcc, cci0, cci1;
    Region csiphy1, csiphy4, csid0, csid2, vfe0, vfeLite0, smmu;
    Region ifePage, refgen, frame;
    IOLock *lock = nullptr;
    uint32_t activeSensor = CAM_SENSOR_REAR_WIDE;
    bool streaming[CAM_SENSOR_COUNT] = {false, false};
    uint8_t rearAddrFound = 0;
    uint8_t frontAddrFound = 0;
    uint32_t cci0Ver = 0;
    uint32_t cci1Ver = 0;
    uint32_t csid2Ver = 0;
    uint32_t vfeLite0Ver = 0;
    uint32_t smmuValidCount = 0;
    uint32_t titanGdscBefore = 0;
    struct cam_frame_ring rings[CAM_SENSOR_COUNT];
};

CamState gCam;
PipaCamera *gService = nullptr;

bool mapRegion(uint64_t phys, uint64_t len, Region &out, IOOptionBits cache = kIOMapInhibitCache) {
    if (out.va) return true;
    IODeviceMemory *mem = IODeviceMemory::withRange(phys, len);
    if (!mem) return false;
    out.keep = OSSharedPtr<IOMemoryMap>(mem->map(kIOMapAnywhere | cache), OSNoRetain);
    mem->release();
    out.va = out.keep ? static_cast<uintptr_t>(out.keep->getVirtualAddress()) : 0;
    return out.va != 0;
}

uint32_t rd32(uintptr_t base, uint32_t reg) {
    return *reinterpret_cast<volatile uint32_t *>(base + reg);
}

void wr32(uintptr_t base, uint32_t reg, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(base + reg) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

void updateRow(const char *note) {
    snprintf(pipa_camera_row, sizeof pipa_camera_row,
             "cam stg=%u/%u err=%d rear=%06x@%02x front=%04x@%02x phy1=%08x csid0=%08x vfe0=%08x sid=%u/8 %s",
             pipa_camera_stage_done, pipa_camera_stage_req, pipa_camera_error,
             pipa_camera_rear_chip_id, gCam.rearAddrFound,
             pipa_camera_front_chip_id, gCam.frontAddrFound,
             pipa_camera_csiphy1_ver, pipa_camera_csid0_ver, pipa_camera_vfe0_ver,
             gCam.smmuValidCount, note ? note : "");
}

bool enableCbcr(uintptr_t base, uint32_t off) {
    uint32_t v = rd32(base, off);
    wr32(base, off, v | CAMCC_CBCR_ENABLE);
    for (uint32_t i = 0; i < kPollLimit; ++i) {
        if ((rd32(base, off) & CAMCC_CBCR_CLK_OFF) == 0u) return true;
    }
    return false;
}

bool enableGdsc(uintptr_t camccBase, uint32_t gdscrOff) {
    uint32_t v = rd32(camccBase, gdscrOff);
    if (v & CAMCC_GDSCR_PWR_ON) return true;
    wr32(camccBase, gdscrOff, v & ~CAMCC_GDSCR_SW_COLLAPSE);
    for (uint32_t i = 0; i < kPollLimit; ++i) {
        if (rd32(camccBase, gdscrOff) & CAMCC_GDSCR_PWR_ON) return true;
    }
    return false;
}

bool configRcgTcxo(uintptr_t camccBase, uint32_t cmdOff) {
    wr32(camccBase, cmdOff + CAMCC_RCG_CFG_OFF, cam_rcg_cfg_val(1u, CAMCC_SRC_BI_TCXO, 0u));
    uint32_t cmd = rd32(camccBase, cmdOff) | CAMCC_RCG_CMD_UPDATE;
    wr32(camccBase, cmdOff, cmd);
    for (uint32_t i = 0; i < kPollLimit; ++i) {
        if ((rd32(camccBase, cmdOff) & CAMCC_RCG_CMD_UPDATE) == 0u) return true;
    }
    return false;
}

// ---- CSIPHY 3PH v1.0 / SM8250 v1.2.1 helpers (camss-csiphy-3ph-1-0.c) ----
uint32_t csiphyReadVersion(uintptr_t base) {
    wr32(base, CSIPHY_CMN_CTRL(6), CSIPHY_CMN_CTRL6_SHOW_REV_ID);
    uint32_t v = (rd32(base, CSIPHY_CMN_STATUS(12)) & 0xFFu)
               | ((rd32(base, CSIPHY_CMN_STATUS(13)) & 0xFFu) << 8)
               | ((rd32(base, CSIPHY_CMN_STATUS(14)) & 0xFFu) << 16)
               | ((rd32(base, CSIPHY_CMN_STATUS(15)) & 0xFFu) << 24);
    return v;
}

void csiphyConfigureSm8250(uintptr_t base, const struct cam_sensor_spec *spec, uint32_t timerClkHz) {
    // Software reset via COMMON_CTRL0 (camss-csiphy-3ph-1-0.c:953-962)
    wr32(base, CSIPHY_CMN_CTRL(0), 0x1u);
    IOSleep(6);
    wr32(base, CSIPHY_CMN_CTRL(0), 0x0u);

    uint8_t settleCnt = cam_csiphy_settle_cnt_calc(spec->link_freq_hz, timerClkHz);
    uint8_t ctrl5 = cam_csiphy_ctrl5_mask(spec->num_lanes, spec->data_lanes);

    wr32(base, CSIPHY_CMN_CTRL(5), ctrl5);
    wr32(base, CSIPHY_CMN_CTRL(6), CSIPHY_CMN_CTRL6_PWRDN_B);
    wr32(base, CSIPHY_CMN_CTRL(7), 0x02u);
    wr32(base, CSIPHY_CMN_CTRL(0), 0x00u);

    for (unsigned i = 0; i < CAM_CSIPHY_SM8250_REG_COUNT; ++i) {
        const struct cam_csiphy_reg_entry *e = &cam_csiphy_sm8250_regs[i];
        if (e->param_type == CAM_CSIPHY_DNP) continue;
        uint32_t val = (e->param_type == CAM_CSIPHY_SETTLE_LOW) ? settleCnt : e->data;
        wr32(base, e->offset, val);
    }

    // Mask all CSIPHY interrupts until frame streaming is enabled
    for (uint32_t r = 11u; r < 22u; ++r) {
        wr32(base, CSIPHY_CMN_CTRL(r), 0u);
    }
}

// ---- CSID Gen2 (`csid480` / `csid-lite480`) helpers (camss-csid-gen2.c) ----
bool csidResetAndConfigRdi0(uintptr_t base, int isLite, const struct cam_sensor_spec *spec) {
    wr32(base, CSID_TOP_IRQ_CLEAR, 1u);
    wr32(base, CSID_IRQ_CMD, 1u);
    wr32(base, CSID_TOP_IRQ_MASK, 1u);
    wr32(base, CSID_IRQ_CMD, 1u);
    wr32(base, CSID_RST_STROBES, CSID_RST_STROBES_PRESERVE);

    bool rstDone = false;
    for (uint32_t i = 0; i < kPollLimit; ++i) {
        uint32_t st = rd32(base, CSID_TOP_IRQ_STATUS);
        if (st & 1u) {
            wr32(base, CSID_TOP_IRQ_CLEAR, st);
            wr32(base, CSID_IRQ_CMD, 1u);
            rstDone = true;
            break;
        }
    }
    if (!rstDone) return false;

    uint32_t rdi0 = cam_csid_rdi_cfg0_off(isLite, 0u);
    wr32(base, rdi0, cam_csid_rdi_cfg0_val(0u, MIPI_CSI2_DT_RAW10, 0u, 0));
    wr32(base, cam_csid_rdi_cfg1_off(isLite, 0u), 2u); // TIMESTAMP_STB_POST_IRQ
    wr32(base, rdi0 + 0x0Cu, 0u); // FRM_DROP_PATTERN
    wr32(base, rdi0 + 0x10u, 1u); // FRM_DROP_PERIOD
    wr32(base, rdi0 + 0x14u, 0u); // IRQ_SUBSAMPLE_PATTERN
    wr32(base, rdi0 + 0x18u, 1u); // IRQ_SUBSAMPLE_PERIOD
    wr32(base, rdi0 + 0x24u, 0u); // RPP_PIX_DROP_PATTERN
    wr32(base, rdi0 + 0x28u, 1u); // RPP_PIX_DROP_PERIOD
    wr32(base, rdi0 + 0x2Cu, 0u); // RPP_LINE_DROP_PATTERN
    wr32(base, rdi0 + 0x30u, 1u); // RPP_LINE_DROP_PERIOD
    wr32(base, cam_csid_rdi_ctrl_off(isLite, 0u), 0u);

    wr32(base, CSID_CSI2_RX_CFG0,
         cam_csid_rx_cfg0_val(spec->num_lanes, spec->lane_assign, spec->csiphy_id, 0));
    wr32(base, CSID_CSI2_RX_CFG1, (1u << 0) | (1u << 6)); // ECC_CORRECTION_EN | MISR_EN
    return true;
}

// ---- VFE 480 (`vfe480` / `vfe-lite480`) helpers (camss-vfe-480.c) ----
bool vfeResetAndArmRdi0(uintptr_t base, int isLite, const struct cam_sensor_spec *spec) {
    uint32_t ackBit = cam_vfe_irq0_reset_ack(isLite);
    wr32(base, cam_vfe_irq_mask0_off(isLite), ackBit);
    wr32(base, cam_vfe_global_reset_off(isLite), cam_vfe_global_reset_val(isLite));

    bool rstDone = false;
    for (uint32_t i = 0; i < kPollLimit; ++i) {
        uint32_t st = rd32(base, cam_vfe_irq_status0_off(isLite));
        if (st & ackBit) {
            wr32(base, cam_vfe_irq_clear0_off(isLite), st);
            wr32(base, cam_vfe_irq_cmd_off(isLite), 1u);
            rstDone = true;
            break;
        }
    }
    if (!rstDone) return false;

    uint8_t wm = cam_vfe_rdi_wm(isLite, 0u);
    uint32_t busBase = cam_vfe_bus_base(isLite);
    uint32_t stride = cam_vfe_raw10_stride(spec->full_width);
    uint32_t frameBytes = stride * spec->full_height;

    wr32(base, busBase + 0x08u, 0x03FFFFFFu); // WM_CGC_OVERRIDE_ALL
    wr32(base, busBase + 0xDCu, 0x0u);        // WM_TEST_BUS_CTRL
    wr32(base, cam_vfe_bus_wm_off(isLite, wm, VFE_WM_F_FRAME_INCR), frameBytes);
    wr32(base, cam_vfe_bus_wm_off(isLite, wm, VFE_WM_F_BURST_LIMIT), 0xFu);
    wr32(base, cam_vfe_bus_wm_off(isLite, wm, VFE_WM_F_IMAGE_CFG_0), VFE480_WM_DEFAULT_WIDTH);
    wr32(base, cam_vfe_bus_wm_off(isLite, wm, VFE_WM_F_IMAGE_CFG_2), stride);
    wr32(base, cam_vfe_bus_wm_off(isLite, wm, VFE_WM_F_PACKER_CFG), 0u);
    wr32(base, cam_vfe_bus_wm_off(isLite, wm, VFE_WM_F_FDROP_PERIOD), 0u);
    wr32(base, cam_vfe_bus_wm_off(isLite, wm, VFE_WM_F_FDROP_PATTERN), 1u);
    wr32(base, cam_vfe_bus_wm_off(isLite, wm, VFE_WM_F_IRQ_SUB_PERIOD), 0u);
    wr32(base, cam_vfe_bus_wm_off(isLite, wm, VFE_WM_F_IRQ_SUB_PATTERN), 1u);
    // Keep WM disabled (bit 0 = 0) until a valid DMA frame buffer is queued at Stage 4
    wr32(base, cam_vfe_bus_wm_off(isLite, wm, VFE_WM_F_CFG),
         (VFE480_WM_MODE_MIPI_RAW << 16));
    return true;
}

uint32_t smmuRdCb(void *ctx, unsigned off) {
    return rd32(reinterpret_cast<uintptr_t>(ctx), off);
}
void smmuWrCb(void *ctx, unsigned off, uint32_t val) {
    wr32(reinterpret_cast<uintptr_t>(ctx), off, val);
}

void dryRunValidateSmmuStreams(void) {
    if (!mapRegion(CAM_APPS_SMMU_PHYS, CAM_APPS_SMMU_SIZE, gCam.smmu)) return;
    struct smmu_io io = { reinterpret_cast<void *>(gCam.smmu.va), smmuRdCb, smmuWrCb };
    uint32_t ok = 0u;
    for (unsigned i = 0; i < CAM_SMMU_IFE_SID_COUNT; ++i) {
        struct smmu_plan p = smmu_plan_bypass(&io, cam_smmu_ife_sids[i], 0x90000000ULL, 0x02000000ULL);
        if (!p.error) ++ok;
    }
    gCam.smmuValidCount = ok;
}

int runStage1(void) {
    if (!mapRegion(CAM_GCC_PHYS, CAM_GCC_SIZE, gCam.gcc) ||
        !mapRegion(CAM_TLMM_NORTH_PHYS, CAM_TLMM_TILE_SIZE, gCam.tlmmNorth) ||
        !mapRegion(CAM_CAMCC_PHYS, CAM_CAMCC_SIZE, gCam.camcc)) {
        return -1;
    }
    // GCC_CAMERA_AHB clocks camcc's registers; Linux keeps it on for good. Nothing of camcc is read before it runs.
    if (!enableCbcr(gCam.gcc.va, GCC_CAMERA_AHB_CBCR)) return -2;
    uint32_t gccAhb = rd32(gCam.gcc.va, GCC_CAMERA_AHB_CBCR);
    uint32_t titanGdsc = rd32(gCam.camcc.va, CAMCC_TITAN_TOP_GDSCR);
    gCam.titanGdscBefore = titanGdsc;

    // Only touch CCI MMIO in Stage 1 if both GCC_CAMERA_AHB and TITAN_TOP_GDSC are already active.
    if (((gccAhb & CAMCC_CBCR_CLK_OFF) == 0u) && (titanGdsc & CAMCC_GDSCR_PWR_ON)) {
        if (mapRegion(CAM_CCI0_PHYS, CAM_CCI_SIZE, gCam.cci0)) {
            gCam.cci0Ver = rd32(gCam.cci0.va, CCI_HW_VERSION);
        }
        if (mapRegion(CAM_CCI1_PHYS, CAM_CCI_SIZE, gCam.cci1)) {
            gCam.cci1Ver = rd32(gCam.cci1.va, CCI_HW_VERSION);
        }
    }
    pipa_camera_stage_done = 1u;
    updateRow("snap");
    return 0;
}

// ---- stage 2: CameraProbe.h on the real registers ----
struct cam_probe_result gProbe;

uintptr_t camVa(uint64_t pa) {
    const struct {uint64_t pa, size; Region &region;} windows[] = {
        {CAM_GCC_PHYS, CAM_GCC_SIZE, gCam.gcc}, {CAM_CAMCC_PHYS, CAM_CAMCC_SIZE, gCam.camcc},
        {CAM_TLMM_NORTH_PHYS, CAM_TLMM_TILE_SIZE, gCam.tlmmNorth}, {CAM_CCI0_PHYS, CAM_CCI_SIZE, gCam.cci0}, {CAM_CCI1_PHYS, CAM_CCI_SIZE, gCam.cci1},
        {CAM_CSIPHY1_PHYS, CAM_CSIPHY1_SIZE, gCam.csiphy1}, {CAM_CSIPHY4_PHYS, CAM_CSIPHY4_SIZE, gCam.csiphy4}, {CAM_IFE_PAGE, CAM_IFE_PAGE_SIZE, gCam.ifePage},
        {CAM_APPS_SMMU_PHYS, CAM_APPS_SMMU_SIZE, gCam.smmu}, {CAM_REFGEN_PHYS, 0x1000, gCam.refgen},
    };
    for (const auto &w : windows) if (w.region.va && pa >= w.pa && pa < w.pa + w.size) return w.region.va + static_cast<uintptr_t>(pa - w.pa);
    panic("PipaCamera: %llx", static_cast<unsigned long long>(pa));
}
uint32_t ioRd(void *, uint64_t pa) {return rd32(camVa(pa), 0);}
void ioWr(void *, uint64_t pa, uint32_t v) {wr32(camVa(pa), 0, v);}
void ioDelay(void *, unsigned us) {if (us >= 1000) IOSleep((us + 999) / 1000); else IODelay(us);}

// One supply on, through active TCS 0 of apps_rsc DRV2 (the audio and sensor DSPs use TCS 1, Wi-Fi TCS 0 once at its start; PipaWifiPcie.cpp
// rpmhVoteVreg is the pattern). Unlike there the TCS's interrupt stays disabled: PipaAdsp.cpp's handler of that line clears TCS 1 only, so TCS
// 0's would never go away. The three commands' own status says when they are done.
int ioRail(void *, const char *name, uint32_t mv) {
    static uintptr_t db, rsc;
    if (!db) db = static_cast<uintptr_t>(ml_io_map(GPB_CMD_DB_BASE, GPB_CMD_DB_BYTES));
    if (!rsc) rsc = static_cast<uintptr_t>(ml_io_map(0x18220000, 0x10000));
    if (!db || !rsc) return -1;
    gpb_cmd_db_entry e = {};
    if (gpb_cmd_db_find(reinterpret_cast<const uint8_t *>(db), GPB_CMD_DB_BYTES, name, &e) || !e.address) return -2;
    constexpr uint32_t kTcs = 0xd00, kControl = 0x14, kIdle = 0x18, kEnable = 0x1c, kMsg = 0x30, kAddr = 0x34, kData = 0x38, kStatus = 0x3c, kCmd = 20;
    const uint32_t config = rd32(rsc, 0x0c);
    if (((config >> 12) & 0x3f) < 2 || ((config >> 27) & 0x1f) < 3) return -3;
    bool idle = false;
    for (unsigned i = 0; i < 1000 && !idle; ++i) {idle = rd32(rsc, kTcs + kIdle) != 0; if (!idle) IODelay(10);}
    if (!idle || (rd32(rsc, kTcs) & 1u)) return -4;                        // somebody is using TCS 0
    const uint32_t regs[3] = {e.address + 0, e.address + 8, e.address + 4}; // voltage, mode, enable
    const uint32_t data[3] = {mv & 0x1fff, 7, 1};                           // mode 7: PMIC5 high power
    wr32(rsc, kTcs + kEnable, 0);
    for (unsigned c = 0; c < 3; ++c) {
        wr32(rsc, kTcs + kMsg + kCmd * c, 8u | 1u << 16 | 1u << 8);          // length 8, write, response required
        wr32(rsc, kTcs + kAddr + kCmd * c, regs[c]);
        wr32(rsc, kTcs + kData + kCmd * c, data[c]);
    }
    wr32(rsc, kTcs + kEnable, 7);
    uint32_t control = rd32(rsc, kTcs + kControl);
    control &= ~(1u << 24); wr32(rsc, kTcs + kControl, control);
    control &= ~(1u << 16); wr32(rsc, kTcs + kControl, control);
    wr32(rsc, kTcs + kControl, 1u << 16);
    wr32(rsc, kTcs + kControl, 1u << 16 | 1u << 24);
    IODelay(100);
    bool done = false;
    for (unsigned i = 0; i < 2000 && !done; ++i) {
        done = rd32(rsc, kTcs + kIdle) != 0;
        for (unsigned c = 0; c < 3; ++c) done = done && (rd32(rsc, kTcs + kStatus + kCmd * c) & 1u << 16);
        if (!done) IODelay(5);
    }
    IOLog("PipaCamera: %s @%x %u mV %s (status %x %x %x)\n", name, e.address, mv, done ? "on" : "NO ANSWER", rd32(rsc, kTcs + kStatus),
          rd32(rsc, kTcs + kStatus + kCmd), rd32(rsc, kTcs + kStatus + 2 * kCmd));
    wr32(rsc, kTcs + 0x08, 1);
    wr32(rsc, kTcs + kEnable, 0);
    return done ? 0 : -5;
}

int runStage2(bool scan) {
    if (!mapRegion(CAM_CCI0_PHYS, CAM_CCI_SIZE, gCam.cci0) || !mapRegion(CAM_CCI1_PHYS, CAM_CCI_SIZE, gCam.cci1)) return -10;
    const struct cam_io io = {nullptr, ioRd, ioWr, ioDelay, ioRail};
    const int rc = cam_probe_sensors(&io, scan, &gProbe);
    gCam.cci0Ver = gProbe.cci_version[0];
    gCam.cci1Ver = gProbe.cci_version[1];
    for (unsigned s = 0; s < CAM_SENSOR_COUNT; ++s) {
        const unsigned a = gProbe.rc[s][0] == 0 && gProbe.id[s][0] == pipa_camera_sensors[s].chip_id_expected ? 0 : gProbe.rc[s][1] == 0 ? 1 : 0;
        (s ? pipa_camera_front_chip_id : pipa_camera_rear_chip_id) = gProbe.id[s][a];
        (s ? gCam.frontAddrFound : gCam.rearAddrFound) = gProbe.rc[s][a] ? 0 : a ? pipa_camera_sensors[s].i2c_addr_alt : pipa_camera_sensors[s].i2c_addr;
        IOLog("PipaCamera: %s %s: rc %d/%d id %x/%x\n", pipa_camera_sensors[s].name, gProbe.found[s] ? "FOUND" : "not found", gProbe.rc[s][0],
              gProbe.rc[s][1], gProbe.id[s][0], gProbe.id[s][1]);
    }
    if (rc) return -10 + gProbe.step;                                        // -11 to -17: CameraProbe.h step 1 to 7
    pipa_camera_stage_done = 2u;
    updateRow("cci");
    return 0;
}

// ---- one frame: CameraCapture.h on the real registers ----
struct cam_capture_result gShot;
struct cam_stream gLive;
IOLock *gLiveLock = nullptr;
void *gLivePart = nullptr;                                                   // the reader's copy buffer, 64 KiB, kept once allocated
uint64_t liveNow(void *) {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000;}
void liveLock(void *, int on) {if (on) IOLockLock(gLiveLock); else IOLockUnlock(gLiveLock);}

int runCapture(int what, struct cam_stream *live = nullptr) {
#ifdef PIPA_CAMERA_HAVE_TABLES
    if (&vm_first_phys && &vm_last_phys && CAM_FRAME_PA + CAM_FRAME_SIZE > vm_first_phys && CAM_FRAME_PA < vm_last_phys) return -40;   // XNU's own memory
    if (!mapRegion(CAM_CCI0_PHYS, CAM_CCI_SIZE, gCam.cci0) || !mapRegion(CAM_CCI1_PHYS, CAM_CCI_SIZE, gCam.cci1) ||
        !mapRegion(CAM_CSIPHY1_PHYS, CAM_CSIPHY1_SIZE, gCam.csiphy1) || !mapRegion(CAM_CSIPHY4_PHYS, CAM_CSIPHY4_SIZE, gCam.csiphy4) ||
        !mapRegion(CAM_IFE_PAGE, CAM_IFE_PAGE_SIZE, gCam.ifePage) || !mapRegion(CAM_APPS_SMMU_PHYS, CAM_APPS_SMMU_SIZE, gCam.smmu) ||
        !mapRegion(CAM_REFGEN_PHYS, 0x1000, gCam.refgen) || !mapRegion(CAM_FRAME_PA, CAM_FRAME_SIZE, gCam.frame, kIOMapWriteCombineCache)) return -41;
    const unsigned source = what == 8 ? CAM_SOURCE_GENERATOR : what == 5 || what == 7 || what == 21 ? CAM_SENSOR_FRONT : CAM_SENSOR_REAR_WIDE;
    const struct cam_io io = {nullptr, ioRd, ioWr, ioDelay, ioRail};
    const struct cam_frame_mem memory = {reinterpret_cast<volatile uint8_t *>(gCam.frame.va), CAM_FRAME_PA, CAM_FRAME_SIZE};
    const int rc = cam_capture(&io, &memory, cam_sensor_tables, source, what == 4 || what == 6 || what == 10 || what == 12 || what >= 20 ? 2 : 0, what == 6 || what == 7,
                              what == 10 || what == 11 || what == 20 ? 2 : what == 12 ? 1 : 0, live, &gShot);
    const struct cam_capture_result &r = gShot;
    IOLog("PipaCamera: frame source %u %ux%u stride %u lanes %u id %x step %d detail %x valid %d pll %x refgen %x csid %x ife %x\n", r.source, r.width, r.height,
          r.stride, r.lanes, r.id, r.step, r.detail, r.valid, r.pll, r.refgen, r.csid_version, r.ife_version);
    for (unsigned i = 0; i < r.attempts; ++i) {
        const struct cam_attempt &a = r.attempt[i];
        IOLog("PipaCamera: try %u settle %u ms %u rx %x packets %u ecc %x crc %u long %x short %x rdi %x ife %x bus %x phy %x\n", i, a.settle, a.ms, a.rx, a.packets,
              a.ecc, a.crc, a.long_packet, a.short_packet, a.rdi, a.ife, a.bus, a.phy);
    }
    IOLog("PipaCamera: smmu bank %u masked %x exact %x refused %x fault %x; written %u of %u mean %u (%u-%u) clipped %u sites %u %u %u %u exposure %u gain %u ae %u/%u\n",
          r.smmu_bank, r.smmu_masked, r.smmu_exact, r.smmu_refused, r.smmu_fault, r.written, r.expected, r.mean, r.lowest, r.highest, r.clipped, r.site[0],
          r.site[1], r.site[2], r.site[3], r.coarse, r.gain, r.ae_state, r.ae_frames);
    if (r.focus_state) {
        char list[160] = "";
        for (unsigned i = 0, n = 0; i < r.focus_count && n < sizeof list - 16; ++i) n += snprintf(list + n, sizeof list - n, " %u:%u", r.focus_at[i], r.focus_score[i]);
        IOLog("PipaCamera: focus state %u best %u of%s\n", r.focus_state, r.focus_best, list);
    }
    if (live) {
        const unsigned ms = static_cast<unsigned>((live->last_us - live->first_us) / 1000);
        IOLog("PipaCamera: live state %d frames %u in %u ms bad %u starved %u worst gap %u us crc %u exposure %u gain %u changes %u mean %u ife %x address %x %x %x %x buffers of %x\n",
              live->state, live->frames, ms, live->bad, live->starved, live->worst_gap_us, live->crc, r.coarse, r.gain, live->exposure_changes, r.mean, live->ife, live->status[0],
              live->status[1], live->status[2], live->status[3], live->bytes);
    }
    if (rc) return -50 + gShot.step;                                         // -51 to -59: CameraCapture.h step 1 to 9
    pipa_camera_stage_done = 3u;
    return 0;
#else
    (void)what;
    return -42;                                                              // built without CameraSensorTables.h
#endif
}

int runStage3(void) {
    if (!mapRegion(CAM_CSIPHY1_PHYS, CAM_CSIPHY1_SIZE, gCam.csiphy1) ||
        !mapRegion(CAM_CSIPHY4_PHYS, CAM_CSIPHY4_SIZE, gCam.csiphy4) ||
        !mapRegion(CAM_CSID0_PHYS, CAM_CSID_SIZE, gCam.csid0) ||
        !mapRegion(CAM_CSID2_PHYS, CAM_CSID_SIZE, gCam.csid2) ||
        !mapRegion(CAM_VFE0_PHYS, CAM_VFE0_SIZE, gCam.vfe0) ||
        !mapRegion(CAM_VFE_LITE0_PHYS, CAM_VFE_LITE_SIZE, gCam.vfeLite0)) {
        return -20;
    }

    if (!enableGdsc(gCam.camcc.va, CAMCC_IFE_0_GDSCR)) {
        return -21;
    }

    // Bring up CSIPHY1/4 + CSID0/2 + VFE0/VFE_LITE0 clocks (safe 19.2 MHz TCXO root for bring-up)
    (void)configRcgTcxo(gCam.camcc.va, CAMCC_CPHY_RX_RCG);
    (void)configRcgTcxo(gCam.camcc.va, CAMCC_CSI1PHYTIMER_RCG);
    (void)configRcgTcxo(gCam.camcc.va, CAMCC_CSI4PHYTIMER_RCG);
    (void)configRcgTcxo(gCam.camcc.va, CAMCC_IFE_0_RCG);
    (void)configRcgTcxo(gCam.camcc.va, CAMCC_IFE_0_CSID_RCG);
    (void)configRcgTcxo(gCam.camcc.va, CAMCC_IFE_LITE_RCG);
    (void)configRcgTcxo(gCam.camcc.va, CAMCC_IFE_LITE_CSID_RCG);

    if (!enableCbcr(gCam.camcc.va, CAMCC_CSIPHY1_CBCR) ||
        !enableCbcr(gCam.camcc.va, CAMCC_CSI1PHYTIMER_CBCR) ||
        !enableCbcr(gCam.camcc.va, CAMCC_CSIPHY4_CBCR) ||
        !enableCbcr(gCam.camcc.va, CAMCC_CSI4PHYTIMER_CBCR) ||
        !enableCbcr(gCam.camcc.va, CAMCC_IFE_0_AHB_CBCR) ||
        !enableCbcr(gCam.camcc.va, CAMCC_IFE_0_AXI_CBCR) ||
        !enableCbcr(gCam.camcc.va, CAMCC_IFE_0_CBCR) ||
        !enableCbcr(gCam.camcc.va, CAMCC_IFE_0_CSID_CBCR) ||
        !enableCbcr(gCam.camcc.va, CAMCC_IFE_0_CPHY_RX_CBCR) ||
        !enableCbcr(gCam.camcc.va, CAMCC_IFE_0_AREG_CBCR) ||
        !enableCbcr(gCam.camcc.va, CAMCC_IFE_LITE_AHB_CBCR) ||
        !enableCbcr(gCam.camcc.va, CAMCC_IFE_LITE_AXI_CBCR) ||
        !enableCbcr(gCam.camcc.va, CAMCC_IFE_LITE_CBCR) ||
        !enableCbcr(gCam.camcc.va, CAMCC_IFE_LITE_CSID_CBCR) ||
        !enableCbcr(gCam.camcc.va, CAMCC_IFE_LITE_CPHY_RX_CBCR)) {
        return -22;
    }

    // Read CSIPHY1 / CSIPHY4 3PH HW revisions and program SM8250 D-PHY lane sequences
    pipa_camera_csiphy1_ver = csiphyReadVersion(gCam.csiphy1.va);
    pipa_camera_csiphy4_ver = csiphyReadVersion(gCam.csiphy4.va);
    csiphyConfigureSm8250(gCam.csiphy1.va, &pipa_camera_sensors[CAM_SENSOR_REAR_WIDE], 19200000u);
    csiphyConfigureSm8250(gCam.csiphy4.va, &pipa_camera_sensors[CAM_SENSOR_FRONT], 19200000u);

    // Read CSID0/CSID2 & VFE0/VFE_LITE0 HW revisions and configure RDI0 RAW10 pipelines
    pipa_camera_csid0_ver = rd32(gCam.csid0.va, CSID_HW_VERSION);
    gCam.csid2Ver         = rd32(gCam.csid2.va, CSID_HW_VERSION);
    pipa_camera_vfe0_ver  = rd32(gCam.vfe0.va, VFE480_HW_VERSION);
    gCam.vfeLite0Ver      = rd32(gCam.vfeLite0.va, VFE480_HW_VERSION);

    if (!csidResetAndConfigRdi0(gCam.csid0.va, 0, &pipa_camera_sensors[CAM_SENSOR_REAR_WIDE]) ||
        !csidResetAndConfigRdi0(gCam.csid2.va, 1, &pipa_camera_sensors[CAM_SENSOR_FRONT])) {
        return -23;
    }
    if (!vfeResetAndArmRdi0(gCam.vfe0.va, 0, &pipa_camera_sensors[CAM_SENSOR_REAR_WIDE]) ||
        !vfeResetAndArmRdi0(gCam.vfeLite0.va, 1, &pipa_camera_sensors[CAM_SENSOR_FRONT])) {
        return -24;
    }

    dryRunValidateSmmuStreams();
    pipa_camera_stage_done = 3u;
    updateRow("camss");
    return 0;
}

} // namespace

// ---- IOKit PipaCamera IOService & PipaCameraUserClient ----
OSDefineMetaClassAndStructors(PipaCamera, IOService)
OSDefineMetaClassAndStructors(PipaCameraUserClient, IOUserClient)

bool PipaCamera::start(IOService *provider) {
    if (provider && !IOService::start(provider)) return false;
    setName("PipaCamera");
    publishTelemetry();
    registerService();
    return true;
}

void PipaCamera::stop(IOService *provider) {
    if (provider) IOService::stop(provider);
}

void PipaCamera::publishTelemetry(void) {
    setProperty("RearSensor", pipa_camera_sensors[CAM_SENSOR_REAR_WIDE].compatible);
    setProperty("FrontSensor", pipa_camera_sensors[CAM_SENSOR_FRONT].compatible);
    setProperty("RearChipID", static_cast<uint64_t>(pipa_camera_rear_chip_id), 32);
    setProperty("FrontChipID", static_cast<uint64_t>(pipa_camera_front_chip_id), 32);
    setProperty("RearI2CAddr", static_cast<uint64_t>(gCam.rearAddrFound), 32);
    setProperty("FrontI2CAddr", static_cast<uint64_t>(gCam.frontAddrFound), 32);
    setProperty("CSIPHY1Version", static_cast<uint64_t>(pipa_camera_csiphy1_ver), 32);
    setProperty("CSIPHY4Version", static_cast<uint64_t>(pipa_camera_csiphy4_ver), 32);
    setProperty("CSID0Version", static_cast<uint64_t>(pipa_camera_csid0_ver), 32);
    setProperty("VFE0Version", static_cast<uint64_t>(pipa_camera_vfe0_ver), 32);
    setProperty("SMMUStreamsValid", static_cast<uint64_t>(gCam.smmuValidCount), 32);
    setProperty("ActiveSensor", static_cast<uint64_t>(gCam.activeSensor), 32);
    setProperty("FramesReceived", static_cast<uint64_t>(pipa_camera_frames_rx), 32);
    setProperty("StageDone", static_cast<uint64_t>(pipa_camera_stage_done), 32);
}

IOReturn PipaCamera::newUserClient(task_t owningTask, void *securityID, UInt32 type,
                                   OSDictionary *properties, IOUserClient **handler) {
    if (!handler) return kIOReturnBadArgument;
    PipaCameraUserClient *client = OSTypeAlloc(PipaCameraUserClient);
    if (!client) return kIOReturnNoMemory;
    if (!client->initWithTask(owningTask, securityID, type, properties) ||
        !client->attach(this) ||
        !client->start(this)) {
        client->release();
        return kIOReturnError;
    }
    *handler = client;
    return kIOReturnSuccess;
}

bool PipaCameraUserClient::initWithTask(task_t owningTask, void *securityToken, UInt32 type,
                                        OSDictionary *properties) {
    if (!IOUserClient::initWithTask(owningTask, securityToken, type, properties)) return false;
    fOwner = nullptr;
    fTask = owningTask;
    return true;
}

bool PipaCameraUserClient::start(IOService *provider) {
    fOwner = OSDynamicCast(PipaCamera, provider);
    if (!fOwner) return false;
    return IOUserClient::start(provider);
}

void PipaCameraUserClient::stop(IOService *provider) {
    fOwner = nullptr;
    IOUserClient::stop(provider);
}

IOReturn PipaCameraUserClient::clientClose(void) {
    terminate();
    return kIOReturnSuccess;
}

IOReturn PipaCameraUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                                              IOExternalMethodDispatch *dispatch, OSObject *target,
                                              void *reference) {
    (void)dispatch;
    (void)target;
    (void)reference;
    if (!fOwner || !args) return kIOReturnNotReady;

    switch (selector) {
    case PIPA_CAM_UC_GET_INFO:
        if (args->scalarOutputCount < 6u) return kIOReturnBadArgument;
        args->scalarOutput[0] = pipa_camera_stage_done;
        args->scalarOutput[1] = pipa_camera_rear_chip_id;
        args->scalarOutput[2] = pipa_camera_front_chip_id;
        args->scalarOutput[3] = gCam.activeSensor;
        args->scalarOutput[4] = pipa_camera_sensors[gCam.activeSensor].full_width;
        args->scalarOutput[5] = pipa_camera_sensors[gCam.activeSensor].full_height;
        return kIOReturnSuccess;

    case PIPA_CAM_UC_SELECT:
        if (args->scalarInputCount < 1u) return kIOReturnBadArgument;
        return (pipa_camera_select_sensor(static_cast<uint32_t>(args->scalarInput[0])) == 0)
             ? kIOReturnSuccess : kIOReturnBadArgument;

    case PIPA_CAM_UC_SET_STREAM: {
        if (args->scalarInputCount < 2u) return kIOReturnBadArgument;
        uint32_t sid = static_cast<uint32_t>(args->scalarInput[0]);
        bool en = args->scalarInput[1] != 0ULL;
        if (sid >= CAM_SENSOR_COUNT || pipa_camera_stage_done < 3u) return kIOReturnBadArgument;
        IOLockLock(gCam.lock);
        gCam.streaming[sid] = en;
        uintptr_t vfeBase = (sid == CAM_SENSOR_REAR_WIDE) ? gCam.vfe0.va : gCam.vfeLite0.va;
        int isLite = pipa_camera_sensors[sid].vfe_is_lite;
        uint8_t wm = cam_vfe_rdi_wm(isLite, 0u);
        uint32_t wmCfg = (VFE480_WM_MODE_MIPI_RAW << 16) | (en ? 1u : 0u);
        if (vfeBase) {
            wr32(vfeBase, cam_vfe_bus_wm_off(isLite, wm, VFE_WM_F_CFG), wmCfg);
            if (en) wr32(vfeBase, cam_vfe_reg_update_off(isLite), cam_vfe_reg_update_rdi_bit(isLite, 0u));
        }
        IOLockUnlock(gCam.lock);
        fOwner->publishTelemetry();
        return kIOReturnSuccess;
    }

    case PIPA_CAM_UC_ENQUEUE_BUF:
        if (args->scalarInputCount < 3u) return kIOReturnBadArgument;
        return (pipa_camera_submit_frame_buf(static_cast<uint32_t>(args->scalarInput[0]),
                                             args->scalarInput[1],
                                             static_cast<uint32_t>(args->scalarInput[2])) == 0)
             ? kIOReturnSuccess : kIOReturnNoSpace;

    case PIPA_CAM_UC_DEQUEUE_BUF: {
        if (args->scalarInputCount < 1u || args->scalarOutputCount < 4u) return kIOReturnBadArgument;
        struct cam_frame_desc desc;
        if (pipa_camera_dequeue_frame(static_cast<uint32_t>(args->scalarInput[0]), &desc) != 0) {
            return kIOReturnUnderrun;
        }
        args->scalarOutput[0] = desc.phys_addr;
        args->scalarOutput[1] = desc.size_bytes;
        args->scalarOutput[2] = desc.seq;
        args->scalarOutput[3] = desc.timestamp_ns;
        return kIOReturnSuccess;
    }

    case PIPA_CAM_UC_GET_STATS: {
        if (args->scalarInputCount < 1u || args->scalarOutputCount < 4u) return kIOReturnBadArgument;
        uint32_t sid = static_cast<uint32_t>(args->scalarInput[0]);
        if (sid >= CAM_SENSOR_COUNT) return kIOReturnBadArgument;
        IOLockLock(gCam.lock);
        args->scalarOutput[0] = gCam.rings[sid].count;
        args->scalarOutput[1] = gCam.rings[sid].next_seq;
        args->scalarOutput[2] = gCam.rings[sid].dropped;
        args->scalarOutput[3] = gCam.streaming[sid] ? 1ULL : 0ULL;
        IOLockUnlock(gCam.lock);
        return kIOReturnSuccess;
    }

    default:
        return kIOReturnUnsupported;
    }
}

extern "C" int pipa_camera_select_sensor(uint32_t sensor_id) {
    if (sensor_id >= CAM_SENSOR_COUNT || !gCam.lock) return -1;
    IOLockLock(gCam.lock);
    gCam.activeSensor = sensor_id;
    IOLockUnlock(gCam.lock);
    if (gService) gService->publishTelemetry();
    return 0;
}

extern "C" int pipa_camera_submit_frame_buf(uint32_t sensor_id, uint64_t phys_addr, uint32_t size_bytes) {
    if (sensor_id >= CAM_SENSOR_COUNT || pipa_camera_stage_done < 4u || !gCam.lock) return -1;
    const struct cam_sensor_spec *spec = &pipa_camera_sensors[sensor_id];
    uint32_t stride = cam_vfe_raw10_stride(spec->full_width);
    if (size_bytes < stride * spec->full_height) return -2;

    struct cam_frame_desc desc = {
        phys_addr,
        mach_absolute_time(),
        size_bytes,
        stride,
        spec->full_width,
        spec->full_height,
        0u,
        static_cast<uint16_t>(sensor_id),
        0u,
    };

    IOLockLock(gCam.lock);
    int rc = cam_frame_ring_enqueue(&gCam.rings[sensor_id], &desc);
    if (rc == 0) {
        uintptr_t vfeBase = (sensor_id == CAM_SENSOR_REAR_WIDE) ? gCam.vfe0.va : gCam.vfeLite0.va;
        int isLite = spec->vfe_is_lite;
        uint8_t wm = cam_vfe_rdi_wm(isLite, 0u);
        if (vfeBase && (phys_addr <= 0xFFFFFFFFULL)) {
            wr32(vfeBase, cam_vfe_bus_wm_off(isLite, wm, VFE_WM_F_IMAGE_ADDR),
                 static_cast<uint32_t>(phys_addr));
            wr32(vfeBase, cam_vfe_reg_update_off(isLite), cam_vfe_reg_update_rdi_bit(isLite, 0u));
        }
        pipa_camera_frames_rx = pipa_camera_frames_rx + 1U;
    }
    IOLockUnlock(gCam.lock);
    if (gService) gService->publishTelemetry();
    return rc;
}

extern "C" int pipa_camera_dequeue_frame(uint32_t sensor_id, struct cam_frame_desc *out_desc) {
    if (sensor_id >= CAM_SENSOR_COUNT || !out_desc || !gCam.lock) return -1;
    IOLockLock(gCam.lock);
    int rc = cam_frame_ring_dequeue(&gCam.rings[sensor_id], out_desc);
    IOLockUnlock(gCam.lock);
    return rc;
}

// kern.pipa_camera (PipaProf.c, root only): 1 reads clock and power state, 2 reads both sensors' chip IDs, 3 also scans both buses, 4 to 9 take one frame.
static volatile uint32_t gCameraBusy;
static bool cameraClaim(void) {
    uint32_t none = 0;
    return __atomic_compare_exchange_n(&gCameraBusy, &none, 1, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}
// Commands 20 (rear 2104x1560) and 21 (front 1920x1080): continuous frames from a thread of their own, until command 22, an error, or ten seconds
// without a reader of kern.pipa_camera_live. The camera stays claimed all that time.
static void liveThread(void *what, wait_result_t) {
    int rc = runStage1();
    if (!rc) rc = runCapture(static_cast<int>(reinterpret_cast<uintptr_t>(what)), &gLive);
    pipa_camera_error = rc;
    IOLockLock(gLiveLock);
    if (gLive.state == CAM_STREAM_STARTING || rc) gLive.state = CAM_STREAM_FAILED;
    gLive.latest = -1;
    IOLockUnlock(gLiveLock);
    IOLog("PipaCamera: live ended: %d\n", rc);
    while (gLive.held >= 0) IOSleep(1);                                      // a reader still copies: no new capture into its buffer
    __atomic_store_n(&gCameraBusy, 0, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}
static int liveStart(int what) {
    if ((!gLiveLock && !(gLiveLock = IOLockAlloc())) || (!gLivePart && !(gLivePart = IOMallocAligned(65536, 16)))) {
        __atomic_store_n(&gCameraBusy, 0, __ATOMIC_RELEASE);
        return 12;
    }
    IOLockLock(gLiveLock);
    bzero(&gLive, sizeof gLive);
    gLive.now_us = liveNow; gLive.lock = liveLock; gLive.latest = gLive.held = -1; gLive.state = CAM_STREAM_STARTING;
    IOLockUnlock(gLiveLock);
    thread_t thread = nullptr;
    if (kernel_thread_start(liveThread, reinterpret_cast<void *>(static_cast<uintptr_t>(what)), &thread) != KERN_SUCCESS) {
        gLive.state = CAM_STREAM_FAILED;
        __atomic_store_n(&gCameraBusy, 0, __ATOMIC_RELEASE);
        return 12;
    }
    thread_deallocate(thread);
    return 0;
}
// The reader (PipaProf.c, one at a time): begin fills the header and, with hold, takes the newest frame until end. Returns its bytes, 0 when there is none.
extern "C" unsigned long pipa_camera_live_begin(struct pipa_camera_live_header *h, int hold) {
    bzero(h, sizeof *h);
    h->magic = PIPA_CAMERA_LIVE_MAGIC;
    if (!gLiveLock) return 0;
    int b;
    if (hold) b = cam_stream_hold(&gLive);
    else {IOLockLock(gLiveLock); b = gLive.state == CAM_STREAM_RUNNING ? gLive.latest : -1; gLive.read_us = liveNow(nullptr); IOLockUnlock(gLiveLock);}
    const struct cam_capture_result &r = gShot;
    h->state = gLive.state; h->source = r.source; h->width = r.width; h->height = r.height; h->stride = r.stride; h->frames = gLive.frames; h->bad = gLive.bad;
    h->starved = gLive.starved; h->worst_gap_us = gLive.worst_gap_us; h->exposure_changes = gLive.exposure_changes; h->coarse = r.coarse; h->gain = r.gain; h->mean = r.mean;
    for (unsigned i = 0; i < 4; ++i) h->site[i] = r.site[i];
    h->focus_state = r.focus_state; h->focus_best = r.focus_best; h->crc = gLive.crc; h->now_us = liveNow(nullptr); h->first_us = gLive.first_us; h->last_us = gLive.last_us;
    h->bayer = r.source == CAM_SENSOR_FRONT;
    if (b < 0) return 0;
    h->seq = gLive.seqs[b]; h->time_us = gLive.stamps[b];
    return static_cast<unsigned long>(r.stride) * r.height;
}
extern "C" void pipa_camera_live_copy(void *to, unsigned long at, unsigned long size) {
    const int b = gLive.held;
    if (b < 0 || !gCam.frame.va) {bzero(to, size); return;}
    const volatile uint64_t *from = reinterpret_cast<volatile uint64_t *>(gCam.frame.va + static_cast<uintptr_t>(gLive.bytes) * static_cast<unsigned>(b) + at);
    uint64_t *out = static_cast<uint64_t *>(to);
    for (unsigned long i = 0; i + 2 <= size / 8; i += 2) {
        uint64_t x, y;
        __asm__ volatile("ldp %0, %1, [%2]" : "=r"(x), "=r"(y) : "r"(from + i));          // pairs: the mapping is uncached
        out[i] = x; out[i + 1] = y;
    }
}
extern "C" void *pipa_camera_live_part(void) {return gLivePart;}
extern "C" void pipa_camera_live_end(void) {cam_stream_release(&gLive);}
extern "C" int pipa_camera_command(int what) {
    if (what == 22) {gLive.stop = 1; return 0;}
    if (what < 1 || (what > 12 && what != 20 && what != 21)) return 22;
    if (!cameraClaim()) return 16;
    if (what >= 20) {
        pipa_camera_stage_req = static_cast<uint32_t>(what);
        pipa_camera_stage_done = 0;
        IOLog("PipaCamera: command %d\n", what);
        return liveStart(what);
    }
    pipa_camera_stage_req = static_cast<uint32_t>(what);
    pipa_camera_stage_done = 0;
    IOLog("PipaCamera: command %d\n", what);
    int rc = runStage1();
    if (!rc && what > 1) rc = what > 3 ? runCapture(what) : runStage2(what == 3);
    pipa_camera_error = rc;
    updateRow(rc ? "failed" : "command");
    IOLog("PipaCamera: command %d: %d\n", what, rc);
    __atomic_store_n(&gCameraBusy, 0, __ATOMIC_RELEASE);
    return rc ? 5 : 0;
}
// kern.pipa_camera_frame: the last frame, packed RAW10. Returns its size; with a buffer also copies [at, at + size) (word reads: the mapping is uncached).
extern "C" unsigned long pipa_camera_frame(void *to, unsigned long at, unsigned long size) {
    const unsigned long total = gShot.valid && gCam.frame.va ? static_cast<unsigned long>(gShot.stride) * gShot.height : 0;
    if (!to) return total;
    if (at >= total || size > total - at || (at | size) & 7 || !cameraClaim()) return 0;
    for (unsigned long i = 0; i < size; i += 8)
        *reinterpret_cast<uint64_t *>(static_cast<char *>(to) + i) = *reinterpret_cast<volatile uint64_t *>(gCam.frame.va + at + i);
    __atomic_store_n(&gCameraBusy, 0, __ATOMIC_RELEASE);
    return size;
}
extern "C" void pipa_camera_text(char *text, unsigned long size) {
    if (pipa_camera_stage_req > 3) {
        const struct cam_capture_result &r = gShot;
        const struct cam_attempt &a = r.attempt[r.attempts ? r.attempts - 1 : 0];
        snprintf(text, size, "done %u/%u error %d step %d detail %x valid %d width %u height %u stride %u source %u id %x tries %u settle %u rx %x packets %u ecc %x crc %u "
                 "bus %x phy %x smmu %x/%x/%x fault %x written %u of %u mean %u low %u high %u sites %u %u %u %u exposure %u gain %u ae %u focus %u at %u", pipa_camera_stage_done,
                 pipa_camera_stage_req, pipa_camera_error, r.step, r.detail, r.valid, r.width, r.height, r.stride, r.source, r.id, r.attempts, a.settle, a.rx, a.packets, a.ecc,
                 a.crc, a.bus, a.phy, r.smmu_masked, r.smmu_exact, r.smmu_refused, r.smmu_fault, r.written, r.expected, r.mean, r.lowest, r.highest, r.site[0], r.site[1],
                 r.site[2], r.site[3], r.coarse, r.gain, r.ae_state, r.focus_state, r.focus_best);
        return;
    }
    const struct cam_probe_result &p = gProbe;
    snprintf(text, size, "done %u/%u error %d step %d detail %x gdsc %x->%x cci %x %x irq %x | rear %s rc %d %d id %x %x | front %s rc %d %d id %x %x | "
             "scan %d rear %08x %08x %08x %08x front %08x %08x %08x %08x", pipa_camera_stage_done, pipa_camera_stage_req, pipa_camera_error, p.step, p.detail,
             gCam.titanGdscBefore, p.gdscr, gCam.cci0Ver, gCam.cci1Ver, p.last_irq, p.found[0] ? "FOUND" : "-", p.rc[0][0], p.rc[0][1], p.id[0][0], p.id[0][1],
             p.found[1] ? "FOUND" : "-", p.rc[1][0], p.rc[1][1], p.id[1][0], p.id[1][1], p.scanned, p.seen[0][0], p.seen[0][1], p.seen[0][2], p.seen[0][3],
             p.seen[1][0], p.seen[1][1], p.seen[1][2], p.seen[1][3]);
}

extern "C" void pipa_camera_probe(void) {
    uint32_t req = 0u;
    PE_parse_boot_argn("pipa-camera", &req, sizeof req);
    pipa_camera_stage_req = req;
    if (req == 0u) return;

    if (!gCam.lock) gCam.lock = IOLockAlloc();
    for (unsigned s = 0; s < CAM_SENSOR_COUNT; ++s) {
        cam_frame_ring_init(&gCam.rings[s]);
    }

    int rc = runStage1();
    if (rc != 0) { pipa_camera_error = rc; updateRow("s1fail"); return; }
    if (req < 2u) return;

    rc = runStage2(false);
    if (rc != 0) { pipa_camera_error = rc; updateRow("s2fail"); return; }
    if (req < 3u) return;

    rc = runStage3();
    if (rc != 0) { pipa_camera_error = rc; updateRow("s3fail"); return; }
    if (req < 4u) return;

    if (!gService) {
        gService = OSTypeAlloc(PipaCamera);
        if (!gService || !gService->init() || !gService->start(nullptr)) {
            if (gService) { gService->release(); gService = nullptr; }
            pipa_camera_error = -30;
            updateRow("s4fail");
            return;
        }
    } else {
        gService->publishTelemetry();
    }
    pipa_camera_stage_done = 4u;
    updateRow("ready");
}
