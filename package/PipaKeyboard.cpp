// SPDX-License-Identifier: BSD-2-Clause-Patent
// Default-off staged bring-up of Xiaomi Pad 6 (pipa, SM8250) Official Magnetic Keyboard (nanosic,803 on i2c2 @ 0x4c).
// Boot argument: `pipa-kbd=<1..4>`:
//   1  read-only GCC/TLMM/Hall snapshot
//   2  RPMh ldoc4/ldoc10 + GCC wrap0/s2 clocks + TLMM pinmux + Nanosic reset/wakeup + GENI I2C init
//   3  Nanosic 803 read-version handshake (66-byte cmd -> 68-byte response)
//   4  live keyboard + touchpad event loop publishing standard HID reports via PipaKeyboardHid (IOHIDDevice) and sink
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#ifdef PIPA_KBD_HAVE_MACOS27_HID_ABI
#include "OriginalHidDeviceMacABI.h"
#include <mach/kmod.h>
#else
#include <IOKit/hid/IOHIDDevice.h>
#endif
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/c++/OSSharedPtr.h>
#include <libkern/c++/OSString.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
#include "GpuPowerBoard.h"
#include "KeyboardBoard.h"
#include "PipaMultitouch.h"
#include "PipaKeyboard.h"

extern uint64_t ml_io_map(uint64_t phys_addr, uint64_t size);
#ifdef PIPA_KBD_HAVE_MACOS27_HID_ABI
extern kmod_info_t g_kernel_kmod_info;
kern_return_t OSKextLoadKextWithIdentifier(const char *identifier);
void pipa_keyboard_static_init(void) __asm__("__GLOBAL__sub_I_PipaKeyboard.cpp");
#endif

char native_kbd_rows[4][120];
volatile uint32_t native_kbd_stage_req;
volatile uint32_t native_kbd_stage_done;
volatile int native_kbd_error;
volatile uint32_t native_kbd_packets;
volatile uint32_t native_kbd_key_reports;
volatile uint32_t native_kbd_tp_reports;
// pipa: live diagnostics for kern.pipa_kbd (read-only). [0] rising edges seen, [1] reads made, [2] reads while the line stayed high after a read,
// [3] read failures, [4] keyboard, [5] touchpad, [6] consumer, [7] other kinds, [8] malformed, [9] touchpad frames that gave a mouse report,
// [10] longest gap between two passes of the loop (ms), [11] consumer reports sent.
volatile uint32_t pipa_kbd_tpcount[4];   // touchpad frames by number of fingers, [0]..[3]
volatile uint32_t pipa_kbd_taps[3];
volatile uint32_t pipa_kbd_mtstat[8];   // multitouch path: [0] pad reports, [1] frames sent, [2] frames refused, [3] contacts retired by the jump rule, [4] palms lifted, [5] child trackpad started, [6] releases by timeout, [7] pad reports with 2+ fingers
extern volatile int pipa_kbd_mt, pipa_kbd_noflipy, pipa_kbd_hold_ms;
extern void pipa_lag_note(unsigned kind, int x, int y) __attribute__((weak_import));   // PipaProf.c, kern.pipa_lag: 11 pad report, 12 repeated, 13 released by us
volatile uint32_t pipa_kbd_swipes[4];   // three-finger swipes sent: up, down, left, right   // [0] one-finger taps, [1] two-finger taps, [2] frames with a button set
volatile uint32_t pipa_kbd_diag[16];   // [12] mouse sub-packets (ID 2) sent, [13] unknown sub-packet types, [14] idle frames, [15] frames with 2+ sub-packets
volatile uint8_t pipa_kbd_lastraw[3][24];   // the last three packets that were not keyboard keys (first 24 bytes), newest at [0]
extern "C" int pipa_kbd_report(char *buf, size_t n)
{
    int w = snprintf(buf, n, "stage %u err %d pkts %u key %u tp %u | edges %u reads %u more %u fail %u | kbd %u tp %u cons %u other %u bad %u mouse %u gap %u ms cons-sent %u mouse2 %u unk %u idle %u multi %u |",
                     native_kbd_stage_done, native_kbd_error, native_kbd_packets, native_kbd_key_reports, native_kbd_tp_reports,
                     pipa_kbd_diag[0], pipa_kbd_diag[1], pipa_kbd_diag[2], pipa_kbd_diag[3], pipa_kbd_diag[4], pipa_kbd_diag[5],
                     pipa_kbd_diag[6], pipa_kbd_diag[7], pipa_kbd_diag[8], pipa_kbd_diag[9], pipa_kbd_diag[10], pipa_kbd_diag[11], pipa_kbd_diag[12], pipa_kbd_diag[13], pipa_kbd_diag[14], pipa_kbd_diag[15]);
    w += snprintf(buf + w, n - (size_t)w, " fingers 0:%u 1:%u 2:%u 3:%u taps %u/%u btn-frames %u swipes %u/%u/%u/%u |", pipa_kbd_tpcount[0], pipa_kbd_tpcount[1], pipa_kbd_tpcount[2],
                  pipa_kbd_tpcount[3], pipa_kbd_taps[0], pipa_kbd_taps[1], pipa_kbd_taps[2], pipa_kbd_swipes[0], pipa_kbd_swipes[1], pipa_kbd_swipes[2], pipa_kbd_swipes[3]);
    w += snprintf(buf + w, n - (size_t)w, " | mt %d pad %u sent %u refused %u retired %u palm %u child %u timeout %u multi %u |", pipa_kbd_mt, pipa_kbd_mtstat[0], pipa_kbd_mtstat[1],
                  pipa_kbd_mtstat[2], pipa_kbd_mtstat[3], pipa_kbd_mtstat[4], pipa_kbd_mtstat[5], pipa_kbd_mtstat[6], pipa_kbd_mtstat[7]);
    for (unsigned k = 0; k < 3 && w > 0 && (size_t)w + 60 < n; ++k) {
        w += snprintf(buf + w, n - (size_t)w, " raw%u", k);
        for (unsigned i = 0; i < 16; ++i) w += snprintf(buf + w, n - (size_t)w, " %02x", pipa_kbd_lastraw[k][i]);
    }
    return w;
}
}

namespace {

struct Region {
    OSSharedPtr<IOMemoryMap> keep;
    uintptr_t va = 0;
};

bool mapRegion(uint64_t phys, uint64_t len, Region &r) {
    IODeviceMemory *mem = IODeviceMemory::withRange(phys, len);
    if (!mem) return false;
    r.keep = OSSharedPtr<IOMemoryMap>(mem->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
    mem->release();
    r.va = r.keep ? static_cast<uintptr_t>(r.keep->getVirtualAddress()) : 0;
    return r.va != 0;
}

inline uint32_t rd32(uintptr_t base, uint32_t off) {
    return *reinterpret_cast<volatile uint32_t *>(base + off);
}

inline void wr32(uintptr_t base, uint32_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(base + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

uint64_t nowMs() {
    uint64_t absT = 0, ns = 0;
    clock_get_uptime(&absT);
    absolutetime_to_nanoseconds(absT, &ns);
    return ns / 1000000ULL;
}

} // namespace

// Combined HID descriptor: Report ID 1 = Boot Keyboard (8B payload), Report ID 4 = Relative Pointer + Wheel (4B payload).
static const uint8_t kKbdHidDescriptor[] = {
    // Xiaomi's own report descriptors (MiCode Xiaomi_Kernel_OpenSource, branch pipa-t-oss, drivers/input/keyboard/nanosic_driver_v2/
    // nano_input.h): the MCU's sub-packets are complete input reports whose first byte is the report ID, so they are passed on as they are.
    // Report ID 5: keyboard (modifiers, reserved, 6 keys; LED output)
    0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x85, 0x05,
    0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x81, 0x03,
    0x95, 0x05, 0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03, 0x91, 0x01,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x26, 0xa4, 0x00, 0x05, 0x07, 0x19, 0x00, 0x2a, 0xa4, 0x00, 0x81, 0x00,
    0xc0,
    // Report ID 6: consumer control (one 16-bit usage)
    0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x85, 0x06,
    0x15, 0x00, 0x26, 0x80, 0x03, 0x19, 0x00, 0x2a, 0x80, 0x03, 0x75, 0x10, 0x95, 0x01, 0x81, 0x00,
    0xc0,
    // Report ID 2: mouse (5 buttons, 16-bit X, Y, wheel)
    0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, 0x02, 0x09, 0x01, 0xa1, 0x00,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x05, 0x15, 0x00, 0x25, 0x01, 0x95, 0x05, 0x75, 0x01, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x03, 0x81, 0x01,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38, 0x16, 0x00, 0x80, 0x26, 0xff, 0x7f, 0x75, 0x10, 0x95, 0x03, 0x81, 0x06,
    0xc0, 0xc0,
    // Report ID 4: relative mouse + scroll wheel, synthesized by this driver from the touchpad's finger frames (ID 0x19)
    0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, 0x04,
    0x09, 0x01, 0xa1, 0x00,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x02, 0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x02, 0x81, 0x02,
    0x75, 0x06, 0x95, 0x01, 0x81, 0x03,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38,
    0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x03, 0x81, 0x06,
    0xc0, 0xc0,
};

class PipaKeyboardHid : public IOHIDDevice {
    OSDeclareDefaultStructors(PipaKeyboardHid)
public:
    OSString *newTransportString() const override { return OSString::withCString("I2C"); }
    OSString *newManufacturerString() const override { return OSString::withCString("Xiaomi/Nanosic"); }
    OSString *newProductString() const override { return OSString::withCString("Xiaomi Pad 6 Magnetic Keyboard"); }
    OSNumber *newVendorIDNumber() const override { return OSNumber::withNumber(0x2717u, 32); }
    OSNumber *newProductIDNumber() const override { return OSNumber::withNumber(0x0803u, 32); }
    IOReturn newReportDescriptor(IOMemoryDescriptor **out) const override {
        if (!out) return kIOReturnBadArgument;
        *out = IOBufferMemoryDescriptor::withBytes(kKbdHidDescriptor, sizeof kKbdHidDescriptor, kIODirectionNone);
        return *out ? kIOReturnSuccess : kIOReturnNoMemory;
    }
    IOReturn setReport(IOMemoryDescriptor *report, IOHIDReportType reportType, IOOptionBits options) override {
        (void)options;
        if (reportType == kIOHIDReportTypeOutput && report && report->getLength() >= 1u) {
            uint8_t leds[2] = {};
            report->readBytes(0, leds, report->getLength() >= 2u ? 2u : 1u);
            uint8_t ledByte = (report->getLength() >= 2u && (leds[0] == 5u || leds[0] == 1u)) ? leds[1] : leds[0];
            pipa_keyboard_set_caps_led((ledByte & 0x02u) != 0u);
        }
        return kIOReturnSuccess;
    }
    void dispatchReport(const uint8_t *bytes, size_t len) {
        IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withBytes(bytes, len, kIODirectionNone);
        if (!buf) return;
        handleReport(buf, kIOHIDReportTypeInput, 0);
        buf->release();
    }
};

OSDefineMetaClassAndStructors(PipaKeyboardHid, IOHIDDevice)

// The pad as an Apple multitouch trackpad (ported from UniXNU-sheng KeyboardCover.cpp, ShengTrackpadCover, same licence): a second HID
// device ("FIFO" transport, vendor and product 0, Built-In) that Apple's AppleTopCaseDriverV2 "Mac MTP MT" personality binds to
// AppleMultitouchTrackpadHIDEventDriver, which then does pointer, scroll, tap, click, pinch, rotate and the multi-finger gestures itself.
// It reads six static feature reports at start (family, sensor geometry, ...) and takes MTCompactV7 frames (report 0x31) from
// pipa_mt_report. Feature D9 is pipa's pad (92.2 x 54.4 mm assumed, raw unit 0.02 mm).
static const uint8_t kTpHidDescriptor[] = {
    0x05, 0x01, 0x09, 0x02, 0xa1, 0x01,
    0x85, 0x02, 0x09, 0x01, 0xa1, 0x00,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x01, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x01, 0x81, 0x02,
    0x95, 0x07, 0x81, 0x03,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x02, 0x81, 0x06,
    0xc0, 0xc0,
    0x05, 0x0d, 0x09, 0x05, 0xa1, 0x01,
    0x85, 0x3f, 0x09, 0x54, 0x15, 0x00, 0x25, 0x0f, 0x75, 0x08, 0x95, 0x01, 0x81, 0x02,
    0xc0,
    0x06, 0x00, 0xff, 0x09, 0x0c, 0xa1, 0x01,
    0x15, 0x00, 0x26, 0xff, 0x00, 0x75, 0x08,
    0x85, 0x31, 0x09, 0x01, 0x95, 0x8f, 0x81, 0x02,
    0x85, 0xd1, 0x09, 0x01, 0x95, 0x01, 0xb1, 0x02,
    0x85, 0xd3, 0x09, 0x01, 0x95, 0x0e, 0xb1, 0x02,
    0x85, 0xd9, 0x09, 0x01, 0x95, 0x10, 0xb1, 0x02,
    0x85, 0xd0, 0x09, 0x01, 0x95, 0x0f, 0xb1, 0x02,
    0x85, 0xa1, 0x09, 0x01, 0x95, 0x06, 0xb1, 0x02,
    0x85, 0x7f, 0x09, 0x01, 0x95, 0x02, 0xb1, 0x02,
    0xc0,
};
static const uint8_t kTpFeatureD1[] = {0xd1, 0x6e};
static const uint8_t kTpFeatureD3[] = {0xd3, 0x01, 18, 26, 0x07, 0x95, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00};
// Width 9220 (0x2404) and height 5440 (0x1540) in 0.01 mm; the range of the raw coordinates: x -2305..2305 (0xf6ff..0x0901), y -1360..1360
// (0xfab0..0x0550), in the order sheng's report has them (min x, min y, max x, max y).
static const uint8_t kTpFeatureD9[] = {
    0xd9,
    0x04, 0x24, 0x00, 0x00,
    0x40, 0x15, 0x00, 0x00,
    0xff, 0xf6,
    0xb0, 0xfa,
    0x01, 0x09,
    0x50, 0x05,
};
static const uint8_t kTpFeatureD0[] = {0xd0, 0x02, 0x01, 0x00, 0x10, 0x01, 0x00, 0x1a, 0x00, 0x02, 0x10, 0x02, 0x01, 0x0c, 0x02, 0x00};
static const uint8_t kTpFeatureA1[] = {0xa1, 0x00, 0x00, 0x04, 0x00, 0x00, 0x02};
static const uint8_t kTpFeature7F[] = {0x7f, 0x00, 0x00};

class PipaTrackpadHid : public IOHIDDevice {
    OSDeclareDefaultStructors(PipaTrackpadHid)
public:
    using IOHIDDevice::getReport;
    using IOHIDDevice::setReport;
    OSString *newTransportString() const override { return OSString::withCString("FIFO"); }
    OSString *newProductString() const override { return OSString::withCString("Apple Internal Keyboard / Trackpad"); }
    OSNumber *newVendorIDNumber() const override { return OSNumber::withNumber(0ULL, 32); }
    OSNumber *newProductIDNumber() const override { return OSNumber::withNumber(0ULL, 32); }
    IOReturn newReportDescriptor(IOMemoryDescriptor **out) const override {
        if (!out) return kIOReturnBadArgument;
        *out = IOBufferMemoryDescriptor::withBytes(kTpHidDescriptor, sizeof kTpHidDescriptor, kIODirectionNone);
        return *out ? kIOReturnSuccess : kIOReturnNoMemory;
    }
    IOReturn getReport(IOMemoryDescriptor *report, IOHIDReportType type, IOOptionBits options) override {
        if (!report || type != kIOHIDReportTypeFeature) return kIOReturnUnsupported;
        const uint8_t *bytes = nullptr;
        IOByteCount total = 0;
        switch (static_cast<uint8_t>(options & 0xff)) {
        case 0xd1: bytes = kTpFeatureD1; total = sizeof kTpFeatureD1; break;
        case 0xd3: bytes = kTpFeatureD3; total = sizeof kTpFeatureD3; break;
        case 0xd9: bytes = kTpFeatureD9; total = sizeof kTpFeatureD9; break;
        case 0xd0: bytes = kTpFeatureD0; total = sizeof kTpFeatureD0; break;
        case 0xa1: bytes = kTpFeatureA1; total = sizeof kTpFeatureA1; break;
        case 0x7f: bytes = kTpFeature7F; total = sizeof kTpFeature7F; break;
        default: return kIOReturnUnsupported;
        }
        if (IOBufferMemoryDescriptor *buf = OSDynamicCast(IOBufferMemoryDescriptor, report)) {
            if (buf->getCapacity() < total) return kIOReturnNoSpace;
            buf->setLength(total);
        } else if (report->getLength() < total) {
            return kIOReturnNoSpace;
        }
        return report->writeBytes(0, bytes, total) == total ? kIOReturnSuccess : kIOReturnNoSpace;
    }
    IOReturn setReport(IOMemoryDescriptor *report, IOHIDReportType type, IOOptionBits) override {
        if (!report || (type != kIOHIDReportTypeOutput && type != kIOHIDReportTypeFeature)) return kIOReturnUnsupported;
        return kIOReturnSuccess;
    }
    bool start(IOService *provider) override {
        if (!setProperty("Built-In", true)) return false;
        return IOHIDDevice::start(provider);
    }
    IOReturn dispatchReport(const uint8_t *bytes, size_t len) {
        IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withBytes(bytes, len, kIODirectionNone);
        if (!buf) return kIOReturnNoMemory;
        const IOReturn r = handleReport(buf, kIOHIDReportTypeInput, 0);
        buf->release();
        return r;
    }
};

OSDefineMetaClassAndStructors(PipaTrackpadHid, IOHIDDevice)

extern "C" volatile int pipa_kbd_scroll_units, pipa_kbd_scroll_max, pipa_kbd_tap_ms, pipa_kbd_swipe_units, pipa_kbd_idle_ms;   // PipaProf.c: kern.pipa_kbd_*

namespace {

inline void pipa_mtstat_palms(unsigned n) { pipa_kbd_mtstat[4] = pipa_kbd_mtstat[4] + n; }

struct KbdState {
    Region gcc, tlmm, se;
    PipaKeyboardHid *hid = nullptr;
    PipaTrackpadHid *tpHid = nullptr;
    struct pipa_mt mt = {};
    bool mtActive = false;
    IOLock *i2cLock = nullptr;
    uint32_t gccVote = 0, s2Cbcr = 0, fwRev = 0;
    uint32_t hallN = 0, hallS = 0, statusPin = 0;
    uint8_t verRsp[16] = {};
    uint32_t vregsVoted = 0;
    bool busReady = false;
    kbd_tp_tracker tp = {};
};

KbdState gKbd;
pipa_kbd_report_sink_fn volatile gSink = nullptr;
void *volatile gSinkCtx = nullptr;

// Vote RPMh VRM regulator via CMD-DB + apps_rsc DRV2 (same sequence verified on pipa in GpuProbe.cpp).
int rpmhVoteVreg(volatile uint32_t *drv, uint32_t baseAddr, uint32_t mv) {
    auto r = [&](uint32_t off) -> uint32_t { return drv[off / 4u]; };
    auto w = [&](uint32_t off, uint32_t v) { drv[off / 4u] = v; __asm__ volatile("dsb sy" ::: "memory"); };
    constexpr uint32_t kTcsBase = 0xd00u, kTcsStride = 672u, kCmdStride = 20u;
    auto tcs = [&](unsigned id, uint32_t reg) -> uint32_t { return kTcsBase + kTcsStride * id + reg; };
    unsigned id = 0;
    for (; id < 2u; ++id) if (r(tcs(id, 0x18u))) break;
    if (id == 2u) return -1;
    const uint32_t addrs[3] = { baseAddr + 0x0u, baseAddr + 0x8u, baseAddr + 0x4u };
    const uint32_t datas[3] = { mv & 0x1fffu, 7u, 1u }; // PMIC5 HPM = 7, enable = 1
    w(tcs(id, 0x1cu), 0u);
    w(kTcsBase + 0x00u, r(kTcsBase + 0x00u) | (1u << id));
    for (unsigned c = 0; c < 3u; ++c) {
        w(tcs(id, 0x30u) + kCmdStride * c, 8u | (1u << 16) | (1u << 8));
        w(tcs(id, 0x34u) + kCmdStride * c, addrs[c]);
        w(tcs(id, 0x38u) + kCmdStride * c, datas[c]);
    }
    w(tcs(id, 0x1cu), 0x7u);
    uint32_t ctrl = r(tcs(id, 0x14u));
    ctrl &= ~(1u << 24); w(tcs(id, 0x14u), ctrl);
    ctrl &= ~(1u << 16); w(tcs(id, 0x14u), ctrl);
    w(tcs(id, 0x14u), 1u << 16);
    w(tcs(id, 0x14u), (1u << 16) | (1u << 24));
    unsigned polls = 0;
    for (; polls < 2000u && !(r(kTcsBase + 0x04u) & (1u << id)); ++polls) IODelay(5u);
    w(kTcsBase + 0x08u, 1u << id);
    w(tcs(id, 0x1cu), 0u);
    w(kTcsBase + 0x00u, r(kTcsBase + 0x00u) & ~(1u << id));
    return polls < 2000u ? 0 : -2;
}

unsigned enableKbdRegulators() {
    uint64_t dbVa = ml_io_map(KBD_CMD_DB_BASE, KBD_CMD_DB_SIZE);
    uint64_t rscVa = ml_io_map(KBD_RPMH_RSC_DRV2_BASE, KBD_RPMH_RSC_DRV2_SIZE);
    if (!dbVa || !rscVa) return 0u;
    const uint8_t *db = reinterpret_cast<const uint8_t *>(static_cast<uintptr_t>(dbVa));
    volatile uint32_t *drv = reinterpret_cast<volatile uint32_t *>(static_cast<uintptr_t>(rscVa));
    struct { const char *name; uint32_t mv; } rails[2] = {
        { KBD_VREG_1V8_NAME, KBD_VREG_1V8_MV },
        { KBD_VREG_3V3_NAME, KBD_VREG_3V3_MV },
    };
    unsigned ok = 0;
    for (unsigned i = 0; i < 2u; ++i) {
        gpb_cmd_db_entry e = {};
        if (gpb_cmd_db_find(db, KBD_CMD_DB_SIZE, rails[i].name, &e) == 0 && e.address) {
            if (rpmhVoteVreg(drv, e.address, rails[i].mv) == 0) ++ok;
        }
    }
    return ok;
}

void geniI2cInit(uintptr_t se) {
    wr32(se, KBD_GENI_FORCE_DEFAULT, 1u);
    wr32(se, KBD_GENI_DMA_MODE_EN, 0u);          // FIFO mode
    wr32(se, KBD_GENI_BYTE_GRAN, 0u);
    wr32(se, KBD_GENI_TX_PACKING_CFG0, KBD_GENI_PACKING_CFG0);
    wr32(se, KBD_GENI_TX_PACKING_CFG1, KBD_GENI_PACKING_CFG1);
    wr32(se, KBD_GENI_RX_PACKING_CFG0, KBD_GENI_PACKING_CFG0);
    wr32(se, KBD_GENI_RX_PACKING_CFG1, KBD_GENI_PACKING_CFG1);
    wr32(se, KBD_GENI_CLK_SEL, 0u);
    wr32(se, KBD_GENI_SER_M_CLK_CFG, KBD_GENI_SER_CLK_EN | (KBD_I2C_400K_CLK_DIV << 4));
    wr32(se, KBD_I2C_SCL_COUNTERS, KBD_I2C_400K_SCL_COUNTERS);
    wr32(se, KBD_GENI_OUTPUT_CTRL, 0x7fu);
    wr32(se, KBD_GENI_M_IRQ_CLEAR, 0xffffffffu);
}

int geniWaitDone(uintptr_t se) {
    for (unsigned i = 0; i < 10000u; ++i) {
        uint32_t st = rd32(se, KBD_GENI_M_IRQ_STATUS);
        if (st & KBD_GENI_M_I2C_ERR_MASK) {
            wr32(se, KBD_GENI_M_IRQ_CLEAR, st);
            wr32(se, KBD_GENI_M_CMD_CTRL, KBD_GENI_M_CMD_ABORT);
            return -5;
        }
        if (st & KBD_GENI_M_CMD_DONE) {
            wr32(se, KBD_GENI_M_IRQ_CLEAR, st);
            return 0;
        }
        IODelay(5u);
    }
    wr32(se, KBD_GENI_M_CMD_CTRL, KBD_GENI_M_CMD_CANCEL);
    return -110;
}

int geniI2cWrite(uintptr_t se, uint8_t addr7, const uint8_t *tx, size_t len, int stretch) {
    wr32(se, KBD_GENI_M_IRQ_CLEAR, 0xffffffffu);
    wr32(se, KBD_I2C_TX_TRANS_LEN, static_cast<uint32_t>(len));
    wr32(se, KBD_GENI_M_CMD0, kbd_geni_i2c_m_cmd(KBD_I2C_CMD_WRITE, addr7, stretch));
    size_t pos = 0;
    while (pos < len) {
        uint32_t w = 0;
        for (unsigned b = 0; b < 4u && pos < len; ++b, ++pos) w |= static_cast<uint32_t>(tx[pos]) << (b * 8u);
        unsigned guard = 0;
        while ((rd32(se, KBD_GENI_TX_FIFO_STATUS) & 0x0fffffffu) >= 14u && ++guard < 2000u) IODelay(2u);
        wr32(se, KBD_GENI_TX_FIFO0, w);
    }
    return geniWaitDone(se);
}

int geniI2cRead(uintptr_t se, uint8_t addr7, uint8_t *rx, size_t len) {
    wr32(se, KBD_GENI_M_IRQ_CLEAR, 0xffffffffu);
    wr32(se, KBD_I2C_RX_TRANS_LEN, static_cast<uint32_t>(len));
    wr32(se, KBD_GENI_M_CMD0, kbd_geni_i2c_m_cmd(KBD_I2C_CMD_READ, addr7, 0));
    size_t pos = 0;
    for (unsigned polls = 0; polls < 20000u; ++polls) {
        while (pos < len && (rd32(se, KBD_GENI_RX_FIFO_STATUS) & 0x0fffffffu) > 0u) {
            uint32_t w = rd32(se, KBD_GENI_RX_FIFO0);
            for (unsigned b = 0; b < 4u && pos < len; ++b, ++pos) rx[pos] = static_cast<uint8_t>((w >> (b * 8u)) & 0xffu);
        }
        uint32_t st = rd32(se, KBD_GENI_M_IRQ_STATUS);
        if (st & KBD_GENI_M_I2C_ERR_MASK) {
            wr32(se, KBD_GENI_M_IRQ_CLEAR, st);
            return -5;
        }
        if ((st & KBD_GENI_M_CMD_DONE) && pos >= len) {
            wr32(se, KBD_GENI_M_IRQ_CLEAR, st);
            return 0;
        }
        IODelay(5u);
    }
    return -110;
}

// Nanosic 803 I2C wire format (nanosic_803.c:201-257): reg prefix byte (0x00 for regmap version, or 0x4c for packets).
int nanosicWritePacket(uint8_t prefix, const uint8_t data[KBD_NANOSIC_WRITE_LEN]) {
    if (!gKbd.busReady || !gKbd.i2cLock) return -19;
    uint8_t frame[1u + KBD_NANOSIC_WRITE_LEN];
    frame[0] = prefix;
    memcpy(frame + 1u, data, KBD_NANOSIC_WRITE_LEN);
    IOLockLock(gKbd.i2cLock);
    int rc = geniI2cWrite(gKbd.se.va, KBD_I2C_ADDR, frame, sizeof frame, 0);
    IOLockUnlock(gKbd.i2cLock);
    return rc;
}

int nanosicReadPacket(uint8_t prefix, uint8_t out[KBD_NANOSIC_READ_LEN]) {
    if (!gKbd.busReady || !gKbd.i2cLock) return -19;
    IOLockLock(gKbd.i2cLock);
    int rc = geniI2cWrite(gKbd.se.va, KBD_I2C_ADDR, &prefix, 1u, 1);
    if (rc == 0) rc = geniI2cRead(gKbd.se.va, KBD_I2C_ADDR, out, KBD_NANOSIC_READ_LEN);
    IOLockUnlock(gKbd.i2cLock);
    return rc;
}

void resetAndWakeNanosic(uintptr_t tlmm) {
    // nanosic_803.c:448-458: reset/sleep/vdd low -> 100 ms -> vdd high -> 2 ms -> reset & sleep high.
    wr32(tlmm, kbd_tlmm_io_off(KBD_GPIO_RESET), 0u);
    wr32(tlmm, kbd_tlmm_io_off(KBD_GPIO_SLEEP), 0u);
    wr32(tlmm, kbd_tlmm_io_off(KBD_GPIO_VDD), 0u);
    IOSleep(100u);
    wr32(tlmm, kbd_tlmm_io_off(KBD_GPIO_VDD), KBD_TLMM_IO_OUT);
    IOSleep(2u);
    wr32(tlmm, kbd_tlmm_io_off(KBD_GPIO_RESET), KBD_TLMM_IO_OUT);
    wr32(tlmm, kbd_tlmm_io_off(KBD_GPIO_SLEEP), KBD_TLMM_IO_OUT);
    IOSleep(25u);

    // Wakeup check (nanosic_803.c:141-163): if IRQ pin stays low, pulse reset once more and allow 500 ms settle.
    if (!(rd32(tlmm, kbd_tlmm_io_off(KBD_GPIO_IRQ)) & KBD_TLMM_IO_IN)) {
        wr32(tlmm, kbd_tlmm_io_off(KBD_GPIO_RESET), 0u);
        IOSleep(100u);
        wr32(tlmm, kbd_tlmm_io_off(KBD_GPIO_RESET), KBD_TLMM_IO_OUT);
        IOSleep(500u);
    }
}

void emitReport(const uint8_t *bytes, size_t len) {
    if (gKbd.hid) gKbd.hid->dispatchReport(bytes, len);
    pipa_kbd_report_sink_fn sink = gSink;
    __asm__ volatile("dmb ish" ::: "memory");
    if (sink) sink(gSinkCtx, bytes, len);
}

// A tap: press and release of the left (one finger) or right (two fingers) button, a few ms apart so macOS sees both.
void sendTap(int kind) {
    kbd_hid_mouse_report down = {4u, (uint8_t)(kind == 2 ? 2u : 1u), 0, 0, 0}, up = {4u, 0u, 0, 0, 0};
    pipa_kbd_taps[kind == 2 ? 1 : 0] = pipa_kbd_taps[kind == 2 ? 1 : 0] + 1u;
    emitReport(reinterpret_cast<const uint8_t *>(&down), sizeof down);
    IOSleep(12u);
    emitReport(reinterpret_cast<const uint8_t *>(&up), sizeof up);
}

// A shortcut: Control plus one key, pressed and released a few ms apart.
void sendChord(uint8_t key) {
    const uint8_t down[9] = {5u, 0x01u, 0u, key, 0u, 0u, 0u, 0u, 0u}, up[9] = {5u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
    pipa_kbd_taps[2] = pipa_kbd_taps[2];
    emitReport(down, sizeof down);
    IOSleep(30u);
    emitReport(up, sizeof up);
}

void syncTunables() {
    gKbd.tp.cfg_scroll_units = pipa_kbd_scroll_units;
    gKbd.tp.cfg_scroll_max = pipa_kbd_scroll_max;
    gKbd.tp.cfg_tap_ms = pipa_kbd_tap_ms;
    gKbd.tp.cfg_swipe_units = pipa_kbd_swipe_units;
}

void formatRows(const char *status) {
    snprintf(native_kbd_rows[0], sizeof native_kbd_rows[0],
             "kbd req=%u done=%u err=%d %s | vote=%08x s2=%08x fw=%08x vregs=%u/2",
             native_kbd_stage_req, native_kbd_stage_done, native_kbd_error, status ? status : "",
             gKbd.gccVote, gKbd.s2Cbcr, gKbd.fwRev, gKbd.vregsVoted);
    snprintf(native_kbd_rows[1], sizeof native_kbd_rows[1],
             "kbd pins hallN=%u hallS=%u status=%u busReady=%d",
             gKbd.hallN, gKbd.hallS, gKbd.statusPin, gKbd.busReady ? 1 : 0);
    snprintf(native_kbd_rows[2], sizeof native_kbd_rows[2],
             "kbd ver %02x %02x %02x %02x %02x %02x %02x %02x",
             gKbd.verRsp[0], gKbd.verRsp[1], gKbd.verRsp[2], gKbd.verRsp[3],
             gKbd.verRsp[4], gKbd.verRsp[5], gKbd.verRsp[6], gKbd.verRsp[7]);
    snprintf(native_kbd_rows[3], sizeof native_kbd_rows[3],
             "kbd pkts=%u key_rep=%u tp_rep=%u hid=%d",
             native_kbd_packets, native_kbd_key_reports, native_kbd_tp_reports, gKbd.hid ? 1 : 0);
}

void kbdThread(void *, wait_result_t) {
    const unsigned req = native_kbd_stage_req;
    if (!mapRegion(KBD_GCC_BASE, KBD_GCC_SIZE, gKbd.gcc) ||
        !mapRegion(KBD_TLMM_BASE, 0x00c00000ULL, gKbd.tlmm) ||
        !mapRegion(KBD_SE_BASE, KBD_SE_SIZE, gKbd.se)) {
        native_kbd_error = -1;
        formatRows("mmio-map-failed");
        return;
    }

    // Stage 1: read-only snapshot.
    gKbd.gccVote   = rd32(gKbd.gcc.va, KBD_GCC_VOTE_ENABLE);
    gKbd.s2Cbcr    = rd32(gKbd.gcc.va, KBD_HALT_S2);
    gKbd.hallN     = rd32(gKbd.tlmm.va, kbd_tlmm_io_off(KBD_GPIO_HALL_N)) & KBD_TLMM_IO_IN;
    gKbd.hallS     = rd32(gKbd.tlmm.va, kbd_tlmm_io_off(KBD_GPIO_HALL_S)) & KBD_TLMM_IO_IN;
    gKbd.statusPin = rd32(gKbd.tlmm.va, kbd_tlmm_io_off(KBD_GPIO_STATUS)) & KBD_TLMM_IO_IN;
    native_kbd_stage_done = KBD_STAGE_SNAPSHOT;
    formatRows("stage1-snapshot");
    if (req < KBD_STAGE_POWER_BUS) return;

    // Stage 2: RPMh regulators + GCC wrap0/s2 clocks + TLMM pinmux + Nanosic reset/wakeup + GENI I2C init.
    gKbd.vregsVoted = enableKbdRegulators();
    wr32(gKbd.gcc.va, KBD_GCC_VOTE_ENABLE, rd32(gKbd.gcc.va, KBD_GCC_VOTE_ENABLE) | KBD_VOTE_ALL);
    for (unsigned i = 0; i < 1000u; ++i) {
        if ((rd32(gKbd.gcc.va, KBD_HALT_S2) & KBD_CBCR_CLK_OFF) == 0u) break;
        IODelay(1u);
    }
    gKbd.gccVote = rd32(gKbd.gcc.va, KBD_GCC_VOTE_ENABLE);
    gKbd.s2Cbcr  = rd32(gKbd.gcc.va, KBD_HALT_S2);
    if (gKbd.s2Cbcr & KBD_CBCR_CLK_OFF) {
        native_kbd_error = -2;
        formatRows("stage2-s2-clk-halted");
        return;
    }

    wr32(gKbd.tlmm.va, kbd_tlmm_ctl_off(KBD_GPIO_I2C_SDA), kbd_pin_cfg(KBD_PULL_NONE, KBD_FUNC_QUP2, KBD_DRIVE_2MA, 0));
    wr32(gKbd.tlmm.va, kbd_tlmm_ctl_off(KBD_GPIO_I2C_SCL), kbd_pin_cfg(KBD_PULL_NONE, KBD_FUNC_QUP2, KBD_DRIVE_2MA, 0));
    wr32(gKbd.tlmm.va, kbd_tlmm_ctl_off(KBD_GPIO_IRQ),     kbd_pin_cfg(KBD_PULL_NONE, KBD_FUNC_GPIO, KBD_DRIVE_2MA, 0));
    wr32(gKbd.tlmm.va, kbd_tlmm_ctl_off(KBD_GPIO_RESET),   kbd_pin_cfg(KBD_PULL_NONE, KBD_FUNC_GPIO, KBD_DRIVE_2MA, 1));
    wr32(gKbd.tlmm.va, kbd_tlmm_ctl_off(KBD_GPIO_SLEEP),   kbd_pin_cfg(KBD_PULL_DOWN, KBD_FUNC_GPIO, KBD_DRIVE_2MA, 1));
    wr32(gKbd.tlmm.va, kbd_tlmm_ctl_off(KBD_GPIO_VDD),     kbd_pin_cfg(KBD_PULL_NONE, KBD_FUNC_GPIO, KBD_DRIVE_2MA, 1));

    gKbd.fwRev = rd32(gKbd.se.va, KBD_GENI_FW_REVISION_RO);
    geniI2cInit(gKbd.se.va);
    gKbd.i2cLock = IOLockAlloc();
    if (!gKbd.i2cLock) {
        native_kbd_error = -12;
        formatRows("stage2-lock-failed");
        return;
    }
    resetAndWakeNanosic(gKbd.tlmm.va);
    gKbd.busReady = true;
    native_kbd_stage_done = KBD_STAGE_POWER_BUS;
    formatRows("stage2-bus-ready");
    if (req < KBD_STAGE_IDENTIFY) return;

    // Stage 3: Nanosic 803 read-version probe (nanosic_803.c:166-197).
    uint8_t cmd[KBD_NANOSIC_WRITE_LEN];
    uint8_t rsp[KBD_NANOSIC_READ_LEN];
    kbd_build_version_cmd(cmd);
    int rc = -1;
    for (unsigned attempt = 0; attempt < 5u; ++attempt) {
        rc = nanosicWritePacket(0x00u, cmd);
        if (rc == 0) {
            IOSleep(2u);
            rc = nanosicReadPacket(0x00u, rsp);
            if (rc == 0) break;
        }
        IOSleep(50u);
    }
    if (rc != 0) {
        native_kbd_error = rc;
        formatRows("stage3-version-nack");
        return;
    }
    memcpy(gKbd.verRsp, rsp, sizeof gKbd.verRsp);
    native_kbd_stage_done = KBD_STAGE_IDENTIFY;
    formatRows("stage3-nanosic-ok");
    if (req < KBD_STAGE_ACTIVE) return;

    // Stage 4: publish PipaKeyboardHid IOHIDDevice and run IRQ-polled packet loop with 75 ms touchpad release timer.
#ifdef PIPA_KBD_HAVE_MACOS27_HID_ABI
    (void)OSKextLoadKextWithIdentifier("com.apple.iokit.IOHIDFamily");
    void *modHandle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (modHandle) {
        pipa_keyboard_static_init();
        (void)OSMetaClass::postModLoad(modHandle);
    }
#endif
    // Child first, as in sheng's cover: the keyboard device does not depend on it, so a trackpad that does not start leaves the old mouse path.
    {
        PipaTrackpadHid *tp = new PipaTrackpadHid;
        if (tp && tp->init()) {
            IOService *plat = IOService::getPlatform();
            if (plat && tp->attach(plat) && tp->start(plat)) {
                tp->registerService();
                gKbd.tpHid = tp;
                pipa_kbd_mtstat[5] = 1;
            } else {
                tp->release();
            }
        } else if (tp) {
            tp->release();
        }
    }
    PipaKeyboardHid *hid = new PipaKeyboardHid;
    if (hid && hid->init()) {
        IOService *plat = IOService::getPlatform();
        if (plat && hid->attach(plat) && hid->start(plat)) {
            hid->registerService();
            gKbd.hid = hid;
        } else {
            hid->release();
        }
    } else if (hid) {
        hid->release();
    }
    native_kbd_stage_done = KBD_STAGE_ACTIVE;
    formatRows("stage4-running");

    uint64_t lastTpMs = 0, lastPass = 0, lastRepeat = 0;
    uint32_t prevIrq = rd32(gKbd.tlmm.va, kbd_tlmm_io_off(KBD_GPIO_IRQ)) & KBD_TLMM_IO_IN;
    bool justRead = false, idleFrame = false;
    for (;;) {
        // pipa: the line was only looked at for a rising edge, every 4 ms or more: on a loaded system a short pulse, or a second packet
        // that arrives while the line is still high after a read, was lost (dropped and stuck keys). Read whenever the line is high.
        const uint64_t passAt = nowMs();
        if (lastPass && passAt - lastPass > pipa_kbd_diag[10]) pipa_kbd_diag[10] = (uint32_t)(passAt - lastPass);
        lastPass = passAt;
        uint32_t irqNow = rd32(gKbd.tlmm.va, kbd_tlmm_io_off(KBD_GPIO_IRQ)) & KBD_TLMM_IO_IN;
        if (irqNow && !prevIrq) pipa_kbd_diag[0] = pipa_kbd_diag[0] + 1u;
        if (irqNow) {
            uint8_t pkt[KBD_NANOSIC_READ_LEN] = {};
            pipa_kbd_diag[1] = pipa_kbd_diag[1] + 1u;
            if (justRead) pipa_kbd_diag[2] = pipa_kbd_diag[2] + 1u;
            if (nanosicReadPacket(KBD_I2C_ADDR, pkt) == 0) {
                native_kbd_packets = native_kbd_packets + 1u;
                // Frame layout (Xiaomi's Nanosic_i2c_parse): 0x57, sequence, marker 0x39/0x4a/0x5b/0x6c (0 = nothing in it), then
                // sub-packets one after the other, each starting with its type = HID report ID: 5 keyboard (9 bytes), 6 consumer (5),
                // 2 mouse (8), 0x19 touchpad (21), 0x22 (16) and 0x23 (32) vendor, 0x24/0x26 vendor to the end of the frame.
                if (pkt[0] != 0x57u || pkt[2] == 0u) {
                    pipa_kbd_diag[pkt[0] == 0x57u ? 14 : 8] = pipa_kbd_diag[pkt[0] == 0x57u ? 14 : 8] + 1u;
                    idleFrame = true;
                } else if (pkt[2] != 0x39u && pkt[2] != 0x4au && pkt[2] != 0x5bu && pkt[2] != 0x6cu) {
                    pipa_kbd_diag[8] = pipa_kbd_diag[8] + 1u;
                } else {
                    unsigned at = 3, subs = 0;
                    while (at < sizeof pkt) {
                        const uint8_t type = pkt[at];
                        unsigned size = 0;
                        if (type == 0x05u) size = 9; else if (type == 0x06u) size = 5; else if (type == 0x02u) size = 8;
                        else if (type == 0x19u) size = 21; else if (type == 0x22u) size = 16; else if (type == 0x23u) size = 32;
                        if (size == 0 || at + size > sizeof pkt) {
                            if (size == 0 && type != 0x24u && type != 0x26u && type != 0u) pipa_kbd_diag[13] = pipa_kbd_diag[13] + 1u;
                            break;
                        }
                        subs++;
                        if (type == 0x05u) {
                            pipa_kbd_diag[4] = pipa_kbd_diag[4] + 1u;
                            emitReport(pkt + at, size);
                            native_kbd_key_reports = native_kbd_key_reports + 1u;
                        } else if (type == 0x06u) {
                            pipa_kbd_diag[6] = pipa_kbd_diag[6] + 1u;
                            emitReport(pkt + at, size);
                            pipa_kbd_diag[11] = pipa_kbd_diag[11] + 1u;
                        } else if (type == 0x02u) {
                            pipa_kbd_diag[12] = pipa_kbd_diag[12] + 1u;
                            memcpy((void *)pipa_kbd_lastraw[2], (const void *)pipa_kbd_lastraw[1], 24);
                            memcpy((void *)pipa_kbd_lastraw[1], (const void *)pipa_kbd_lastraw[0], 24);
                            memcpy((void *)pipa_kbd_lastraw[0], pkt + at, 8);
                            emitReport(pkt + at, size);
                        } else if (type == 0x19u) {
                            pipa_kbd_diag[5] = pipa_kbd_diag[5] + 1u;
                            // Our touchpad decoder works on a whole frame with the sub-packet at offset 3.
                            uint8_t one[KBD_NANOSIC_READ_LEN] = {};
                            memcpy(one, pkt, 3);
                            memcpy(one + 3, pkt + at, size);
                            if (gKbd.tpHid && pipa_kbd_mt && size == PIPA_MT_PAD_REPORT) {
                                // Apple multitouch path: the pad's report as it is, to the child trackpad as MTCompactV7 frames.
                                uint8_t padRep[PIPA_MT_PAD_REPORT];
                                pipa_mtstat_palms(pipa_mt_pad_report(pkt + at, padRep));
                                const uint32_t nowM = (uint32_t)nowMs();
                                lastTpMs = nowM;
                                if (&pipa_lag_note) {   // first and second contact: X | flags << 12, Y | buttons << 11 | count << 13
                                    const uint8_t *const q = pkt + at;
                                    pipa_lag_note(11, q[4] | q[5] << 8 | (q[2] & 15) << 12, q[6] | q[7] << 8 | (q[1] & 3) << 11 | (q[20] & 7) << 13);
                                    if (q[8]) pipa_lag_note(14, q[10] | q[11] << 8 | (q[8] & 15) << 12, q[12] | q[13] << 8);
                                }
                                pipa_kbd_mtstat[0] = pipa_kbd_mtstat[0] + 1u;
                                if (padRep[PIPA_MT_PAD_REPORT - 1] >= 2u) pipa_kbd_mtstat[7] = pipa_kbd_mtstat[7] + 1u;
                                pipa_kbd_tpcount[padRep[PIPA_MT_PAD_REPORT - 1] & 3u] = pipa_kbd_tpcount[padRep[PIPA_MT_PAD_REPORT - 1] & 3u] + 1u;
                                struct pipa_mt_batch batch;
                                const unsigned cnt = pipa_mt_report(&gKbd.mt, padRep, nowM, &batch);
                                for (unsigned b = 0; b < cnt; ++b) {
                                    if (gKbd.tpHid->dispatchReport(batch.data[b], batch.length[b]) == kIOReturnSuccess) pipa_kbd_mtstat[1] = pipa_kbd_mtstat[1] + 1u;
                                    else pipa_kbd_mtstat[2] = pipa_kbd_mtstat[2] + 1u;
                                }
                                pipa_kbd_mtstat[3] = gKbd.mt.restarts;
                                gKbd.mtActive = padRep[PIPA_MT_PAD_REPORT - 1] != 0 || padRep[1] != 0;
                            } else {
                            kbd_parsed_packet ev;
                            if (kbd_parse_packet(one, sizeof one, &ev) == KBD_EVT_TOUCHPAD) {
                                lastTpMs = nowMs();
                                pipa_kbd_tpcount[ev.tp.count & 3u] = pipa_kbd_tpcount[ev.tp.count & 3u] + 1u;
                                if (ev.tp.buttons) pipa_kbd_taps[2] = pipa_kbd_taps[2] + 1u;
                                syncTunables();
                                const int swipe = kbd_tp_swipe(&gKbd.tp, &ev.tp);
                                if (swipe) {
                                    pipa_kbd_swipes[swipe == 0x52 ? 0 : swipe == 0x51 ? 1 : swipe == 0x50 ? 2 : 3] += 1u;
                                    sendChord((uint8_t)swipe);
                                }
                                const int tap = ev.tp.count >= 3u ? 0 : kbd_tp_tap(&gKbd.tp, &ev.tp, (uint32_t)lastTpMs);
                                kbd_hid_mouse_report mr;
                                if (kbd_tp_to_mouse(&gKbd.tp, &ev.tp, &mr)) {
                                    pipa_kbd_diag[9] = pipa_kbd_diag[9] + 1u;
                                    emitReport(reinterpret_cast<const uint8_t *>(&mr), sizeof mr);
                                    native_kbd_tp_reports = native_kbd_tp_reports + 1u;
                                }
                                if (tap) sendTap(tap);
                            }
                            }
                        } else {
                            pipa_kbd_diag[7] = pipa_kbd_diag[7] + 1u;   // vendor frames (0x22, 0x23): answers to commands, not input
                        }
                        at += size;
                    }
                    if (subs > 1) pipa_kbd_diag[15] = pipa_kbd_diag[15] + 1u;
                }
            } else {
                pipa_kbd_diag[3] = pipa_kbd_diag[3] + 1u;
            }
            justRead = true;
        } else {
            justRead = false;
        }
        prevIrq = irqNow;

        // Fingers that rest send nothing. Lifting them after 75 ms (as nanosic_803.c:27, 318-330 does) ends a scroll, a slow drag or a careful
        // pointer movement half way, so they are repeated instead until the pad reports the lift. Limit for a lost lift report:
        // kern.pipa_kbd_hold_ms (0: the old 75 ms), four times that with the button down.
        const bool held = gKbd.mt.fingers_down != 0 || gKbd.mt.buttons != 0;
        const uint64_t quiet = nowMs() - lastTpMs;
        const uint64_t limit = held && pipa_kbd_hold_ms > 0 ? (uint64_t)pipa_kbd_hold_ms * (gKbd.mt.buttons ? 4u : 1u) : KBD_NANOSIC_TP_TIMEOUT_MS;
        if (gKbd.tpHid && pipa_kbd_mt && gKbd.mtActive && held && pipa_kbd_hold_ms > 0 && quiet >= 40u && quiet < limit && nowMs() - lastRepeat >= 16u) {
            struct pipa_mt_batch batch;
            lastRepeat = nowMs();
            const unsigned cnt = pipa_mt_repeat(&gKbd.mt, (uint32_t)lastRepeat, &batch);
            for (unsigned b = 0; b < cnt; ++b) (void)gKbd.tpHid->dispatchReport(batch.data[b], batch.length[b]);
            if (cnt && &pipa_lag_note) pipa_lag_note(12, (int)quiet, gKbd.mt.fingers_down);
        }
        if (gKbd.tpHid && pipa_kbd_mt && gKbd.mtActive && quiet >= limit) {
            if (held && &pipa_lag_note) pipa_lag_note(13, (int)quiet, gKbd.mt.fingers_down);
            // The pad went quiet with a finger or the button down: lift everything (an empty report), so no contact stays stuck.
            uint8_t none[PIPA_MT_PAD_REPORT] = {PIPA_MT_PAD_ID};
            struct pipa_mt_batch batch;
            const unsigned cnt = pipa_mt_report(&gKbd.mt, none, (uint32_t)nowMs(), &batch);
            for (unsigned b = 0; b < cnt; ++b) {
                if (gKbd.tpHid->dispatchReport(batch.data[b], batch.length[b]) == kIOReturnSuccess) pipa_kbd_mtstat[1] = pipa_kbd_mtstat[1] + 1u;
                else pipa_kbd_mtstat[2] = pipa_kbd_mtstat[2] + 1u;
            }
            pipa_kbd_mtstat[6] = pipa_kbd_mtstat[6] + 1u;
            gKbd.mtActive = false;
        }
        if (!(gKbd.tpHid && pipa_kbd_mt) && (gKbd.tp.tracking || gKbd.tp.tap_active) && (nowMs() - lastTpMs) >= KBD_NANOSIC_TP_TIMEOUT_MS) {
            kbd_touchpad_frame empty = {};
            const int tap = kbd_tp_tap(&gKbd.tp, &empty, (uint32_t)lastTpMs);
            if (tap) sendTap(tap);
            kbd_hid_mouse_report mr;
            if (kbd_tp_to_mouse(&gKbd.tp, &empty, &mr)) {
                emitReport(reinterpret_cast<const uint8_t *>(&mr), sizeof mr);
            }
        }
        // An empty frame says nothing is pending while the line is still high: slow down to 4 ms (about 250 reads a second, not 500); after real data come back after 1 ms.
        if (idleFrame) { idleFrame = false; IOSleep(pipa_kbd_idle_ms > 0 ? (uint32_t)pipa_kbd_idle_ms : 4u); } else { IOSleep(1u); }
    }
}

} // namespace

extern "C" void pipa_keyboard_probe(void) {
    unsigned stage = 0;
    if (!PE_parse_boot_argn("pipa-kbd", &stage, sizeof stage) || stage < KBD_STAGE_SNAPSHOT || native_kbd_stage_req)
        return;
    if (stage > KBD_STAGE_ACTIVE) stage = KBD_STAGE_ACTIVE;
    native_kbd_stage_req = stage;
    thread_t thread = nullptr;
    if (kernel_thread_start(kbdThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else native_kbd_error = -12;
}

extern "C" void native_keyboard_set_sink(pipa_kbd_report_sink_fn sink, void *ctx) {
    gSink = nullptr;
    __asm__ volatile("dmb ish" ::: "memory");
    gSinkCtx = ctx;
    __asm__ volatile("dmb ish" ::: "memory");
    gSink = sink;
}

extern "C" int pipa_keyboard_set_caps_led(int enable) {
    if (!gKbd.busReady) return -19;
    uint8_t cmd[KBD_NANOSIC_WRITE_LEN];
    kbd_build_caps_led_cmd(cmd, enable);
    return nanosicWritePacket(KBD_I2C_ADDR, cmd);
}
