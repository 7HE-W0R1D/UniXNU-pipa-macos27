// SPDX-License-Identifier: BSD-2-Clause-Patent
// The built-in microphone's hardware path, from the capsule to the audio DSP's port: WCD9380 converter 4 (input 5, bias 4), its SoundWire
// link (swr2), the LPASS TX macro's decimator 0. The DSP's own commands (votes, clocks, port, stream) are PipaSound.cpp's.
// Sequences from Linux v6.6 (wcd938x.c, wcd938x-sdw.c, soundwire/qcom.c, lpass-tx-macro.c, lpass-va-macro.c), wiring from pipa's stock
// mixer_paths_overlay_static.xml ("speaker-mic") and device tree. Tried live first (tools/mic/lab.py, 2026-12-25).
// These registers answer only while the DSP holds its votes for the macro and codec blocks and the TX core clocks: any other access can
// reset the tablet.
#ifndef PIPA_MIC_H
#define PIPA_MIC_H
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include "PipaCrumbs.h"

namespace pipa_mic {
constexpr uint32_t kLpass = 0x03200000, kLpassSize = 0x200000, kSlew = 0x0355a000, kResetPin = 0x0f520000;   // GPIO 32: control, value
constexpr uint32_t kTx = 0x03220000, kSwr = 0x03230000, kVa = 0x03370000, kPins = 0x033c0000;
constexpr uint32_t kCodecId = 0x01170223, kCodecId2 = 0x0d;
constexpr uint8_t kAnalogGain = 16;      // 1.5 dB steps, at most 20
constexpr uint8_t kDigitalGain = 12;     // dB
inline volatile uint32_t *gLpass, *gSlew, *gReset;
inline uint8_t gId;

inline volatile uint32_t *map(uint32_t base, uint32_t size) {
    IODeviceMemory *m = IODeviceMemory::withRange(base, size);
    IOMemoryMap *v = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;   // kept for good
    if (m) m->release();
    return v ? reinterpret_cast<volatile uint32_t *>(v->getVirtualAddress()) : nullptr;
}
inline bool mapAll() {
    if (!gLpass) gLpass = map(kLpass, kLpassSize);
    if (!gSlew) gSlew = map(kSlew, 0x1000);
    if (!gReset) gReset = map(kResetPin, 0x1000);
    return gLpass && gSlew && gReset;
}
inline uint32_t rd(uint32_t a) {
    const unsigned mark = pipa_crumb_begin(PIPA_CRUMB_OTHER, 1, a, 0);
    const uint32_t v = gLpass[(a - kLpass) / 4];
    pipa_crumb_end(mark, v);
    return v;
}
inline void wr(uint32_t a, uint32_t v) {
    const unsigned mark = pipa_crumb_begin(PIPA_CRUMB_OTHER, 1 | PIPA_CRUMB_WRITE, a, v);
    gLpass[(a - kLpass) / 4] = v;
    __asm__ volatile("dsb sy" ::: "memory");
    pipa_crumb_end(mark, v);
}
inline void set(uint32_t a, uint32_t mask, uint32_t v) {wr(a, (rd(a) & ~mask) | (v & mask));}
inline void pause(uint32_t us) {if (us >= 1000) IOSleep((us + 999) / 1000); else IODelay(us);}

// ---- the codec's registers, over SoundWire (device 1; 0xf is every device) ----
inline uint8_t nextId() {return gId = (uint8_t)(gId % 14 + 1);}
inline void put(uint16_t reg, uint8_t v, uint8_t device = 1) {
    wr(kSwr + 0x300, (uint32_t)v << 24 | (uint32_t)device << 20 | (device == 15 ? 15u : nextId()) << 16 | reg);
    IODelay(300);
}
inline bool get(uint16_t reg, uint8_t &v) {
    for (unsigned attempt = 0; attempt < 3; ++attempt) {
        const uint8_t id = nextId();
        wr(kSwr + 0x304, 1u << 24 | 1u << 20 | (uint32_t)id << 16 | reg);
        for (unsigned i = 0; i < 40; ++i) {
            IODelay(50);
            if (!(rd(kSwr + 0x30c) >> 16 & 0x1f)) continue;          // answers waiting
            const uint32_t got = rd(kSwr + 0x318);
            if ((got >> 8 & 15) == id) {v = (uint8_t)got; return true;}
        }
        wr(kSwr + 0x308, 1);                                         // drop what is left
    }
    return false;
}
struct Change {uint16_t reg; uint8_t mask, value; uint16_t wait;};   // wait: microseconds afterwards
template <size_t N> bool apply(const Change (&list)[N]) {
    for (const Change &c : list) {
        uint8_t v = 0;
        if (c.mask != 0xff && !get(c.reg, v)) {IOLog("PipaMic: codec register %x did not answer\n", c.reg); return false;}
        put(c.reg, (uint8_t)((v & ~c.mask) | (c.value & c.mask)));
        if (c.wait) pause(c.wait);
    }
    return true;
}

// The frame clock (VA macro), the TX macro's clocks, the SoundWire master (50 rows, 16 columns), the codec out of reset and found.
inline bool link() {
    set(kVa, 1, 1); set(kVa + 4, 3, 3); set(kVa + 4, 3, 1); set(kVa + 0x80, 2, 2);
    set(kTx + 0x90, 1, 1); set(kTx, 1, 1); set(kTx + 4, 1, 1);
    set(kTx + 8, 2, 2); set(kTx + 8, 1, 1); set(kTx + 8, 2, 0);      // the link's reset, its clock, out of reset
    set(kPins, 0x3ff, 4); set(kPins + 0x1000, 0x3ff, 6); set(kPins + 0x2000, 0x3ff, 6);   // clock, data, data (bus hold)
    gSlew[0] = (gSlew[0] & ~0x3fu) | 0x15u;
    gReset[1] = 0; gReset[0] = (gReset[0] & ~0x7ffu) | 0x200u; __asm__ volatile("dsb sy" ::: "memory");
    pause(1000);
    gReset[1] = 2; __asm__ volatile("dsb sy" ::: "memory");
    pause(5000);
    wr(kSwr + 0x101c, 0x0f); wr(kSwr + 0x105c, 0x0f);                // frame shape, banks 0 and 1
    wr(kSwr + 0x500, 1); wr(kSwr + 0x204, 0x1ffff);                  // enumerate by itself
    set(kSwr + 0x1048, 0x3e0000, 0x3e0000); wr(kSwr + 0x1044, 2); wr(kSwr + 0x314, 0x80000007);
    wr(kSwr + 4, 2); wr(kSwr + 4, 1); wr(kSwr + 0x208, 0xffffffff); wr(kSwr + 4, 3);
    for (unsigned i = 0; i < 50; ++i) {
        pause(2000);
        if ((rd(kSwr + 0x1090) >> 2 & 3) == 1 && rd(kSwr + 0x538) == kCodecId && rd(kSwr + 0x53c) == kCodecId2) return true;
    }
    IOLog("PipaMic: no codec on the link (%x, %x %x)\n", rd(kSwr + 0x1090), rd(kSwr + 0x538), rd(kSwr + 0x53c));
    return false;
}
inline bool converter() {
    static const Change init[] = {
        {0x3103, 0x0e, 0x0e, 0}, {0x3103, 0x80, 0x80, 1000}, {0x3103, 0x40, 0x40, 1000}, {0x312a, 0x10, 0, 0}, {0x3029, 0xf0, 0x80, 0},
        {0x3001, 0x80, 0x80, 0}, {0x3001, 0x40, 0x40, 10000}, {0x3001, 0x40, 0, 0}, {0x31e1, 0xff, 0x14, 0}, {0x31df, 0x1f, 0x08, 0},
        {0x34d0, 0xff, 0x55, 0}, {0x34d1, 0xff, 0x44, 0}, {0x34d2, 0xff, 0x11, 0}, {0x34d3, 0xff, 0, 0}, {0x34d4, 0xff, 0, 0},
        {0x3074, 0xe0, 0xe0, 0}, {0x308f, 0x01, 0, 0}};
    static const Change path[] = {
        {0x3026, 0x3f, 35, 0}, {0x3409, 0xf0, 0xf0, 0}, {0x3408, 0x10, 0x10, 0}, {0x3417, 1, 1, 0}, {0x3026, 0xc0, 0x40, 2000},   // bias 4: 2.75 V
        {0x3127, 0x20, 0, 0}, {0x3011, 0x1f, kAnalogGain, 0}, {0x3408, 0x18, 0x18, 0}, {0x3457, 3, 2, 0}, {0x3011, 0x20, 0x20, 0},
        {0x3411, 0xf0, 0x30, 0}, {0x3409, 0x80, 0x80, 0}, {0x3011, 0x20, 0, 0}, {0x3011, 0x80, 0x80, 0}, {0x3405, 0xff, 0, 0}};
    return apply(init) && apply(path);
}
// The codec's port 2, channel 2 into the master's port 3 (interval 2, offset 0, second data line), set up in bank 1, then the bank switch.
inline void ports() {
    const uint32_t master = kSwr + 0x1000 + 0x200 + 0x40;
    wr(master + 0x124, 2u << 24 | 1); wr(master + 0x128, 1);
    put(0x232, 1); put(0x234, 0); put(0x238, 1); put(0x230, 2);
    put(0x70, 0x0f, 15);
    pause(10000);
}
// Decimator 0 from the link's fourth converter: 48 kHz, 150 Hz high pass.
inline void decimator() {
    set(kTx + 0x42c, 0x3f, 0x0a); set(kTx + 0xd0, 0xff, 0); set(kTx + 0xd4, 0xff, 0);
    set(kTx + 0x100, 0x0f, 4); set(kTx + 0x104, 1, 1);
    set(kTx + 0x404, 0x86, 0); set(kTx + 0x400, 0x1f, 0x14); set(kTx + 0x400, 0x20, 0x20); set(kTx + 0x404, 0x60, 0x40);
    set(kTx + 0x418, 3, 2); set(kTx + 0x418, 3, 1); pause(6000);
    wr(kTx + 0x40c, kDigitalGain);
    set(kTx + 0x400, 0x10, 0);
}
inline bool on() {
    if (!mapAll() || !link() || !converter()) return false;
    ports(); decimator();
    return (rd(kSwr + 0x104c) & 1) == 1;
}
// Everything off again, the codec held in reset. Only while the DSP's votes and clocks are still held.
inline void off() {
    if (!gLpass || !gSlew || !gReset) return;
    static const Change quiet[] = {{0x3011, 0x80, 0, 0}, {0x3409, 0xf0, 0, 0}, {0x3026, 0xc0, 0, 0}, {0x3408, 0x18, 0, 0}, {0x3417, 1, 0, 0}, {0x3001, 0x80, 0, 0}};
    set(kTx + 0x400, 0x30, 0x10);
    if ((rd(kSwr + 0x1090) >> 2 & 3) == 1) (void)apply(quiet);
    gReset[1] = 0; __asm__ volatile("dsb sy" ::: "memory");
    set(kTx + 8, 1, 0); set(kTx + 4, 1, 0); set(kTx, 1, 0);
    set(kVa + 4, 1, 0); set(kVa, 1, 0); set(kVa + 0x80, 2, 0);
}
}  // namespace pipa_mic
#endif
