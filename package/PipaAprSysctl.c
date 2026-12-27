/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Development interface to PipaApr.cpp, root only (both directions):
 *   kern.pipa_apr       write: one APR packet in hex, or "map", or "tone HZ PEAK CHANNELS", "sound" (start
 *                       the playback service), "line SYNC INVERT DELAY SLOTS MASK CHANNELS" (next start of playback),
 *                       "spk XXXX" (what slots 0 to 3, one per amplifier, play from now: l, r or - each); read: the packets
 *                       received since the last read, one line of hex each
 *   kern.pipa_apr_info  the channel, the counters and the buffer's DSP address
 * A raw command path to the audio DSP: exists only when the DSP was started with adsp=2. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include <libkern/libkern.h>
#include <IOKit/IOLib.h>
#include "PipaApr.h"
#include "PipaAudio.h"
#include "PipaSound.h"

#define TEXT 4096

static int nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static int command(const char *text, size_t length)
{
    if (!strncmp(text, "map", 4)) return pipa_apr_map();
    if (!strncmp(text, "tone ", 5)) {
        char *at = __DECONST(char *, text + 5);
        const uint32_t hz = (uint32_t)strtoul(at, &at, 10), peak = (uint32_t)strtoul(at, &at, 10), channels = (uint32_t)strtoul(at, &at, 10);
        return pipa_apr_tone(hz, peak, channels);
    }
    if (!strncmp(text, "sound", 6)) return pipa_sound_start() ? ENOMEM : 0;
    if (!strncmp(text, "amp ", 4)) {
        const char *at = strchr(text + 4, ' ');
        return pipa_audio_amps(text + 4, at ? (uint32_t)strtoul(at + 1, NULL, 10) : 0);
    }
    if (!strncmp(text, "spk ", 4)) {
        uint8_t map[4];
        for (unsigned i = 0; i < 4; ++i) {
            const char c = text[4 + i];
            if (c == 'l') map[i] = 0; else if (c == 'r') map[i] = 1; else if (c == '-') map[i] = 2; else return EINVAL;
        }
        if (text[8] && text[8] != '\n') return EINVAL;
        memcpy(pipa_sound_speakers, map, sizeof map);
        return 0;
    }
    if (!strncmp(text, "line ", 5)) {
        char *at = __DECONST(char *, text + 5);
        uint32_t v[6];
        for (unsigned i = 0; i < 6; ++i) v[i] = (uint32_t)strtoul(at, &at, 0);
        if (v[0] > 1 || v[1] > 1 || v[2] > 2 || !v[3] || v[3] > 8 || !v[4] || v[4] >> v[3] || !v[5] || v[5] > 4) return EINVAL;
        pipa_sound_line = (PipaSoundLine){(uint16_t)v[0], (uint16_t)v[1], (uint16_t)v[2], (uint16_t)v[3], v[4], v[5]};
        return 0;
    }
    uint32_t words[PIPA_APR_MAX / 4];
    uint8_t *bytes = (uint8_t *)words;
    if ((length & 1) || length / 2 > sizeof words) return EINVAL;
    for (size_t i = 0; i < length / 2; ++i) {
        const int high = nibble(text[2 * i]), low = nibble(text[2 * i + 1]);
        if (high < 0 || low < 0) return EINVAL;
        bytes[i] = (uint8_t)(high << 4 | low);
    }
    return pipa_apr_packet(words, (uint32_t)(length / 2));
}

static int apr_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    int error = 0;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    char *text = IOMallocZeroData(TEXT);
    if (!text) return ENOMEM;
    if (req->newptr) {
        if (!req->newlen || req->newlen >= TEXT) error = EINVAL;
        else if (!(error = SYSCTL_IN(req, text, req->newlen))) error = command(text, strnlen(text, TEXT));
    } else if (!req->oldptr) {
        error = SYSCTL_OUT(req, text, TEXT);
    } else {
        static const char hex[] = "0123456789abcdef";
        uint32_t words[PIPA_APR_MAX / 4], length;
        size_t at = 0;
        while (at + 2 * sizeof words + 2 < TEXT && (length = pipa_apr_take(words, sizeof words))) {
            for (uint32_t i = 0; i < length; ++i) {
                const uint8_t b = ((uint8_t *)words)[i];
                text[at++] = hex[b >> 4];
                text[at++] = hex[b & 15];
            }
            text[at++] = '\n';
        }
        error = SYSCTL_OUT(req, text, at + 1);
    }
    IOFreeData(text, TEXT);
    return error;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_apr, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, apr_sysctl, "A", "audio DSP packets");

static int info_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    char text[256];
    PipaAprInfo info;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    pipa_apr_info(&info);
    const int n = scnprintf(text, sizeof text, "up=%u sent=%u received=%u dropped=%u buffer=%d pa=%llx smmu=%s", info.up, info.sent,
                            info.received, info.dropped, (int)info.buffer_error, info.buffer_pa, info.smmu ? info.smmu : "-");
    return SYSCTL_OUT(req, text, (size_t)n + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_apr_info, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, info_sysctl, "A", "audio DSP channel state");

/* kern.pipa_lpass: a development tool for the audio codec's bring-up, root only. A write is a list of steps, each separated by a space:
 *   rADDR  read    wADDR=V  write    mADDR=MASK:V  change the bits of MASK    pADDR=MASK:V  wait up to 20 ms for (value & MASK) == V
 *   dUS    wait    (all hexadecimal, dUS too)
 * A read gives the values of the last write's r, m and p steps in order ("!" after a wait that ran out). Only the audio block's own
 * registers and GPIO 32, the codec's reset, are allowed. The DSP must hold the block's power and clocks (tools/mic): an access without
 * them can reset the tablet. kern.pipa_apr_buffer: the buffer shared with the DSP. */
#include "PipaCrumbs.h"
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
static const struct { uint32_t base, size; } lpass_windows[] = {{0x03200000, 0x200000}, {0x03550000, 0x10000}, {0x0f520000, 0x1000}};
static vm_offset_t lpass_va[3];
static char lpass_out[TEXT];
static volatile uint32_t *lpass_at(uint32_t address)
{
    for (unsigned i = 0; i < 3; ++i) {
        const uint32_t offset = address - lpass_windows[i].base;
        if (offset >= lpass_windows[i].size || (address & 3)) continue;
        if (!lpass_va[i]) lpass_va[i] = ml_io_map(lpass_windows[i].base, lpass_windows[i].size);
        return lpass_va[i] ? (volatile uint32_t *)(lpass_va[i] + offset) : NULL;
    }
    return NULL;
}
static uint32_t lpass_read(uint32_t address, volatile uint32_t *at)
{
    const unsigned mark = pipa_crumb_begin(PIPA_CRUMB_OTHER, 1, address, 0);
    const uint32_t v = *at;
    pipa_crumb_end(mark, v);
    return v;
}
static void lpass_write(uint32_t address, volatile uint32_t *at, uint32_t v)
{
    const unsigned mark = pipa_crumb_begin(PIPA_CRUMB_OTHER, 1 | PIPA_CRUMB_WRITE, address, v);
    *at = v;
    __asm__ volatile("dsb sy" ::: "memory");
    pipa_crumb_end(mark, v);
}
static int lpass_steps(char *text)
{
    size_t out = 0;
    lpass_out[0] = 0;
    for (char *at = text; *at;) {
        const char op = *at++;
        if (op == ' ' || op == '\n') continue;
        const uint32_t a = (uint32_t)strtoul(at, &at, 16);
        uint32_t mask = 0xffffffff, v = 0;
        if (*at == '=') {
            v = (uint32_t)strtoul(at + 1, &at, 16);
            if (*at == ':') { mask = v; v = (uint32_t)strtoul(at + 1, &at, 16); }
        }
        if (*at && *at != ' ' && *at != '\n') return EINVAL;
        if (op == 'd') { if (a > 0x7a120) return EINVAL; if (a >= 1000) IOSleep(a / 1000); else IODelay(a); continue; }
        volatile uint32_t *reg = lpass_at(a);
        if (!reg) return EFAULT;
        uint32_t got = 0;
        bool late = false;
        if (op == 'r') got = lpass_read(a, reg);
        else if (op == 'w') { lpass_write(a, reg, v); continue; }
        else if (op == 'm') { got = lpass_read(a, reg); lpass_write(a, reg, (got & ~mask) | (v & mask)); }
        else if (op == 'p') {
            unsigned tries = 0;
            while (((got = lpass_read(a, reg)) & mask) != v && ++tries < 2000) IODelay(10);
            late = tries >= 2000;
        } else return EINVAL;
        if (out + 12 < sizeof lpass_out) out += (size_t)snprintf(lpass_out + out, sizeof lpass_out - out, "%x%s ", got, late ? "!" : "");
    }
    return 0;
}
static int lpass_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    int error = SYSCTL_OUT(req, lpass_out, strnlen(lpass_out, sizeof lpass_out) + 1);
    if (error || !req->newptr) return error;
    if (!req->newlen || req->newlen >= TEXT) return EINVAL;
    char *text = IOMallocZeroData(TEXT);
    if (!text) return ENOMEM;
    if (!(error = SYSCTL_IN(req, text, req->newlen))) error = lpass_steps(text);
    IOFreeData(text, TEXT);
    return error;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_lpass, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, lpass_sysctl, "A", "audio codec registers, for bring-up");

static int buffer_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    const void *buffer = pipa_apr_buffer();
    if (!buffer) return ENOENT;
    void *copy = IOMallocData(PIPA_APR_BUFFER);
    if (!copy) return ENOMEM;
    memcpy(copy, buffer, PIPA_APR_BUFFER);
    const int error = SYSCTL_OUT(req, copy, PIPA_APR_BUFFER);
    IOFreeData(copy, PIPA_APR_BUFFER);
    return error;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_apr_buffer, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, buffer_sysctl, "S", "the buffer shared with the audio DSP");
