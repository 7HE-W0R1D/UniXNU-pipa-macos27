// SPDX-License-Identifier: BSD-2-Clause-Patent
// Playback through pipa's audio DSP for the macOS audio server: one thread takes the plug-in's samples from a shared ring, hands them to the
// DSP's stream manager (ASM) in 10 ms buffers and keeps the shared timeline. Ring, timeline and drift handling follow UniXNU-sheng
// package/AudioProbe.cpp (632d260); the DSP commands are APR's, written for this firmware.
//
// Path: ring -> ASM session 1 (16-bit PCM) -> ADM device (no processing) -> AFE port 0x9020, the tertiary TDM line to the four AW88261
// amplifiers. The bit clock runs only while something plays.
//
// Boot argument adsp: 2 starts the DSP only; 3 also runs this service. The amplifiers are not touched here: with adsp=3 the path carries
// samples and the speakers stay silent.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include "PipaApr.h"
#include "PipaAudio.h"
#include "AudioBoard.h"
#include "AprWindow.h"
#include "PipaSound.h"
#include "ShengAudioAbi.h"
#include "PipaMic.h"

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
void pipa_sound_static_init(void) __asm__("__GLOBAL__sub_I_PipaSoundService.cpp");
void sheng_audio_service_start(void);
extern volatile int32_t native_audio_service[8];
// Line settings: see PipaSound.h. pipa's stock overlay gives sync mode 0, inverted sync and one bit of delay.
// Sync mode 1, not inverted (AudioBoard.h): with mode 0 two of the four amplifiers lost the clock in silence and none switched (perf48).
// Four channels, one slot each: with two, the amplifiers on slots 2 and 3 played silence.
PipaSoundLine pipa_sound_line = {1, 0, 1, 4, 0xf, 4};
// Slot 0 is bottom left in landscape, 1 top right, 2 bottom right, 3 top left (each heard alone, 2026-12-19), so the
// "secondary" pair plays the other way round from its stock names.
uint8_t pipa_sound_speakers[4] = {0, 1, 1, 0};
}

namespace {
constexpr uint32_t kRate = SHENG_AUDIO_RATE, kChannels = SHENG_AUDIO_OUT_CHANNELS, kPeriod = SHENG_AUDIO_PERIOD_FRAMES;
constexpr uint32_t kRing = SHENG_AUDIO_RING_FRAMES, kSlots = 8, kInFlight = 4;
// macOS plays stereo; the DSP gets one channel per amplifier (front left and right, side left and right).
constexpr uint32_t kDspBytes = kPeriod * AUD_TDM_SLOTS * 2;
constexpr uint8_t kDspMap[8] = {1, 2, 4, 5};
static_assert(kChannels == 2 && kSlots * kDspBytes <= 65536, "DSP buffer layout");
constexpr uint32_t kLead = 30 * kPeriod, kKeepMs = 5000;
constexpr uint8_t kCore = 3, kAfe = 4, kAsm = 7, kAdm = 8;
constexpr uint16_t kPort = 0x9020, kSession = 1 << 8 | 1;
constexpr uint32_t kBasicResult = 0x110e8, kWriteDone = 0x10d99;
constexpr unsigned kAnswers = 32;

struct Answer {uint32_t opcode, token, length; uint32_t word[6];};
IOLock *gLock;
// The answers for one thread. The recording thread's commands carry kMicToken, so the two threads never take each other's.
struct Queue {Answer answers[kAnswers]; unsigned head, count; uint32_t token, mark;};
constexpr uint32_t kMicToken = 0x80000000u;
Queue gPlay = {{}, 0, 0, 0, 0}, gMic = {{}, 0, 0, 0, kMicToken};
uint32_t gWant, gServing;
IOBufferMemoryDescriptor *gControl, *gOut, *gIn;
ShengAudioControl *gCtl;
int16_t *gRing;
uint8_t *gDsp;             // the DSP's buffer, write-combined
uint64_t gDspPa;
uint32_t gMapHandle;
uint16_t gCopp;
bool gMapped, gRunning;
uint64_t gNext, gDone, gFirst;
uint32_t gInFlight;
int64_t gBaseLead;
uint64_t gLastDone;

uint64_t nowMs() {uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000000;}

void listener(const uint8_t *data, uint32_t length) {
    const uint32_t header = apr_header_bytes(data, length);
    if (!header) return;
    Answer a = {};
    memcpy(&a.token, data + 12, 4);
    memcpy(&a.opcode, data + 16, 4);
    a.length = length - header;
    memcpy(a.word, data + header, a.length < sizeof a.word ? a.length : sizeof a.word);
    Queue &q = a.token & kMicToken ? gMic : gPlay;
    IOLockLock(gLock);
    if (q.count < kAnswers) {q.answers[(q.head + q.count++) % kAnswers] = a; IOLockWakeup(gLock, &q.count, true);}
    IOLockUnlock(gLock);
}
// The next answer, or false after ms (or when a start or stop request arrives).
bool next(Answer &a, uint32_t ms, Queue &q = gPlay) {
    IOLockLock(gLock);
    if (!q.count) {
        AbsoluteTime deadline;
        clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
        (void)IOLockSleepDeadline(gLock, &q.count, deadline, THREAD_UNINT);
    }
    const bool got = q.count != 0;
    if (got) {a = q.answers[q.head]; q.head = (q.head + 1) % kAnswers; q.count--;}
    IOLockUnlock(gLock);
    return got;
}

int send(uint8_t service, uint32_t opcode, const void *payload, uint32_t length, uint16_t source, uint16_t target, uint32_t token) {
    struct __attribute__((packed)) {
        uint16_t field, size; uint8_t ss, sd; uint16_t sp; uint8_t ds, dd; uint16_t dp; uint32_t token, opcode; uint8_t body[128];
    } p = {0x250, (uint16_t)(20 + length), service, 5, source, service, 4, target, token, opcode, {}};
    if (length > sizeof p.body) return -1;
    if (length) memcpy(p.body, payload, length);
    return pipa_apr_packet(&p, 20 + length);
}

void finished(const Answer &a);
// Sends a command and waits for its answer: a basic result for the opcode, or the given reply.
bool command(const char *what, uint8_t service, uint32_t opcode, const void *payload, uint32_t length, uint16_t source, uint16_t target,
             uint32_t reply = 0, Answer *out = nullptr, Queue &q = gPlay) {
    const uint32_t token = (++q.token << 8 & ~kMicToken) | q.mark;
    const int rc = send(service, opcode, payload, length, source, target, token);
    if (rc) {IOLog("PipaSound: %s not sent (%d)\n", what, rc); return false;}
    const uint64_t end = nowMs() + 1000;
    Answer a;
    while (nowMs() < end) {
        if (!next(a, 100, q)) continue;
        if (a.opcode == kWriteDone) {finished(a); continue;}
        if (reply && a.opcode == reply) {if (out) *out = a; return true;}
        if (a.opcode == kBasicResult && a.word[0] == opcode) {
            if (!a.word[1] && !reply) return true;
            if (a.word[1]) {IOLog("PipaSound: %s refused, status %x\n", what, a.word[1]); return false;}
        }
    }
    IOLog("PipaSound: %s had no answer\n", what);
    return false;
}

// ---- the line (AFE) ----
bool portParameter(const char *what, uint32_t module, uint32_t parameter, const void *data, uint16_t size) {
    struct __attribute__((packed)) {uint16_t port, bytes; uint32_t low, high, handle, module, parameter; uint16_t size, zero; uint8_t data[64];} p =
        {kPort, (uint16_t)(12 + size), 0, 0, 0, module, parameter, size, 0, {}};
    memcpy(p.data, data, size);
    return command(what, kAfe, 0x100ef, &p, 28u + size, 0, 0);
}
bool clock(uint32_t hz) {
    struct __attribute__((packed)) {
        uint32_t bytes, low, high, handle, module, parameter; uint16_t size, zero;
        uint32_t version, id, hz; uint16_t attribute, root; uint32_t enable;
    } p = {12 + 20, 0, 0, 0, 0x1028f, 0x10290, 20, 0, 1, 0x204, hz, 1, 0, hz ? 1u : 0u};
    return command(hz ? "clock on" : "clock off", kAfe, 0x100f3, &p, sizeof p, 0, 0);
}
bool startLine() {
    const PipaSoundLine &l = pipa_sound_line;
    struct __attribute__((packed)) {
        uint32_t version, channels, rate, bits; uint16_t format, mode, source, slots, output, invert, delay, width; uint32_t mask;
    } tdm = {1, l.channels, kRate, 16, 0, l.sync_mode, 1, l.slots, 0, l.invert, l.delay, 32, l.mask};
    struct __attribute__((packed)) {uint32_t version; uint16_t channels, bits; uint32_t align; uint16_t offset[8];} map = {1, (uint16_t)l.channels, 16, 0, {}};
    for (unsigned i = 0; i < 8; ++i) map.offset[i] = i < l.channels ? (uint16_t)(4 * i) : 0xffff;
    const uint16_t port[2] = {kPort, 0};
    return clock(kRate * 32u * l.slots) && portParameter("line format", 0x1020c, 0x1029d, &tdm, sizeof tdm) &&
           portParameter("slot map", 0x1028a, 0x10297, &map, sizeof map) && command("line start", kAfe, 0x100e5, port, 4, 0, 0);
}
void stopLine() {
    const uint16_t port[2] = {kPort, 0};
    (void)command("line stop", kAfe, 0x100e6, port, 4, 0, 0);
    (void)clock(0);
}

// ---- the stream (ASM) and its device (ADM) ----
bool mapBuffer() {
    if (gMapped) return true;
    if (pipa_apr_map()) return false;
    PipaAprInfo info;
    pipa_apr_info(&info);
    gDspPa = info.buffer_pa;
    gDsp = static_cast<uint8_t *>(pipa_apr_buffer());
    const struct __attribute__((packed)) {uint16_t pool, regions; uint32_t flags, low, high, bytes;} p = {3, 1, 0, (uint32_t)gDspPa, 1, 65536};
    Answer a;
    if (!gDsp || !command("buffer map", kAsm, 0x10d92, &p, sizeof p, kSession, 0, 0x10d93, &a) || !a.word[0]) return false;
    gMapHandle = a.word[0];
    return gMapped = true;
}
bool openStream() {
    const struct __attribute__((packed)) {uint32_t flags; uint16_t sink, bits; uint32_t topology, format;} open = {0, 0, 16, 0x10c68, 0x10da5};
    if (!command("stream open", kAsm, 0x10db3, &open, sizeof open, kSession, kSession)) return false;
    const struct __attribute__((packed)) {uint16_t flags, mode, port, port2; uint32_t topology; uint16_t channels, bits; uint32_t rate; uint8_t map[8];}
        device = {0, 1, kPort, 0xffff, 0x10312,   // playback, no processing (Linux v6.6 q6adm.h)
                  (uint16_t)pipa_sound_line.channels, 16, kRate, {kDspMap[0], kDspMap[1], kDspMap[2], kDspMap[3]}};
    Answer a;
    if (!command("device open", kAdm, 0x10326, &device, sizeof device, kPort, kPort, 0x10329, &a) || a.word[0]) {
        IOLog("PipaSound: device status %x\n", a.word[0]);
        return false;
    }
    gCopp = (uint16_t)a.word[1];
    const struct __attribute__((packed)) {uint32_t matrix, sessions; uint16_t session, devices, device, pad;} route = {0, 1, 1, 1, gCopp, 0};
    if (!command("route", kAdm, 0x10325, &route, sizeof route, 0, 0)) return false;
    const struct __attribute__((packed)) {uint32_t bytes; uint16_t channels, bits; uint32_t rate; uint16_t is_signed, zero; uint8_t map[8];}
        format = {20, AUD_TDM_SLOTS, 16, kRate, 1, 0, {kDspMap[0], kDspMap[1], kDspMap[2], kDspMap[3]}};
    const uint32_t now[3] = {0, 0, 0};
    return command("stream format", kAsm, 0x10d98, &format, sizeof format, kSession, kSession) &&
           command("stream run", kAsm, 0x10daa, now, sizeof now, kSession, kSession);
}
void closeStream() {
    (void)command("stream pause", kAsm, 0x10bd3, nullptr, 0, kSession, kSession);
    (void)command("stream flush", kAsm, 0x10bce, nullptr, 0, kSession, kSession);
    (void)command("stream close", kAsm, 0x10bcd, nullptr, 0, kSession, kSession);
    if (gCopp != 0xffff) (void)command("device close", kAdm, 0x10327, nullptr, 0, kPort, gCopp);
    gCopp = 0xffff;
}

// ---- the timeline ----
uint64_t framesNow() {
    const uint64_t now = mach_absolute_time(), anchor = gCtl->out_anchor_host;
    return now > anchor ? (uint64_t)(((__uint128_t)(now - anchor) << 32) / gCtl->ticks_per_frame_q32) : 0;
}
bool setupShared() {
    const IOOptionBits shared = static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
    gControl = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, 16384, 16384);
    gOut = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, kRing * kChannels * 2, 16384);
    gIn = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, kRing * SHENG_AUDIO_IN_CHANNELS * 2, 16384);
    if (!gControl || !gOut || !gIn) return false;
    gCtl = static_cast<ShengAudioControl *>(gControl->getBytesNoCopy());
    gRing = static_cast<int16_t *>(gOut->getBytesNoCopy());
    memset(gCtl, 0, 16384);
    memset(gRing, 0, kRing * kChannels * 2);
    memset(gIn->getBytesNoCopy(), 0, kRing * SHENG_AUDIO_IN_CHANNELS * 2);
    mach_timebase_info_data_t tb;
    clock_timebase_info(&tb);
    gCtl->rate = kRate; gCtl->out_channels = kChannels; gCtl->in_channels = SHENG_AUDIO_IN_CHANNELS;
    gCtl->period_frames = kPeriod; gCtl->ring_frames = kRing; gCtl->lead_frames = kLead;
    gCtl->ticks_per_frame_q32 = (uint64_t)(((__uint128_t)1000000000ULL * tb.denom << 32) / ((uint64_t)kRate * tb.numer));
    gCtl->out_anchor_host = gCtl->in_anchor_host = mach_absolute_time();
    gCtl->version = SHENG_AUDIO_VERSION;
    __atomic_store_n(&gCtl->magic, SHENG_AUDIO_MAGIC, __ATOMIC_RELEASE);
    return true;
}

// Sends period n of the timeline; the frames taken are cleared, so a frame the plug-in did not write in time plays as silence.
bool submit(uint64_t n) {
    const uint32_t slot = (uint32_t)(n % kSlots), at = (uint32_t)(n * kPeriod % kRing), head = kRing - at < kPeriod ? kRing - at : kPeriod;
    int16_t *to = reinterpret_cast<int16_t *>(gDsp + slot * kDspBytes), *from = gRing + at * kChannels;
    aud_spread_stereo(to, from, head, pipa_sound_speakers);
    int32_t peak = native_audio_service[7];
    for (uint32_t i = 0; i < head * kChannels; ++i) {const int32_t v = from[i] < 0 ? -from[i] : from[i]; if (v > peak) peak = v;}
    memset(from, 0, head * kChannels * 2);
    if (head < kPeriod) {
        aud_spread_stereo(to + head * AUD_TDM_SLOTS, gRing, kPeriod - head, pipa_sound_speakers);
        for (uint32_t i = 0; i < (kPeriod - head) * kChannels; ++i) {const int32_t v = gRing[i] < 0 ? -gRing[i] : gRing[i]; if (v > peak) peak = v;}
        memset(gRing, 0, (kPeriod - head) * kChannels * 2);
    }
    native_audio_service[7] = peak;
    __asm__ volatile("dsb sy" ::: "memory");
    const uint32_t write[8] = {(uint32_t)gDspPa + slot * kDspBytes, 1, gMapHandle, kDspBytes, (uint32_t)n, 0, 0, 0};
    if (send(kAsm, 0x10dab, write, sizeof write, kSession, kSession, (uint32_t)n)) return false;
    gInFlight++;
    return true;
}
void fill() {while (gInFlight < kInFlight && submit(gNext)) gNext++;}
// The DSP answers a buffer once it has queued it; the steady distance from the play position is taken after eight buffers, and a drift of
// three periods between the two clocks is corrected by moving the next period.
void finished(const Answer &a) {
    if (a.word[3]) IOLog("PipaSound: write status %x\n", a.word[3]);
    if (gInFlight) gInFlight--;
    if (!gRunning) return;
    gLastDone = nowMs();
    const uint64_t played = ++gDone - gFirst;
    gCtl->out_frames = played * kPeriod;
    const int64_t now = (int64_t)framesNow(), lead = (int64_t)(gNext * kPeriod) - now;
    if (played == 2 * kInFlight) {
        gBaseLead = lead;
        const int64_t want = lead + 2 * (int64_t)kPeriod;
        gCtl->lead_frames = (uint32_t)(want < (int64_t)kLead ? kLead : want > 24000 ? 24000 : want);
    } else if (played > 2 * kInFlight) {
        const int64_t drift = lead - gBaseLead;
        if (drift > 3 * (int64_t)kPeriod || drift < -3 * (int64_t)kPeriod) {
            gNext = (uint64_t)(now + gBaseLead + kPeriod / 2) / kPeriod;
            gCtl->out_late = gCtl->out_late + 1;
        }
    }
    fill();
}

bool startOutput() {
    if (!mapBuffer()) return false;
    gCopp = 0xffff;
    if (!startLine() || !openStream()) {closeStream(); stopLine(); return false;}
    memset(gRing, 0, kRing * kChannels * 2);
    gNext = gDone = gFirst = (framesNow() + kPeriod - 1) / kPeriod;
    gInFlight = 0;
    gRunning = true;
    gLastDone = nowMs();
    fill();
    __atomic_or_fetch(&gCtl->state, ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
    IOLog("PipaSound: playing\n");
    pipa_audio_line(1);
    return true;
}
void stopOutput() {
    const uint64_t played = gDone - gFirst;
    gRunning = false;
    pipa_audio_line(0);   // before the clock stops
    closeStream();
    stopLine();
    gInFlight = 0;
    __atomic_and_fetch(&gCtl->state, ~ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
    IOLog("PipaSound: stopped after %llu periods, %u resyncs, peak %d\n", played, gCtl->out_late, native_audio_service[7]);
}

// ---- recording: the microphone (PipaMic.h) through the DSP's codec port, a session and device of its own ----
constexpr uint16_t kMicPort = 0xb037, kMicSession = 2 << 8 | 1;     // TX_CODEC_DMA_TX_3
constexpr uint32_t kReadDone = 0x10d9a, kReads = 8, kMicBytes = kPeriod * 2, kMicOffset = 65536;
constexpr uint32_t kMicSettle = 12;                                 // periods recorded as silence while the converter settles
uint32_t gVotes[2], gMicMap, gMicVoted;
uint16_t gMicCopp = 0xffff;
bool gMicClocks, gMicPortOn, gMicOpen, gMicHardware;
uint8_t *gMicDsp;
uint64_t gMicPeriods;

bool micCommand(const char *what, uint8_t service, uint32_t opcode, const void *payload, uint32_t length, uint16_t source, uint16_t target,
                uint32_t reply = 0, Answer *out = nullptr) {
    return command(what, service, opcode, payload, length, source, target, reply, out, gMic);
}
bool micClock(uint32_t id, uint32_t hz) {
    const struct __attribute__((packed)) {
        uint32_t bytes, low, high, handle, module, parameter; uint16_t size, zero;
        uint32_t version, id, hz; uint16_t attribute, root; uint32_t enable;
    } p = {12 + 20, 0, 0, 0, 0x1028f, 0x10290, 20, 0, 1, id, hz, 1, 0, hz ? 1u : 0u};
    return micCommand("microphone clock", kAfe, 0x100f3, &p, sizeof p, 0, 0);
}
bool readPeriod(uint32_t slot) {
    const uint32_t read[5] = {(uint32_t)gDspPa + kMicOffset + slot * kMicBytes, 1, gMicMap, kMicBytes, slot};
    for (unsigned i = 0; i < 20; ++i) {     // the channel takes eight packets at a time, playback's included
        if (!send(kAsm, 0x10dac, read, sizeof read, kMicSession, kMicSession, kMicToken | slot)) return true;
        IOSleep(1);
    }
    return false;
}
void stopInput() {
    __atomic_and_fetch(&gCtl->state, ~ShengAudioInputRunning, __ATOMIC_ACQ_REL);
    if (gMicOpen) {
        (void)micCommand("recording pause", kAsm, 0x10bd3, nullptr, 0, kMicSession, kMicSession);
        (void)micCommand("recording flush", kAsm, 0x10bce, nullptr, 0, kMicSession, kMicSession);
        (void)micCommand("recording close", kAsm, 0x10bcd, nullptr, 0, kMicSession, kMicSession);
    }
    if (gMicCopp != 0xffff) (void)micCommand("microphone device close", kAdm, 0x10327, nullptr, 0, kMicPort, gMicCopp);
    const uint16_t port[2] = {kMicPort, 0};
    if (gMicPortOn) (void)micCommand("microphone port stop", kAfe, 0x100e6, port, 4, 0, 0);
    if (gMicHardware) pipa_mic::off();
    if (gMicClocks) {(void)micClock(0x30d, 0); (void)micClock(0x30c, 0);}
    for (; gMicVoted; --gMicVoted) {
        const uint32_t vote[2] = {gMicVoted + 2, gVotes[gMicVoted - 1]};
        (void)micCommand("microphone power off", kAfe, 0x100f6, vote, sizeof vote, 0, 0);
    }
    gMicCopp = 0xffff;
    gMicOpen = gMicPortOn = gMicHardware = gMicClocks = false;
}
bool startInput() {
    if (pipa_apr_map()) return false;
    PipaAprInfo info;
    pipa_apr_info(&info);
    gDspPa = info.buffer_pa;
    gMicDsp = static_cast<uint8_t *>(pipa_apr_buffer()) + kMicOffset;
    Answer a;
    if (!gMicMap) {
        const struct __attribute__((packed)) {uint16_t pool, regions; uint32_t flags, low, high, bytes;} p = {3, 1, 0, (uint32_t)gDspPa + kMicOffset, 1, 65536};
        if (!micCommand("microphone buffer", kAsm, 0x10d92, &p, sizeof p, kMicSession, 0, 0x10d93, &a) || !a.word[0]) return false;
        gMicMap = a.word[0];
    }
    // The registers behind PipaMic.h answer only with both votes (macro 3, codec 4) and both clocks held.
    for (; gMicVoted < 2; ++gMicVoted) {
        const struct __attribute__((packed)) {uint32_t block; char name[8];} vote = {gMicVoted + 3, {'p', 'i', 'p', 'a'}};
        if (!micCommand("microphone power", kAfe, 0x100f4, &vote, sizeof vote, 0, 0, 0x100f5, &a)) return false;
        gVotes[gMicVoted] = a.word[0];
    }
    gMicClocks = true;
    if (!micClock(0x30c, 19200000) || !micClock(0x30d, 19200000)) return false;
    gMicHardware = true;
    if (!pipa_mic::on()) return false;
    const struct __attribute__((packed)) {
        uint16_t port, bytes; uint32_t low, high, handle, module, parameter; uint16_t size, zero;
        uint32_t version, rate; uint16_t bits, format, channels, mask;
    } line = {kMicPort, 12 + 16, 0, 0, 0, 0x1020c, 0x102b8, 16, 0, 1, kRate, 16, 0, 1, 1};
    const uint16_t port[2] = {kMicPort, 0};
    if (!micCommand("microphone port", kAfe, 0x100ef, &line, sizeof line, 0, 0)) return false;
    gMicPortOn = true;
    if (!micCommand("microphone port start", kAfe, 0x100e5, port, 4, 0, 0)) return false;
    const struct __attribute__((packed)) {uint32_t flags, source, topology, format; uint16_t bits, zero;} open = {0, 0, 0x10c68, 0x10da5, 16, 0};
    if (!micCommand("recording open", kAsm, 0x10db4, &open, sizeof open, kMicSession, kMicSession)) return false;
    gMicOpen = true;
    const struct __attribute__((packed)) {uint16_t flags, mode, port, port2; uint32_t topology; uint16_t channels, bits; uint32_t rate; uint8_t map[8];}
        device = {0, 2, kMicPort, 0xffff, 0x10312, 1, 16, kRate, {3}};
    if (!micCommand("microphone device open", kAdm, 0x10326, &device, sizeof device, kMicPort, kMicPort, 0x10329, &a) || a.word[0]) return false;
    gMicCopp = (uint16_t)a.word[1];
    const struct __attribute__((packed)) {uint32_t matrix, sessions; uint16_t session, devices, device, pad;} route = {1, 1, 2, 1, gMicCopp, 0};
    const struct __attribute__((packed)) {uint32_t parameter, size, frames, bytes; uint16_t channels, bits; uint32_t rate; uint16_t is_signed, zero; uint8_t map[8];}
        format = {0x10da3, 28, 0, 20, 1, 16, kRate, 1, 0, {3}};
    const uint32_t now[3] = {0, 0, 0};
    if (!micCommand("microphone route", kAdm, 0x10325, &route, sizeof route, 0, 0) ||
        !micCommand("recording format", kAsm, 0x10c10, &format, sizeof format, kMicSession, kMicSession) ||
        !micCommand("recording run", kAsm, 0x10daa, now, sizeof now, kMicSession, kMicSession)) return false;
    memset(gIn->getBytesNoCopy(), 0, kRing * SHENG_AUDIO_IN_CHANNELS * 2);
    gMicPeriods = 0;
    // After the run: the DSP never returned a buffer that was handed over before it.
    for (uint32_t i = 0; i < kReads; ++i) if (!readPeriod(i)) return false;
    __atomic_or_fetch(&gCtl->state, ShengAudioInputRunning, __ATOMIC_ACQ_REL);
    return true;
}
// One buffer from the DSP: into the ring at the shared timeline. The first ends now; later ones follow without a gap unless the two clocks
// have moved more than three periods apart.
void recorded(const Answer &a) {
    const uint32_t slot = a.token & 0xff, bytes = a.word[4];
    if (slot >= kReads || a.word[0] || bytes > kMicBytes) {IOLog("PipaMic: buffer %u status %x, %u bytes\n", slot, a.word[0], bytes); return;}
    const uint32_t frames = bytes / 2;
    const uint64_t now = framesNow(), end = gCtl->in_written + frames;
    uint64_t at = gCtl->in_written;
    const int64_t apart = (int64_t)(now - end);
    if (!gMicPeriods || apart > 3 * (int64_t)kPeriod || apart < -3 * (int64_t)kPeriod) {
        if (gMicPeriods) gCtl->in_late = gCtl->in_late + 1;
        at = now > frames ? now - frames : 0;
    }
    int16_t *ring = static_cast<int16_t *>(gIn->getBytesNoCopy());
    const int16_t *from = reinterpret_cast<const int16_t *>(gMicDsp + slot * kMicBytes);
    for (uint32_t i = 0; i < frames; ++i) ring[(at + i) % kRing] = gMicPeriods < kMicSettle ? (int16_t)0 : from[i];
    gMicPeriods++;
    gCtl->in_frames = gCtl->in_frames + frames;
    __atomic_store_n(&gCtl->in_written, at + frames, __ATOMIC_RELEASE);
    if (!readPeriod(slot)) IOLog("PipaMic: buffer %u not given back\n", slot);
}
void micThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "pipa microphone");
    uint64_t last = 0, retry = 0;
    bool running = false;
    for (;;) {
        const bool want = __atomic_load_n(&gWant, __ATOMIC_ACQUIRE) & ShengAudioInputRunning;
        if (want && !running && nowMs() >= retry) {
            running = startInput();
            last = nowMs();
            IOLog("PipaMic: %s\n", running ? "recording" : "could not start");
            if (!running) {stopInput(); retry = nowMs() + 5000;}
        } else if (running && (!want || nowMs() - last > 2000)) {
            if (want) {IOLog("PipaMic: the DSP stopped sending samples\n"); retry = nowMs() + 2000;}
            stopInput();
            running = false;
            IOLog("PipaMic: stopped after %llu periods, %u resyncs\n", gMicPeriods, gCtl->in_late);
        }
        Answer a;
        if (next(a, running ? 100 : 1000, gMic) && running && a.opcode == kReadDone) {last = nowMs(); recorded(a);}
    }
}

void soundThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "pipa sound");
    PipaAprInfo info = {};
    for (unsigned i = 0; i < 600 && !info.up; ++i) {IOSleep(500); pipa_apr_info(&info);}
    if (!info.up) {IOLog("PipaSound: the DSP never opened its channel\n"); return;}
    // The services answer some time after the channel opens: ask the core service until it says ready (state 1).
    bool ready = false;
    for (unsigned i = 0; i < 60 && !ready; ++i) {
        Answer a;
        ready = command("state", kCore, 0x1290c, nullptr, 0, 0, 0, 0x1290d, &a) && a.word[0];
        if (!ready) IOSleep(500);
    }
    IOLog("PipaSound: DSP %s\n", ready ? "ready" : "not ready");
    if (!ready || !setupShared()) return;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) return;
    pipa_sound_static_init();
    if (OSMetaClass::postModLoad(handle)) return;
    thread_t mic;
    const bool input = kernel_thread_start(micThread, nullptr, &mic) == KERN_SUCCESS;
    if (input) thread_deallocate(mic);
    __atomic_store_n(&gCtl->state, (uint32_t)ShengAudioOutputReady | (input ? (uint32_t)ShengAudioInputReady : 0u), __ATOMIC_RELEASE);
    __atomic_store_n(&gServing, 1u, __ATOMIC_RELEASE);
    sheng_audio_service_start();
    IOLog("PipaSound: service %d\n", native_audio_service[0]);
    // adsp=4: the speakers follow playback from boot, at -30 dB below full scale (the owner's approval of 2026-12-11; no
    // louder without a new one). A fault switches them off until the next boot or "amp on"; a lost clock is retried.
    uint32_t stage = 0;
    if (PE_parse_boot_argn("adsp", &stage, sizeof stage) && stage >= 4u) {
        const int setup = pipa_audio_amps("setup", 0), check = setup ? setup : pipa_audio_amps("check", 0), armed = setup ? setup : pipa_audio_amps("on", 240);
        if (check) IOLog("PipaSound: amplifier check %d\n", check);
        IOLog("PipaSound: speakers automatic at -30 dB: %d\n", armed);
    }
    uint64_t stopAsked = 0, retry = 0;
    for (;;) {
        const bool want = __atomic_load_n(&gWant, __ATOMIC_ACQUIRE) & ShengAudioOutputRunning;
        if (want) {
            stopAsked = 0;
            if (!gRunning && nowMs() >= retry && !startOutput()) retry = nowMs() + 5000;
        } else if (gRunning) {
            if (!stopAsked) stopAsked = nowMs();
            else if (nowMs() - stopAsked >= kKeepMs) {stopAsked = 0; stopOutput();}
        }
        // The DSP stopped taking buffers: start the path again.
        if (gRunning && nowMs() - gLastDone > 2000) {IOLog("PipaSound: the DSP stopped taking samples\n"); stopOutput(); retry = nowMs() + 2000;}
        if (gRunning) pipa_audio_line_poll(nowMs());
        Answer a;
        if (next(a, gRunning ? 100 : 1000) && a.opcode == kWriteDone) finished(a);
    }
}
}  // namespace

extern "C" IOBufferMemoryDescriptor *sheng_audio_memory(uint32_t type) {
    if (!__atomic_load_n(&gServing, __ATOMIC_ACQUIRE)) return nullptr;
    IOBufferMemoryDescriptor *m = type == ShengAudioMemoryControl ? gControl : type == ShengAudioMemoryOutput ? gOut :
                                  type == ShengAudioMemoryInput ? gIn : nullptr;
    if (m) m->retain();
    return m;
}
extern "C" int sheng_audio_request(uint32_t selector) {
    if (!__atomic_load_n(&gServing, __ATOMIC_ACQUIRE)) return -1;
    if (selector == ShengAudioStartOutput) __atomic_or_fetch(&gWant, (uint32_t)ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
    else if (selector == ShengAudioStopOutput) __atomic_and_fetch(&gWant, ~(uint32_t)ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
    else if (selector == ShengAudioStartInput) __atomic_or_fetch(&gWant, (uint32_t)ShengAudioInputRunning, __ATOMIC_ACQ_REL);
    else if (selector == ShengAudioStopInput) __atomic_and_fetch(&gWant, ~(uint32_t)ShengAudioInputRunning, __ATOMIC_ACQ_REL);
    else return -1;
    IOLockLock(gLock);
    IOLockWakeup(gLock, &gPlay.count, false);
    IOLockWakeup(gLock, &gMic.count, false);
    IOLockUnlock(gLock);
    return 0;
}

extern "C" int pipa_sound_start(void) {
    static uint32_t started;
    if (__atomic_exchange_n(&started, 1u, __ATOMIC_ACQ_REL)) return 0;
    gLock = IOLockAlloc();
    if (!gLock) return -1;
    pipa_apr_listen(listener);
    thread_t thread;
    if (kernel_thread_start(soundThread, nullptr, &thread) != KERN_SUCCESS) return -1;
    thread_deallocate(thread);
    return 0;
}
