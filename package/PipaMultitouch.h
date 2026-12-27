// SPDX-License-Identifier: BSD-2-Clause-Patent
// Apple multitouch trackpad framing (MTCompactV7, report ID 0x31) for the Xiaomi Pad 6 magnetic keyboard's touchpad.
//
// Provenance: ported from UniXNU-sheng (https://github.com/UniXNU/UniXNU-sheng, commit 63880c7, 2026-12-19), package/Wn8030.c and
// Wn8030.h (wn8030_mt_report and its helpers; same licence line as this file) and package/KeyboardCover.cpp (the trackpad descriptor and
// the six static feature reports, in PipaKeyboard.cpp). Changes: names (pipa_mt_*), header-only, the pad's size (2879 x 1799 counts
// instead of 3047 x 2031), and pipa_mt_pad_report below, which prepares a controller report (sheng: wn8030_touchpad_report).
// The pad itself is the same Nanosic report 0x19 as sheng's cover: report ID, buttons, three fingers {flags (bit 0 tip, 1 in range,
// 2 confidence), contact id, X16, Y16}, contact count (Xiaomi's nanosic_driver_v2/nano_input.h descriptor).
#ifndef PIPA_MULTITOUCH_H
#define PIPA_MULTITOUCH_H
#include <stdint.h>

#define PIPA_MT_PAD_REPORT 21u
#define PIPA_MT_PAD_FINGERS 3u
#define PIPA_MT_PAD_ID 0x19u
#define PIPA_MT_PAD_X_MAX 2879u   // pipa's pad (Xiaomi descriptor: logical maximum X 2879, Y 1799)
#define PIPA_MT_PAD_Y_MAX 1799u
#define PIPA_MT_RAW_X 4610u       // pad width in raw units: 92.2 mm (assumed from Xiaomi's descriptor, 363 x 214 hundredths of an inch) / 0.02 mm
#define PIPA_MT_RAW_Y 2720u       // pad height: 54.4 mm
#define PIPA_MT_GAP_BUCKETS 8u
#define PIPA_MT_POINTER_GAP_MS 60u

/* Native Apple Multitouch trackpad framing (MTCompactV7, report ID 0x31) for macOS: assembles 1..8-finger PTP hybrid packets,
 * maps controller contacts onto slot IDs 1..15, retires contacts that jump across the pad after > 60 ms, and appends a 4-byte
 * empty convergence frame whenever the last touching contact lifts with no button held. */
#define PIPA_MT_ID 0x31u
#define PIPA_MT_SLOTS 15u
#define PIPA_MT_MAX_FINGERS 8u
#define PIPA_MT_MAX_REPORT 144u
#define PIPA_MT_MAX_OUT 3u
#define PIPA_MT_JUMP_COUNTS 300
#define PIPA_MT_STAGE_TIMEOUT_MS 8u

struct pipa_mt_slot {
    uint8_t active, contact_id, touching;
    uint16_t x, y;
};
struct pipa_mt_finger {
    uint8_t contact_id;
    uint16_t x, y;
};
struct pipa_mt {
    struct pipa_mt_slot slots[PIPA_MT_SLOTS];
    struct pipa_mt_finger staged[PIPA_MT_MAX_FINGERS];
    uint8_t staged_count, staged_packets_left, staged_buttons;
    uint32_t staged_at_ms;
    uint8_t buttons, fingers_down, ts_started;
    /* The slots the last frame sent lifted (state 7): a landing contact takes another while one is free. */
    uint16_t retired_last;
    uint32_t at_ms, last_ts21;
    uint32_t reports, sent, restarts, wide;
    uint32_t gaps[PIPA_MT_GAP_BUCKETS];
};
struct pipa_mt_batch {
    unsigned count;
    uint32_t length[PIPA_MT_MAX_OUT];
    uint8_t data[PIPA_MT_MAX_OUT][PIPA_MT_MAX_REPORT];
};


static inline unsigned pipa_mt_gap_bucket(uint32_t ms)
{
    static const uint32_t below[PIPA_MT_GAP_BUCKETS - 1] = {10, 20, 30, 45, 60, 100, 250};
    unsigned bucket = 0;
    while (bucket < PIPA_MT_GAP_BUCKETS - 1 && ms >= below[bucket]) ++bucket;
    return bucket;
}


static inline uint32_t mt_next_ts21(struct pipa_mt *state, uint32_t target_ms)
{
    if (!state->ts_started) {
        state->ts_started = 1;
        state->last_ts21 = target_ms;
    } else if ((int32_t)(target_ms - state->last_ts21) <= 0) {
        state->last_ts21 += 1u;
    } else {
        state->last_ts21 = target_ms;
    }
    return state->last_ts21 & 0x1fffffu;
}

static inline void mt_pack_header(uint8_t out[4], uint8_t button, uint32_t ts21)
{
    const uint32_t hdr = ((uint32_t)(button & 1u)) | ((ts21 & 0x1fffffu) << 3);
    out[0] = PIPA_MT_ID;
    out[1] = (uint8_t)(hdr & 0xffu);
    out[2] = (uint8_t)((hdr >> 8) & 0xffu);
    out[3] = (uint8_t)((hdr >> 16) & 0xffu);
}

static inline void mt_pack_contact(uint8_t c[9], uint16_t x, uint16_t y, uint8_t cstate, uint8_t pressure, uint8_t slot_id)
{
    const uint32_t cx = x > PIPA_MT_PAD_X_MAX ? PIPA_MT_PAD_X_MAX : x;
    const uint32_t cy = y > PIPA_MT_PAD_Y_MAX ? PIPA_MT_PAD_Y_MAX : y;
    /* Raw units are 0.02 mm (about Apple's 0.021 mm on a Magic Trackpad 2), centred on the pad, and are the same range the
       trackpad's static feature report D9 declares (PipaKeyboard.cpp). Sheng's cover packs X in -2337..2337 and Y in -2500..275 while its
       D9 declares X -4674..4674 and Y 0..5550; that does not agree with itself and was not captured on hardware, so pipa's agrees. */
    const int32_t raw_x = (int32_t)((cx * PIPA_MT_RAW_X + PIPA_MT_PAD_X_MAX / 2u) / PIPA_MT_PAD_X_MAX) - (int32_t)(PIPA_MT_RAW_X / 2u);
    const int32_t raw_y = (int32_t)((cy * PIPA_MT_RAW_Y + PIPA_MT_PAD_Y_MAX / 2u) / PIPA_MT_PAD_Y_MAX) - (int32_t)(PIPA_MT_RAW_Y / 2u);
    const uint32_t ux = (uint32_t)raw_x & 0x1fffu;
    const uint32_t uy = (uint32_t)raw_y & 0x1fffu;
    c[0] = (uint8_t)(ux & 0xffu);
    c[1] = (uint8_t)(((ux >> 8) & 0x1fu) | ((uy & 0x07u) << 5));
    c[2] = (uint8_t)((uy >> 3) & 0xffu);
    c[3] = (uint8_t)(((uy >> 11) & 0x03u) | (2u << 2) | (((uint32_t)cstate & 0x07u) << 5));
    if (cstate == 7u) {
        c[4] = 0; c[5] = 0; c[6] = 0; c[7] = 0;
    } else {
        c[4] = 100u; c[5] = 100u; c[6] = 30u; c[7] = pressure;
    }
    /* Bits 5..7 are the angle, 4 for none (Linux hid-magicmouse reads (tdata[8] >> 5) - 4); bit 4 stays clear. */
    c[8] = (uint8_t)((slot_id & 0x0fu) | (4u << 5));
}

static inline void mt_stage_add(struct pipa_mt_finger *list, uint8_t *count, uint8_t id, uint16_t x, uint16_t y)
{
    for (uint8_t i = 0; i < *count; ++i) {
        if (list[i].contact_id == id) {
            list[i].x = x;
            list[i].y = y;
            return;
        }
    }
    if (*count < PIPA_MT_MAX_FINGERS) {
        list[*count].contact_id = id;
        list[*count].x = x;
        list[*count].y = y;
        ++(*count);
    }
}

static inline void mt_commit_frame(struct pipa_mt *state, const struct pipa_mt_finger *fingers, uint8_t nfingers,
                            uint8_t raw_buttons, uint32_t frame_ms, struct pipa_mt_batch *out)
{
    const uint8_t button = (raw_buttons & 3u) ? 1u : 0u;
    const int had_fingers = state->fingers_down != 0;
    const int paused = had_fingers && (frame_ms - state->at_ms > PIPA_MT_POINTER_GAP_MS);
    if (had_fingers) ++state->gaps[pipa_mt_gap_bucket(frame_ms - state->at_ms)];
    state->at_ms = frame_ms;

    uint8_t matched_slot[PIPA_MT_SLOTS] = {0};
    uint8_t retired_slot[PIPA_MT_SLOTS] = {0};
    int finger_slot[PIPA_MT_MAX_FINGERS];
    for (uint8_t i = 0; i < nfingers; ++i) finger_slot[i] = -1;

    for (uint8_t i = 0; i < nfingers; ++i) {
        for (unsigned s = 0; s < PIPA_MT_SLOTS; ++s) {
            if (!state->slots[s].active || matched_slot[s] || retired_slot[s]) continue;
            if (state->slots[s].contact_id != fingers[i].contact_id) continue;
            const int32_t dx = (int32_t)fingers[i].x - (int32_t)state->slots[s].x;
            const int32_t dy = (int32_t)fingers[i].y - (int32_t)state->slots[s].y;
            const int32_t dist = (dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy);
            if (paused && dist > PIPA_MT_JUMP_COUNTS) {
                retired_slot[s] = 1;
                ++state->restarts;
            } else {
                matched_slot[s] = 1;
                finger_slot[i] = (int)s;
            }
            break;
        }
    }
    for (unsigned s = 0; s < PIPA_MT_SLOTS; ++s) {
        if (state->slots[s].active && !matched_slot[s]) retired_slot[s] = 1;
    }

    uint16_t used_mask = 0;
    for (unsigned s = 0; s < PIPA_MT_SLOTS; ++s) {
        if (matched_slot[s] || retired_slot[s]) used_mask |= (uint16_t)(1u << s);
    }

    if (out->count >= PIPA_MT_MAX_OUT) return;
    uint8_t *frame = out->data[out->count];
    unsigned nrecords = 0;
    int had_retired = 0;

    for (unsigned s = 0; s < PIPA_MT_SLOTS; ++s) {
        if (!retired_slot[s]) continue;
        mt_pack_contact(frame + 4 + 9 * nrecords, state->slots[s].x, state->slots[s].y, 7u, 0u, (uint8_t)(s + 1u));
        ++nrecords;
        had_retired = 1;
        state->slots[s].active = 0;
        state->slots[s].touching = 0;
    }

    int primary_assigned = 0;
    for (uint8_t i = 0; i < nfingers; ++i) {
        int slot = finger_slot[i];
        uint8_t cstate = 4u;
        if (slot < 0) {
            /* MultitouchSupport ends a path only after a frame without its slot (mt_CleanupOldPaths): a slot the last frame
             * lifted waits one frame, unless no other slot is free. */
            for (unsigned pass = 0; pass < 2 && slot < 0; ++pass) {
                const uint16_t avoid = (uint16_t)(used_mask | (pass ? 0u : state->retired_last));
                for (unsigned s = 0; s < PIPA_MT_SLOTS; ++s) {
                    if (!(avoid & (uint16_t)(1u << s))) {
                        slot = (int)s;
                        used_mask |= (uint16_t)(1u << s);
                        break;
                    }
                }
            }
            if (slot < 0) continue;
            cstate = 3u;
            state->slots[slot].active = 1;
            state->slots[slot].contact_id = fingers[i].contact_id;
        }
        state->slots[slot].touching = 1;
        state->slots[slot].x = fingers[i].x;
        state->slots[slot].y = fingers[i].y;
        const uint8_t pressure = (button && !primary_assigned) ? 100u : 10u;
        primary_assigned = 1;
        mt_pack_contact(frame + 4 + 9 * nrecords, fingers[i].x, fingers[i].y, cstate, pressure, (uint8_t)(slot + 1));
        ++nrecords;
    }

    unsigned active_now = 0;
    for (unsigned s = 0; s < PIPA_MT_SLOTS; ++s) {
        if (state->slots[s].active) ++active_now;
    }
    state->fingers_down = (uint8_t)active_now;

    if (nrecords == 0 && button == state->buttons) return;
    state->buttons = button;
    uint16_t retired_mask = 0;
    for (unsigned s = 0; s < PIPA_MT_SLOTS; ++s) {
        if (retired_slot[s]) retired_mask |= (uint16_t)(1u << s);
    }
    state->retired_last = retired_mask;

    mt_pack_header(frame, button, mt_next_ts21(state, frame_ms));
    out->length[out->count] = 4u + 9u * nrecords;
    ++out->count;
    ++state->sent;

    if (had_retired && active_now == 0 && button == 0 && out->count < PIPA_MT_MAX_OUT) {
        uint8_t *empty = out->data[out->count];
        mt_pack_header(empty, 0u, mt_next_ts21(state, state->last_ts21 + 1u));
        out->length[out->count] = 4u;
        ++out->count;
        ++state->sent;
        state->retired_last = 0;   /* the empty frame lacks every slot */
    }
}

static inline unsigned pipa_mt_report(struct pipa_mt *state, const uint8_t touchpad[PIPA_MT_PAD_REPORT], uint32_t now_ms,
                          struct pipa_mt_batch *out)
{
    if (!out) return 0;
    out->count = 0;
    if (!state || !touchpad || touchpad[0] != PIPA_MT_PAD_ID) return 0;

    ++state->reports;
    const uint8_t raw_buttons = touchpad[1];
    const uint8_t count = touchpad[PIPA_MT_PAD_REPORT - 1];
    if (count > PIPA_MT_PAD_FINGERS) ++state->wide;

    struct pipa_mt_finger pkt[PIPA_MT_PAD_FINGERS];
    uint8_t pkt_n = 0;
    for (uint32_t f = 0; f < PIPA_MT_PAD_FINGERS; ++f) {
        const uint8_t *p = touchpad + 2 + 6 * f;
        if (!(p[0] & 1u)) continue;
        mt_stage_add(pkt, &pkt_n, p[1], (uint16_t)(p[2] | p[3] << 8), (uint16_t)(p[4] | p[5] << 8));
    }

    if (state->staged_packets_left > 0) {
        if (count == 0 && pkt_n > 0 && now_ms - state->staged_at_ms <= PIPA_MT_STAGE_TIMEOUT_MS) {
            state->staged_buttons |= raw_buttons;
            for (uint8_t i = 0; i < pkt_n; ++i) {
                mt_stage_add(state->staged, &state->staged_count, pkt[i].contact_id, pkt[i].x, pkt[i].y);
            }
            --state->staged_packets_left;
            if (state->staged_packets_left == 0) {
                mt_commit_frame(state, state->staged, state->staged_count, state->staged_buttons, now_ms, out);
                state->staged_count = 0;
                state->staged_buttons = 0;
            }
            return out->count;
        }
        state->staged_packets_left = 0;
        mt_commit_frame(state, state->staged, state->staged_count, state->staged_buttons, state->staged_at_ms, out);
        state->staged_count = 0;
        state->staged_buttons = 0;
    }

    if (count == 0 && pkt_n > 0) return out->count;

    if (count > PIPA_MT_PAD_FINGERS && pkt_n > 0) {
        const uint8_t capped = count > PIPA_MT_MAX_FINGERS ? PIPA_MT_MAX_FINGERS : count;
        state->staged_count = 0;
        for (uint8_t i = 0; i < pkt_n; ++i) {
            mt_stage_add(state->staged, &state->staged_count, pkt[i].contact_id, pkt[i].x, pkt[i].y);
        }
        state->staged_buttons = raw_buttons;
        state->staged_at_ms = now_ms;
        state->staged_packets_left = (uint8_t)((capped - 1u) / PIPA_MT_PAD_FINGERS);
        return out->count;
    }

    mt_commit_frame(state, pkt, pkt_n, raw_buttons, now_ms, out);
    return out->count;
}

/* The pad went quiet with fingers or the button down (they rest, or move less than one count): the same contacts once more, as Apple's own
 * trackpads send them while touched. at_ms keeps the time of the last real report, so the jump rule still sees the pause. */
static inline unsigned pipa_mt_repeat(struct pipa_mt *state, uint32_t now_ms, struct pipa_mt_batch *out)
{
    out->count = 0;
    if (!state->fingers_down || state->staged_packets_left) return 0;
    struct pipa_mt_finger held[PIPA_MT_MAX_FINGERS];
    uint8_t n = 0;
    for (unsigned s = 0; s < PIPA_MT_SLOTS && n < PIPA_MT_MAX_FINGERS; ++s) {
        if (!state->slots[s].active) continue;
        held[n].contact_id = state->slots[s].contact_id;
        held[n].x = state->slots[s].x;
        held[n].y = state->slots[s].y;
        ++n;
    }
    const uint32_t real_ms = state->at_ms;
    state->at_ms = now_ms;
    mt_commit_frame(state, held, n, state->buttons, now_ms, out);
    state->at_ms = real_ms;
    return out->count;
}

extern volatile int pipa_kbd_noflipy;   // PipaProf.c, kern.pipa_kbd_noflipy: 1 leaves the pad's Y as the controller sends it

// The pad's report as the Apple trackpad path takes it: Y counted from the other edge (sheng's controller counts Y toward the hinge;
// whether pipa's does is checked on the device with kern.pipa_kbd_noflipy), and a touching contact without confidence (a palm) lifted,
// except a report's only touching contact, which is kept as the finger (sheng: "boot argument keyboard-lone=1": the controller marks every
// contact without confidence for the first seconds). Returns how many contacts were lifted.
static inline unsigned pipa_mt_pad_report(const uint8_t in[PIPA_MT_PAD_REPORT], uint8_t out[PIPA_MT_PAD_REPORT])
{
    unsigned lifted = 0, touching = 0;
    for (uint32_t f = 0; f < PIPA_MT_PAD_FINGERS; ++f) if (in[2 + 6 * f] & 1u) ++touching;
    for (uint32_t i = 0; i < PIPA_MT_PAD_REPORT; ++i) out[i] = in[i];
    for (uint32_t f = 0; f < PIPA_MT_PAD_FINGERS; ++f) {
        uint8_t *p = out + 2 + 6 * f;
        if (!pipa_kbd_noflipy) {
            uint32_t y = (uint32_t)p[4] | (uint32_t)p[5] << 8;
            if (y > PIPA_MT_PAD_Y_MAX) y = PIPA_MT_PAD_Y_MAX;
            y = PIPA_MT_PAD_Y_MAX - y;
            p[4] = (uint8_t)y;
            p[5] = (uint8_t)(y >> 8);
        }
        if ((p[0] & 1u) && !(p[0] & 4u)) {
            if (touching == 1) {
                p[0] |= 4u;
            } else {
                p[0] = (uint8_t)(p[0] & ~3u);
                ++lifted;
            }
        }
    }
    return lifted;
}

#endif
