/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Continuous raw frames for CameraCapture.h: four buffers, two of them always queued in the write master (its image address register is a queue:
 * Linux v6.15 camss vfe_enable_output_v2 and vfe_buf_done keep two in it), one holds the newest picture, one is spare or with the reader.
 * The end of every buffer is marked before it is queued: a picture is only handed out if the camera overwrote that mark. */
#ifndef PIPA_CAMERA_STREAM_H
#define PIPA_CAMERA_STREAM_H
#include <stdint.h>

#define CAM_STREAM_BUFFERS 4
#define CAM_STREAM_IDLE_US 10000000ULL           /* nobody read for this long: the camera goes off */
#define CAM_STREAM_MARK 0x5aa5c33c96690ff0ULL
enum cam_stream_state {CAM_STREAM_OFF = 0, CAM_STREAM_STARTING = 1, CAM_STREAM_RUNNING = 2, CAM_STREAM_ENDED = 3,
                       CAM_STREAM_NO_FRAMES = -1, CAM_STREAM_BAD_FRAMES = -2, CAM_STREAM_NO_ROOM = -3, CAM_STREAM_FAILED = -4};
struct cam_stream {
    void *ctx;
    uint64_t (*now_us)(void *ctx);
    void (*lock)(void *ctx, int on);             /* guards latest, held and the stamps against the reader */
    volatile int stop, state;
    volatile uint64_t read_us;                   /* the reader's last visit */
    int latest, held;                            /* buffer numbers, -1 none */
    uint32_t bytes, seq, seqs[CAM_STREAM_BUFFERS];
    uint64_t stamps[CAM_STREAM_BUFFERS], first_us, last_us;
    uint32_t frames, bad, starved, worst_gap_us, exposure_changes, crc, ife, status[4];
};
static inline void cam_barrier(void) {
#ifdef __aarch64__
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}
/* For the reader, lock held by neither: takes the newest picture out of circulation until cam_stream_release. -1: none. */
static inline int cam_stream_hold(struct cam_stream *t) {
    t->lock(t->ctx, 1);
    const int b = t->state == CAM_STREAM_RUNNING && t->held < 0 ? t->latest : -1;
    if (b >= 0) t->held = b;
    t->read_us = t->now_us(t->ctx);
    t->lock(t->ctx, 0);
    return b;
}
static inline void cam_stream_release(struct cam_stream *t) {t->lock(t->ctx, 1); t->held = -1; t->lock(t->ctx, 0);}
#endif
