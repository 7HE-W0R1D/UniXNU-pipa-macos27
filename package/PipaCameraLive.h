/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* kern.pipa_camera_live: this header, then (when asked for more than the header) the newest frame, packed RAW10. Shared with user space. */
#ifndef PIPA_CAMERA_LIVE_H
#define PIPA_CAMERA_LIVE_H
#include <stdint.h>
#define PIPA_CAMERA_LIVE_MAGIC 0x4d414350u       /* PCAM */
struct pipa_camera_live_header {
    uint32_t magic;
    int32_t state;                               /* enum cam_stream_state: 1 starting, 2 running, 3 ended, negative failed */
    uint32_t source, width, height, stride, seq, frames, bad, starved, worst_gap_us, exposure_changes, coarse, gain, mean, site[4], focus_state, focus_best, crc;
    uint64_t time_us, now_us, first_us, last_us;
    uint32_t bayer;                              /* 0 rear BGGR, 1 front GRBG */
    uint32_t spare[1];
};
#ifdef __cplusplus
static_assert(sizeof(struct pipa_camera_live_header) == 128, "shared layout");
#else
_Static_assert(sizeof(struct pipa_camera_live_header) == 128, "shared layout");
#endif
#endif
