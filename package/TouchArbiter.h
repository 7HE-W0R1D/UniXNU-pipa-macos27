// SPDX-License-Identifier: BSD-2-Clause-Patent
// Who may report fingers: the touch controller or a scripted stroke (kern.pipa_touch_play), never both. Each report is the whole set of
// fingers, so two reporters at once lift each other's finger with every report; WindowServer hung in its gesture code when the owner touched
// the screen during a scripted swipe (2026-12-24). A real finger always wins: it lifts the scripted one, and that stroke ends.
#pragma once

struct touch_arbiter {int real_down, script_down;};

// A scripted report. first: the stroke's first one. 1: send it; 0: drop it and end the stroke.
static inline int touch_arbiter_script(struct touch_arbiter *a, int first, unsigned count) {
    if (first ? (a->real_down || a->script_down) : !a->script_down) return 0;
    a->script_down = count != 0;
    return 1;
}

// A report of the controller, which is always sent. 1: send an empty report first, to lift the scripted finger.
static inline int touch_arbiter_real(struct touch_arbiter *a, unsigned count) {
    const int lift = a->script_down;
    a->script_down = 0;
    a->real_down = count != 0;
    return lift;
}
