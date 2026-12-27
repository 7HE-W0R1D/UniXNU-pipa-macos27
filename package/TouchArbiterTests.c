// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test: cc -Wall -Wextra -Werror TouchArbiterTests.c -o t && ./t
#include <assert.h>
#include <stdio.h>
#include "TouchArbiter.h"

int main(void) {
    struct touch_arbiter a = {0, 0};
    // A stroke alone: all of it goes out.
    assert(touch_arbiter_script(&a, 1, 1) && touch_arbiter_script(&a, 0, 1) && touch_arbiter_script(&a, 0, 0) && !a.script_down);
    // A real finger lands during a stroke: the scripted one is lifted once, the rest of the stroke is dropped, its lift too.
    assert(touch_arbiter_script(&a, 1, 1));
    assert(touch_arbiter_real(&a, 1) == 1 && touch_arbiter_real(&a, 1) == 0);
    assert(!touch_arbiter_script(&a, 0, 1));
    assert(touch_arbiter_real(&a, 0) == 0);
    assert(!touch_arbiter_script(&a, 0, 1) && !touch_arbiter_script(&a, 0, 0));   // still dropped after the real finger has gone
    // No stroke begins while a real finger is down, nor a second one beside a first; afterwards they work again.
    touch_arbiter_real(&a, 2);
    assert(!touch_arbiter_script(&a, 1, 1));
    touch_arbiter_real(&a, 0);
    assert(touch_arbiter_script(&a, 1, 1) && !touch_arbiter_script(&a, 1, 1));
    assert(touch_arbiter_script(&a, 0, 0));
    puts("TouchArbiterTests PASS");
    return 0;
}
