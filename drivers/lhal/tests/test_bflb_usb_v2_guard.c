#include "bflb_usb_v2_guard.h"

#include <assert.h>
#include <stdio.h>

static void test_cancel_witness(void)
{
    bflb_ep_cancel_witness_t w = {0};
    bflb_f0_counters_t c = {0};

    bflb_ep_cancel_begin(&w, 100);
    assert(w.state == BFLB_EP_CANCEL_PENDING);
    assert(bflb_ep_cancel_witness_step(&w, &c, true) == BFLB_WITNESS_PENDING);
    assert(w.state == BFLB_EP_CANCEL_PENDING);
    assert(c.stale_drop == 1);
    assert(bflb_ep_cancel_witness_step(&w, &c, false) == BFLB_WITNESS_SETTLED);
    assert(w.state == BFLB_EP_CANCEL_SETTLED);
    assert(!bflb_ep_cancel_witness_timeout(&w, &c, 100 + BFLB_EP_CANCEL_WITNESS_TIMEOUT_US));
}

static void test_timeout_never_settles(void)
{
    bflb_ep_cancel_witness_t w = {0};
    bflb_f0_counters_t c = {0};

    bflb_ep_cancel_begin(&w, 1000);
    assert(bflb_ep_cancel_witness_timeout(&w, &c, 1000 + BFLB_EP_CANCEL_WITNESS_TIMEOUT_US));
    assert(w.state == BFLB_EP_CANCEL_PENDING);
    assert(c.witness_timeout == 1);
    assert(bflb_ep_cancel_witness_timeout(&w, 1000 + 2 * BFLB_EP_CANCEL_WITNESS_TIMEOUT_US));
    assert(c.witness_timeout == 1);
}

static void test_f0_idle_is_not_a_deadlock(void)
{
    bflb_f0_guard_t g;
    bflb_f0_input_t in = {
        .guard_ep = 1, .fifo_ep = 1, .armed = true,
        .start = true, .cmplt = false, .fifo_bytes = 0,
        .now_us = 100000
    };

    bflb_f0_guard_init(&g, 1);
    for (unsigned i = 0; i < BFLB_F0_ARM_MIN_PASSES + 5; i++) {
        in.now_us += 1000;
        assert(bflb_f0_guard_step(&g, &in) == BFLB_F0_ACT_NONE);
    }
    assert(g.state != BFLB_F0_FAULT);
    assert(g.cnt.idle > 0);
}

int main(void)
{
    test_cancel_witness();
    test_timeout_never_settles();
    test_f0_idle_is_not_a_deadlock();
    puts("BL USB V2 guard host tests passed");
    return 0;
}
