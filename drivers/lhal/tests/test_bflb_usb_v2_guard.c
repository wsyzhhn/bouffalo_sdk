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
    assert(bflb_ep_cancel_witness_timeout(&w, &c, 1000 + 2 * BFLB_EP_CANCEL_WITNESS_TIMEOUT_US));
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

static void test_f0_idle_time_is_not_charged_to_later_data(void)
{
    bflb_f0_guard_t g;
    bflb_f0_input_t in = {
        .guard_ep = 1, .fifo_ep = 1, .armed = true,
        .start = true, .cmplt = false, .fifo_bytes = 0,
        .now_us = 0
    };

    bflb_f0_guard_init(&g, 1);

    /* A long host pause must not open the queued-data evidence window. */
    for (unsigned i = 0; i < 500; i++) {
        in.now_us += 1000;
        assert(bflb_f0_guard_step(&g, &in) == BFLB_F0_ACT_NONE);
    }
    assert(g.data_passes == 0);
    assert(g.data_since_us == 0);

    /* The evidence window starts only when bytes first appear. */
    in.fifo_bytes = 64;
    for (unsigned i = 0; i < BFLB_F0_ARM_MIN_PASSES - 1; i++) {
        in.now_us += 1000;
        assert(bflb_f0_guard_step(&g, &in) == BFLB_F0_ACT_NONE);
    }
    assert(g.data_passes == BFLB_F0_ARM_MIN_PASSES - 1);
    in.now_us += 1000;
    assert(bflb_f0_guard_step(&g, &in) == BFLB_F0_ACT_ABORT);
    assert(g.state == BFLB_F0_RECOVERING);
}

static void test_f0_repeated_recovery_escalates_to_fault(void)
{
    bflb_f0_guard_t g;
    bflb_f0_input_t in = {
        .guard_ep = 1, .fifo_ep = 1, .armed = true,
        .start = true, .cmplt = false, .fifo_bytes = 64,
        .now_us = 0
    };

    bflb_f0_guard_init(&g, 1);

    for (unsigned episode = 0; episode < BFLB_F0_MAX_ABORTS; episode++) {
        bflb_f0_action_t expected =
            (episode + 1 == BFLB_F0_MAX_ABORTS) ?
            BFLB_F0_ACT_FAULT : BFLB_F0_ACT_ABORT;

        for (unsigned i = 0; i < BFLB_F0_ARM_MIN_PASSES; i++) {
            in.now_us += 1000;
            bflb_f0_action_t action = bflb_f0_guard_step(&g, &in);
            if (i + 1 < BFLB_F0_ARM_MIN_PASSES) {
                assert(action == BFLB_F0_ACT_NONE);
            } else {
                assert(action == expected);
            }
        }

        if (expected == BFLB_F0_ACT_ABORT) {
            /* One clean G3 pass witnesses silence and synthesises recovery. */
            in.cmplt = false;
            in.now_us += 1000;
            assert(bflb_f0_guard_step(&g, &in) == BFLB_F0_ACT_SYNTH);
            assert(g.state == BFLB_F0_ARMED);
        }
    }

    assert(g.state == BFLB_F0_FAULT);
    assert(g.cnt.fault == 1);
}

static void test_f0_real_completion_clears_abort_streak(void)
{
    bflb_f0_guard_t g;
    bflb_f0_input_t in = {
        .guard_ep = 1, .fifo_ep = 1, .armed = true,
        .start = true, .cmplt = false, .fifo_bytes = 64,
        .now_us = 0
    };

    bflb_f0_guard_init(&g, 1);
    for (unsigned i = 0; i < BFLB_F0_ARM_MIN_PASSES; i++) {
        in.now_us += 1000;
        bflb_f0_guard_step(&g, &in);
    }
    assert(g.state == BFLB_F0_RECOVERING);

    in.cmplt = false;
    in.now_us += 1000;
    assert(bflb_f0_guard_step(&g, &in) == BFLB_F0_ACT_SYNTH);
    assert(g.abort_streak == 1);

    in.cmplt = true;
    in.now_us += 1000;
    assert(bflb_f0_guard_step(&g, &in) == BFLB_F0_ACT_NONE);
    assert(g.abort_streak == 0);
    assert(g.abort_cnt == 0);
}

int main(void)
{
    test_cancel_witness();
    test_timeout_never_settles();
    test_f0_idle_is_not_a_deadlock();
    test_f0_idle_time_is_not_charged_to_later_data();
    test_f0_repeated_recovery_escalates_to_fault();
    test_f0_real_completion_clears_abort_streak();
    puts("BL USB V2 guard host tests passed");
    return 0;
}
