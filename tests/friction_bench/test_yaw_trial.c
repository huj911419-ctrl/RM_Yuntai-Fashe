/* Host unit test for pure-C11 YawTrial (+/-30 deg fenced autonomous pulses). */
#include "yaw_trial.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    YawTrial_s t;
    YawTrialInit(&t);
    assert(t.state == YAW_TRIAL_IDLE && !t.anchor_valid);

    /* Reject out-of-range commands. */
    assert(!YawTrialStartPulse(&t, 0.0, 100, 200, 0U));
    assert(!YawTrialStartPulse(&t, 0.0, 700, 200, 0U));
    assert(!YawTrialStartPulse(&t, 0.0, 300, 30U, 0U));
    assert(!YawTrialStartPulse(&t, 0.0, 300, 700U, 0U));

    /* Set anchor and run a +400 m (=> -yaw) 220 ms pulse. */
    YawTrialSetAnchor(&t, 1.0);
    assert(t.anchor_valid && fabs(t.anchor_yaw_rad - 1.0) < 1e-9);
    assert(YawTrialStartPulse(&t, 1.0, 400, 220U, 100U));

    float ch0 = 0.0f;
    assert(YawTrialStep(&t, 102U, 0.99, true, true, true, false, &ch0));
    assert(fabsf(ch0 - 0.40f) < 1e-6f);
    assert(YawTrialStep(&t, 318U, 0.70, true, true, true, false, &ch0));
    assert(!YawTrialStep(&t, 320U, 0.70, true, true, true, false, &ch0));
    assert(ch0 == 0.0f && t.state == YAW_TRIAL_IDLE && t.completed_count == 1U);

    /* Soft fence ends pulse early without abort when moving outward past 0.48 rad. */
    assert(YawTrialStartPulse(&t, 0.60, 400, 400U, 400U));
    assert(!YawTrialStep(&t, 410U, 0.51, true, true, true, false, &ch0));
    assert(t.state == YAW_TRIAL_IDLE && t.last_abort == YAW_TRIAL_ABORT_NONE && ch0 == 0.0f);

    /* Hard fence (+/-0.52 rad) aborts immediately. */
    assert(YawTrialStartPulse(&t, 0.80, 400, 400U, 500U));
    assert(!YawTrialStep(&t, 502U, 0.47, true, true, true, false, &ch0));
    assert(t.state == YAW_TRIAL_IDLE && t.last_abort == YAW_TRIAL_ABORT_FENCE && ch0 == 0.0f);

    /* Manual stick touch, remote loss, disarm, and fault each abort immediately. */
    assert(YawTrialStartPulse(&t, 1.0, -350, 200U, 600U));
    assert(!YawTrialStep(&t, 602U, 1.0, true, false, true, false, &ch0));
    assert(t.last_abort == YAW_TRIAL_ABORT_MANUAL_OVERRIDE);

    assert(YawTrialStartPulse(&t, 1.0, -350, 200U, 700U));
    assert(!YawTrialStep(&t, 702U, 1.0, false, true, true, false, &ch0));
    assert(t.last_abort == YAW_TRIAL_ABORT_REMOTE_LOST);

    assert(YawTrialStartPulse(&t, 1.0, -350, 200U, 800U));
    assert(!YawTrialStep(&t, 802U, 1.0, true, true, false, false, &ch0));
    assert(t.last_abort == YAW_TRIAL_ABORT_NOT_ARMED);

    assert(YawTrialStartPulse(&t, 1.0, -350, 200U, 900U));
    assert(!YawTrialStep(&t, 902U, 1.0, true, true, true, true, &ch0));
    assert(t.last_abort == YAW_TRIAL_ABORT_FAULT);

    /* Centering drives toward anchor with correct sign (yaw < anchor => ch0 < 0). */
    assert(YawTrialStartCenter(&t, 0.70, 1000U));
    assert(YawTrialStep(&t, 1002U, 0.70, true, true, true, false, &ch0));
    assert(ch0 < -0.10f && ch0 >= -0.32f);
    assert(!YawTrialStep(&t, 1100U, 0.99, true, true, true, false, &ch0));
    assert(t.state == YAW_TRIAL_IDLE && ch0 == 0.0f);

    /* Centering timeout aborts safely. */
    assert(YawTrialStartCenter(&t, 0.70, 2000U));
    assert(!YawTrialStep(&t, 2000U + YAW_TRIAL_CENTER_MAX_MS + 1U, 0.80, true, true, true, false, &ch0));
    assert(t.last_abort == YAW_TRIAL_ABORT_TIMEOUT);

    puts("PASS yaw_trial: bounds, soft/hard +/-30deg fence, interlocks, centering, timeout");
    return 0;
}
