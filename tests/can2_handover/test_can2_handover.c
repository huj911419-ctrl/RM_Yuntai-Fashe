#include "can2_handover.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static void TestConfigValidation(void)
{
    Can2Handover_s ho;
    Can2HandoverConfig_s good = {
        .initial_delay_ms = 200U,
        .tx_period_ms = 50U,
        .settle_quiet_ms = 40U,
        .settle_max_ms = 500U
    };
    assert(!Can2HandoverInit(NULL, &good, 0U));
    assert(!Can2HandoverInit(&ho, NULL, 0U));

    Can2HandoverConfig_s bad = good;
    bad.tx_period_ms = 9U;
    assert(!Can2HandoverInit(&ho, &bad, 0U));

    bad = good;
    bad.tx_period_ms = 1001U;
    assert(!Can2HandoverInit(&ho, &bad, 0U));

    bad = good;
    bad.settle_quiet_ms = 4U;
    assert(!Can2HandoverInit(&ho, &bad, 0U));

    bad = good;
    bad.settle_max_ms = 39U;
    assert(!Can2HandoverInit(&ho, &bad, 0U));

    bad = good;
    bad.settle_max_ms = 5001U;
    assert(!Can2HandoverInit(&ho, &bad, 0U));

    assert(Can2HandoverInit(&ho, &good, 100U));
    assert(ho.state == CAN2_HANDOVER_WAIT_ACK);
    assert(!Can2HandoverMasterOwns(&ho));
    assert(strcmp(Can2HandoverStateName(ho.state), "WAIT_ACK") == 0);

    uint8_t tx[CAN2_HANDOVER_DLC];
    Can2HandoverGetTxPayload(tx);
    const uint8_t expected_tx[CAN2_HANDOVER_DLC] = {
        0xA5U, 0x5AU, 0x01U, 0x01U, 0x00U, 0x00U, 0x00U, 0x55U
    };
    assert(memcmp(tx, expected_tx, CAN2_HANDOVER_DLC) == 0);
}

static void TestWaitAckAndInvalidRx(void)
{
    Can2Handover_s ho;
    Can2HandoverConfig_s cfg = {
        .initial_delay_ms = 200U,
        .tx_period_ms = 50U,
        .settle_quiet_ms = 40U,
        .settle_max_ms = 500U
    };
    assert(Can2HandoverInit(&ho, &cfg, 0U));

    /* Silent during initial 200 ms. */
    for (uint32_t t = 0U; t < 200U; t += 2U)
    {
        Can2HandoverStepResult_s r = Can2HandoverStep(&ho, t);
        assert(!r.send_303 && !r.yaw_tx_allowed && !r.yaw_rx_allowed && !r.takeover_just_completed);
    }
    assert(ho.tx_303_count == 0U);

    /* First TX at 200 ms, then every 50 ms. */
    Can2HandoverStepResult_s r = Can2HandoverStep(&ho, 200U);
    assert(r.send_303 && !r.yaw_tx_allowed && !r.yaw_rx_allowed);
    assert(ho.tx_303_count == 1U);

    r = Can2HandoverStep(&ho, 248U);
    assert(!r.send_303);
    r = Can2HandoverStep(&ho, 250U);
    assert(r.send_303);
    assert(ho.tx_303_count == 2U);

    /* Wrong DLC and 1-bit flipped byte rejected. */
    const uint8_t valid_rx[CAN2_HANDOVER_DLC] = {
        0x5AU, 0xA5U, 0x01U, 0x01U, 0x00U, 0x00U, 0x00U, 0xAAU
    };
    assert(!Can2HandoverOnRx403(&ho, valid_rx, 7U, 260U));
    assert(ho.rx_403_invalid_count == 1U && ho.rx_403_valid_count == 0U);
    assert(ho.last_rx_len == 7U);
    assert(ho.state == CAN2_HANDOVER_WAIT_ACK);

    uint8_t bad_byte[CAN2_HANDOVER_DLC];
    memcpy(bad_byte, valid_rx, sizeof(bad_byte));
    bad_byte[7] ^= 0x01U;
    assert(!Can2HandoverOnRx403(&ho, bad_byte, 8U, 262U));
    assert(ho.rx_403_invalid_count == 2U && ho.rx_403_valid_count == 0U);
    assert(ho.last_rx_403[7] == 0xABU);
    assert(ho.state == CAN2_HANDOVER_WAIT_ACK);

    /* Observing motor RX while waiting increments counter without advancing state. */
    Can2HandoverObserveMotorRx(&ho, 264U);
    Can2HandoverObserveMotorRx(&ho, 266U);
    assert(ho.motor_rx_during_wait == 2U);
    assert(ho.state == CAN2_HANDOVER_WAIT_ACK);
}

static void TestSettleQuietAndTakeover(void)
{
    Can2Handover_s ho;
    Can2HandoverConfig_s cfg = {
        .initial_delay_ms = 200U,
        .tx_period_ms = 50U,
        .settle_quiet_ms = 40U,
        .settle_max_ms = 500U
    };
    const uint8_t valid_rx[CAN2_HANDOVER_DLC] = {
        0x5AU, 0xA5U, 0x01U, 0x01U, 0x00U, 0x00U, 0x00U, 0xAAU
    };
    assert(Can2HandoverInit(&ho, &cfg, 0U));
    assert(Can2HandoverOnRx403(&ho, valid_rx, 8U, 300U));
    assert(ho.state == CAN2_HANDOVER_SETTLING);
    assert(strcmp(Can2HandoverStateName(ho.state), "SETTLING") == 0);
    assert(ho.rx_403_valid_count == 1U);

    /* No 0x303 TX while settling. */
    Can2HandoverStepResult_s r = Can2HandoverStep(&ho, 330U);
    assert(!r.send_303 && !r.yaw_tx_allowed && !r.takeover_just_completed);

    /* Late motor RX at 330 ms restarts 40 ms quiet timer -> still settling at 368 ms. */
    Can2HandoverObserveMotorRx(&ho, 330U);
    r = Can2HandoverStep(&ho, 368U);
    assert(ho.state == CAN2_HANDOVER_SETTLING);
    assert(!r.yaw_tx_allowed && !r.takeover_just_completed);

    /* Duplicate valid 0x403 during SETTLING is safe and does not abort or reset settle. */
    assert(Can2HandoverOnRx403(&ho, valid_rx, 8U, 369U));
    assert(ho.rx_403_valid_count == 2U);
    assert(ho.state == CAN2_HANDOVER_SETTLING);

    /* Quiet for 40 ms since 330 ms -> MASTER_OWNS at 370 ms with one-shot pulse. */
    r = Can2HandoverStep(&ho, 370U);
    assert(ho.state == CAN2_HANDOVER_MASTER_OWNS);
    assert(strcmp(Can2HandoverStateName(ho.state), "MASTER") == 0);
    assert(Can2HandoverMasterOwns(&ho));
    assert(r.takeover_just_completed && r.yaw_tx_allowed && r.yaw_rx_allowed && !r.send_303);

    /* Next step does not repeat takeover_just_completed. */
    r = Can2HandoverStep(&ho, 372U);
    assert(!r.takeover_just_completed && r.yaw_tx_allowed && r.yaw_rx_allowed);
}

static void TestSettleAbortAndRetry(void)
{
    Can2Handover_s ho;
    Can2HandoverConfig_s cfg = {
        .initial_delay_ms = 200U,
        .tx_period_ms = 50U,
        .settle_quiet_ms = 40U,
        .settle_max_ms = 500U
    };
    const uint8_t valid_rx[CAN2_HANDOVER_DLC] = {
        0x5AU, 0xA5U, 0x01U, 0x01U, 0x00U, 0x00U, 0x00U, 0xAAU
    };
    assert(Can2HandoverInit(&ho, &cfg, 0U));
    assert(Can2HandoverOnRx403(&ho, valid_rx, 8U, 300U));

    for (uint32_t t = 320U; t < 800U; t += 20U)
    {
        Can2HandoverObserveMotorRx(&ho, t);
        Can2HandoverStepResult_s r = Can2HandoverStep(&ho, t);
        assert(ho.state == CAN2_HANDOVER_SETTLING);
        assert(!r.yaw_tx_allowed);
    }
    /* At t=800 ms, settle_max_ms (500 ms) elapsed -> abort back to WAIT_ACK. */
    Can2HandoverStepResult_s r = Can2HandoverStep(&ho, 800U);
    assert(ho.state == CAN2_HANDOVER_WAIT_ACK);
    assert(ho.settle_abort_count == 1U);
    assert(!r.yaw_tx_allowed);

    /* Next step immediately resumes sending 0x303. */
    r = Can2HandoverStep(&ho, 802U);
    assert(r.send_303);
    assert(ho.tx_303_count == 1U);
}

static void TestBypassAndWrapAround(void)
{
    Can2Handover_s ho;
    Can2HandoverConfig_s cfg = {
        .initial_delay_ms = 200U,
        .tx_period_ms = 50U,
        .settle_quiet_ms = 40U,
        .settle_max_ms = 500U
    };
    const uint8_t valid_rx[CAN2_HANDOVER_DLC] = {
        0x5AU, 0xA5U, 0x01U, 0x01U, 0x00U, 0x00U, 0x00U, 0xAAU
    };
    /* Tick wrap-around across 0xFFFFFFFF -> 0x00000100. */
    uint32_t t0 = 0xFFFFFFF0U;
    assert(Can2HandoverInit(&ho, &cfg, t0));
    assert(!Can2HandoverStep(&ho, t0 + 198U).send_303);
    assert(Can2HandoverStep(&ho, t0 + 200U).send_303);
    assert(Can2HandoverOnRx403(&ho, valid_rx, 8U, t0 + 210U));
    assert(!Can2HandoverStep(&ho, t0 + 248U).takeover_just_completed);
    Can2HandoverStepResult_s r = Can2HandoverStep(&ho, t0 + 250U);
    assert(r.takeover_just_completed && Can2HandoverMasterOwns(&ho));

    /* Bypass works and is idempotent once already MASTER_OWNS. */
    Can2HandoverForceMaster(&ho);
    r = Can2HandoverStep(&ho, t0 + 252U);
    assert(!r.takeover_just_completed && !ho.bypassed);

    assert(Can2HandoverInit(&ho, &cfg, 0U));
    Can2HandoverForceMaster(&ho);
    r = Can2HandoverStep(&ho, 10U);
    assert(ho.bypassed && r.takeover_just_completed && Can2HandoverMasterOwns(&ho));
    Can2HandoverForceMaster(&ho);
    r = Can2HandoverStep(&ho, 12U);
    assert(!r.takeover_just_completed && Can2HandoverMasterOwns(&ho));
}

static void TestManualTriggerIdleToMaster(void)
{
    Can2Handover_s ho;
    Can2HandoverConfig_s cfg = {
        .initial_delay_ms = 200U,
        .tx_period_ms = 50U,
        .settle_quiet_ms = 40U,
        .settle_max_ms = 500U,
        .manual_trigger = true
    };
    const uint8_t valid_rx[CAN2_HANDOVER_DLC] = {
        0x5AU, 0xA5U, 0x01U, 0x01U, 0x00U, 0x00U, 0x00U, 0xAAU
    };
    assert(Can2HandoverInit(&ho, &cfg, 0U));
    assert(ho.state == CAN2_HANDOVER_IDLE);
    assert(strcmp(Can2HandoverStateName(ho.state), "IDLE") == 0);

    /* Never sends 0x303 while IDLE, even after a long wait. */
    for (uint32_t t = 0U; t <= 1000U; t += 10U)
    {
        Can2HandoverStepResult_s r = Can2HandoverStep(&ho, t);
        assert(!r.send_303 && !r.yaw_tx_allowed && !r.yaw_rx_allowed && !r.takeover_just_completed);
    }
    assert(ho.tx_303_count == 0U);

    /* Manual trigger immediately transitions IDLE -> WAIT_ACK and sends 0x303 on the same tick. */
    assert(Can2HandoverRequestTakeover(&ho, 1000U));
    assert(ho.state == CAN2_HANDOVER_WAIT_ACK);
    assert(!Can2HandoverRequestTakeover(&ho, 1002U)); /* Only valid from IDLE. */
    Can2HandoverStepResult_s r = Can2HandoverStep(&ho, 1000U);
    assert(r.send_303 && ho.tx_303_count == 1U && !r.yaw_tx_allowed);

    /* Slave replies 0x403 -> SETTLING -> MASTER_OWNS after 40 ms quiet. */
    assert(Can2HandoverOnRx403(&ho, valid_rx, 8U, 1005U));
    assert(ho.state == CAN2_HANDOVER_SETTLING);
    assert(!Can2HandoverStep(&ho, 1043U).takeover_just_completed);
    r = Can2HandoverStep(&ho, 1045U);
    assert(r.takeover_just_completed && Can2HandoverMasterOwns(&ho));

    /* Bypass also works directly from IDLE. */
    assert(Can2HandoverInit(&ho, &cfg, 0U));
    assert(ho.state == CAN2_HANDOVER_IDLE);
    Can2HandoverForceMaster(&ho);
    r = Can2HandoverStep(&ho, 50U);
    assert(ho.bypassed && r.takeover_just_completed && Can2HandoverMasterOwns(&ho));
}

static void TestDirectTakeoverWithoutAck(void)
{
    Can2Handover_s ho;
    Can2HandoverConfig_s cfg = {
        .initial_delay_ms = 200U,
        .tx_period_ms = 50U,
        .settle_quiet_ms = 40U,
        .settle_max_ms = 500U,
        .manual_trigger = true,
        .direct_takeover = true
    };
    assert(Can2HandoverInit(&ho, &cfg, 0U));
    assert(ho.state == CAN2_HANDOVER_IDLE);
    Can2HandoverStepResult_s r = Can2HandoverStep(&ho, 400U);
    assert(!r.send_303 && !r.yaw_tx_allowed && ho.tx_303_count == 0U);

    assert(Can2HandoverRequestTakeover(&ho, 500U));
    assert(ho.state == CAN2_HANDOVER_SETTLING);
    r = Can2HandoverStep(&ho, 500U);
    assert(r.send_303 && ho.tx_303_count == 1U && !r.yaw_tx_allowed && !r.takeover_just_completed);

    /* Even without 0x403 and even with motor RX at 520 ms, takes over at 540 ms. */
    Can2HandoverObserveMotorRx(&ho, 520U);
    r = Can2HandoverStep(&ho, 538U);
    assert(!r.send_303 && !r.yaw_tx_allowed && ho.state == CAN2_HANDOVER_SETTLING);

    r = Can2HandoverStep(&ho, 540U);
    assert(r.takeover_just_completed && r.yaw_tx_allowed && r.yaw_rx_allowed);
    assert(ho.state == CAN2_HANDOVER_MASTER_OWNS && ho.tx_303_count == 1U);
}

int main(void)
{
    TestConfigValidation();
    TestWaitAckAndInvalidRx();
    TestSettleQuietAndTakeover();
    TestSettleAbortAndRetry();
    TestBypassAndWrapAround();
    TestManualTriggerIdleToMaster();
    TestDirectTakeoverWithoutAck();
    printf("test_can2_handover: ALL PASSED\n");
    return 0;
}
